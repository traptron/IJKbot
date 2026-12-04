#!/usr/bin/env python3
"""Save and display the bounded RTAB-Map preview associated with an occupancy map."""

import argparse
import hashlib
import json
from pathlib import Path
import tempfile
import time
from zipfile import BadZipFile

from geometry_msgs.msg import Point
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker
import yaml


TOPIC = '/terrain/rviz_map'
MAX_VOXELS = 8000


def map_revision(path: Path) -> str:
    config = yaml.safe_load(path.read_text(encoding='utf-8'))
    geometry = {key: config.get(key) for key in (
        'origin', 'resolution', 'negate', 'occupied_thresh', 'free_thresh', 'mode',
    )}
    digest = hashlib.sha256(json.dumps(geometry, sort_keys=True).encode())
    with (path.parent / config['image']).open('rb') as stream:
        for block in iter(lambda: stream.read(65536), b''):
            digest.update(block)
    return digest.hexdigest()


def save_preview(map_path: Path, marker: Marker) -> None:
    if (marker.header.frame_id != 'map' or marker.type != Marker.CUBE_LIST
            or marker.action != Marker.ADD or not 0 < len(marker.points) <= MAX_VOXELS):
        raise ValueError('Expected a bounded 3D preview in the map frame')
    points = np.asarray([(p.x, p.y, p.z) for p in marker.points], dtype=np.float32)
    colors = marker.colors or [marker.color] * len(points)
    rgba = np.asarray([(c.r, c.g, c.b, c.a) for c in colors], dtype=np.float32)
    scale = np.asarray([marker.scale.x, marker.scale.y, marker.scale.z], dtype=np.float32)
    if (len(rgba) != len(points) or not np.isfinite(points).all() or not np.isfinite(rgba).all()
            or not np.all((scale > 0) & (scale <= 1))):
        raise ValueError('Invalid 3D preview geometry')
    destination = map_path.with_suffix('.preview.npz')
    with tempfile.NamedTemporaryFile(dir=map_path.parent, suffix='.npz', delete=False) as stream:
        temporary = Path(stream.name)
        try:
            np.savez_compressed(stream, revision=map_revision(map_path), points=points,
                                scale=scale, colors=np.rint(np.clip(rgba, 0., 1.)*255).astype(np.uint8))
            stream.close()
            temporary.replace(destination)
        finally:
            temporary.unlink(missing_ok=True)


def load_preview(map_path: Path) -> Marker:
    with np.load(map_path.with_suffix('.preview.npz'), allow_pickle=False) as data:
        if data['revision'].item() != map_revision(map_path):
            raise ValueError('Сохранённый 3D-слой принадлежит другой версии карты')
        points, scale, colors = data['points'], data['scale'], data['colors']
    if (points.ndim != 2 or not 0 < len(points) <= MAX_VOXELS or points.shape[1] != 3
            or not np.isfinite(points).all() or scale.shape != (3,)
            or not np.all((scale > 0) & (scale <= 1))
            or colors.shape != (len(points), 4) or colors.dtype != np.uint8):
        raise ValueError('Некорректная геометрия сохранённого 3D-слоя')
    marker = Marker(ns='rtabmap', id=0, type=Marker.CUBE_LIST)
    # A static view uses the map frame at the latest available transform.
    marker.header.frame_id = 'map'
    marker.pose.orientation.w = 1.
    marker.scale.x, marker.scale.y, marker.scale.z = scale.tolist()
    marker.color.a = 1.
    marker.points = [Point(x=x, y=y, z=z) for x, y, z in points.tolist()]
    marker.colors = [ColorRGBA(r=r, g=g, b=b, a=a) for r, g, b, a in (colors / 255.).tolist()]
    return marker


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('capture', 'publish'))
    parser.add_argument('map', type=Path)
    parser.add_argument('--timeout', type=float, default=30.)
    parser.add_argument('--if-available', action='store_true')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('ijk_saved_3d_map')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    try:
        if args.action == 'publish':
            marker = load_preview(args.map)
            publisher = node.create_publisher(Marker, TOPIC, qos)
            publisher.publish(marker)
            node.get_logger().info(f'Загружена 3D-карта {args.map.stem} ({len(marker.points)} элементов)')
            rclpy.spin(node)
        else:
            received = []

            def receive(msg):
                if msg.action == Marker.ADD and msg.points:
                    received.append(msg)

            node.create_subscription(Marker, TOPIC, receive, qos)
            deadline = time.monotonic() + args.timeout
            while not received and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.15)
            if received:
                save_preview(args.map, received[-1])
                node.get_logger().info(f'Сохранена 3D-карта {args.map.stem}')
            elif not args.if_available:
                raise RuntimeError('Нет 3D-слоя RTAB-Map в /terrain/rviz_map')
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (BadZipFile, KeyError, OSError, ValueError, RuntimeError) as error:
        node.get_logger().error(str(error))
        raise SystemExit(1) from error
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
