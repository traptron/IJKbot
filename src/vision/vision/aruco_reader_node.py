#!/usr/bin/env python3
"""Read ArUco IDs from the compressed D435 colour stream."""

import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import Int32, Int32MultiArray

from .core.aruco import ArucoDetector, annotate


class ArucoReaderNode(Node):
    """Publish visible IDs and a confirmed ID with its annotated evidence frame."""

    def __init__(self) -> None:
        super().__init__('aruco_reader_node')
        self.declare_parameter('image_topic', '/camera/color/image_raw/compressed')
        self.declare_parameter('ids_topic', '/vision/aruco/ids')
        self.declare_parameter('id_topic', '/vision/aruco/id')
        self.declare_parameter('image_output_topic', '/vision/aruco/image/compressed')
        self.declare_parameter('dictionary', 'DICT_6X6_250')
        self.declare_parameter('confirm_frames', 3)
        self.declare_parameter('max_fps', 5.0)

        confirm_frames = int(self.get_parameter('confirm_frames').value)
        max_fps = float(self.get_parameter('max_fps').value)
        if confirm_frames < 1 or max_fps <= 0:
            raise ValueError('confirm_frames and max_fps must be positive')
        self._detector = ArucoDetector(str(self.get_parameter('dictionary').value))
        self._confirm_frames = confirm_frames
        self._min_interval = 1.0 / max_fps
        self._last_processed = 0.0
        self._last_stamp = None
        self._counts: dict[int, int] = {}
        self._published: set[int] = set()

        self._ids_publisher = self.create_publisher(
            Int32MultiArray, str(self.get_parameter('ids_topic').value), 10)
        self._id_publisher = self.create_publisher(
            Int32, str(self.get_parameter('id_topic').value), 10)
        self._image_publisher = self.create_publisher(
            CompressedImage, str(self.get_parameter('image_output_topic').value), 10)
        image_topic = str(self.get_parameter('image_topic').value)
        self.create_subscription(
            CompressedImage, image_topic, self._image_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        self.get_logger().info(
            f'ArUco reader: {image_topic}, dictionary={self.get_parameter("dictionary").value}, '
            f'confirm_frames={confirm_frames}, max_fps={max_fps}')

    def _image_callback(self, message: CompressedImage) -> None:
        now = time.monotonic()
        if now - self._last_processed < self._min_interval:
            return
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        if stamp != (0, 0) and stamp == self._last_stamp:
            return
        if now - self._last_processed > 1.0:
            self._counts.clear()
            self._published.clear()
        self._last_processed = now
        self._last_stamp = stamp
        image = cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            self.get_logger().warning('ArUco: invalid JPEG frame', throttle_duration_sec=5.0)
            return
        markers = self._detector.detect(image)
        visible_ids = {marker.marker_id for marker in markers}
        self._ids_publisher.publish(Int32MultiArray(data=sorted(visible_ids)))
        self._counts = {marker_id: self._counts.get(marker_id, 0) + 1
                        for marker_id in visible_ids}
        self._published.intersection_update(visible_ids)
        confirmed = sorted(marker_id for marker_id, count in self._counts.items()
                           if count >= self._confirm_frames and marker_id not in self._published)
        if not confirmed:
            return
        for marker_id in confirmed:
            self._id_publisher.publish(Int32(data=marker_id))
            self._published.add(marker_id)
            self.get_logger().info(f'ArUco marker confirmed: ID {marker_id}')
        ok, encoded = cv2.imencode('.jpg', annotate(image, markers))
        if ok:
            evidence = CompressedImage()
            evidence.header = message.header
            evidence.format = 'jpeg'
            evidence.data = encoded.tobytes()
            self._image_publisher.publish(evidence)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = ArucoReaderNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
