#!/usr/bin/env python3
"""Turn timestamped D435 terrain evidence into Nav2 costs and a velocity interlock."""

from collections import deque
import json
import math
from pathlib import Path
import time

from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Point, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import ColorRGBA, Header, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from mapping_depth_filter import filter_depth
from surface import (
    BLOCKED, CLEAR, RESOLUTION, UNKNOWN, Surface, at_reference_start, project_depth, read_reference,
    rotation, surface_cell_mask, yaw_matrix,
)

RGB = '/camera/color'
DEPTH = '/camera/aligned_depth_to_color/image_raw'


def xyz(point):
    return np.array([point.x, point.y, point.z])


def surface_marker(surface, states, header):
    mark = Marker(header=header, ns='bridge_surface', id=0, type=Marker.CUBE_LIST)
    mark.pose.orientation.w = 1.
    mark.scale.x = mark.scale.y = RESOLUTION
    mark.scale.z = .005
    mark.color.a = 1.
    colors = {
        CLEAR: ColorRGBA(r=.12, g=.85, b=.2, a=.75),
        BLOCKED: ColorRGBA(r=1., g=.1, b=.08, a=.95),
        UNKNOWN: ColorRGBA(r=1., g=.65, b=.0, a=.7),
    }
    ys, xs = np.nonzero(surface.mask | surface.keepout)
    for y, x in zip(ys, xs):
        z = float(surface.heights[y, x]) if surface.mask[y, x] else 0.
        mark.points.append(Point(x=surface.origin[0]+(x+.5)*RESOLUTION,
                                 y=surface.origin[1]+(y+.5)*RESOLUTION, z=z+.005))
        mark.colors.append(colors[int(states[y, x])])
    return mark


class BridgeGuard(Node):
    def __init__(self):
        super().__init__('bridge_guard')
        self.reference = read_reference(Path(self.declare_parameter('reference', '').value))
        self.surface = Surface(self.reference)
        self.config = self.reference['calibration']
        self.ramp = self.reference.get('ramp', False)
        self.crossings = self.reference.get('crossings', [])
        self.filter_lidar = self.reference.get('filter_lidar_surface', False)
        self.projections = deque(maxlen=8)
        self.planner_barrier = surface_cell_mask(self.reference, 'planner_barrier', self.surface.heights)
        self.barrier_grid = np.where(self.planner_barrier, BLOCKED, 0)
        if self.ramp:
            self.cv = CvBridge()
            self.intrinsics = None
        if self.ramp or self.crossings:
            self.cloud = self.create_publisher(PointCloud2, '/navigation/depth_points', 2)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.info = None
        self.depth = deque(maxlen=6)
        self.last_depth = None
        self.visual = deque(maxlen=15)
        self.previous_visual = None
        self.odom = None
        self.amcl = None
        self.scan_stamp = None
        self.zero_height = None
        self.visual_floor = None
        self.depth_ok = float('-inf')
        self.attempt = ''
        self.mission_state = ''
        self.last_reason = ''
        self.grid = self.surface.grid(time.monotonic(), False)
        self.qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.grid_pub = self.create_publisher(OccupancyGrid, '/terrain/grid', self.qos)
        if self.crossings:
            self.planner_pub = self.create_publisher(OccupancyGrid, '/terrain/planner_grid', self.qos)
        if self.filter_lidar:
            self.scan_pub = self.create_publisher(LaserScan, '/terrain/obstacle_scan', qos_profile_sensor_data)
        self.markers = self.create_publisher(Marker, '/terrain/markers', self.qos)
        self.status = self.create_publisher(String, '/terrain/status', self.qos)
        self.velocity = self.create_publisher(Twist, '/cmd_vel_terrain_safe', 1)
        self.create_subscription(CameraInfo, RGB+'/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, DEPTH, self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/terrain/visual_odom', self.on_visual, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(String, '/mission/attempt_id', self.on_attempt, 10)
        self.create_subscription(String, '/mission/state', self.on_mission_state, 10)
        self.create_subscription(Twist, '/cmd_vel_terrain_input', self.command, 1)
        self.create_timer(.05, self.tick)
        self.create_timer(.25, self.publish_grid)

    def age(self, stamp):
        return (self.get_clock().now() - Time.from_msg(stamp)).nanoseconds * 1e-9

    def recent(self, stamp, limit=.3):
        return stamp is not None and 0 <= self.age(stamp) <= limit

    def on_info(self, msg):
        self.info = msg

    def on_depth(self, msg):
        self.depth.append(msg)

    def on_visual(self, msg):
        self.visual.append(msg)

    def on_odom(self, msg):
        self.odom = msg

    def on_amcl(self, msg):
        self.amcl = msg

    def on_scan(self, msg):
        if any(math.isfinite(value) and msg.range_min <= value <= msg.range_max for value in msg.ranges):
            self.scan_stamp = msg.header.stamp
        if self.filter_lidar:
            self.publish_obstacle_scan(msg)

    def publish_obstacle_scan(self, msg):
        ranges = np.asarray(msg.ranges)
        stamp = Time.from_msg(msg.header.stamp)
        now = time.monotonic()
        if self.projections and self.depth_fresh(now):
            beam = np.arange(len(ranges))
            valid = (ranges >= msg.range_min) & (ranges <= msg.range_max)
            try:
                tf = self.buffer.lookup_transform('base_footprint', msg.header.frame_id, stamp).transform
                mount_rotation, mount_position = rotation(tf.rotation), xyz(tf.translation)
                grid = self.current_grid()
                for depth_stamp, orientation, position in reversed(self.projections):
                    offset = (stamp-depth_stamp).nanoseconds * 1e-9 + beam*msg.time_increment
                    indices = np.flatnonzero(valid & (np.abs(offset) <= .035))
                    if not indices.size:
                        continue
                    angles = msg.angle_min + indices*msg.angle_increment
                    distance = ranges[indices]
                    points = np.column_stack((distance*np.cos(angles), distance*np.sin(angles),
                                              np.zeros_like(distance)))
                    points = (points @ mount_rotation.T + mount_position) @ orientation.T + position
                    same_surface = self.surface.confirmed_returns(points, grid, observed_since=now-.30)
                    for index in indices[same_surface]:
                        msg.ranges[int(index)] = math.nan
                    valid[indices] = False
            except (TransformException, ValueError):
                pass
        self.scan_pub.publish(msg)

    def discard_evidence(self):
        self.surface.reset()
        self.depth.clear()
        self.visual.clear()
        self.depth_ok = float('-inf')
        self.projections.clear()

    def on_attempt(self, msg):
        if msg.data != self.attempt:
            self.attempt = msg.data
            self.discard_evidence()

    def on_mission_state(self, msg):
        if msg.data == 'READY_TO_START' and msg.data != self.mission_state:
            self.discard_evidence()
        self.mission_state = msg.data

    def localized(self):
        if self.amcl is None or self.odom is None or self.amcl.header.frame_id != 'map':
            return False
        covariance = self.amcl.pose.covariance
        std = self.config['max_pose_error_m']
        return bool(self.recent(self.scan_stamp) and self.recent(self.odom.header.stamp)
                    and self.recent(self.amcl.header.stamp, .6)
                    and 0 <= covariance[0] <= std**2 and 0 <= covariance[7] <= std**2
                    and 0 <= covariance[35] <= .2**2)

    def planar_pose(self, stamp):
        tf = self.buffer.lookup_transform('map', 'base_footprint', stamp).transform
        matrix = rotation(tf.rotation)
        translation = xyz(tf.translation)
        if not np.isfinite(translation).all():
            raise ValueError('Non-finite map pose')
        return (*translation[:2], math.atan2(matrix[1, 0], matrix[0, 0]))

    def process_ramp_depth(self, msg, orientation, position):
        """Use the calibrated surface inside the ramp and standard depth outside it."""
        k = tuple(self.info.k)
        if (msg.encoding not in ('16UC1', '32FC1') or not np.isfinite(k).all()
                or min(k[0], k[4]) <= 0):
            raise ValueError('Expected calibrated RGB-D depth for the ramp')
        intrinsics = (msg.width, msg.height, k)
        if intrinsics != self.intrinsics:
            u, v = np.meshgrid((np.arange(msg.width, dtype=np.float32)-k[2])/k[0],
                               (np.arange(msg.height, dtype=np.float32)-k[5])/k[4])
            self.rays = np.stack((u, v, np.ones_like(u)), axis=-1)
            self.intrinsics = intrinsics
        depth = self.cv.imgmsg_to_cv2(msg).astype(np.float32)
        if msg.encoding == '16UC1':
            depth *= .001
        keep = filter_depth(depth, self.rays @ orientation[2].astype(np.float32),
                            position[2], .40, preserve_foreground=True)[::2, ::2]
        if np.count_nonzero(keep) < 50:
            return np.empty((0, 3))
        raw = self.rays[::2, ::2][keep] * depth[::2, ::2][keep, None]
        points = raw @ orientation.T + position
        ix, iy = np.floor((points[:, :2]-self.surface.origin)/RESOLUTION).astype(int).T
        ny, nx = self.surface.mask.shape
        in_ramp = self.surface.mask[np.clip(iy, 0, ny-1), np.clip(ix, 0, nx-1)]
        in_ramp &= (ix>=0) & (ix<nx) & (iy>=0) & (iy<ny)
        # Keep dense obstacle samples and sparse floor clearing outside the ramp.
        # The surface grid handles observed support and hazards inside it.
        floor_samples = np.zeros(keep.shape, dtype=bool)
        floor_samples[::3, ::3] = True
        outside = ~in_ramp & ((points[:, 2] >= .025) | floor_samples[keep])
        header = Header(stamp=msg.header.stamp, frame_id='map')
        self.cloud.publish(create_cloud_xyz32(header, points[outside].astype(np.float32)))
        return points

    def process_depth(self):
        if not self.localized() or not self.depth or self.info is None or not self.visual:
            return
        for msg in reversed(self.depth):
            stamp = Time.from_msg(msg.header.stamp)
            if ((self.last_depth is not None and self.last_depth >= stamp)
                    or not self.recent(msg.header.stamp)
                    or self.info.header.frame_id != msg.header.frame_id
                    or (self.info.width, self.info.height) != (msg.width, msg.height)):
                continue
            visual = min(self.visual, key=lambda odom: abs((Time.from_msg(odom.header.stamp)-stamp).nanoseconds))
            if abs((Time.from_msg(visual.header.stamp)-stamp).nanoseconds) <= 35_000_000:
                break
        else:
            return
        cov = visual.pose.covariance
        if (visual.child_frame_id != 'base_footprint' or visual.header.frame_id != 'rgbd_odom'
                or not all(0 <= cov[i] < .1 for i in (0, 7, 14, 21, 28, 35))):
            return
        vo = visual.pose.pose
        vo_rotation = rotation(vo.orientation)
        x, y, yaw = self.planar_pose(stamp)
        if self.zero_height is None:
            motion = self.odom.twist.twist
            if (not at_reference_start(x, y, self.reference) or abs(motion.linear.x) >= .01
                    or abs(motion.angular.z) >= .02 or vo_rotation[2, 2] < .995):
                return
            self.zero_height = vo.position.z
        if self.previous_visual is not None:
            prev_xy, prev_z = self.previous_visual
            if abs(vo.position.z - prev_z) > .035 + .5 * math.dist((x, y), prev_xy):
                self.zero_height = None
                self.previous_visual = None
                self.discard_evidence()
                return
        self.previous_visual = ((x, y), vo.position.z)
        height = vo.position.z - self.zero_height
        if not math.isfinite(height) or not -.08 <= height <= .20:
            return
        tf = self.buffer.lookup_transform('base_footprint', msg.header.frame_id, stamp).transform
        vo_yaw = math.atan2(vo_rotation[1, 0], vo_rotation[0, 0])
        orientation = yaw_matrix(yaw - vo_yaw) @ vo_rotation
        # Unfold the optical projection using pitch/roll from RGB-D odometry.
        camera_rotation = orientation @ rotation(tf.rotation)
        position = np.array([x, y, height])
        camera_position = orientation @ xyz(tf.translation) + position
        if self.ramp:
            points = self.process_ramp_depth(msg, camera_rotation, camera_position)
        else:
            points = project_depth(msg.data, msg.height, msg.width, msg.step, msg.encoding,
                                   msg.is_bigendian, self.info.k)
            points = np.einsum('ij,kj->ik', points, camera_rotation) + camera_position
        if not len(points):
            return
        now = time.monotonic()
        self.surface.observe(points, now)
        if self.crossings:
            _, _, in_surface = self.surface.cells(points)
            floor = (points[:, 2] >= -.035) & (points[:, 2] < .025)
            floor &= np.arange(len(points)) % 12 == 0
            obstacles = (points[:, 2] >= .025) & (points[:, 2] <= .40)
            outside = ~in_surface & (floor | obstacles)
            self.cloud.publish(create_cloud_xyz32(Header(stamp=msg.header.stamp, frame_id='map'),
                                                  points[outside].astype(np.float32)))
        self.depth_ok = now
        self.last_depth = stamp
        if self.filter_lidar:
            self.projections.append((stamp, orientation, position))

    def depth_fresh(self, now):
        return (self.localized() and now - self.depth_ok <= .30 and self.last_depth is not None
                and 0 <= (self.get_clock().now() - self.last_depth).nanoseconds <= 350_000_000)

    def current_grid(self):
        now = time.monotonic()
        return self.surface.grid(now, self.depth_fresh(now))

    def tick(self):
        if not self.depth_fresh(time.monotonic()):
            self.surface.invalidate_clear()
        try:
            self.process_depth()
        except (TransformException, ValueError, OverflowError, CvBridgeError) as exc:
            self.get_logger().debug(str(exc))
        if not self.localized() or ((self.ramp or self.crossings) and not self.depth_fresh(time.monotonic())):
            self.velocity.publish(Twist())

    def report(self, reason):
        if reason != self.last_reason:
            self.get_logger().info(reason)
            self.last_reason = reason

    def command(self, msg):
        if not math.isfinite(msg.linear.x) or not math.isfinite(msg.angular.z):
            self.velocity.publish(Twist())
            return
        if msg.linear.x == 0 and msg.angular.z == 0:
            self.velocity.publish(Twist())
            return
        if not self.localized():
            self.report('Локализация по лидару недоступна')
            self.velocity.publish(Twist())
            return
        if self.zero_height is None:
            self.report('Ожидание привязки D435 на ровном старте')
            self.velocity.publish(Twist())
            return
        if (self.ramp or self.crossings) and not self.depth_fresh(time.monotonic()):
            self.report('Ожидание свежей глубины и RGB-D одометрии')
            self.velocity.publish(Twist())
            return
        v = float(np.clip(msg.linear.x, -self.config['max_speed_m_s'], self.config['max_speed_m_s']))
        w = float(np.clip(msg.angular.z, -.45, .45))
        actual = self.odom.twist.twist
        try:
            pose = self.planar_pose(Time.from_msg(self.odom.header.stamp))
            grid = self.current_grid()
            if self.crossings and (v < 0 or (v <= .005 and abs(w) > 0)):
                if not self.surface.permits(self.barrier_grid, pose, 0., 0.):
                    self.report('На мосту разрешена только коррекция курса при движении вперёд')
                    self.velocity.publish(Twist())
                    return
            permitted = all(
                math.isfinite(linear) and math.isfinite(angular)
                and self.surface.permits(grid, pose, linear, angular)
                for linear, angular in ((v, w), (actual.linear.x, actual.angular.z),
                                        (actual.linear.x, w), (v, actual.angular.z))
            )
        except (TransformException, ValueError, OverflowError):
            permitted = False
        if not permitted:
            self.report('Проезд перекрыт или поверхность не подтверждена')
            self.velocity.publish(Twist())
            return
        command = Twist()
        command.linear.x, command.angular.z = v, w
        self.report('Траектория разрешена')
        self.velocity.publish(command)

    def publish_grid(self):
        self.grid = self.current_grid()
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.info.resolution = RESOLUTION
        grid.info.height, grid.info.width = self.grid.shape
        grid.info.origin.position.x, grid.info.origin.position.y = map(float, self.surface.origin)
        grid.info.origin.orientation.w = 1.
        grid.data = self.grid.ravel().tolist()
        self.grid_pub.publish(grid)
        if self.crossings:
            grid.data = np.where(self.planner_barrier, BLOCKED, self.grid).ravel().tolist()
            self.planner_pub.publish(grid)
        self.status.publish(String(data=json.dumps({
            'reason': self.last_reason, 'localized': self.localized(),
            'height_initialized': self.zero_height is not None,
            'depth_fresh': self.depth_fresh(time.monotonic()),
            'blocked_cells': int(np.count_nonzero(self.surface.hazards)),
            'clear_cells': int(np.count_nonzero(self.grid == CLEAR)),
        }, ensure_ascii=False)))
        if self.markers.get_subscription_count():
            self.markers.publish(surface_marker(self.surface, self.grid, grid.header))


def main():
    rclpy.init()
    node = BridgeGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
