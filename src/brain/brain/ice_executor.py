"""ROS 2 executor for one Ice Challenge attempt."""
import json
import math

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import BackUp, DriveOnHeading, NavigateToPose, Spin
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Int32MultiArray, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, TransformException

from brain.ice_mission import IceMission, Phase


class IceExecutor(Node):
    def __init__(self):
        super().__init__('ice_executor')
        coast = self.declare_parameter('coast_seconds', 1.0).value
        self.sm = IceMission(coast_seconds=coast)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.actions = {kind: ActionClient(self, kind, name) for kind, name in (
            (NavigateToPose, '/navigate_to_pose'), (Spin, '/spin'),
            (DriveOnHeading, '/drive_on_heading'), (BackUp, '/backup'))}
        self.brush = self.create_publisher(String, '/brushes/command', 1)
        self.zero = self.create_publisher(Twist, '/cmd_vel_emergency', 1)
        self.status = self.create_publisher(String, '/ice/mission/status', 1)
        self.create_subscription(String, '/brushes/state', self.feedback, 1)
        self.create_subscription(String, '/ice/mission/results', self.results, 1)
        self.create_service(Trigger, '/ice/mission/start', self.start)
        self.create_service(Trigger, '/ice/mission/estop', self.stop)
        self.marker_frames = 0
        self.last_marker = None
        self.create_subscription(Int32MultiArray, '/vision/aruco/ids', self.markers, 1)
        self.sequence = -1
        self.pending = False
        self.goal_handle = None
        self.create_timer(.1, self.tick)

    def yaw(self):
        tf = self.tf.lookup_transform('map', 'base_footprint', Time())
        age = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds / 1e9
        if not -.1 <= age < 1:
            raise ValueError('Устарела локализация')
        q = tf.transform.rotation
        return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))

    def start(self, _, reply):
        try:
            if not all(client.server_is_ready() for client in self.actions.values()):
                raise ValueError('Действия Nav2 недоступны')
            self.yaw()
            self.sm.start()
            reply.success = True
            reply.message = 'Миссия запущена'
        except (ValueError, RuntimeError, TransformException) as exc:
            reply.message = str(exc)
        return reply

    def stop(self, _, reply):
        self.sm.abort('Экстренный стоп')
        self.halt()
        reply.success = not self.pending
        reply.message = 'Миссия остановлена' if reply.success else 'Ожидание отмены цели Nav2'
        return reply

    def halt(self):
        self.zero.publish(Twist())
        self.brush.publish(String(data='off'))
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    def feedback(self, msg):
        try:
            state = json.loads(msg.data)
            self.sm.brush_state(state['mode'], state['speed'], state['target'], state['ramping'])
        except (ValueError, KeyError, TypeError):
            self.get_logger().warning('Некорректный статус щёток')

    def results(self, msg):
        try:
            for item in json.loads(msg.data)['armatures']:
                self.sm.observe(item['slot'], letter=item.get('letter'), aruco_id=item.get('arucoId'),
                                gauge=(item.get('gauge') or {}).get('sector'),
                                animal=(item.get('animal') or {}).get('type'))
        except (ValueError, KeyError, TypeError, AttributeError):
            self.get_logger().warning('Некорректный результат распознавания')

    def markers(self, msg):
        if self.sm.phase != Phase.WATCH_ELEMENTS or len(msg.data) != 1:
            self.marker_frames = 0
            return
        marker = (self.sm.sequence, msg.data[0])
        self.marker_frames = self.marker_frames + 1 if marker == self.last_marker else 1
        self.last_marker = marker
        if self.marker_frames >= 3:
            self.sm.observe(self.sm.station, aruco_id=marker[1])

    def move(self, req):
        if req.motion == 'turn':
            delta = req.heading_rad - self.yaw()
            goal = Spin.Goal()
            goal.target_yaw = math.atan2(math.sin(delta), math.cos(delta))
            kind = Spin
        elif req.motion in ('approach', 'back_up'):
            reverse = req.motion == 'back_up'
            kind = BackUp if reverse else DriveOnHeading
            goal = kind.Goal()
            goal.target.x = -.20 if reverse else .20
            goal.speed = .06
        else:
            kind = NavigateToPose
            goal = kind.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            pose = goal.pose.pose
            pose.position.x, pose.position.y = req.target_xy
            yaw = req.heading_rad if req.heading_rad is not None else self.yaw()
            pose.orientation.z, pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        if kind != NavigateToPose:
            goal.time_allowance.sec = 20
        client = self.actions[kind]
        if not client.server_is_ready():
            raise RuntimeError('Потеряна связь с Nav2')
        future = client.send_goal_async(goal)
        self.pending = True
        future.add_done_callback(lambda f: self.accepted(f, req.sequence))

    def accepted(self, future, seq):
        try:
            handle = future.result()
            if not handle.accepted:
                self.pending = False
                self.sm.motion_done(seq, False)
                return
            self.goal_handle = handle
            handle.get_result_async().add_done_callback(lambda f: self.finished(f, seq))
            if seq != self.sm.sequence:
                self.halt()
        except Exception as exc:
            self.sm.abort(str(exc))

    def finished(self, future, seq):
        self.pending = False
        self.goal_handle = None
        try:
            ok = future.result().status == GoalStatus.STATUS_SUCCEEDED
            self.sm.motion_done(seq, ok)
        except Exception as exc:
            self.sm.abort(str(exc))

    def tick(self):
        self.sm.tick()
        req = self.sm.request
        changed = self.sequence != req.sequence
        if changed:
            self.sequence = req.sequence
            self.get_logger().info(f'{req.phase.value} · лунка {req.station}')
        if req.phase == Phase.ABORT:
            self.halt()
        elif req.phase != Phase.IDLE:
            if changed or req.brush in ('min', 'max', 'keep'):
                self.brush.publish(String(data=req.brush if changed else 'keep'))
            if changed and req.motion != 'hold':
                try:
                    self.move(req)
                except (RuntimeError, ValueError, TransformException) as exc:
                    self.sm.abort(str(exc))
                    self.halt()
        self.status.publish(String(data=json.dumps({
            'phase': self.sm.phase.value, 'station': self.sm.station,
            'stopped': self.sm.phase == Phase.ABORT and not self.pending,
            'aruco': {str(s): result.aruco_id for s, result in self.sm.surveys.items()
                      if result.aruco_id is not None},
            'cleaned': [s for s, result in self.sm.surveys.items() if result.cleaning_cycle_completed],
        })))


def main():
    rclpy.init()
    node = IceExecutor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.halt()
        node.destroy_node()
        rclpy.try_shutdown()
