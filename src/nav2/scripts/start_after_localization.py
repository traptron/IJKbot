#!/usr/bin/env python3
"""Start Nav2 after manual AMCL initialization provides the map transform."""

from nav2_msgs.srv import ManageLifecycleNodes
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


class StartAfterLocalization(Node):
    def __init__(self):
        super().__init__('start_after_localization')
        self.buffer = Buffer(node=self)
        self.listener = TransformListener(self.buffer, self)
        self.lifecycle = self.create_client(ManageLifecycleNodes, 'lifecycle_manager_navigation/manage_nodes')
        self.configured = False
        self.pending = None
        self.timer = self.create_timer(.2, self.start_when_ready)
        self.get_logger().info('Ожидание начальной позы AMCL. Укажите её через 2D Pose Estimate.')

    def start_when_ready(self):
        if self.pending is not None or not self.lifecycle.service_is_ready():
            return
        if not self.configured:
            command = ManageLifecycleNodes.Request.CONFIGURE
        elif self.buffer.can_transform('map', 'base_footprint', Time()):
            command = ManageLifecycleNodes.Request.RESUME
        else:
            return
        self.pending = self.lifecycle.call_async(ManageLifecycleNodes.Request(command=command))
        self.pending.add_done_callback(self.report_transition)

    def report_transition(self, future):
        self.pending = None
        if not future.result().success:
            self.timer.cancel()
            self.get_logger().error('Nav2 не смог подготовить или активировать узлы навигации.')
        elif self.configured:
            self.timer.cancel()
            self.get_logger().info('Локализация получена. Nav2 запущен.')
        else:
            self.configured = True


def main():
    rclpy.init()
    node = StartAfterLocalization()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
