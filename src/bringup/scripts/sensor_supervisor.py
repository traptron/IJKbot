#!/usr/bin/env python3
"""Restart a stalled sensor driver without restarting mapping or the drive stack."""
import signal
import subprocess
import sys
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan


def main():
    kind, *driver_args = sys.argv[1:]
    package, executable, topic, message = {
        'camera': ('realsense2_camera', 'realsense2_camera_node',
                   '/camera/depth/image_rect_raw', Image),
        'lidar': ('sllidar_ros2', 'sllidar_node', '/scan_raw', LaserScan),
    }[kind]
    rclpy.init(args=[])
    node = rclpy.create_node('ijk_' + kind + '_supervisor', use_global_arguments=False)
    last_frame = time.monotonic()

    def received(_):
        nonlocal last_frame
        last_frame = time.monotonic()

    node.create_subscription(message, topic, received, qos_profile_sensor_data)
    command = [get_package_prefix(package) + '/lib/' + package + '/' + executable, *driver_args]
    child = None
    retries = 0

    def stop():
        if child is None or child.poll() is not None:
            return
        child.send_signal(signal.SIGINT)
        try:
            child.wait(timeout=5)
        except subprocess.TimeoutExpired:
            child.kill()
            child.wait()

    try:
        while rclpy.ok():
            last_frame = time.monotonic()
            started = last_frame
            child = subprocess.Popen(command)
            node.get_logger().info(f'Started {kind} driver; monitoring {topic}')
            while rclpy.ok() and child.poll() is None:
                rclpy.spin_once(node, timeout_sec=.25)
                now = time.monotonic()
                if now - started > 30 and now - last_frame > 10:
                    node.get_logger().error(f'{topic}: no data for 10 seconds; restarting sensor')
                    break
                if now - started > 120 and now - last_frame < 1:
                    retries = 0
            stop()
            if not rclpy.ok():
                break
            retries += 1
            if retries > 3:
                node.get_logger().error(f'{kind}: recovery limit reached; check USB and power')
                break
            time.sleep(2)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
