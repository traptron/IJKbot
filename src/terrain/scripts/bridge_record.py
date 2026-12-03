#!/usr/bin/env python3
"""Record bridge sensors onboard and finalize the survey on an operator request."""
import argparse
import json
from pathlib import Path
import signal
import subprocess
import sys
import time

TOPICS = ['/camera/color/image_raw', '/camera/color/camera_info',
          '/camera/aligned_depth_to_color/image_raw', '/scan', '/odom',
          '/terrain/visual_odom', '/tf', '/tf_static']


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('directory', type=Path)
    argv = sys.argv[1:]
    if '--ros-args' in argv:
        from rclpy.utilities import remove_ros_args
        argv = remove_ros_args()[1:]
    args = parser.parse_args(argv)
    directory = args.directory
    directory.mkdir(parents=True, exist_ok=True)
    status = directory / 'recording.json'

    def report(state, message):
        temporary = status.with_suffix('.tmp')
        temporary.write_text(json.dumps(dict(state=state, message=message, directory=str(directory)), ensure_ascii=False))
        temporary.replace(status)

    def run(command, timeout):
        result = subprocess.run(command, capture_output=True, text=True, timeout=timeout)
        with (directory/'save.log').open('a') as log:
            log.write(result.stdout + result.stderr)
        if result.returncode:
            raise RuntimeError(result.stderr[-600:] or 'Команда сохранения завершилась с ошибкой')
        return result.stdout

    bag = None
    interrupted = False

    def stop(_signal, _frame):
        nonlocal interrupted
        interrupted = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    report('starting', 'Ожидаем глубину RealSense')
    try:
        with (directory/'bag.log').open('w') as log:
            bag = subprocess.Popen(['ros2', 'bag', 'record', '-o', str(directory/'bag'), *TOPICS],
                                   stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            sources = [('/camera/aligned_depth_to_color/image_raw', 'sensor_msgs/msg/Image'),
                       ('/scan', 'sensor_msgs/msg/LaserScan'), ('/odom', 'nav_msgs/msg/Odometry'),
                       ('/terrain/visual_odom', 'nav_msgs/msg/Odometry')]
            for topic, message_type in sources:
                run(['ros2', 'topic', 'echo', '--once', '--field', 'header', topic, message_type], 45)
                if interrupted or (directory/'finish').exists():
                    break
            report('recording', 'Запись идёт. Медленно снимите мост с обоих концов')
            while not interrupted and not (directory/'finish').exists():
                if bag.poll() is not None:
                    raise RuntimeError('Запись rosbag остановилась. Проверьте bag.log')
                time.sleep(.25)
            report('saving', 'Сохраняем облако RTAB-Map (тайм-аут 35 с)')
            output = run(['ros2', 'service', 'call', '/terrain/capture', 'std_srvs/srv/Trigger', '{}'], 35)
            if 'success=True' not in output and 'success: true' not in output:
                raise RuntimeError('Облако не сохранено. Проверьте save.log')
            report('saving', 'Сохраняем карту помещения (тайм-аут 35 с)')
            run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(directory/'occupancy'),
                 '--ros-args', '-p', 'map_subscribe_transient_local:=true'], 35)
        report('saving', 'Завершаем rosbag')
    except Exception as error:
        report('error', str(error))
    finally:
        if bag is not None and bag.poll() is None:
            bag.send_signal(signal.SIGINT)
            try:
                bag.wait(timeout=20)
            except subprocess.TimeoutExpired:
                bag.terminate()
                bag.wait(timeout=5)
        if json.loads(status.read_text())['state'] != 'error':
            required = ['cloud.npz', 'rtabmap.db', 'occupancy.yaml', 'occupancy.pgm', 'bag/metadata.yaml']
            missing = [name for name in required if not (directory/name).is_file()]
            report('error' if missing else 'saved',
                   'Не сохранены файлы: '+', '.join(missing) if missing else 'Запись и карта сохранены')


if __name__ == '__main__':
    main()
