"""Start the robot-local YOLO preview; model files stay on Orin."""

from __future__ import annotations

import os
from pathlib import PurePosixPath
import shlex
import subprocess


class OrinYoloPreview:
    def __init__(self, config, robot_ip: str | None) -> None:
        self.user = config.network.default_user
        self.robot_ip = robot_ip
        self.port = config.network.ssh_port
        self.domain_id = config.network.domain_id
        self.remote_ws = config.network.remote_ws
        self.preview_ws = f'{self.remote_ws}-yolo-preview'
        weights = PurePosixPath(self.remote_ws).parent / 'ijkbot-datasets/evacuation_models_20261203/weights'
        self.model_path = str(weights / 'dolls_best.onnx')
        self.objects_model_path = str(weights / 'objects_best.onnx')

    @staticmethod
    def model_input_size(model_path: str) -> int:
        # The field dolls export has a fixed 768x768 ONNX input.
        path = PurePosixPath(model_path)
        return 768 if path.name == 'dolls_best.onnx' and path.parent.parent.name == 'evacuation_models_20261203' else 640

    def _ssh(self, command: str) -> subprocess.CompletedProcess:
        if not self.robot_ip:
            raise RuntimeError('Orin не найден. Подключите робота к сети и запустите поиск.')
        options = ['-o', 'BatchMode=yes', '-o', 'ConnectTimeout=3',
                   '-o', 'StrictHostKeyChecking=accept-new', '-p', str(self.port)]
        identity = os.environ.get('IJK_SSH_IDENTITY_FILE')
        if identity:
            options += ['-o', 'IdentitiesOnly=yes', '-o', 'IdentityAgent=none', '-i', identity]
        target = f'{self.user}@{self.robot_ip}'
        result = subprocess.run(['ssh', *options, target, shlex.join(['bash', '-lc', command])],
                                capture_output=True, text=True, timeout=30, check=False)
        if result.returncode:
            raise RuntimeError((result.stderr or result.stdout).strip()[-1000:]
                               or 'Команда на Orin завершилась ошибкой')
        return result

    def start(self, model_path: str, objects_model_path: str | None = None) -> dict:
        path = PurePosixPath(model_path.strip())
        if (not path.is_absolute() or path.suffix.lower() not in ('.onnx', '.pt', '.engine')
                or '\x00' in model_path or model_path.strip() != model_path):
            raise ValueError('Укажите абсолютный путь к .onnx, .pt или .engine на Orin')
        objects_value = self.objects_model_path if objects_model_path is None else objects_model_path.strip()
        objects_path = PurePosixPath(objects_value) if objects_value else None
        if objects_path and (not objects_path.is_absolute() or objects_path.suffix.lower() not in ('.onnx', '.pt', '.engine')
                             or '\x00' in objects_value or objects_value != objects_model_path and objects_model_path is not None):
            raise ValueError('Укажите абсолютный путь к модели объектов на Orin')
        robot_setup = shlex.quote(str(PurePosixPath(self.remote_ws) / 'install/setup.bash'))
        camera_runtime = (f'source /opt/ros/jazzy/setup.bash && source {robot_setup} && '
                          f'export ROS_DOMAIN_ID={self.domain_id} && '
                          'exec ros2 launch bringup realsense_laserscan.launch.py '
                          'color_profile:=640x480x15 depth_profile:=848x480x15 enable_depth_scan:=false')
        camera_launch = shlex.quote(shlex.join(['bash', '-lc', camera_runtime]))
        camera_check = (f'source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID={self.domain_id}; '
                        'timeout 8 ros2 topic echo --once /camera/preview/image_raw/compressed '
                        'sensor_msgs/msg/CompressedImage --field header.stamp >/dev/null 2>&1')
        model_checks = f'test -f {shlex.quote(str(path))}; '
        if objects_path:
            model_checks += f'test -f {shlex.quote(str(objects_path))}; '
        self._ssh(model_checks +
                  f'if ! ({camera_check}); then '
                  'tmux kill-session -t ijk-yolo-camera 2>/dev/null || true; '
                  f'sleep 1; tmux new-session -d -s ijk-yolo-camera {camera_launch}; fi')
        setup = shlex.quote(str(PurePosixPath(self.preview_ws) / 'install/setup.bash'))
        python_dir = shlex.quote(str(PurePosixPath(self.preview_ws) / 'python'))
        input_size = self.model_input_size(str(path))
        object_options = (f' -p objects_model_path:={shlex.quote(str(objects_path))} '
                          '-p objects_input_size:=960') if objects_path else ''
        runtime = (f'source /opt/ros/jazzy/setup.bash && source {setup} && '
                   f'export ROS_DOMAIN_ID={self.domain_id} && '
                   f'export PYTHONPATH={python_dir}:"${{PYTHONPATH:-}}" && '
                   f'exec ros2 run vision navigation_camera --ros-args '
                   f'-p model_path:={shlex.quote(str(path))} -p model_input_size:={input_size}'
                   f'{object_options}')
        launch = shlex.join(['bash', '-lc', runtime])
        command = (f'set -e; test -f {shlex.quote(str(path))}; '
                   'tmux kill-session -t ijk-yolo-preview 2>/dev/null || true; '
                   f'tmux new-session -d -s ijk-yolo-preview {shlex.quote(launch)}')
        try:
            self._ssh(command)
        except RuntimeError as exc:
            if not str(exc) or 'Команда на Orin завершилась ошибкой' in str(exc):
                raise RuntimeError(f'Модель не найдена на Orin: {path}') from exc
            raise
        self.model_path = str(path)
        self.objects_model_path = str(objects_path) if objects_path else ''
        return {'model_path': self.model_path, 'objects_model_path': self.objects_model_path,
                'started': True}

    def stop(self) -> dict:
        self._ssh('tmux kill-session -t ijk-yolo-preview 2>/dev/null || true')
        return {'stopped': True}

    def running(self) -> bool:
        try:
            self._ssh('tmux has-session -t ijk-yolo-preview')
            return True
        except (RuntimeError, OSError, subprocess.TimeoutExpired):
            return False

    def start_target_detector(self) -> None:
        setup = shlex.quote(str(PurePosixPath(self.preview_ws) / 'install/setup.bash'))
        python_dir = shlex.quote(str(PurePosixPath(self.preview_ws) / 'python'))
        backend = 'opencv' if PurePosixPath(self.model_path).suffix.lower() == '.onnx' else 'auto'
        check = shlex.quote(
            'import inspect; from vision.victim_yolo_node import VictimYoloNode; '
            'assert "/vision/targets" in inspect.getsource(VictimYoloNode), '
            '"Обновите и пересоберите vision в IJKbot-yolo-preview на Orin"')
        runtime = (f'source /opt/ros/jazzy/setup.bash && source {setup} && '
                   f'export ROS_DOMAIN_ID={self.domain_id} && '
                   f'export PYTHONPATH={python_dir}:"${{PYTHONPATH:-}}" && '
                   f'python3 -c {check} && '
                   'exec ros2 run vision victim_yolo_node --ros-args '
                   f'-p model_path:={shlex.quote(self.model_path)} -p backend:={backend} '
                   f'-p input_size:={self.model_input_size(self.model_path)}')
        command = ('set -e; '
                   f'test -f {shlex.quote(self.model_path)}; '
                   'tmux kill-session -t ijk-yolo-target 2>/dev/null || true; '
                   f'tmux new-session -d -s ijk-yolo-target {shlex.quote(shlex.join(["bash", "-lc", runtime]))}')
        self._ssh(command)
