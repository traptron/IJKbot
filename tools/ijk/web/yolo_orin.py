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
        self.model_path = str(PurePosixPath(self.remote_ws).parent /
                              'ijkbot-datasets/evacuation_models_20261203/weights/dolls_best.onnx')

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
                                capture_output=True, text=True, timeout=15, check=False)
        if result.returncode:
            raise RuntimeError((result.stderr or result.stdout).strip()[-1000:]
                               or 'Команда на Orin завершилась ошибкой')
        return result

    def start(self, model_path: str) -> dict:
        path = PurePosixPath(model_path.strip())
        if (not path.is_absolute() or path.suffix.lower() not in ('.onnx', '.pt', '.engine')
                or '\x00' in model_path or model_path.strip() != model_path):
            raise ValueError('Укажите абсолютный путь к .onnx, .pt или .engine на Orin')
        setup = shlex.quote(str(PurePosixPath(self.preview_ws) / 'install/setup.bash'))
        python_dir = shlex.quote(str(PurePosixPath(self.preview_ws) / 'python'))
        runtime = (f'source /opt/ros/jazzy/setup.bash && source {setup} && '
                   f'export ROS_DOMAIN_ID={self.domain_id} && '
                   f'export PYTHONPATH={python_dir}:"${{PYTHONPATH:-}}" && '
                   f'exec ros2 run vision navigation_camera --ros-args -p model_path:={shlex.quote(str(path))} '
                   f'-p input_size:={self.model_input_size(str(path))}')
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
        return {'model_path': self.model_path, 'started': True}

    def stop(self) -> dict:
        self._ssh('tmux kill-session -t ijk-yolo-preview 2>/dev/null || true')
        return {'stopped': True}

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
