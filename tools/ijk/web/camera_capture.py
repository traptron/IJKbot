"""SSH bridge to the robot-local dataset camera recorder."""

from __future__ import annotations

import json
import os
from pathlib import Path
import shlex
import subprocess


ROOT = Path(__file__).resolve().parents[3]
SCRIPTS = ('record_ros_camera_video.py', 'dataset_camera_control.py')
REMOTE_DIR = '.local/share/ijkbot-camera'


class CameraCapture:
    def __init__(self, config, robot_ip: str | None) -> None:
        self.user = config.network.default_user
        self.robot_ip = robot_ip
        self.port = config.network.ssh_port
        self.domain_id = config.network.domain_id
        self.deployed = False

    def _ssh_options(self) -> list[str]:
        options = ['-o', 'BatchMode=yes', '-o', 'ConnectTimeout=3',
                   '-o', 'StrictHostKeyChecking=accept-new', '-p', str(self.port)]
        key = os.environ.get('IJK_SSH_IDENTITY_FILE')
        if key:
            options += ['-o', 'IdentitiesOnly=yes', '-o', 'IdentityAgent=none', '-i', key]
        return options

    def _target(self) -> str:
        if not self.robot_ip:
            raise RuntimeError('Робот не найден')
        return f'{self.user}@{self.robot_ip}'

    def _run(self, argv: list[str], timeout: int = 20) -> subprocess.CompletedProcess:
        result = subprocess.run(argv, capture_output=True, text=True, timeout=timeout)
        if result.returncode:
            raise RuntimeError((result.stdout or result.stderr).strip()[-1000:] or 'SSH command failed')
        return result

    def _deploy(self) -> None:
        if self.deployed:
            return
        target = self._target()
        options = self._ssh_options()
        self._run(['ssh', *options, target, f'mkdir -p ~/{REMOTE_DIR}'])
        scp_options = [*options]
        scp_options[scp_options.index('-p')] = '-P'
        for script in SCRIPTS:
            self._run(['scp', *scp_options, str(ROOT / 'tools' / script),
                       f'{target}:{REMOTE_DIR}/{script}'])
        self.deployed = True

    def action(self, action: str, dataset: str = 'evacuation') -> dict:
        if action not in ('start', 'stop', 'status', 'photo'):
            raise ValueError('Unknown camera action')
        if dataset not in ('evacuation', 'ice_challenge'):
            raise ValueError('Unknown dataset')
        self._deploy()
        command = (
            'source /opt/ros/jazzy/setup.bash; '
            f'export ROS_DOMAIN_ID={self.domain_id} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; '
            f'python3 ~/{REMOTE_DIR}/dataset_camera_control.py {action}'
            + (f' --dataset {dataset}' if action == 'start' else '')
        )
        result = subprocess.run(
            ['ssh', *self._ssh_options(), self._target(), f'bash -lc {shlex.quote(command)}'],
            capture_output=True, text=True, timeout=35 if action in ('photo', 'stop') else 20,
        )
        try:
            payload = json.loads(result.stdout.strip().splitlines()[-1])
        except (ValueError, IndexError) as exc:
            raise RuntimeError((result.stderr or result.stdout).strip()[-1000:] or 'Нет ответа с Orin') from exc
        if result.returncode or 'error' in payload:
            raise RuntimeError(payload.get('error', result.stderr.strip()))
        return payload
