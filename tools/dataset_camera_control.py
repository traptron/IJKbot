#!/usr/bin/env python3
"""Manage camera dataset capture locally on the robot; emit JSON for ijk ui."""

from __future__ import annotations

import argparse
import fcntl
import json
import os
import signal
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path


DATA_DIR = Path.home() / 'ijkbot-datasets'
STATE = DATA_DIR / '.camera_recording.json'
LOCK = DATA_DIR / '.camera_recording.lock'
RECORDER = Path(__file__).with_name('record_ros_camera_video.py')


def running(pid: int, output: str) -> bool:
    try:
        command = Path(f'/proc/{pid}/cmdline').read_bytes().replace(b'\0', b' ').decode()
        return str(RECORDER) in command and output in command
    except (OSError, UnicodeError):
        return False


def read_state() -> dict:
    if not STATE.exists():
        return {'recording': False, 'file': None, 'frames': None}
    try:
        data = json.loads(STATE.read_text())
    except (OSError, ValueError):
        return {'recording': False, 'file': None, 'frames': None}
    path = Path(data['file'])
    parts = ([path] if path.exists() else []) + sorted(path.parent.glob(
        f'{path.stem}_part*{path.suffix}'))
    recording = running(int(data['pid']), str(path))
    return {'recording': recording, 'streaming': bool(parts) and recording and
            time.time() - parts[-1].stat().st_mtime < 10,
            'file': str(path), 'files': [str(part) for part in parts],
            'bytes': sum(part.stat().st_size for part in parts),
            'pid': int(data['pid'])}


def capture_name(extension: str, dataset: str = 'evacuation') -> Path:
    return DATA_DIR / f'{dataset}_{datetime.now().strftime("%Y%m%d_%H%M%S_%f")}.{extension}'


def start(dataset: str = 'evacuation') -> dict:
    current = read_state()
    if current['recording']:
        raise RuntimeError(f'Video already recording: {current["file"]}')
    path = capture_name('mp4', dataset)
    log = path.with_suffix('.log')
    with log.open('wb') as stream:
        process = subprocess.Popen(
            [sys.executable, str(RECORDER), '--output', str(path), '--duration', '0',
             '--segment-seconds', '120'],
            stdin=subprocess.DEVNULL, stdout=stream, stderr=subprocess.STDOUT,
            start_new_session=True, close_fds=True,
        )
    STATE.write_text(json.dumps({'pid': process.pid, 'file': str(path)}))
    for _ in range(72):
        time.sleep(0.25)
        if process.poll() is not None:
            STATE.unlink(missing_ok=True)
            details = log.read_text(errors='replace')
            if 'No camera frames received' in details:
                raise RuntimeError('Нет кадров D435. Сначала запустите профиль Teleop или Camera.')
            raise RuntimeError(details[-1000:] or 'Camera recorder exited')
        if path.is_file() and path.stat().st_size > 0:
            return read_state()
    process.send_signal(signal.SIGTERM)
    STATE.unlink(missing_ok=True)
    raise RuntimeError('No camera frames within 18 seconds; start the camera/Teleop profile first')


def stop() -> dict:
    current = read_state()
    if not current['recording']:
        raise RuntimeError('No video recording is running')
    os.kill(current['pid'], signal.SIGINT)
    for _ in range(40):
        time.sleep(0.25)
        if not read_state()['recording']:
            result = read_state()
            if result.get('bytes', 0) <= 0:
                raise RuntimeError('Recording ended without a video file')
            return result
    raise RuntimeError('Recorder has not stopped; check status before starting again')


def photo() -> dict:
    path = capture_name('jpg')
    result = subprocess.run(
        [sys.executable, str(RECORDER), '--photo', '--output', str(path)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=25,
    )
    if result.returncode or not path.is_file() or path.stat().st_size == 0:
        raise RuntimeError(result.stdout[-1000:] or 'Could not save photo')
    return {'file': str(path), 'bytes': path.stat().st_size}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['start', 'stop', 'status', 'photo'])
    parser.add_argument('--dataset', choices=['evacuation', 'ice_challenge'],
                        default='evacuation')
    args = parser.parse_args()
    DATA_DIR.mkdir(parents=True, exist_ok=True)
    with LOCK.open('w') as stream:
        fcntl.flock(stream, fcntl.LOCK_EX)
        try:
            result = start(args.dataset) if args.action == 'start' else {
                'stop': stop, 'status': read_state, 'photo': photo}[args.action]()
            print(json.dumps(result, ensure_ascii=False))
            return 0
        except (RuntimeError, OSError, subprocess.TimeoutExpired) as exc:
            print(json.dumps({'error': str(exc)}, ensure_ascii=False))
            return 1


if __name__ == '__main__':
    raise SystemExit(main())
