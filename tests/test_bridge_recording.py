"""Bridge survey start, finalization and ownership checks without hardware."""
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock
import subprocess
from pathlib import Path
import sys

import pytest

from aiohttp.test_utils import TestClient, TestServer
from aiohttp import web
import asyncio

from tools.ijk.web.bridges import BridgeRecording


def test_recording_finalizes_before_stopping_mapping():
    asyncio.run(recording_workflow())


@pytest.mark.parametrize('code,stderr,expected', [
    (1, '', 'Команда на Orin завершилась с кодом 1'),
    (1, 'Не установлен bridge_record.py', 'Не установлен bridge_record.py'),
    (255, 'Connection timed out', 'Нет связи с Orin: Connection timed out'),
])
def test_remote_command_failure_is_not_always_connection_loss(monkeypatch, code, stderr, expected):
    monkeypatch.setattr('tools.ijk.web.bridges.Runner', lambda *args: SimpleNamespace(
        run_remote_ssh=lambda *args: subprocess.CompletedProcess(args, code, '', stderr)))
    recording = BridgeRecording(SimpleNamespace(config=object(), robot_ip='robot'))
    with pytest.raises(web.HTTPServiceUnavailable) as error:
        asyncio.run(recording.remote('test -x /missing'))
    assert expected in error.value.text


def test_recording_reports_missing_installation_before_switching_profile(monkeypatch):
    def ssh(command, timeout):
        return subprocess.run(['bash', '-c', command], capture_output=True, text=True, timeout=timeout)
    monkeypatch.setattr('tools.ijk.web.bridges.Runner', lambda *args: SimpleNamespace(run_remote_ssh=ssh))
    center = SimpleNamespace(require_owner=Mock(), mock=False, local=False, robot_ip='robot',
        config=SimpleNamespace(network=SimpleNamespace(remote_ws='/nonexistent ijk workspace')),
        run_process=AsyncMock())
    recording = BridgeRecording(center)
    with pytest.raises(web.HTTPServiceUnavailable) as error:
        asyncio.run(recording.start(None))
    assert 'не установлен bridge_record.py' in error.value.text
    assert 'Нет связи' not in error.value.text
    center.run_process.assert_not_awaited()
    assert recording.session is None


def test_recorder_accepts_ros_launch_arguments():
    script = Path(__file__).resolve().parents[1] / 'src/terrain/scripts/bridge_record.py'
    result = subprocess.run([sys.executable, str(script), '--help', '--ros-args'],
                            capture_output=True, text=True, timeout=10)
    assert result.returncode == 0, result.stderr


@pytest.mark.parametrize('alive,expected', [('', 'error'), ('alive\n', 'saving')])
@pytest.mark.parametrize('status_file', ['', '{"state":"saving","message":"Сохраняем"}'])
def test_recorder_crash_does_not_leave_ui_saving_forever(alive, expected, status_file):
    center = SimpleNamespace(proc=object())
    recording = BridgeRecording(center)
    recording.session = '/survey/session'
    recording.started_at = 0
    recording.status = {'state': 'saving', 'message': 'Сохраняем'}
    recording.remote = AsyncMock(side_effect=[status_file, alive])
    response = asyncio.run(recording.get(None))
    assert response.status == 200
    assert recording.status['state'] == expected


async def recording_workflow():
    center = SimpleNamespace(require_owner=Mock(), mock=False, local=False, robot_ip='robot',
        config=SimpleNamespace(network=SimpleNamespace(default_user='orin', remote_ws='/workspace')),
        run_process=AsyncMock(), stop_process=AsyncMock(), proc=object(),
        active_options={}, bridge=SimpleNamespace(publish=Mock()), moving=False)
    recording = BridgeRecording(center)
    recording.remote = AsyncMock(return_value='')
    app = web.Application()
    app.add_routes([web.post('/start', recording.start), web.post('/finish', recording.finish),
                    web.get('/status', recording.get)])
    async with TestClient(TestServer(app)) as client:
        assert (await client.post('/start')).status == 200
        args = center.run_process.call_args.args
        assert args[0] == 'mapping' and '--bridge-survey' in args[1] and '--bridge-record' in args[1]
        assert (await client.post('/start')).status == 409
        assert (await client.post('/finish')).status == 200
        center.stop_process.assert_not_called()
        recording.remote.return_value = '{"state":"saved","message":"Сохранено"}'
        assert (await (await client.get('/status')).json())['state'] == 'saved'
        center.stop_process.assert_awaited_once()
        assert (await client.post('/finish')).status == 409
