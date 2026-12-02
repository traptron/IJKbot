"""Bridge survey start, finalization and ownership checks without hardware."""
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

from aiohttp.test_utils import TestClient, TestServer
from aiohttp import web
import asyncio

from tools.ijk.web.bridges import BridgeRecording


def test_recording_finalizes_before_stopping_mapping():
    asyncio.run(recording_workflow())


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
