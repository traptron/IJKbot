"""A test approach requires fresh acquisition and stops when the target is lost."""
import asyncio
import time
from types import SimpleNamespace as NS
from unittest.mock import AsyncMock

from tools.ijk.web.target_approach import TargetApproach


def test_detect_plan_and_stop_when_observation_disappears():
    async def scenario():
        bridge = NS(target=None, plan_target=AsyncMock(return_value=True),
            telemetry=NS(snapshot=lambda: {'topics': {'pose': {'data': {'x': 0., 'y': 0.}}}}))
        navigation = NS(start=AsyncMock(), busy=lambda: True, interrupt=AsyncMock(), state='running')
        center = NS(bridge=bridge, navigation=navigation, yolo_orin=NS(start_target_detector=lambda: None),
            autonomous_reason=lambda: None, active_options={'map': 'field'},
            navigation_context=lambda _: ({'map_id':'field','fingerprint':'test'}, None), log=AsyncMock())
        approach = TargetApproach(center)
        async def detection():
            await asyncio.sleep(.05)
            bridge.target = (time.monotonic(), {'position': [1., 0., .1]})
            await asyncio.sleep(.2)
            bridge.target = None
        await asyncio.gather(approach.run(.5), detection())
        navigation.start.assert_awaited_once()
        navigation.interrupt.assert_awaited_once()
        assert approach.state == 'failed'
    asyncio.run(scenario())


def test_unsupported_class_is_rejected_before_starting_detector():
    async def scenario():
        from aiohttp import web
        from unittest.mock import Mock
        center = NS(require_owner=Mock(), navigation=NS(busy=lambda: False, cancel_uncertain=False),
                    autonomous_reason=lambda: None,
                    json_body=AsyncMock(return_value={'target_class':'unsupported'}))
        approach = TargetApproach(center)
        try:
            await approach.start(None)
        except web.HTTPBadRequest:
            pass
        else:
            raise AssertionError('An unsupported class must not start navigation')
        assert approach.task is None
        assert approach.available_classes() == ['victim']
    asyncio.run(scenario())
