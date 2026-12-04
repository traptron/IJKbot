"""One explicitly armed YOLO acquisition and Nav2 approach."""
import asyncio
import math
import time

from aiohttp import web


class TargetApproach:
    def __init__(self, center):
        self.center = center
        self.task = None
        self.state = 'idle'
        self.message = 'Готов к тесту подъезда к фигурке'
        self.started_navigation = False
        self.selected_class = 'victim'

    def available_classes(self):
        # The RGB-D pipeline currently validates a single-class victim model.
        from vision.core.victim_yolo import CLASS_NAMES

        return list(CLASS_NAMES.values())

    def busy(self):
        return self.task is not None and not self.task.done()

    async def status(self, request):
        return web.json_response(dict(state=self.state, message=self.message,
                                      classes=self.available_classes(), selected_class=self.selected_class))

    async def start(self, request):
        c = self.center
        c.require_owner(request)
        if self.busy() or c.navigation.busy() or c.navigation.cancel_uncertain:
            raise web.HTTPConflict(text='Сначала завершите текущую задачу')
        reason = c.autonomous_reason()
        if reason:
            raise web.HTTPConflict(text=reason)
        data = await c.json_body(request)
        label = data.get('target_class', 'victim')
        if not isinstance(label, str) or label not in self.available_classes():
            raise web.HTTPBadRequest(text='Выберите доступный класс текущего RGB-D детектора')
        distance = data.get('distance_m', .5)
        if type(distance) not in (int, float) or not .4 <= distance <= 1.:
            raise web.HTTPBadRequest(text='Дистанция остановки должна быть от 0,4 до 1 м')
        self.state, self.message = 'starting', 'Запускаем YOLO с глубиной и координатами карты'
        self.started_navigation = False
        self.selected_class = label
        self.task = asyncio.create_task(self.run(float(distance)))
        return await self.status(request)

    async def run(self, distance):
        c = self.center
        try:
            from brain.target_approach import approach_candidates

            await asyncio.to_thread(c.yolo_orin.start_target_detector)
            since = time.monotonic()
            self.state, self.message = 'searching', 'Ожидаем подтверждённую фигурку и глубину D435 (30 с)'
            while time.monotonic()-since < 30:
                reason = c.autonomous_reason()
                if reason:
                    raise ValueError(reason)
                target = c.bridge.target
                if (target and target[1].get('label', 'victim') == self.selected_class
                        and target[0] >= since and time.monotonic()-target[0] <= 1):
                    break
                await asyncio.sleep(.1)
            else:
                raise ValueError('Фигурка с координатами map не найдена. Проверьте глубину, TF и модель')
            target = target[1]['position']
            self.state, self.message = 'planning', 'Проверяем свободную точку и путь к фигурке'
            pose = c.bridge.telemetry.snapshot()['topics']['pose']['data']
            chosen = None
            for point in approach_candidates(target, pose, distance):
                reason = c.autonomous_reason()
                if reason:
                    raise ValueError(reason)
                if await c.bridge.plan_target(point, target):
                    chosen = point
                    break
            if chosen is None:
                raise ValueError('Нет свободного пути с зазором до фигурки')
            reason = c.autonomous_reason()
            if reason:
                raise ValueError(reason)
            document, _ = c.navigation_context(c.active_options['map'])
            await c.navigation.start(document['map_id'], document['fingerprint'], [chosen], 'Подъезд к фигурке YOLO')
            self.started_navigation = True
            self.state, self.message = 'approaching', 'Подъезд к фигурке. Для остановки нажмите «Отменить»'
            while c.navigation.busy():
                observation = c.bridge.target
                if (not observation or time.monotonic()-observation[0] > 2.5
                        or math.dist(observation[1]['position'][:2], target[:2]) > .2):
                    await c.navigation.interrupt('paused', 'Цель потеряна или переместилась; повторите тест')
                    raise ValueError('Цель потеряна или переместилась; движение остановлено')
                await asyncio.sleep(.1)
            if c.navigation.state != 'complete':
                raise ValueError(c.navigation.error or 'Подъезд остановлен')
            self.state, self.message = 'complete', 'Подъезд завершён. Для нового теста нажмите кнопку ещё раз'
        except asyncio.CancelledError:
            self.state, self.message = 'cancelled', 'Тест отменён'
            raise
        except Exception as error:
            self.state, self.message = 'failed', str(error)
            await c.log('Подъезд YOLO: '+str(error))

    async def cancel(self, request):
        self.center.require_owner(request)
        await self.close()
        return await self.status(request)

    async def close(self):
        if self.busy():
            self.task.cancel()
            try:
                await self.task
            except asyncio.CancelledError:
                pass
        if self.started_navigation:
            await self.center.navigation.interrupt('cancelled', 'Тест YOLO остановлен')
            self.started_navigation = False
