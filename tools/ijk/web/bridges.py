"""One-button bridge survey operations using onboard recording files."""
import asyncio
import json
import shlex
import uuid

from aiohttp import web
from tools.ijk.runner import Runner


class BridgeRecording:
    def __init__(self, center):
        self.center = center
        self.session = None
        self.status = {'state': 'idle', 'message': 'Поставьте робота на ровный старт перед съёмкой'}
        self.lock = asyncio.Lock()

    async def remote(self, command):
        c = self.center
        result = await asyncio.to_thread(Runner(c.config, c.robot_ip).run_remote_ssh, command, 5)
        if result.returncode:
            raise web.HTTPServiceUnavailable(text=result.stderr or 'Нет связи с Orin')
        return result.stdout

    async def start(self, request):
        c = self.center
        c.require_owner(request)
        async with self.lock:
            if c.mock or c.local or not c.robot_ip:
                raise web.HTTPConflict(text='Для записи подключите Orin и выключите симуляцию')
            if self.status['state'] in ('starting', 'recording', 'saving'):
                raise web.HTTPConflict(text='Съёмка уже выполняется')
            check = 'test -x '+shlex.quote(c.config.network.remote_ws+'/install/terrain/lib/terrain/bridge_record.py')
            await self.remote(check)
            self.session = '/home/'+c.config.network.default_user+'/bridge-surveys/'+uuid.uuid4().hex
            parts = ['mapping', '--bridge-survey', '--bridge-record', '--terrain-session', self.session, '--no-rviz']
            await c.run_process('mapping', parts)
            c.active_options = {'terrain_3d': True, 'bridge_record': True}
            self.status = dict(state='starting', message='Запускаем камеру, лидар и запись на Orin', directory=self.session)
            return web.json_response(self.status)

    async def get(self, request):
        async with self.lock:
            if self.session and self.status['state'] in ('starting', 'recording', 'saving'):
                output = await self.remote('cat '+shlex.quote(self.session+'/recording.json')+' 2>/dev/null || true')
                if output:
                    result = json.loads(output)
                    if result['state'] in ('saved', 'error'):
                        if self.center.active_options.get('bridge_record'):
                            await self.center.stop_process()
                    self.status = result
                elif not self.center.proc:
                    self.status.update(state='error', message='Профиль завершился до запуска записи. Откройте журнал')
        return web.json_response(self.status)

    async def finish(self, request):
        self.center.require_owner(request)
        async with self.lock:
            if not self.session or self.status['state'] not in ('starting', 'recording', 'saving'):
                raise web.HTTPConflict(text='Нет активной записи')
            self.center.bridge.publish()
            self.center.moving = False
            await self.remote('touch '+shlex.quote(self.session+'/finish'))
            self.status.update(state='saving', message='Сохраняем облако и карту. Оставьте робота неподвижным')
            return web.json_response(self.status)
