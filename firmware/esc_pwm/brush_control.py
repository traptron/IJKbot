#!/usr/bin/env python3
"""Keyboard brush bench control using the PWM6 bench USB protocol."""

import argparse
import logging
from logging.handlers import QueueHandler, QueueListener, RotatingFileHandler
import math
import os
from pathlib import Path
import queue
import select
import signal
import sys
import termios
import time
import tty
from contextlib import closing, contextmanager
from dataclasses import dataclass

from control import VERSION, Port, Speeds, open_port, pulse_us, MIN_RUN_SPEED

# A host-side bench ceiling, NOT a measured safe RPM/current limit.
# No command-line option can lift it to the former full throttle (2600).
HARD_SPEED_LIMIT = 2300
GPIO4_START_COMMAND = 500
CALIBRATED_START = 10
SEND_PERIOD = 0.05
MAX_LOOP_GAP = 0.15
FEEDBACK_TIMEOUT = 0.5
LOG = logging.getLogger('ijkbot.brush')
LOG.addHandler(logging.NullHandler())
LOG.propagate = False


@contextmanager
def diagnostics(path: Path):
    """Record UART and control state without disk I/O in the keepalive loop."""
    path.parent.mkdir(parents=True, exist_ok=True)
    sink = RotatingFileHandler(path, maxBytes=2_000_000, backupCount=3, encoding='utf-8')
    sink.setFormatter(logging.Formatter('%(asctime)s %(levelname)s %(message)s'))
    handler = QueueHandler(queue.SimpleQueue())
    listener = QueueListener(handler.queue, sink)
    LOG.addHandler(handler)
    previous_level = LOG.level
    LOG.setLevel(logging.DEBUG)
    listener.start()
    try:
        LOG.info('SESSION START version=%s pid=%s', VERSION, os.getpid())
        yield
    except BaseException:
        LOG.exception('SESSION interrupted')
        raise
    finally:
        LOG.info('SESSION END')
        listener.stop()
        LOG.removeHandler(handler)
        LOG.setLevel(previous_level)
        sink.close()


@dataclass(frozen=True)
class Settings:
    max_speed: int = 2300
    idle_speed: int = 1000
    clean_speed: int = 2300
    step: int = 10
    ramp_up: float = 20.0
    ramp_down: float = 40.0
    ramped: bool = False
    sync_ratio5: float | None = None

    def __post_init__(self) -> None:
        for value in (self.max_speed, self.idle_speed, self.clean_speed, self.step):
            if type(value) is not int:
                raise ValueError('Скорости и шаг должны быть целыми числами')
        if not MIN_RUN_SPEED <= self.max_speed <= HARD_SPEED_LIMIT:
            raise ValueError(f'Предел задания: {MIN_RUN_SPEED}..{HARD_SPEED_LIMIT}')
        if not MIN_RUN_SPEED <= self.idle_speed <= self.clean_speed <= self.max_speed:
            raise ValueError('Требуется 0 <= idle-speed <= clean-speed <= max-speed <= 2300')
        if not 1 <= self.step <= self.max_speed:
            raise ValueError('Шаг должен быть в пределах 1..max-speed')
        for value, maximum in ((self.ramp_up, 50), (self.ramp_down, 100)):
            if not math.isfinite(value) or not 0 < value <= maximum:
                raise ValueError(f'Параметр должен быть положительным и не больше {maximum}')
        if self.sync_ratio5 is not None and not (0 < self.sync_ratio5 <= 1):
            raise ValueError('Коэффициент GPIO5 должен быть больше 0 и не больше 1')


class BrushConsole:
    """Incremental outputs with optional slew limiting and latched stops after any fault.

    The UART transport is shared with control.py. Disabled channels always get
    zero. The board independently disarms after 200 ms without speed commands.
    A speed key explicitly requests arm; the chosen output is held until STOP.
    """

    def __init__(self, port: Port, settings: Settings, channels: str | None = None,
                 startup_wait: float = 0.0, clock=time.monotonic) -> None:
        if channels not in (None, '4', '5', 'both'):
            raise ValueError('Выберите GPIO4, GPIO5 или both')
        self.port, self.settings, self.channels, self.clock = port, settings, channels, clock
        self.armed = self.pending_arm = self.version_seen = self.stopped_seen = False
        self.speed = 0.0
        self.target = 0
        self.reason = 'Выберите исправный канал: 4, 5 или b (оба). Затем + — пуск.'
        self.started = self.last_tick = self.last_reply = clock()
        self.last_sent = self.last_probe = self.started
        self.arm_requested = self.started
        self.startup_wait = startup_wait
        self.received = bytearray()
        self.write(b'stop\nversion\nstatus\n')

    def write(self, data: bytes) -> None:
        before = time.monotonic()
        written = self.port.write(data)
        LOG.debug('TX mono=%.6f data=%r written=%d elapsed_ms=%.2f',
                  before, data, written, (time.monotonic() - before) * 1000)
        if written != len(data):
            raise OSError('Неполная запись UART')

    def stop(self, reason: str) -> None:
        LOG.warning('STOP reason=%r armed=%s speed=%s target=%s',
                    reason, self.armed, self.speed, self.target)
        self.armed = self.pending_arm = False
        self.speed, self.target = 0.0, 0
        self.reason = reason
        self.stopped_seen = False
        self.write(b'stop\n')

    @property
    def ready(self) -> bool:
        return (self.version_seen and self.stopped_seen
                and self.clock() - self.started >= self.startup_wait)

    def request_arm(self, target: int = 0) -> bool:
        if not self.ready or self.channels is None:
            self.reason = 'Дождитесь PWM6/STOP и выберите канал (4, 5, b).'
            return False
        self.speed, self.target = 0.0, min(self.settings.max_speed, max(0, target))
        self.pending_arm = True
        self.arm_requested = self.clock()
        self.write(b'arm\n')
        self.reason = f'Ожидание OK ARM; задание {self.target}, шаг {self.settings.step}.'
        return True

    def key(self, key: str) -> None:
        LOG.info('KEY %r', key if key in '45b+=wa-sic0h\r\n \x1b\x03' else '<unknown>')
        if key in (' ', '\x1b', '\x03'):
            self.stop('СТОП. Для продолжения нажмите +.')
        elif key in ('4', '5', 'b'):
            if self.armed or self.pending_arm:
                self.stop('Смена каналов: сначала остановка, затем повторите выбор.')
            else:
                self.channels = 'both' if key == 'b' else key
                self.reason = f'Выбрано: {self.channels}; + — пуск с нуля.'
        elif key in ('+', '=', 'w'):
            if not (self.armed or self.pending_arm):
                self.request_arm(self.settings.step)
            else:
                self.target = min(self.settings.max_speed, self.target + self.settings.step)
                self.reason = 'Задание удерживается; +/− — шаг, Esc — STOP.'
        elif key == 'a':
            if self.armed or self.pending_arm:
                self.reason = 'Уже разрешено; пробел — стоп.'
            else:
                self.request_arm()
        elif key in ('-', 's', 'i', 'c', '0', 'h', '\r', '\n'):
            if not (self.armed or self.pending_arm):
                self.reason = 'Нажмите + для пуска. Скорость 0.'
                return
            if key in ('-', 's'):
                self.target = max(0, self.target - self.settings.step)
            elif key == 'i':
                self.target = self.settings.idle_speed
            elif key == 'c':
                self.target = self.settings.clean_speed
            elif key == '0':
                self.target = 0
            self.reason = 'Задание удерживается; +/− — шаг, Esc — STOP.'
        else:
            self.stop('Неизвестная клавиша: СТОП. Для продолжения нажмите +.')

    def _response(self, line: str, now: float) -> None:
        LOG.debug('RX mono=%.6f line=%r', now, line)
        if line == VERSION:
            self.version_seen = True
        elif (line == 'OK ARM' and self.pending_arm
              and now - self.arm_requested < FEEDBACK_TIMEOUT):
            self.armed, self.pending_arm = True, False
            self.last_sent = now - SEND_PERIOD
            self.reason = 'Задание удерживается; +/− — шаг, Esc — STOP.'
        elif line in ('OK STOP', 'STATE DISARMED'):
            if self.armed or self.pending_arm:
                self.stop('Плата сняла разрешение. Для пуска нажмите +.')
            self.stopped_seen = True
        elif line == 'STATE ARMED':
            if not (self.armed or self.pending_arm):
                self.stop('Неожиданное разрешение платы: СТОП.')
        elif line.startswith('READY'):
            self.version_seen = False
            self.started = now
            self.stop('Плата перезапустилась. Автоматического запуска нет.')
            self.write(b'version\nstatus\n')
        else:
            self.stop(f'Ответ платы: {line}. СТОП; для пуска нажмите +.')

    def poll(self) -> None:
        now = self.clock()
        gap = now - self.last_tick
        self.last_tick = now
        if gap >= .075:
            LOG.warning('LOOP_GAP ms=%.2f armed=%s speed=%s', gap * 1000, self.armed, self.speed)
        # Do not refresh stale nonzero commands after a stalled host loop.
        if (self.armed or self.pending_arm) and gap >= MAX_LOOP_GAP:
            self.stop('Задержка управляющего цикла: СТОП.')
        self.received.extend(self.port.read(1024))
        if len(self.received) > 4096:
            self.stop('Переполнение ответа платы: СТОП.')
            raise RuntimeError('Переполнение ответа платы')
        while b'\n' in self.received:
            raw, _, tail = self.received.partition(b'\n')
            self.received = bytearray(tail)
            line = raw.decode('ascii', errors='replace').strip()
            if line:
                self._response(line, now)
                self.last_reply = now
        if self.pending_arm and now - self.arm_requested >= FEEDBACK_TIMEOUT:
            self.stop('Нет подтверждения ARM: СТОП.')
        if (self.armed or self.pending_arm) and now - self.last_reply >= FEEDBACK_TIMEOUT:
            self.stop('Нет ответов платы: СТОП.')
        if self.armed:
            if not self.settings.ramped:
                self.speed = float(self.target)
            else:
                if self.target == 0:
                    self.speed = 0.0
                rate = self.settings.ramp_up if self.target > self.speed else self.settings.ramp_down
                change = min(abs(self.target - self.speed), rate * max(0.0, gap))
                self.speed += change if self.target > self.speed else -change
        if self.armed or self.pending_arm:
            if now - self.last_sent >= SEND_PERIOD:
                # Floor rather than round: never round an increase above the slew limit.
                speeds = self.outputs()
                self.write(speeds.wire())
                self.last_sent = now
        if now - self.last_probe >= 0.1:
            self.write(b'status\n' if self.version_seen else b'version\nstatus\n')
            self.last_probe = now
        if not self.version_seen and now - self.started > 6:
            raise RuntimeError('Нет версии PWM6; проверьте порт и прошивку')

    def outputs(self) -> Speeds:
        """Map the logical dial to the measured brush starting commands."""
        value = min(self.settings.max_speed, max(0, int(self.speed))) if self.armed else 0
        if not value or self.channels is None:
            return Speeds(0, 0)
        if self.channels == '5':
            return Speeds(0, value)
        fraction = max(0, value - CALIBRATED_START) / (HARD_SPEED_LIMIT - CALIBRATED_START)
        gpio4 = round(GPIO4_START_COMMAND + fraction * (HARD_SPEED_LIMIT - GPIO4_START_COMMAND))
        gpio4 = min(self.settings.max_speed, gpio4)
        gpio5 = min(self.settings.max_speed, round(200 + fraction * (HARD_SPEED_LIMIT - 200)))
        if self.settings.sync_ratio5 is not None:
            gpio5 = int(gpio4 * self.settings.sync_ratio5)
        return Speeds(gpio4, gpio5 if self.channels == 'both' else 0)

    def status(self) -> str:
        state = 'ARMED' if self.armed else 'WAIT ARM' if self.pending_arm else 'STOP'
        value = int(self.speed)
        outputs = self.outputs()
        return (f'{state} | GPIO {self.channels or "не выбран"} | '
                f'задание {value} → {self.target}, предел {self.settings.max_speed} | '
                f'GPIO4={outputs.gpio4} ({pulse_us(outputs.gpio4)} мкс); '
                f'GPIO5={outputs.gpio5} ({pulse_us(outputs.gpio5)} мкс) | {self.reason}')


def run(console: BrushConsole, input_fd: int) -> None:
    """Read individual keys without Enter; a stop anywhere in a batch wins."""
    previous_status = ''
    last_display = 0.0
    while True:
        console.poll()
        readable, _, _ = select.select([input_fd], [], [], 0.01)
        if readable:
            keys = os.read(input_fd, 64).decode('ascii', errors='replace').lower()
            if not keys or 'q' in keys:
                return
            stops = [key for key in keys if key in (' ', '\x1b', '\x03')]
            if stops:
                console.key(stops[0])
            else:
                for key in keys:
                    console.key(key)
        now = time.monotonic()
        status = console.status()
        if now - last_display >= .2 and status != previous_status:
            LOG.info('STATE %s', status)
            print(status, flush=True)
            previous_status, last_display = status, now


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', help='Порт существующей ESP32/PWM6, например /dev/ttyACM0')
    parser.add_argument('--mock', action='store_true', help='Без UART и моторов')
    parser.add_argument('--log-file', type=Path,
                        default=Path(__file__).resolve().parents[2] / 'logs' / 'brush_control.log',
                        help='Журнал UART, STOP и задержек цикла')
    parser.add_argument('--channels', choices=('4', '5', 'both'), help='Только выбранные выходы')
    parser.add_argument('--max-speed', type=int, default=2300, help='Предел задания, максимум 2300')
    parser.add_argument('--idle-speed', type=int, default=1000)
    parser.add_argument('--clean-speed', type=int, default=2300)
    parser.add_argument('--step', type=int, default=10)
    parser.add_argument('--sync-ratio5', type=float, default=None,
                        help='GPIO5 / GPIO4 в режиме both; 500:250 даёт 0.5')
    parser.add_argument('--ramp', action='store_true', help='Плавное изменение вместо прямых шагов')
    parser.add_argument('--ramp-up', type=float, default=20, help='Единиц задания в секунду, до 50')
    parser.add_argument('--ramp-down', type=float, default=40, help='Единиц задания в секунду, до 100')
    args = parser.parse_args(argv)
    try:
        settings = Settings(args.max_speed, args.idle_speed, args.clean_speed, args.step,
                            args.ramp_up, args.ramp_down, args.ramp, args.sync_ratio5)
    except ValueError as error:
        parser.error(str(error))
    if not sys.stdin.isatty():
        parser.error('Нужен интерактивный терминал (для SSH используйте ssh -t)')
    fd = sys.stdin.fileno()
    previous_terminal = termios.tcgetattr(fd)
    with diagnostics(args.log_file), closing(open_port(args.port, args.mock)) as port:
        try:
            LOG.info('CONFIG mock=%s port=%s channels=%s settings=%r',
                     args.mock, args.port, args.channels, settings)
            console = BrushConsole(port, settings, args.channels,
                                   startup_wait=0 if args.mock else 3.5)
            print('Пульт щёток. Повреждённый мотор отключить; числа — задание ШИМ, не RPM.')
            print(f'Журнал диагностики: {args.log_file}')
            print(f'4/5/b: выбор; +/w: +{settings.step} от нуля; -/s: -{settings.step} до нуля;')
            print('0: минимальный сигнал; пробел/Esc: немедленная команда STOP; q/Ctrl+C: выход.')
            print(f'Шкала 0..{settings.max_speed}. Первый +: {settings.step}. До Esc/STOP.')
            print(f'Режим: {"плавный" if settings.ramped else "инкрементальный"}; '
                  f'шаг {settings.step}; предел {settings.max_speed} ({pulse_us(settings.max_speed)} мкс).')
            print(f'В режиме b/both: GPIO4 по стартовой калибровке, GPIO5 по калибровке или --sync-ratio5; '
                  'это начальная компенсация, без измерения RPM. В режиме 5 задание прямое.')
            tty.setcbreak(fd)
            run(console, fd)
        finally:
            try:
                port.write(b'stop\n')
            finally:
                termios.tcsetattr(fd, termios.TCSADRAIN, previous_terminal)
    return 0


def interrupt(signum: int, frame: object) -> None:
    raise KeyboardInterrupt


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, interrupt)
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print('\nSTOP. Выход.')
    except (OSError, RuntimeError) as error:
        print(f'Управление остановлено: {error}', file=sys.stderr)
        raise SystemExit(1)
