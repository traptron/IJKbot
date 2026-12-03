#!/usr/bin/env python3
"""Linux USB console for the ESC bench generator; explicit arm, 50 ms keepalive."""

import argparse
import select
import signal
import sys
import time
from contextlib import closing
from dataclasses import dataclass
from typing import Protocol

VERSION = "PWM6 GPIO4 GPIO5 SPEED0_2300 HOLD"
MAX_SPEED = 2600  # Conversion scale retained; accepted bench commands are narrower.
MIN_RUN_SPEED = 0  # Command lower bound, not a measured motor-start threshold.
MAX_RUN_SPEED = 2300


@dataclass(frozen=True)
class Speeds:
    gpio4: int = 0
    gpio5: int = 0

    def wire(self) -> bytes:
        if any(v != 0 and not MIN_RUN_SPEED <= v <= MAX_RUN_SPEED for v in (self.gpio4, self.gpio5)):
            raise ValueError("Допустимы 0 или 0..2300 (1000..1885 мкс).")
        return f"speed {self.gpio4} {self.gpio5}\n".encode("ascii")


def parse_speeds(command: str, current: Speeds) -> Speeds:
    """One number sets both; `4 N` / `5 N` set one; `set N4 N5` sets both."""
    parts = command.split()
    if len(parts) == 1:
        values = parts * 2
    elif len(parts) == 2 and parts[0] in ("4", "5"):
        values = [str(current.gpio4), str(current.gpio5)]
        values[int(parts[0]) - 4] = parts[1]
    elif len(parts) == 3 and parts[0] == "set":
        values = parts[1:]
    else:
        raise ValueError("Команды скорости: N, 4 N, 5 N, set N4 N5; N = 0..2300.")
    if any(not v.isascii() or not v.isdecimal() or len(v) > 4 for v in values):
        raise ValueError("Скорость должна быть целым числом 0..2300.")
    numbers = [int(v) for v in values]
    if any(v != 0 and not MIN_RUN_SPEED <= v <= MAX_RUN_SPEED for v in numbers):
        raise ValueError("Допустимы 0 (стоп) или 0..2300 (1000..1885 мкс).")
    return Speeds(*numbers)


def pulse_us(speed: int) -> int:
    return 1000 + (speed * 1000 + MAX_SPEED // 2) // MAX_SPEED


class Port(Protocol):
    def read(self, size: int) -> bytes: ...
    def write(self, data: bytes) -> int: ...
    def reset_input_buffer(self) -> None: ...
    def close(self) -> None: ...


class MockPort:
    """Console transport simulation; the C++ tests verify the board failsafe."""

    def __init__(self) -> None:
        self.received = bytearray()
        self.armed = False
        self.last_command = time.monotonic()

    def read(self, size: int) -> bytes:
        if self.armed and time.monotonic() - self.last_command >= 0.2:
            self.armed = False
            self.received.extend(b"FAILSAFE TIMEOUT; DISARMED\n")
        result = bytes(self.received[:size])
        del self.received[:size]
        return result

    def write(self, data: bytes) -> int:
        for command in data.decode("ascii").splitlines():
            response = None
            if command == "version":
                response = VERSION
            elif command == "stop":
                self.armed = False
                response = "OK STOP"
            elif command == "arm":
                self.armed = True
                self.last_command = time.monotonic()
                response = "OK ARM"
            elif command == "status":
                response = "STATE ARMED" if self.armed else "STATE DISARMED"
            elif command.startswith("speed ") and self.armed:
                self.last_command = time.monotonic()
                values = list(map(int, command.split()[1:]))
                if any(v != 0 and not MIN_RUN_SPEED <= v <= MAX_RUN_SPEED for v in values):
                    self.armed = False
                    response = "ERR BENCH; STOPPED"
            else:
                self.armed = False
                response = "ERR COMMAND; STOPPED"
            if response:
                self.received.extend((response + "\n").encode("ascii"))
        return len(data)

    def reset_input_buffer(self) -> None:
        self.received.clear()

    def close(self) -> None:
        pass


def open_port(name: str | None, mock: bool) -> Port:
    if mock:
        print("MOCK: UART не открывается, моторы не подключаются.")
        return MockPort()
    try:
        import serial
        from serial.tools import list_ports
    except ImportError as error:
        raise RuntimeError("Нужен pyserial: python3 -m pip install pyserial==3.5") from error
    if name is None:
        candidates = [p.device for p in list_ports.comports() if p.vid in (0x303A, 0x1A86, 0x10C4)]
        if len(candidates) != 1:
            raise RuntimeError(f"Укажите --port: найденные порты ESP/USB-UART: {candidates}")
        name = candidates[0]
    print(f"UART: {name}, 115200 бод")
    return serial.Serial(name, 115200, timeout=0, write_timeout=0.05, exclusive=True)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="USB-UART; по умолчанию поиск единственной ESP/USB-UART")
    parser.add_argument("--mock", action="store_true", help="проверка консоли без платы и моторов")
    args = parser.parse_args()
    armed = pending_arm = firmware_ready = False
    speeds = Speeds()
    received = bytearray()
    with closing(open_port(args.port, args.mock)) as port:
        try:
            # Opening a USB UART can reset the ESP32. Never arm automatically.
            if not args.mock:
                time.sleep(3.5)
            port.reset_input_buffer()
            port.write(b"stop\nversion\nstatus\n")
            print("Снять пропеллеры и закрепить моторы. Шкала 0..2300: 0 = 1000 мкс; 10 = 1004 мкс; 2300 = 1885 мкс; удержание до STOP.")
            print("Команды: arm, N (оба), 4 N, 5 N, set N4 N5, stop, status, quit.")
            last_sent = handshake_started = time.monotonic()
            while True:
                readable, _, _ = select.select([sys.stdin], [], [], 0.01)
                # Consume board errors before accepting a new throttle setting.
                received.extend(port.read(1024))
                if len(received) > 4096:
                    raise RuntimeError("Переполнение ответа платы")
                while b"\n" in received:
                    raw, _, tail = received.partition(b"\n")
                    received = bytearray(tail)
                    response = raw.decode("ascii", errors="replace").strip()
                    print(f"ESP32: {response}", flush=True)
                    if response == VERSION:
                        firmware_ready = True
                    elif response == "OK ARM" and pending_arm and firmware_ready:
                        armed, pending_arm, speeds = True, False, Speeds()
                        last_sent = 0.0  # Send a zero-speed keepalive immediately.
                    elif response.startswith(("ERR", "FAILSAFE", "READY", "OK STOP")) or response == "STATE DISARMED":
                        armed, pending_arm, speeds = False, False, Speeds()
                        if response.startswith("READY"):
                            firmware_ready = False
                            handshake_started = time.monotonic()
                            port.write(b"version\n")
                if not firmware_ready and time.monotonic() - handshake_started > 2:
                    raise RuntimeError("Нет ответа PWM6: нужна новая прошивка для GPIO4 и GPIO5.")
                if sys.stdin in readable:
                    raw_input = sys.stdin.readline()
                    if not raw_input:
                        break
                    command = raw_input.strip().lower()
                    if command in ("quit", "exit"):
                        break
                    if command == "stop":
                        armed, pending_arm, speeds = False, False, Speeds()
                        port.write(b"stop\n")
                    elif command == "arm":
                        if not firmware_ready:
                            print("Ожидание версии PWM6 от платы.")
                        elif armed or pending_arm:
                            print("Уже разрешено или ожидается OK ARM; сначала stop.")
                        else:
                            port.write(b"arm\n")
                            pending_arm = True
                    elif command == "status":
                        port.write(b"status\n")
                        print(f"Задано: GPIO4={speeds.gpio4}, GPIO5={speeds.gpio5}")
                    else:
                        try:
                            updated = parse_speeds(command, speeds)
                        except ValueError as error:
                            armed, pending_arm, speeds = False, False, Speeds()
                            port.write(b"stop\n")
                            print(f"{error} Оба выхода остановлены.")
                            continue
                        if armed:
                            speeds = updated
                            port.write(speeds.wire())
                            last_sent = time.monotonic()
                            print(f"GPIO4: {speeds.gpio4} ({pulse_us(speeds.gpio4)} мкс); "
                                  f"GPIO5: {speeds.gpio5} ({pulse_us(speeds.gpio5)} мкс)", flush=True)
                        else:
                            print("Сначала arm и подтверждение OK ARM от платы.")
                now = time.monotonic()
                if armed and now - last_sent >= 0.05:
                    port.write(speeds.wire())
                    last_sent = now
        finally:
            # If USB is gone, the board independently falls back after 200 ms.
            try:
                port.write(b"stop\n")
            except OSError:
                pass
    return 0


def interrupt(signum: int, frame: object) -> None:
    raise KeyboardInterrupt


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, interrupt)
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("\nОстановлено.")
    except (OSError, RuntimeError) as error:
        print(f"Связь остановлена: {error}", file=sys.stderr)
        raise SystemExit(1)
