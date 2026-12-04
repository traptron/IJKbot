"""Console checks without opening a real serial port or running motors."""

import os
from pathlib import Path
import select
import subprocess
import sys
import time
import unittest

FIRMWARE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(FIRMWARE))
from control import Speeds, parse_speeds, pulse_us  # noqa: E402


class SpeedCommandsTest(unittest.TestCase):
    def test_independent_and_combined_commands(self):
        speeds = parse_speeds("1000", Speeds())
        self.assertEqual(speeds, Speeds(1000, 1000))
        speeds = parse_speeds("5 2300", speeds)
        self.assertEqual(speeds, Speeds(1000, 2300))
        self.assertEqual(parse_speeds("4 0", speeds), Speeds(0, 2300))
        self.assertEqual(parse_speeds("set 2300 0", speeds).wire(), b"speed 2300 0\n")
        self.assertEqual(parse_speeds("0", speeds), Speeds())
        self.assertEqual(parse_speeds("4 10", Speeds()), Speeds(10, 0))
        self.assertEqual(parse_speeds("4 20", Speeds(10, 0)).wire(), b"speed 20 0\n")
        self.assertEqual(pulse_us(10), 1004)
        self.assertEqual([pulse_us(v) for v in (0, 1000, 2300)], [1000, 1385, 1885])

    def test_invalid_speed_is_rejected(self):
        for command in ("2301", "", "-1", "+1", "2601", "1.5", "１２", "4 -1", "5 2601",
                        "set 1 2601", "set 2601 1", "set 1", "set 1 2 3", "6 500"):
            with self.subTest(command=command), self.assertRaises(ValueError):
                parse_speeds(command, Speeds(100, 200))


class ConsoleTest(unittest.TestCase):
    def setUp(self):
        self.process = subprocess.Popen(
            [sys.executable, "-u", str(FIRMWARE / "control.py"), "--mock"],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        )
        self.output = b""
        self.wait_for("STATE DISARMED")

    def tearDown(self):
        if self.process.poll() is None:
            self.process.terminate()
            self.process.wait(timeout=3)
        self.process.stdin.close()
        self.process.stdout.close()

    def wait_for(self, expected):
        target = expected.encode("utf-8")
        deadline = time.monotonic() + 3
        while target not in self.output:
            if time.monotonic() >= deadline:
                self.fail(f"Missing {expected!r}: {self.output.decode('utf-8')}")
            readable, _, _ = select.select([self.process.stdout], [], [], 0.05)
            if readable:
                data = os.read(self.process.stdout.fileno(), 4096)
                if not data:
                    self.fail(f"Console exited early: {self.output.decode('utf-8')}")
                self.output += data
        self.output = self.output.split(target, 1)[1]

    def send(self, command):
        self.process.stdin.write((command + "\n").encode("utf-8"))
        self.process.stdin.flush()

    def test_keepalive_independent_outputs_and_invalid_input_stop(self):
        self.send("arm")
        self.wait_for("OK ARM")
        self.send("1000")
        self.wait_for("GPIO5: 1000 (1385 мкс)")
        self.send("5 2300")
        self.wait_for("GPIO4: 1000 (1385 мкс); GPIO5: 2300 (1885 мкс)")
        time.sleep(0.3)  # Longer than the board command lease: keepalive is required.
        self.send("status")
        self.wait_for("STATE ARMED")
        self.send("4 2601")
        self.wait_for("Оба выхода остановлены.")
        self.wait_for("OK STOP")
        self.send("1000")
        self.wait_for("Сначала arm")
        self.send("quit")
        self.assertEqual(self.process.wait(timeout=3), 0)

    def test_keepalive_holds_until_explicit_stop(self):
        self.send("arm")
        self.wait_for("OK ARM")
        self.send("4 1000")
        self.wait_for("GPIO4: 1000 (1385 мкс)")
        time.sleep(1.7)
        self.send("status")
        self.wait_for("STATE ARMED")
        self.send("stop")
        self.wait_for("OK STOP")
        self.send("4 1000")
        self.wait_for("Сначала arm")

    def test_eof_exits_cleanly(self):
        self.send("arm")
        self.wait_for("OK ARM")
        self.send("set 0 2300")
        self.wait_for("GPIO5: 2300 (1885 мкс)")
        self.process.stdin.close()
        self.assertEqual(self.process.wait(timeout=3), 0)


if __name__ == "__main__":
    unittest.main()
