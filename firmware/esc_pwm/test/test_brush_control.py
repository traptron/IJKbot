"""Brush ramp and fault tests; no physical UART or motors are opened."""

import os
from pathlib import Path
import pty
import select
import signal
import subprocess
import sys
import tempfile
import time
import unittest

FIRMWARE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(FIRMWARE))
from brush_control import BrushConsole, Settings, diagnostics  # noqa: E402
from control import VERSION  # noqa: E402


class Clock:
    value = 0.0

    def __call__(self):
        return self.value


class Board:
    def __init__(self):
        self.commands = []
        self.received = bytearray()
        self.armed = False
        self.silent = False

    def write(self, data):
        for line in data.decode('ascii').splitlines():
            self.commands.append(line)
            reply = None
            if line == 'stop':
                self.armed, reply = False, 'OK STOP'
            elif line == 'version':
                reply = VERSION
            elif line == 'arm':
                self.armed, reply = True, 'OK ARM'
            elif line == 'status':
                reply = 'STATE ARMED' if self.armed else 'STATE DISARMED'
            if reply and not self.silent:
                self.received.extend((reply + '\n').encode('ascii'))
        return len(data)

    def read(self, size):
        value = bytes(self.received[:size])
        del self.received[:size]
        return value


class BrushTest(unittest.TestCase):
    def setUp(self):
        self.clock, self.board = Clock(), Board()
        self.console = BrushConsole(self.board, Settings(), '4', clock=self.clock)
        self.console.poll()

    def advance(self, seconds, heartbeat=False):
        for _ in range(round(seconds / .01)):
            self.clock.value += .01
            if heartbeat:
                self.console.key('h')
            self.console.poll()

    def arm(self):
        self.console.key('a')
        self.assertFalse(self.console.armed)
        self.console.poll()
        self.assertTrue(self.console.armed)
        self.assertEqual(self.console.speed, 0)
        self.assertEqual(self.console.target, 0)

    def test_bad_limits_rejected_before_hardware(self):
        for kwargs in ({'max_speed': 2600}, {'max_speed': 2301}, {'idle_speed': -1},
                       {'clean_speed': 2301}, {'ramp_up': float('nan')},
                       {'ramp_up': 51}, {'ramp_down': 0}, {'step': 0}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                Settings(**kwargs)

    def test_old_firmware_version_cannot_arm(self):
        board = Board()
        console = BrushConsole(board, Settings(), '4', clock=self.clock)
        board.received = bytearray(b'OK STOP\nPWM2 GPIO4 GPIO5 SPEED0_2600 US1000_2000\nSTATE DISARMED\n')
        console.poll()
        console.key('+')
        self.assertFalse(console.ready)
        self.assertNotIn('arm', board.commands)

    def test_paired_mapping_starts_at_measured_pair(self):
        self.console.key('b')
        self.assertEqual(self.console.outputs().wire(), b'speed 0 0\n')
        self.console.key('+')
        self.console.poll()
        self.assertEqual(self.console.outputs().wire(), b'speed 500 250\n')
        for _ in range(49):
            self.console.key('+')
        self.advance(.1)
        self.assertEqual(self.console.outputs().wire(), b'speed 885 442\n')
        self.assertIn('speed 885 442', self.board.commands)
        self.assertIn('GPIO5=442', self.console.status())
        self.console.key('\x1b')
        self.assertEqual(self.console.outputs().wire(), b'speed 0 0\n')
        self.assertEqual(self.board.commands[-1], 'stop')

    def test_single_gpio5_has_direct_control(self):
        self.console.key('5')
        self.arm()
        for _ in range(50):
            self.console.key('+')
        self.advance(.1)
        self.assertEqual(self.console.outputs().wire(), b'speed 0 500\n')

    def test_sync_ratio_is_bounded_and_can_be_adjusted(self):
        for ratio in (0, -1, 1.01, float('nan'), float('inf')):
            with self.subTest(ratio=ratio), self.assertRaises(ValueError):
                Settings(sync_ratio5=ratio)
        self.console.settings = Settings(sync_ratio5=.4)
        self.console.key('b')
        self.arm()
        for _ in range(50):
            self.console.key('+')
        self.advance(.1)
        self.assertEqual(self.console.outputs().wire(), b'speed 885 354\n')
        for _ in range(1000):
            self.console.key('+')
        self.advance(.1)
        self.assertEqual(self.console.outputs().wire(), b'speed 2300 920\n')

    def test_requires_channel_handshake_and_explicit_arm(self):
        self.console.channels = None
        self.console.key('a')
        self.assertNotIn('arm', self.board.commands)
        self.console.key('4')
        self.arm()

    def test_keys_before_arm_do_not_queue_throttle(self):
        for key in ('c', 'i', '-', 's'):
            self.console.key(key)
        self.arm()
        self.assertIn('speed 0 0', self.board.commands)

    def test_ramp_and_single_channel_mask(self):
        self.console.settings = Settings(ramped=True)
        self.arm()
        self.console.key('c')
        self.advance(1, heartbeat=True)
        self.assertAlmostEqual(self.console.speed, 20)
        self.assertEqual(self.console.target, 2300)
        speeds = [list(map(int, c.split()[1:])) for c in self.board.commands if c.startswith('speed ')]
        self.assertTrue(speeds)
        self.assertTrue(all((a == 0 or 500 <= a <= 508) and b == 0 for a, b in speeds))
        self.console.key('0')
        self.advance(.25, heartbeat=True)
        self.assertEqual(self.console.speed, 0)

    def test_target_is_clamped_and_modes_are_bounded(self):
        self.arm()
        for _ in range(1000):
            self.console.key('+')
        self.assertEqual(self.console.target, 2300)
        self.console.key('i')
        self.assertEqual(self.console.target, 1000)
        self.console.key('c')
        self.assertEqual(self.console.target, 2300)
        for _ in range(1000):
            self.console.key('-')
        self.assertEqual(self.console.target, 0)

    def test_exact_step_and_output_bounds(self):
        self.assertEqual(self.console.settings.step, 10)
        self.console.key('+')
        self.console.poll()
        for expected in range(20, 2301, 10):
            self.console.key('+')
            self.console.poll()
            self.assertEqual(self.console.speed, expected)
        self.console.key('+')
        self.console.poll()
        self.assertEqual(self.console.speed, 2300)
        for expected in range(2290, -1, -10):
            self.console.key('-')
            self.console.poll()
            self.assertEqual(self.console.speed, expected)
        self.console.key('-')
        self.console.poll()
        self.assertEqual(self.console.speed, 0)

    def test_stop_bypasses_ramp_and_never_resumes_on_speed_key(self):
        self.arm()
        self.console.key('c')
        self.advance(.5, heartbeat=True)
        self.console.key(' ')
        self.assertEqual(self.board.commands[-1], 'stop')
        self.assertEqual(self.console.speed, 0)
        self.assertFalse(self.console.armed)
        self.console.key('c')
        self.advance(.2)
        self.assertFalse(self.console.armed)
        self.arm()

    def test_above_2300_limit_is_rejected(self):
        with self.assertRaises(ValueError):
            Settings(max_speed=2301)

    def test_incremental_steps_hold_without_keyboard_until_esc(self):
        self.console.key('+')
        self.console.poll()
        self.assertEqual(self.console.speed, 10)
        self.console.key('+')
        self.console.poll()
        self.assertEqual(self.console.speed, 20)
        self.console.key('+')
        self.console.poll()
        self.assertEqual(self.console.speed, 30)
        self.console.key('-')
        self.console.poll()
        self.assertEqual(self.console.speed, 20)
        self.advance(60)
        self.assertTrue(self.console.armed)
        self.assertEqual(self.console.speed, 20)
        self.assertIn('speed 508 0', self.board.commands)
        self.console.key('\x1b')
        position = len(self.board.commands)
        self.advance(1)
        self.assertFalse(self.console.armed)
        self.assertEqual(self.console.speed, 0)
        self.assertFalse(any(c.startswith('speed ') for c in self.board.commands[position:]))

    def test_plus_starts_at_ten_and_restart_is_explicit(self):
        self.console.key('+')
        self.assertTrue(self.console.pending_arm)
        self.assertEqual(self.console.target, 10)
        self.console.poll()
        self.assertTrue(self.console.armed)
        self.assertEqual(self.console.speed, 10)
        self.advance(.5)
        speeds = [c for c in self.board.commands if c.startswith('speed ')]
        self.assertEqual(speeds[-1], 'speed 500 0')
        self.console.key('\x1b')
        self.advance(.1)
        self.assertFalse(self.console.armed)
        self.console.key('+')
        self.console.poll()
        self.assertTrue(self.console.armed)
        self.assertEqual(self.console.target, 10)

    def test_zero_then_plus_resumes_at_ten(self):
        self.console.key('+')
        self.console.poll()
        self.advance(2)
        self.console.key('0')
        self.console.poll()
        self.assertEqual(self.console.speed, 0)
        self.advance(2)
        self.console.key('+')
        self.console.poll()
        self.assertEqual(self.console.speed, 10)
        self.advance(2)
        self.assertTrue(self.console.armed)

    def test_host_stall_never_sends_stale_nonzero_speed(self):
        self.arm()
        self.console.key('c')
        self.advance(.5, heartbeat=True)
        position = len(self.board.commands)
        self.clock.value += .16
        self.console.poll()
        self.assertEqual(self.board.commands[position], 'stop')
        self.assertFalse(self.console.armed)
        self.assertFalse(any(c.startswith('speed ') for c in self.board.commands[position:]))

    def test_trace_distinguishes_uart_feedback_and_host_stop(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'brush.log'
            with diagnostics(path):
                self.console.key('+')
                self.console.poll()
                self.advance(.1)
                self.clock.value += .16
                self.console.poll()
            text = path.read_text()
        self.assertIn('data=b\'arm\\n\'', text)
        self.assertIn("line='OK ARM'", text)
        self.assertIn('LOOP_GAP', text)
        self.assertIn('STOP reason=', text)
        self.assertIn('Задержка управляющего цикла', text)

    def test_missing_board_feedback_stops_despite_live_keyboard(self):
        self.arm()
        self.console.key('c')
        self.board.silent = True
        self.advance(.7, heartbeat=True)
        self.assertFalse(self.console.armed)
        self.assertEqual(self.console.speed, 0)

    def test_missing_arm_ack_stops_and_late_ack_cannot_restart(self):
        self.board.silent = True
        self.console.key('a')
        self.advance(.6)
        self.assertFalse(self.console.pending_arm)
        self.assertFalse(self.console.armed)
        self.board.received.extend(b'OK ARM\n')
        self.console.poll()
        self.assertFalse(self.console.armed)
        self.assertEqual(self.console.speed, 0)

    def test_no_arm_until_startup_wait_and_stop_ack(self):
        self.console = BrushConsole(self.board, Settings(), '4', startup_wait=3.5,
                                    clock=self.clock)
        self.console.poll()
        self.console.key('a')
        self.assertFalse(self.console.pending_arm)
        self.advance(3.6)
        self.arm()

    def test_firmware_fault_and_restart_do_not_rearm(self):
        for response in ('FAILSAFE TIMEOUT; DISARMED', 'READY PWM2 GPIO4 GPIO5 50Hz; WAIT 3s'):
            self.console.poll()
            self.arm()
            self.board.received.extend((response + '\n').encode('ascii'))
            self.console.poll()
            self.assertFalse(self.console.armed)
            self.advance(.2)
            self.assertFalse(self.console.armed)

    def test_channel_switch_while_armed_requires_stop_then_selection(self):
        self.arm()
        self.console.key('5')
        self.assertFalse(self.console.armed)
        self.assertEqual(self.console.channels, '4')
        self.console.poll()
        self.console.key('5')
        self.arm()
        self.console.key('c')
        self.advance(.5, heartbeat=True)
        speeds = [c for c in self.board.commands if c.startswith('speed ')]
        self.assertTrue(speeds[-1].startswith('speed 0 '))


class KeyboardProcessTest(unittest.TestCase):
    def test_real_terminal_mock_arm_ramp_stop_and_exit(self):
        self._terminal_session(False)

    def test_sigterm_restores_terminal_and_exits(self):
        self._terminal_session(True)

    def _terminal_session(self, terminate):
        master, slave = pty.openpty()
        log_fd, log_name = tempfile.mkstemp(prefix='ijkbot-brush-test-', suffix='.log')
        os.close(log_fd)
        process = subprocess.Popen(
            [sys.executable, '-u', str(FIRMWARE / 'brush_control.py'), '--mock', '--channels', '4',
             '--log-file', log_name],
            stdin=slave, stdout=slave, stderr=slave,
        )
        output = bytearray()

        def wait_for(text):
            deadline = time.monotonic() + 4
            while text.encode() not in output:
                if time.monotonic() >= deadline:
                    self.fail(f'Missing {text}: {output.decode(errors="replace")}')
                readable, _, _ = select.select([master], [], [], .05)
                if readable:
                    output.extend(os.read(master, 4096))
            output.clear()

        try:
            wait_for('STOP | GPIO 4')
            os.write(master, b'+')
            wait_for('ARMED | GPIO 4')
            os.write(master, b'+++')
            wait_for('40,')
            time.sleep(2.2)  # Holding an output does not require holding a key.
            os.write(master, b'-')
            wait_for('30,')
            if terminate:
                process.send_signal(signal.SIGTERM)
            else:
                # Even if the same read also contains throttle/arm, stop wins.
                os.write(master, b'\x1ba+c')
                wait_for('STOP | GPIO 4')
                os.write(master, b'q')
            self.assertEqual(process.wait(timeout=3), 0)
        finally:
            if process.poll() is None:
                process.kill()
                process.wait(timeout=3)
            os.close(master)
            os.close(slave)
            Path(log_name).unlink(missing_ok=True)


if __name__ == '__main__':
    unittest.main()
