#!/usr/bin/env python3
"""Translate teleop mode selections into acknowledged ESP32 brush commands."""
import json
import time

import rclpy
import serial
from rclpy.node import Node
from std_msgs.msg import Float32, String


class BrushDriver(Node):
    def __init__(self):
        super().__init__('brush_driver')
        self.device = self.declare_parameter(
            'port', '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C4C203898-if00'
        ).value
        self.port = None
        self.mode = 'offline'
        self.speed = 0.0
        self.target = 0.0
        self.last_tick = time.monotonic()
        self.last_keep = self.next_connect = 0.
        self.speed_pub = self.create_publisher(Float32, '/brushes/speed', 1)
        self.pub = self.create_publisher(String, '/brushes/state', 1)
        self.create_subscription(String, '/brushes/command', self.command, 10)
        self.create_timer(.05, self.tick)
        self.create_timer(.25, self.report)

    def report(self):
        self.speed_pub.publish(Float32(data=float(self.speed)))
        self.pub.publish(String(data=json.dumps({
            'mode': self.mode, 'speed': round(self.speed, 2), 'target': self.target,
            'ramping': self.speed != self.target,
        })))

    def exchange(self, command, expected):
        self.port.write((command + '\n').encode('ascii'))
        reply = self.port.read_until(b'\n', 80).strip()
        if reply != expected.encode('ascii'):
            raise OSError(f'{command}: {reply!r}')

    def disconnect(self, error):
        if self.port is not None:
            try:
                self.port.write(b'stop\n')
            except OSError:
                pass
            finally:
                self.port.close()
        if self.mode != 'offline':
            self.get_logger().warning(str(error))
        self.port = None
        self.mode = 'offline'
        self.speed = self.target = 0.0
        self.report()
        self.next_connect = time.monotonic() + 1.

    def send_speed(self):
        gpio4 = round(500 + (self.speed - 10) * 1800 / 2290)
        gpio5 = round(200 + (self.speed - 10) * 2100 / 2290)
        self.port.write(f'speed {gpio4} {gpio5}\n'.encode('ascii'))
        self.exchange('status', 'STATE ARMED')

    def set_speed(self, speed):
        target = max(0, min(200, speed))
        if target == 0:
            self.exchange('stop', 'OK STOP')
            self.speed = self.target = 0.0
            self.mode = 'off'
        else:
            if self.mode == 'off':
                self.exchange('arm', 'OK ARM')
                self.speed = 10.0
                self.last_tick = time.monotonic()
            self.target = max(10, target)
            self.send_speed()
            self.mode = 'running'
        self.get_logger().info(f'Щётки: цель {self.target}')
        self.report()

    def command(self, msg):
        if self.port is None or self.mode == 'offline':
            return
        now = time.monotonic()
        try:
            if self.mode != 'off' and now - self.last_keep >= .35:
                self.set_speed(0)
            if msg.data == 'keep':
                self.last_keep = now
            elif msg.data in ('on', 'min', 'max', 'plus', 'minus', 'off'):
                targets = {'on': 10, 'min': 10, 'max': 200, 'off': 0,
                           'plus': self.target + 10, 'minus': self.target - 10}
                self.set_speed(targets[msg.data])
                self.last_keep = now
        except OSError as exc:
            self.disconnect(exc)

    def tick(self):
        now = time.monotonic()
        try:
            if self.port is None:
                if now >= self.next_connect:
                    self.port = serial.Serial(self.device, 115200, timeout=.035,
                                              write_timeout=.035, exclusive=True)
                    # UART opening may reset the ESP. Allow its boot interlock to elapse.
                    self.next_connect = now + 3.5
            elif self.mode == 'offline' and now >= self.next_connect:
                self.port.reset_input_buffer()
                self.exchange('brush?', 'BRUSH1')
                self.set_speed(0)
            elif self.mode == 'running':
                if now - self.last_keep >= .35:
                    self.set_speed(0)
                else:
                    step = (200 - 10) / 3 * max(0, now - self.last_tick)
                    delta = self.target - self.speed
                    self.speed += max(-step, min(step, delta))
                    self.send_speed()
            elif self.mode == 'off' and now >= self.next_connect:
                self.exchange('status', 'STATE DISARMED')
                self.next_connect = now + .5
        except OSError as exc:
            self.disconnect(exc)
        self.last_tick = now


def main():
    rclpy.init()
    node = BrushDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.disconnect('Завершение')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
