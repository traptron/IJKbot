#!/usr/bin/env python3
"""Record the robot's compressed ROS camera stream to a local MP4 file."""

from __future__ import annotations

import argparse
import signal
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import CompressedImage


class VideoRecorder(Node):
    def __init__(self, topic: str, output: Path, fps: float) -> None:
        super().__init__('ijk_dataset_video_recorder')
        self.output = output
        self.fps = fps
        self.writer: cv2.VideoWriter | None = None
        self.frames = 0
        self.first_frame_at: float | None = None
        self.last_frame_at: float | None = None
        qos = QoSProfile(depth=10)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        qos.durability = DurabilityPolicy.VOLATILE
        self.create_subscription(CompressedImage, topic, self.on_frame, qos)

    def on_frame(self, message: CompressedImage) -> None:
        array = np.frombuffer(message.data, dtype=np.uint8)
        frame = cv2.imdecode(array, cv2.IMREAD_COLOR)
        if frame is None:
            self.get_logger().warning('Could not decode JPEG frame')
            return
        if self.writer is None:
            height, width = frame.shape[:2]
            self.output.parent.mkdir(parents=True, exist_ok=True)
            self.writer = cv2.VideoWriter(
                str(self.output), cv2.VideoWriter_fourcc(*'mp4v'), self.fps,
                (width, height),
            )
            if not self.writer.isOpened():
                raise RuntimeError(f'Could not open video writer: {self.output}')
            self.get_logger().info(f'Recording {width}x{height} to {self.output}')
            self.first_frame_at = time.monotonic()
        self.writer.write(frame)
        self.frames += 1
        self.last_frame_at = time.monotonic()

    def close(self) -> None:
        if self.writer is not None:
            self.writer.release()


class PhotoRecorder(Node):
    def __init__(self, topic: str, output: Path) -> None:
        super().__init__('ijk_dataset_photo_recorder')
        self.output = output
        self.saved = False
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.BEST_EFFORT
        qos.durability = DurabilityPolicy.VOLATILE
        self.create_subscription(CompressedImage, topic, self.on_frame, qos)

    def on_frame(self, message: CompressedImage) -> None:
        frame = cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            return
        self.output.parent.mkdir(parents=True, exist_ok=True)
        if not cv2.imwrite(str(self.output), frame):
            raise RuntimeError(f'Could not save photo: {self.output}')
        self.saved = True


def take_photo(topic: str, output: Path) -> int:
    rclpy.init()
    recorder = PhotoRecorder(topic, output)
    started = time.monotonic()
    try:
        while rclpy.ok() and not recorder.saved and time.monotonic() - started < 15:
            rclpy.spin_once(recorder, timeout_sec=0.5)
    finally:
        recorder.destroy_node()
        rclpy.try_shutdown()
    if not recorder.saved:
        raise RuntimeError('No camera frame received within 15 seconds')
    print(f'Saved photo to {output}')
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--photo', action='store_true', help='Save one JPEG frame instead of video')
    parser.add_argument('--duration', type=float, default=120.0,
                        help='Seconds after the first camera frame (default: 120)')
    parser.add_argument('--fps', type=float, default=15.0)
    parser.add_argument('--topic', default='/camera/color/image_raw/compressed')
    args = parser.parse_args()
    if args.duration <= 0 or args.fps <= 0:
        parser.error('--duration and --fps must be positive')
    if args.photo:
        if args.output.suffix.lower() not in ('.jpg', '.jpeg'):
            parser.error('--photo requires a .jpg output path')
        return take_photo(args.topic, args.output)
    def handle_term(_signum: int, _frame: object) -> None:
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, handle_term)
    rclpy.init()
    recorder = VideoRecorder(args.topic, args.output, args.fps)
    started = time.monotonic()
    try:
        while rclpy.ok():
            rclpy.spin_once(recorder, timeout_sec=0.5)
            now = time.monotonic()
            if recorder.first_frame_at is None and now - started > 15:
                raise RuntimeError('No camera frames received within 15 seconds')
            if recorder.first_frame_at is not None:
                if now - recorder.first_frame_at >= args.duration:
                    break
                if recorder.last_frame_at is not None and now - recorder.last_frame_at > 10:
                    raise RuntimeError('Camera stream stopped for 10 seconds')
    except KeyboardInterrupt:
        pass
    finally:
        recorder.close()
        recorder.destroy_node()
        rclpy.try_shutdown()
    if recorder.frames == 0:
        return 1
    print(f'Saved {recorder.frames} frames to {args.output}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
