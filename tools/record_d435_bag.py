#!/usr/bin/env python3
"""Record one bounded RealSense D435 dataset session to a native .bag file.

Run on the computer directly connected to D435. No robot motion is started.
The resulting file can be sampled with tools/extract_dataset_frames.py.
"""

import argparse
from pathlib import Path
import time


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True, help='New .bag output path')
    parser.add_argument('--duration-sec', type=float, default=60.0)
    parser.add_argument('--width', type=int, default=1920)
    parser.add_argument('--height', type=int, default=1080)
    parser.add_argument('--fps', type=int, default=15)
    parser.add_argument('--color-only', action='store_true',
                        help='Do not record depth (smaller file)')
    args = parser.parse_args()
    if args.duration_sec <= 0 or args.width <= 0 or args.height <= 0 or args.fps <= 0:
        parser.error('Duration, resolution, and FPS must be positive')
    if args.out.suffix.lower() != '.bag':
        parser.error('--out must end in .bag')
    if args.out.exists():
        parser.error(f'Output already exists: {args.out}')

    try:
        import pyrealsense2 as rs
    except ImportError as exc:
        parser.exit(2, f'pyrealsense2 is required on the D435 host: {exc}\n')
    if not rs.context().query_devices():
        parser.exit(2, 'No RealSense device detected on this computer\n')

    args.out.parent.mkdir(parents=True, exist_ok=True)
    config = rs.config()
    config.enable_stream(rs.stream.color, args.width, args.height, rs.format.bgr8, args.fps)
    if not args.color_only:
        config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, args.fps)
    config.enable_record_to_file(str(args.out.resolve()))
    pipeline = rs.pipeline()
    count = 0
    try:
        pipeline.start(config)
        deadline = time.monotonic() + args.duration_sec
        print(f'Recording D435 for {args.duration_sec:.1f} s to {args.out}', flush=True)
        while time.monotonic() < deadline:
            frames = pipeline.wait_for_frames(timeout_ms=5000)
            if frames.get_color_frame():
                count += 1
    except KeyboardInterrupt:
        print('Recording interrupted; closing bag', flush=True)
    except RuntimeError as exc:
        parser.exit(2, f'RealSense recording failed: {exc}\n')
    finally:
        try:
            pipeline.stop()
        except RuntimeError:
            pass
    print(f'Saved {count} color frames to {args.out}', flush=True)
    return 0 if count else 2


if __name__ == '__main__':
    raise SystemExit(main())
