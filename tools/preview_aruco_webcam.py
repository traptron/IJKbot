#!/usr/bin/env python3
"""Preview live ArUco detection from a local V4L2 webcam; press q to stop."""

import argparse
import sys
from pathlib import Path

import cv2


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src' / 'vision'))
from vision.core.aruco import ArucoDetector, annotate  # noqa: E402


def main() -> int:
    parser = argparse.ArgumentParser(description='Live ArUco webcam check')
    parser.add_argument('--camera-index', type=int, default=0)
    parser.add_argument('--dictionary', default='DICT_6X6_250')
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--height', type=int, default=720)
    parser.add_argument('--evidence-dir', type=Path,
                        help='Save the first frame for each detected ID here')
    args = parser.parse_args()

    detector = ArucoDetector(args.dictionary)
    camera = cv2.VideoCapture(args.camera_index, cv2.CAP_V4L2)
    if not camera.isOpened():
        print(f'Cannot open /dev/video{args.camera_index}', file=sys.stderr)
        return 1
    camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    camera.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)
    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)
    camera.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    last_ids: tuple[int, ...] = ()
    saved_ids: set[int] = set()
    failures = 0
    print(f'Camera /dev/video{args.camera_index}: '
          f'{int(camera.get(cv2.CAP_PROP_FRAME_WIDTH))}x'
          f'{int(camera.get(cv2.CAP_PROP_FRAME_HEIGHT))}; '
          f'dictionary={args.dictionary}; press q to stop', flush=True)
    try:
        while True:
            ok, frame = camera.read()
            if not ok:
                failures += 1
                if failures >= 10:
                    print('Camera stopped returning frames', file=sys.stderr)
                    return 1
                continue
            failures = 0
            markers = detector.detect(frame)
            ids = tuple(marker.marker_id for marker in markers)
            if ids != last_ids:
                print('ArUco IDs: ' + (', '.join(map(str, ids)) if ids else 'none'),
                      flush=True)
                last_ids = ids
            if args.evidence_dir:
                for marker_id in ids:
                    if marker_id not in saved_ids:
                        args.evidence_dir.mkdir(parents=True, exist_ok=True)
                        cv2.imwrite(str(args.evidence_dir / f'aruco-{marker_id}.jpg'),
                                    annotate(frame, markers))
                        saved_ids.add(marker_id)
            preview = annotate(frame, markers)
            cv2.putText(preview, 'ArUco IDs: ' + (', '.join(map(str, ids)) if ids else 'none'),
                        (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
            cv2.imshow('IJKbot ArUco webcam - q to quit', preview)
            if cv2.waitKey(1) & 0xFF == ord('q'):
                return 0
    except KeyboardInterrupt:
        return 0
    finally:
        camera.release()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    raise SystemExit(main())
