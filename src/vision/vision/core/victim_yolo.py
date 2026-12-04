"""YOLO RGB inference core, JPEG evidence encoding, and /vision/observations builder."""

from __future__ import annotations

import base64
from collections.abc import Mapping
from dataclasses import dataclass, field
from io import BytesIO
import logging
from math import isfinite
from pathlib import Path
from typing import Any, Callable, Sequence

_LOGGER = logging.getLogger(__name__)

import numpy as np

from .depth_3d import (
    CameraIntrinsics,
    DepthPointResult,
    Extrinsics,
    Victim3DFilter,
    estimate_bbox_3d,
)

VICTIM_CLASS_ID = 0
CLASS_NAMES = {VICTIM_CLASS_ID: 'victim'}
MOVABLE_LABELS = frozenset({
    'car_jam', 'debris_pvc', 'tanker_truck', 'fallen_tree',
    'trash_bin', 'bus_stop', 'qr_stand',
})
ICE_LABELS = frozenset({
    'wolf', 'reindeer', 'valve_A', 'valve_BE', 'valve_VE',
    'gauge', 'gauge_needle',
    'gauge_red', 'gauge_middle', 'gauge_green',
})
SUPPORTED_LABELS = frozenset({'victim'}) | MOVABLE_LABELS | ICE_LABELS
LABEL_ALIASES = {
    'traffic_jam': 'car_jam', 'debris': 'debris_pvc',
    'building_debris': 'debris_pvc', 'fuel_truck': 'tanker_truck',
    'fuel_tanker': 'tanker_truck',
}


def canonical_label(label: str) -> str:
    return LABEL_ALIASES.get(label, label)
MAX_OBSERVATION_JPEG_BYTES = 2_000_000
MIN_OBSERVATION_CONFIDENCE = 0.6
DEFAULT_SNAPSHOT_MAX_WIDTH = 640


@dataclass(frozen=True)
class YoloDetection:
    """Single 2D YOLO detection in source color image pixel coordinates."""

    class_id: int
    label: str
    confidence: float
    bbox_xyxy: tuple[float, float, float, float]


@dataclass(frozen=True)
class FrameProcessResult:
    """Output of a single RGB-D detection and map-frame 3D confirmation step."""

    stamp_sec: float
    all_detections: tuple[YoloDetection, ...] = ()
    victim_detections: tuple[YoloDetection, ...] = ()
    best_victim: YoloDetection | None = None
    point_optical: DepthPointResult | None = None
    point_map: tuple[float, float, float] | None = None
    confirmed_map_xyz: tuple[float, float, float] | None = None
    confirmed_objects: tuple['ConfirmedDetection', ...] = ()


@dataclass(frozen=True)
class ConfirmedDetection:
    """Temporally confirmed YOLO class at a map-frame 3D position."""

    detection: YoloDetection
    position_map: tuple[float, float, float]


@dataclass(frozen=True)
class ObservationOutputs:
    """Prepared /vision/observations JSON and /vision/victim/image/compressed JPEG."""

    jpeg_bytes: bytes
    observation_payload: dict[str, Any] | None
    observation_json: str | None


def image_to_bgr(data: Any, width: int, height: int, step: int, encoding: str) -> np.ndarray:
    """Convert raw ROS Image buffer (rgb8/bgr8/mono8) into contiguous BGR uint8 array."""
    if encoding not in ('rgb8', 'bgr8', 'mono8'):
        raise ValueError(f'Unsupported image encoding: {encoding}')
    channels = 1 if encoding == 'mono8' else 3
    row_bytes = width * channels
    if width <= 0 or height <= 0 or step < row_bytes:
        raise ValueError('Invalid image dimensions or stride')
    buf = np.frombuffer(data, dtype=np.uint8)
    if buf.size != height * step:
        raise ValueError('Image buffer size does not match height * step')
    rows = buf.reshape(height, step)[:, :row_bytes]
    if encoding == 'mono8':
        gray = rows.reshape(height, width)
        return np.repeat(gray[..., None], 3, axis=2)
    pixels = rows.reshape(height, width, 3)
    if encoding == 'rgb8':
        return np.ascontiguousarray(pixels[..., ::-1])
    return np.ascontiguousarray(pixels)


def depth_to_array(
    data: Any,
    width: int,
    height: int,
    step: int,
    encoding: str,
    is_bigendian: int = 0,
) -> np.ndarray:
    """Convert raw ROS depth Image buffer (16UC1/32FC1) to a 2D numpy array."""
    if encoding not in ('16UC1', '32FC1'):
        raise ValueError(f'Unsupported depth encoding: {encoding}')
    dtype = np.dtype(('>' if is_bigendian else '<') + ('u2' if encoding == '16UC1' else 'f4'))
    row_bytes = width * dtype.itemsize
    if width <= 0 or height <= 0 or step < row_bytes:
        raise ValueError('Invalid depth dimensions or stride')
    buf = np.frombuffer(data, dtype=np.uint8)
    if buf.size != height * step:
        raise ValueError('Depth buffer size does not match height * step')
    return np.ndarray((height, width), dtype=dtype, buffer=buf, strides=(step, dtype.itemsize))


def transform_point(
    point_xyz: Sequence[float],
    translation_xyz: Sequence[float],
    rotation_xyzw: Sequence[float],
) -> tuple[float, float, float]:
    """Apply rigid transform (translation + XYZW quaternion) to a 3D point."""
    if len(point_xyz) != 3 or len(translation_xyz) != 3 or len(rotation_xyzw) != 4:
        raise ValueError('Expected 3D point, 3D translation, and 4D xyzw quaternion')
    p = np.asarray(point_xyz, dtype=np.float64)
    t = np.asarray(translation_xyz, dtype=np.float64)
    qx, qy, qz, qw = (float(v) for v in rotation_xyzw)
    norm = float(np.sqrt(qx * qx + qy * qy + qz * qz + qw * qw))
    if not (isfinite(norm) and norm > 1e-9):
        raise ValueError('Invalid quaternion norm')
    qx, qy, qz, qw = qx / norm, qy / norm, qz / norm, qw / norm
    rot = np.array(
        [
            [1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qz * qw), 2.0 * (qx * qz + qy * qw)],
            [2.0 * (qx * qy + qz * qw), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qx * qw)],
            [2.0 * (qx * qz - qy * qw), 2.0 * (qy * qz + qx * qw), 1.0 - 2.0 * (qx * qx + qy * qy)],
        ],
        dtype=np.float64,
    )
    out = rot @ p + t
    if not np.all(np.isfinite(out)):
        raise ValueError('Transformed point is non-finite')
    return (float(out[0]), float(out[1]), float(out[2]))


def encode_observation_jpeg(
    bgr_image: np.ndarray,
    *,
    snapshot_max_width: int = DEFAULT_SNAPSHOT_MAX_WIDTH,
    max_height: int | None = None,
    quality: int = 80,
    max_bytes: int = MAX_OBSERVATION_JPEG_BYTES,
) -> bytes:
    """Proportionally downscale if wider than snapshot_max_width and encode as bounded JPEG."""
    if bgr_image.ndim != 3 or bgr_image.shape[2] != 3:
        raise ValueError(f'Expected (H, W, 3) BGR image, got {bgr_image.shape}')
    if snapshot_max_width <= 0 or (max_height is not None and max_height <= 0):
        raise ValueError('Invalid JPEG resize bounds')
    if not 1 <= quality <= 100 or max_bytes <= 0:
        raise ValueError('Invalid JPEG encoding parameters')

    h, w = bgr_image.shape[:2]
    scale = min(1.0, snapshot_max_width / float(w))
    if max_height is not None:
        scale = min(scale, max_height / float(h))
    target_w = max(1, int(round(w * scale)))
    target_h = max(1, int(round(h * scale)))

    quality_ladder = [int(quality)]
    for fallback_q in (60, 40, 25):
        if fallback_q < quality_ladder[-1]:
            quality_ladder.append(fallback_q)

    try:
        import cv2  # Lazy optional import

        img = (
            cv2.resize(bgr_image, (target_w, target_h), interpolation=cv2.INTER_AREA)
            if (target_w, target_h) != (w, h)
            else bgr_image
        )
        for q in quality_ladder:
            ok, encoded = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), q])
            if ok:
                data = encoded.tobytes()
                if len(data) <= max_bytes:
                    return data
    except ImportError:
        from PIL import Image as PilImage

        rgb = np.ascontiguousarray(bgr_image[..., ::-1])
        pil = PilImage.fromarray(rgb)
        if (target_w, target_h) != (w, h):
            pil = pil.resize((target_w, target_h), PilImage.Resampling.BILINEAR)
        for q in quality_ladder:
            with BytesIO() as out:
                pil.save(out, format='JPEG', quality=q)
                data = out.getvalue()
                if len(data) <= max_bytes:
                    return data

    raise ValueError(f'Unable to encode JPEG within {max_bytes} bytes')


def build_observation_payload(
    *,
    attempt_id: str,
    label: str,
    stamp: float,
    position_map: Sequence[float],
    confidence: float,
    jpeg_bytes: bytes,
    frame_id: str = 'map',
) -> dict[str, Any]:
    """Build and validate a JSON-serializable /vision/observations dictionary."""
    if not isinstance(attempt_id, str) or not attempt_id.strip():
        raise ValueError('attempt_id must be a non-empty string')
    if frame_id != 'map':
        raise ValueError(f"Observation frame_id must be 'map', got {frame_id!r}")
    if not label:
        raise ValueError('label must be non-empty')
    if not (isfinite(stamp) and stamp >= 0.0):
        raise ValueError('stamp must be a finite non-negative ROS timestamp')
    if len(position_map) != 3 or not all(isfinite(float(v)) for v in position_map):
        raise ValueError('position_map must contain 3 finite coordinates')
    conf = float(confidence)
    if not (MIN_OBSERVATION_CONFIDENCE <= conf <= 1.0):
        raise ValueError(
            f'confidence must be in [{MIN_OBSERVATION_CONFIDENCE}, 1.0], got {conf}'
        )
    if not jpeg_bytes.startswith(b'\xff\xd8') or len(jpeg_bytes) > MAX_OBSERVATION_JPEG_BYTES:
        raise ValueError('Invalid or oversized JPEG snapshot')

    return {
        'attempt_id': attempt_id.strip(),
        'label': label,
        'stamp': float(stamp),
        'frame_id': 'map',
        'position': [float(position_map[0]), float(position_map[1]), float(position_map[2])],
        'image_jpeg_b64': base64.b64encode(jpeg_bytes).decode('ascii'),
        'confidence': conf,
    }


def _nms_xyxy(boxes: np.ndarray, scores: np.ndarray, iou_threshold: float) -> list[int]:
    """Pure-NumPy greedy NMS on [x1, y1, x2, y2] boxes."""
    if len(boxes) == 0:
        return []
    x1, y1, x2, y2 = boxes[:, 0], boxes[:, 1], boxes[:, 2], boxes[:, 3]
    areas = np.maximum(0.0, x2 - x1) * np.maximum(0.0, y2 - y1)
    order = scores.argsort()[::-1]
    keep: list[int] = []
    while order.size > 0:
        i = int(order[0])
        keep.append(i)
        if order.size == 1:
            break
        rest = order[1:]
        xx1 = np.maximum(x1[i], x1[rest])
        yy1 = np.maximum(y1[i], y1[rest])
        xx2 = np.minimum(x2[i], x2[rest])
        yy2 = np.minimum(y2[i], y2[rest])
        inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
        union = areas[i] + areas[rest] - inter
        iou = np.where(union > 0.0, inter / union, 0.0)
        order = rest[iou <= iou_threshold]
    return keep


def _letterbox_rgb(
    bgr_image: np.ndarray,
    input_size: int,
) -> tuple[np.ndarray, float, tuple[float, float]]:
    """Resize with aspect ratio + 114 padding, returning NCHW float32 RGB in [0, 1]."""
    import cv2

    h, w = bgr_image.shape[:2]
    scale = min(input_size / float(w), input_size / float(h))
    new_w, new_h = int(round(w * scale)), int(round(h * scale))
    pad_w = (input_size - new_w) / 2.0
    pad_h = (input_size - new_h) / 2.0
    resized = cv2.resize(bgr_image, (new_w, new_h), interpolation=cv2.INTER_LINEAR) if (new_w, new_h) != (w, h) else bgr_image
    top, bottom = int(round(pad_h - 0.1)), int(round(pad_h + 0.1))
    left, right = int(round(pad_w - 0.1)), int(round(pad_w + 0.1))
    padded = cv2.copyMakeBorder(
        resized, top, bottom, left, right, cv2.BORDER_CONSTANT, value=(114, 114, 114)
    )
    rgb = cv2.cvtColor(padded, cv2.COLOR_BGR2RGB)
    tensor = np.ascontiguousarray(rgb.transpose(2, 0, 1), dtype=np.float32) / 255.0
    return tensor[None, ...], scale, (float(left), float(top))


def _decode_yolo_output(
    output: np.ndarray,
    *,
    scale: float,
    pad_wh: tuple[float, float],
    img_wh: tuple[int, int],
    conf_threshold: float,
    iou_threshold: float,
    class_names: dict[int, str],
) -> list[YoloDetection]:
    """Decode YOLO11 raw class scores or scored boxes with built-in NMS."""
    arr = np.asarray(output, dtype=np.float32)
    if arr.ndim == 3 and arr.shape[0] == 1:
        arr = arr[0]
    if arr.ndim != 2:
        return []

    # Raw YOLO11 exports normally use channels-first [4 + classes, anchors].
    expected_channels = 4 + len(class_names)
    transposed_raw = (arr.shape[0] == expected_channels
                      and (expected_channels != 6 or arr.shape[1] > 6))
    if transposed_raw:
        arr = arr.T
    if arr.shape[1] != expected_channels and arr.shape[1] != 6:
        return []
    raw_head = arr.shape[1] != 6 or (transposed_raw and len(class_names) == 2)
    if raw_head:
        class_ids = np.argmax(arr[:, 4:], axis=1)
        scores = arr[np.arange(len(arr)), 4 + class_ids]
    else:
        scores = arr[:, 4]
        class_ids = arr[:, 5].astype(np.int32)
    mask = ((scores >= conf_threshold) & (scores <= 1.0)
            & np.isfinite(arr[:, :4]).all(axis=1)
            & np.isin(class_ids, list(class_names)))
    boxes, scores, class_ids = arr[mask, :4], scores[mask], class_ids[mask]
    if raw_head:
        half_size = boxes[:, 2:] / 2.0
        boxes = np.column_stack((boxes[:, :2] - half_size, boxes[:, :2] + half_size))

    # Convert input coordinates back into the source image before suppression.
    pad = np.asarray(pad_wh * 2, dtype=np.float32)
    boxes = np.clip((boxes - pad) / scale, 0.0, np.asarray(img_wh * 2, dtype=np.float32))
    valid = (boxes[:, 2:] > boxes[:, :2]).all(axis=1)
    boxes, scores, class_ids = boxes[valid], scores[valid], class_ids[valid]
    if raw_head:
        keep = []
        for class_id in np.unique(class_ids):
            indices = np.flatnonzero(class_ids == class_id)
            keep.extend(int(indices[i]) for i in _nms_xyxy(boxes[indices], scores[indices], iou_threshold))
    else:
        keep = range(len(boxes))

    detections = []
    for idx in keep:
        x1, y1, x2, y2 = (float(v) for v in boxes[idx])
        class_id = int(class_ids[idx])
        detections.append(YoloDetection(class_id, class_names[class_id], float(scores[idx]), (x1, y1, x2, y2)))
    return detections


def classify_gauge_needle(
    bgr_image: np.ndarray,
    gauge_xyxy: tuple[float, float, float, float],
    needle_xyxy: tuple[float, float, float, float] | None,
) -> str | None:
    """Resolve manometer sector from dial color arcs and detected black needle geometry."""
    if needle_xyxy is None or bgr_image.ndim != 3 or bgr_image.shape[2] != 3:
        return None
    img_h, img_w = bgr_image.shape[:2]
    gx1 = max(0, int(round(gauge_xyxy[0])))
    gy1 = max(0, int(round(gauge_xyxy[1])))
    gx2 = min(img_w, int(round(gauge_xyxy[2])))
    gy2 = min(img_h, int(round(gauge_xyxy[3])))
    cw = gx2 - gx1
    ch = gy2 - gy1
    if cw < 8 or ch < 8:
        return None

    import cv2

    lx1 = max(0, int(np.floor(needle_xyxy[0] - gx1)))
    ly1 = max(0, int(np.floor(needle_xyxy[1] - gy1)))
    lx2 = min(cw, int(np.ceil(needle_xyxy[2] - gx1)))
    ly2 = min(ch, int(np.ceil(needle_xyxy[3] - gy1)))
    if lx2 - lx1 < 2 or ly2 - ly1 < 2:
        return None

    crop = bgr_image[gy1:gy2, gx1:gx2]
    hsv = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]

    yy, xx = np.ogrid[:ch, :cw]
    cx0, cy0 = cw / 2.0, ch / 2.0
    rad0 = min(cw, ch) * 0.42
    circle = ((xx - cx0) ** 2 + (yy - cy0) ** 2) <= (rad0 ** 2)

    green_all = circle & (h >= 42) & (h <= 96) & (s > 55) & (v > 35)
    red_all = circle & ((h < 14) | (h > 164)) & (s > 55) & (v > 35)
    colored = green_all | red_all
    if int(colored.sum()) < 5:
        return None

    arc = colored.astype(np.uint8) * 255
    k = max(5, int(rad0 * 0.35) | 1)
    arc = cv2.morphologyEx(arc, cv2.MORPH_CLOSE, np.ones((k, k), np.uint8))
    ys_arc, xs_arc = np.where(arc > 0)
    if len(xs_arc) < 3:
        return None
    (ox, oy), _ = cv2.minEnclosingCircle(np.column_stack((xs_arc, ys_arc)).astype(np.float32))

    needle_roi = np.zeros((ch, cw), dtype=bool)
    needle_roi[ly1:ly2, lx1:lx2] = True
    sub_mask = needle_roi & circle
    if int(sub_mask.sum()) < 4:
        return None

    sub_s = s[sub_mask].astype(np.float32)
    sub_v = v[sub_mask].astype(np.float32)
    # Score dark pointer ink using V + 0.65*S because deep green can have lower V than red.
    score = sub_v + 0.65 * sub_s
    thr = float(np.percentile(score, 12)) + 4.0
    sub_y, sub_x = np.where(sub_mask)
    dark = score <= thr
    pts = np.column_stack((sub_x[dark], sub_y[dark])).astype(np.float32)
    if len(pts) == 0:
        return None

    dists = np.hypot(pts[:, 0] - ox, pts[:, 1] - oy)
    tip_pts = pts[dists >= float(np.percentile(dists, 70))]
    if len(tip_pts) == 0:
        return None
    tx = float(tip_pts[:, 0].mean())
    ty = float(tip_pts[:, 1].mean())

    tip_rad = max(4.0, rad0 * 0.24)
    tip_disk = (((xx - tx) ** 2 + (yy - ty) ** 2) <= (tip_rad ** 2)) & circle
    g_cnt = int((tip_disk & green_all).sum())
    r_cnt = int((tip_disk & red_all).sum())
    if g_cnt + r_cnt < 5:
        return None

    bal = (r_cnt - g_cnt) / float(g_cnt + r_cnt)
    if bal < -0.25:
        return 'gauge_green'
    if bal > 0.28:
        return 'gauge_red'
    return 'gauge_middle'


def _needle_match_rank(
    gauge_xyxy: tuple[float, float, float, float],
    needle_xyxy: tuple[float, float, float, float],
    needle_conf: float,
) -> tuple[int, float, float, float] | None:
    """Score candidate (gauge, gauge_needle) containment; higher tuple is a better match."""
    gx1, gy1, gx2, gy2 = gauge_xyxy
    nx1, ny1, nx2, ny2 = needle_xyxy
    gw = max(1.0, gx2 - gx1)
    gh = max(1.0, gy2 - gy1)
    ncx = 0.5 * (nx1 + nx2)
    ncy = 0.5 * (ny1 + ny2)
    pad_x = gw * 0.10
    pad_y = gh * 0.10
    if not (gx1 - pad_x <= ncx <= gx2 + pad_x and gy1 - pad_y <= ncy <= gy2 + pad_y):
        return None
    ix1, iy1 = max(gx1, nx1), max(gy1, ny1)
    ix2, iy2 = min(gx2, nx2), min(gy2, ny2)
    inter = max(0.0, ix2 - ix1) * max(0.0, iy2 - iy1)
    n_area = max(1.0, (nx2 - nx1) * (ny2 - ny1))
    if inter <= 0.0:
        return None
    strict_inside = int(gx1 <= ncx <= gx2 and gy1 <= ncy <= gy2)
    gcx = 0.5 * (gx1 + gx2)
    gcy = 0.5 * (gy1 + gy2)
    norm_dist = ((ncx - gcx) ** 2 + (ncy - gcy) ** 2) / max(1.0, gw * gw + gh * gh)
    return (strict_inside, inter / n_area, needle_conf, -norm_dist)


def _box_iou(
    a: tuple[float, float, float, float],
    b: tuple[float, float, float, float],
) -> float:
    """Compute IoU between two (x1, y1, x2, y2) boxes."""
    inter = max(0.0, min(a[2], b[2]) - max(a[0], b[0])) * max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    if inter <= 0.0:
        return 0.0
    area_a = max(0.0, (a[2] - a[0]) * (a[3] - a[1]))
    area_b = max(0.0, (b[2] - b[0]) * (b[3] - b[1]))
    union = area_a + area_b - inter
    return inter / union if union > 0.0 else 0.0


def resolve_gauge_detections(
    bgr_image: np.ndarray,
    detections: Sequence[YoloDetection],
    *,
    drop_needles: bool = True,
) -> list[YoloDetection]:
    """Pair detected gauges with needles to label sectors (`gauge_green`/`gauge_middle`/`gauge_red`)."""
    if not any(d.label in ('gauge', 'gauge_needle') for d in detections):
        return list(detections)

    needle_indices = [idx for idx, det in enumerate(detections) if det.label == 'gauge_needle']
    gauge_indices = [idx for idx, det in enumerate(detections) if det.label == 'gauge']
    matched_needle_for_gauge: dict[int, int] = {}

    if gauge_indices and needle_indices:
        candidates: list[tuple[tuple[int, float, float, float], int, int]] = []
        for g_idx in gauge_indices:
            for n_idx in needle_indices:
                rank = _needle_match_rank(
                    detections[g_idx].bbox_xyxy,
                    detections[n_idx].bbox_xyxy,
                    detections[n_idx].confidence,
                )
                if rank is not None:
                    candidates.append((rank, g_idx, n_idx))
        candidates.sort(key=lambda item: item[0], reverse=True)
        used_gauges: set[int] = set()
        used_needles: set[int] = set()
        for _, g_idx, n_idx in candidates:
            if g_idx in used_gauges or n_idx in used_needles:
                continue
            used_gauges.add(g_idx)
            used_needles.add(n_idx)
            matched_needle_for_gauge[g_idx] = n_idx

    resolved_sectors: dict[int, str] = {}
    resolved_boxes: list[tuple[int, tuple[float, float, float, float]]] = []
    for g_idx, n_idx in matched_needle_for_gauge.items():
        sector = classify_gauge_needle(bgr_image, detections[g_idx].bbox_xyxy, detections[n_idx].bbox_xyxy)
        if sector is not None:
            resolved_sectors[g_idx] = sector
            resolved_boxes.append((g_idx, detections[g_idx].bbox_xyxy))

    resolved: list[YoloDetection] = []
    for idx, det in enumerate(detections):
        if det.label == 'gauge_needle' and drop_needles:
            continue
        if det.label == 'gauge':
            sector = resolved_sectors.get(idx)
            if sector is None:
                # Suppress duplicate shifted gauge proposals on an already-resolved dial.
                if any(
                    _box_iou(det.bbox_xyxy, r_box) >= 0.30
                    and detections[r_idx].confidence >= det.confidence
                    for r_idx, r_box in resolved_boxes
                ):
                    continue
            else:
                det = YoloDetection(det.class_id, sector, det.confidence, det.bbox_xyxy)
        resolved.append(det)
    return resolved


class YoloDetector:
    """Lazy YOLO detector for TensorRT, ONNX Runtime, OpenCV DNN, or Ultralytics."""

    def __init__(
        self,
        model_path: str | Path = '',
        *,
        backend: str = 'auto',
        conf_threshold: float = MIN_OBSERVATION_CONFIDENCE,
        iou_threshold: float = 0.45,
        input_size: int = 640,
        class_names: Mapping[int, str] | Sequence[str] | None = None,
        require_victim: bool = True,
        detector_fn: Callable[[np.ndarray, float], Sequence[YoloDetection]] | None = None,
    ) -> None:
        if not 0.0 < conf_threshold <= 1.0:
            raise ValueError('conf_threshold must be in (0, 1]')
        if not 0.0 < iou_threshold <= 1.0:
            raise ValueError('iou_threshold must be in (0, 1]')
        if input_size < 32:
            raise ValueError('input_size must be >= 32')

        self.model_path = Path(model_path) if model_path else None
        self.conf_threshold = float(conf_threshold)
        self.iou_threshold = float(iou_threshold)
        self.input_size = int(input_size)
        if class_names is None:
            names = {}
        elif isinstance(class_names, Mapping):
            names = dict(class_names)
        elif isinstance(class_names, Sequence) and not isinstance(class_names, (str, bytes)):
            names = dict(enumerate(class_names))
        else:
            raise ValueError('class_names must be a mapping or sequence of labels')
        if names:
            if (set(names) != set(range(len(names))) or (require_victim and names.get(0) != 'victim')
                    or len({canonical_label(v) for v in names.values()}) != len(names)
                    or not {canonical_label(v) for v in names.values()}.issubset(SUPPORTED_LABELS)):
                raise ValueError('class_names must start with victim and contain unique supported labels')
        self.class_names = {k: canonical_label(v) for k, v in names.items()} if names else dict(CLASS_NAMES)
        self._detector_fn = detector_fn
        self.backend = self._resolve_backend(backend, self.model_path, detector_fn)
        self._runtime: Any = None

    @staticmethod
    def _resolve_backend(
        backend: str,
        model_path: Path | None,
        detector_fn: Callable[..., Any] | None,
    ) -> str:
        if detector_fn is not None or backend == 'mock':
            return 'mock'
        mode = backend.strip().lower()
        if mode == 'auto':
            if model_path is None:
                raise ValueError("model_path is required when backend is 'auto'")
            suffix = model_path.suffix.lower()
            mapping = {'.engine': 'tensorrt', '.onnx': 'onnx', '.pt': 'ultralytics'}
            if suffix not in mapping:
                raise ValueError(f'Cannot infer YOLO backend from model extension: {suffix!r}')
            return mapping[suffix]
        if mode not in ('tensorrt', 'onnx', 'opencv', 'ultralytics'):
            raise ValueError(f'Unsupported YOLO backend: {backend!r}')
        return mode

    def _ensure_loaded(self) -> None:
        if self.backend == 'mock' or self._runtime is not None:
            return
        if self.model_path is None or not self.model_path.is_file():
            raise FileNotFoundError(f'YOLO model file not found: {self.model_path}')

        if self.backend == 'ultralytics':
            try:
                from ultralytics import YOLO
            except ImportError as exc:
                raise RuntimeError('ultralytics package is required for .pt inference') from exc
            self._runtime = YOLO(str(self.model_path))
            return

        if self.backend == 'onnx':
            try:
                import onnxruntime as ort
            except ImportError as exc:
                raise RuntimeError('onnxruntime package is required for .onnx inference') from exc
            providers = [p for p in ('CUDAExecutionProvider', 'CPUExecutionProvider') if p in ort.get_available_providers()]
            session = ort.InferenceSession(str(self.model_path), providers=providers or None)
            self._runtime = (session, session.get_inputs()[0].name)
            return

        if self.backend == 'opencv':
            import cv2

            self._runtime = cv2.dnn.readNetFromONNX(str(self.model_path))
            return

        if self.backend == 'tensorrt':
            self._runtime = self._load_tensorrt(self.model_path)

    @staticmethod
    def _load_tensorrt(engine_path: Path) -> Any:
        try:
            import tensorrt as trt
        except ImportError as exc:
            raise RuntimeError('tensorrt package is required for .engine inference') from exc
        try:
            import pycuda.driver as cuda  # noqa: F401
            import pycuda.autoinit  # noqa: F401
        except ImportError as exc:
            raise RuntimeError('pycuda is required for raw TensorRT .engine execution') from exc

        logger = trt.Logger(trt.Logger.WARNING)
        runtime = trt.Runtime(logger)
        engine = runtime.deserialize_cuda_engine(engine_path.read_bytes())
        if engine is None:
            raise RuntimeError(f'Failed to deserialize TensorRT engine: {engine_path}')
        return (engine, engine.create_execution_context(), cuda)

    def detect(self, bgr_image: np.ndarray) -> list[YoloDetection]:
        """Run inference on a (H, W, 3) BGR uint8 image and resolve gauge sectors."""
        return resolve_gauge_detections(bgr_image, self._detect_raw(bgr_image))

    def _detect_raw(self, bgr_image: np.ndarray) -> list[YoloDetection]:
        """Run raw backend inference on a (H, W, 3) BGR uint8 image."""
        if bgr_image.ndim != 3 or bgr_image.shape[2] != 3:
            raise ValueError(f'Expected (H, W, 3) BGR image, got {bgr_image.shape}')

        if self._detector_fn is not None:
            raw = self._detector_fn(bgr_image, self.conf_threshold)
            return [YoloDetection(d.class_id, self.class_names[d.class_id], d.confidence, d.bbox_xyxy)
                    for d in raw if self.conf_threshold <= d.confidence <= 1.0
                    and self.class_names.get(d.class_id) == canonical_label(d.label)]

        if self.backend == 'mock':
            return []

        self._ensure_loaded()
        if self.backend == 'ultralytics':
            results = self._runtime.predict(
                bgr_image,
                imgsz=self.input_size,
                conf=self.conf_threshold,
                iou=self.iou_threshold,
                verbose=False,
            )
            detections: list[YoloDetection] = []
            for res in results:
                boxes = getattr(res, 'boxes', None)
                if boxes is None:
                    continue
                for box in boxes:
                    cls_id = int(box.cls[0])
                    conf = float(box.conf[0])
                    if cls_id not in self.class_names or not self.conf_threshold <= conf <= 1.0:
                        continue
                    x1, y1, x2, y2 = (float(v) for v in box.xyxy[0].tolist())
                    detections.append(YoloDetection(cls_id, self.class_names[cls_id], conf, (x1, y1, x2, y2)))
            return detections

        h, w = bgr_image.shape[:2]
        tensor, scale, pad_wh = _letterbox_rgb(bgr_image, self.input_size)
        if self.backend in ('onnx', 'opencv'):
            if self.backend == 'opencv':
                self._runtime.setInput(tensor)
                output = self._runtime.forward()
            else:
                session, input_name = self._runtime
                output = session.run(None, {input_name: tensor})[0]
            return _decode_yolo_output(
                output,
                scale=scale,
                pad_wh=pad_wh,
                img_wh=(w, h),
                conf_threshold=self.conf_threshold,
                iou_threshold=self.iou_threshold,
                class_names=self.class_names,
            )

        # TensorRT execution path
        engine, context, cuda = self._runtime
        in_name = engine.get_tensor_name(0)
        out_name = engine.get_tensor_name(1)
        out_shape = tuple(context.get_tensor_shape(out_name))
        out_host = np.empty(out_shape, dtype=np.float32)
        d_in = cuda.mem_alloc(tensor.nbytes)
        d_out = cuda.mem_alloc(out_host.nbytes)
        stream = cuda.Stream()
        cuda.memcpy_htod_async(d_in, tensor, stream)
        context.set_tensor_address(in_name, int(d_in))
        context.set_tensor_address(out_name, int(d_out))
        context.execute_async_v3(stream_handle=stream.handle)
        cuda.memcpy_dtoh_async(out_host, d_out, stream)
        stream.synchronize()
        return _decode_yolo_output(
            out_host,
            scale=scale,
            pad_wh=pad_wh,
            img_wh=(w, h),
            conf_threshold=self.conf_threshold,
            iou_threshold=self.iou_threshold,
            class_names=self.class_names,
        )


@dataclass
class VictimObservationPipeline:
    """Coordinate YOLO detection, unaligned 3D depth lookup, map-frame filtering, and payload creation."""

    detector: YoloDetector
    victim_filter: Victim3DFilter = field(default_factory=Victim3DFilter)
    min_observation_confidence: float = MIN_OBSERVATION_CONFIDENCE
    depth_scale: float = 0.001
    jpeg_quality: int = 80
    snapshot_max_width: int = DEFAULT_SNAPSHOT_MAX_WIDTH
    jpeg_max_height: int | None = None
    point_transformer: Callable[[tuple[float, float, float]], tuple[float, float, float] | None] | None = None
    estimate_kwargs: dict[str, Any] = field(default_factory=dict)
    object_filters: dict[str, Victim3DFilter] = field(default_factory=dict)

    def __post_init__(self) -> None:
        if not MIN_OBSERVATION_CONFIDENCE <= self.min_observation_confidence <= 1.0:
            raise ValueError(
                f'min_observation_confidence must be in [{MIN_OBSERVATION_CONFIDENCE}, 1.0]'
            )
        if not 1 <= self.snapshot_max_width <= DEFAULT_SNAPSHOT_MAX_WIDTH:
            raise ValueError(f'snapshot_max_width must be in [1, {DEFAULT_SNAPSHOT_MAX_WIDTH}]')
        self.object_filters = {
            name: Victim3DFilter(
                confirm_count=self.victim_filter.confirm_count,
                max_spread_m=self.victim_filter.max_spread_m,
                max_age_sec=self.victim_filter.max_age_sec,
            )
            for name in self.detector.class_names.values() if name in MOVABLE_LABELS
        }

    def reset_filters(self) -> None:
        self.victim_filter.reset()
        for temporal_filter in self.object_filters.values():
            temporal_filter.reset()

    def _confirm_objects(
        self,
        detections: Sequence[YoloDetection],
        depth_image: np.ndarray | None,
        color_intrinsics: CameraIntrinsics,
        depth_intrinsics: CameraIntrinsics | None,
        extrinsics: Extrinsics | None,
        monotonic_sec: float,
        transformer: Callable[[tuple[float, float, float]], tuple[float, float, float] | None] | None,
    ) -> tuple[ConfirmedDetection, ...]:
        confirmed: list[ConfirmedDetection] = []
        for label, temporal_filter in self.object_filters.items():
            candidates = [d for d in detections if d.label == label
                          and self.min_observation_confidence <= d.confidence <= 1.0]
            if not candidates or depth_image is None or depth_intrinsics is None or extrinsics is None:
                temporal_filter.observe(None, monotonic_sec)
                continue
            best = max(candidates, key=lambda d: d.confidence)
            point = estimate_bbox_3d(
                best.bbox_xyxy, depth_image, color_intrinsics, depth_intrinsics,
                extrinsics, depth_scale=self.depth_scale, **self.estimate_kwargs,
            )
            if point is None:
                temporal_filter.observe(None, monotonic_sec)
                continue
            if transformer is None:
                continue
            try:
                map_xyz = transformer((point.x, point.y, point.z))
            except Exception as exc:
                _LOGGER.warning('point_transformer failed for %s: %s', label, exc)
                continue
            if map_xyz is None or len(map_xyz) != 3 or not all(isfinite(v) for v in map_xyz):
                continue
            position = temporal_filter.observe(tuple(float(v) for v in map_xyz), monotonic_sec)
            if position is not None:
                confirmed.append(ConfirmedDetection(best, position))
        return tuple(confirmed)

    def process_frame(
        self,
        bgr_image: np.ndarray,
        depth_image: np.ndarray | None,
        color_intrinsics: CameraIntrinsics,
        depth_intrinsics: CameraIntrinsics | None,
        extrinsics: Extrinsics | None,
        *,
        stamp_sec: float,
        monotonic_sec: float,
        point_transformer: Callable[[tuple[float, float, float]], tuple[float, float, float] | None] | None = None,
    ) -> FrameProcessResult:
        """Detect a victim, estimate 3D pose, transform to map, and update Victim3DFilter."""
        detections = self.detector.detect(bgr_image)
        transformer = point_transformer if point_transformer is not None else self.point_transformer
        objects = self._confirm_objects(
            detections, depth_image, color_intrinsics, depth_intrinsics,
            extrinsics, monotonic_sec, transformer,
        )
        victims = tuple(
            d for d in detections
            if d.class_id == VICTIM_CLASS_ID and self.min_observation_confidence <= d.confidence <= 1.0
        )
        if not victims or depth_image is None or depth_intrinsics is None or extrinsics is None:
            self.victim_filter.observe(None, monotonic_sec)
            return FrameProcessResult(
                stamp_sec=stamp_sec,
                all_detections=tuple(detections),
                victim_detections=victims,
                confirmed_objects=objects,
            )

        best = max(victims, key=lambda d: d.confidence)
        point_3d = estimate_bbox_3d(
            best.bbox_xyxy,
            depth_image,
            color_intrinsics,
            depth_intrinsics,
            extrinsics,
            depth_scale=self.depth_scale,
            **self.estimate_kwargs,
        )
        if point_3d is None:
            self.victim_filter.observe(None, monotonic_sec)
            return FrameProcessResult(
                stamp_sec=stamp_sec,
                all_detections=tuple(detections),
                victim_detections=victims,
                best_victim=best,
                confirmed_objects=objects,
            )

        optical_xyz = (point_3d.x, point_3d.y, point_3d.z)
        transformed = None
        if transformer is not None:
            try:
                transformed = transformer(optical_xyz)
            except Exception as exc:
                _LOGGER.warning('point_transformer failed; skipping frame without resetting filter: %s', exc)

        if transformed is None or len(transformed) != 3 or not all(isfinite(v) for v in transformed):
            # Skip this frame without losing recent map-frame samples.
            return FrameProcessResult(
                stamp_sec=stamp_sec,
                all_detections=tuple(detections),
                victim_detections=victims,
                best_victim=best,
                point_optical=point_3d,
                confirmed_objects=objects,
            )
        point_map = (float(transformed[0]), float(transformed[1]), float(transformed[2]))

        confirmed_map = self.victim_filter.observe(point_map, monotonic_sec)
        return FrameProcessResult(
            stamp_sec=stamp_sec,
            all_detections=tuple(detections),
            victim_detections=victims,
            best_victim=best,
            point_optical=point_3d,
            point_map=point_map,
            confirmed_map_xyz=confirmed_map,
            confirmed_objects=objects,
        )

    def build_object_outputs(
        self, bgr_image: np.ndarray, result: FrameProcessResult,
        confirmed: ConfirmedDetection, *, attempt_id: str,
    ) -> ObservationOutputs:
        """Build evidence for one confirmed movable object using the victim contract."""
        import json

        evidence_image = bgr_image.copy()
        try:
            import cv2
            x1, y1, x2, y2 = (int(round(value)) for value in confirmed.detection.bbox_xyxy)
            cv2.rectangle(evidence_image, (x1, y1), (x2, y2), (0, 220, 80), 3)
            cv2.putText(
                evidence_image,
                f'{confirmed.detection.label} {confirmed.detection.confidence:.0%}',
                (max(0, x1), max(22, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX,
                0.8, (0, 220, 80), 2, cv2.LINE_AA,
            )
        except ImportError:
            pass
        jpeg_bytes = encode_observation_jpeg(
            evidence_image, snapshot_max_width=self.snapshot_max_width,
            max_height=self.jpeg_max_height, quality=self.jpeg_quality,
        )
        if not attempt_id or not attempt_id.strip():
            return ObservationOutputs(jpeg_bytes, None, None)
        payload = build_observation_payload(
            attempt_id=attempt_id, label=confirmed.detection.label,
            stamp=result.stamp_sec, position_map=confirmed.position_map,
            confidence=confirmed.detection.confidence, jpeg_bytes=jpeg_bytes,
        )
        return ObservationOutputs(jpeg_bytes, payload, json.dumps(payload, ensure_ascii=False))

    def build_outputs(
        self,
        bgr_image: np.ndarray,
        result: FrameProcessResult,
        *,
        attempt_id: str,
    ) -> ObservationOutputs:
        """Encode downscaled JPEG snapshot and (when attempt_id is non-empty) build /vision/observations JSON."""
        import json

        if result.best_victim is None or result.confirmed_map_xyz is None:
            raise ValueError('Cannot build outputs without confirmed map victim detection')

        jpeg_bytes = encode_observation_jpeg(
            bgr_image,
            snapshot_max_width=self.snapshot_max_width,
            max_height=self.jpeg_max_height,
            quality=self.jpeg_quality,
        )
        if not attempt_id or not attempt_id.strip():
            return ObservationOutputs(
                jpeg_bytes=jpeg_bytes,
                observation_payload=None,
                observation_json=None,
            )

        payload = build_observation_payload(
            attempt_id=attempt_id,
            label='victim',
            stamp=result.stamp_sec,
            position_map=result.confirmed_map_xyz,
            confidence=result.best_victim.confidence,
            jpeg_bytes=jpeg_bytes,
            frame_id='map',
        )
        return ObservationOutputs(
            jpeg_bytes=jpeg_bytes,
            observation_payload=payload,
            observation_json=json.dumps(payload, ensure_ascii=False),
        )
