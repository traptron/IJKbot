"""Draw live YOLO and QR results on the same compressed navigation frame."""

import json
import os
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String

from .core.victim_yolo import YoloDetection, YoloDetector, canonical_label, encode_observation_jpeg
from .qr_decoder import QrDetection, annotate_qr_image, decode_image


def annotate_frame(image: np.ndarray, detections: list[YoloDetection], qr: QrDetection | None) -> np.ndarray:
    preview = image.copy()
    height, width = preview.shape[:2]
    for detection in detections:
        x1, y1, x2, y2 = (round(value) for value in detection.bbox_xyxy)
        color = (255, 180, 35)
        cv2.rectangle(preview, (max(0, x1), max(0, y1)),
                      (min(width-1, x2), min(height-1, y2)), color, 2)
        cv2.putText(preview, f'{detection.label} {detection.confidence:.0%}', (max(0, x1), max(16, y1-5)),
                    cv2.FONT_HERSHEY_SIMPLEX, .48, color, 2, cv2.LINE_AA)
    if qr is not None and qr.corners:
        preview = annotate_qr_image(preview, qr.corners)
        x, y = min(qr.corners, key=lambda point: point[1])
        text = ''.join(char if char.isascii() and char.isprintable() else '?' for char in qr.text[:48])
        cv2.putText(preview, f'QR: {text}', (min(max(0, x), width-90), max(16, y-5)),
                    cv2.FONT_HERSHEY_SIMPLEX, .48, (0, 255, 0), 2, cv2.LINE_AA)
    return preview


def model_path() -> Path:
    cache = Path(os.environ.get('XDG_CACHE_HOME', Path.home() / '.cache'))
    default = cache / 'ijkbot/navigation-yolo/victim_yolo11n.onnx'
    return Path(os.environ.get('IJKBOT_NAV_YOLO_MODEL', str(default))).expanduser()


class NavigationCamera(Node):
    def __init__(self):
        super().__init__('navigation_camera')
        cv2.setNumThreads(2)
        path = Path(self.declare_parameter('model_path', str(model_path())).value).expanduser()
        model_input_size = int(self.declare_parameter('model_input_size', 640).value)
        input_size = int(self.declare_parameter('input_size', 640).value)
        effective_input_size = model_input_size if model_input_size != 640 else input_size
        objects_path_value = str(self.declare_parameter('objects_model_path', '').value)
        objects_input_size = int(self.declare_parameter('objects_input_size', 960).value)
        object_labels = ['bus_stop', 'fuel_tanker', 'building_debris',
                         'traffic_jam', 'trash_bin', 'fallen_tree']
        self.detector = None
        if path.is_file():
            backend = 'opencv' if path.suffix.lower() == '.onnx' else 'auto'
            try:
                self.detector = YoloDetector(path, backend=backend, conf_threshold=.40,
                                             input_size=effective_input_size)
                self.get_logger().info(f'Модель YOLO для превью: {path}')
            except ValueError as error:
                self.get_logger().warning(f'YOLO недоступен, QR остаётся активным: {error}')
        else:
            self.get_logger().warning(f'Модель YOLO отсутствует: {path}. Доступно превью с QR.')
        self.objects_detector = None
        self.objects_model_path = objects_path_value
        self.names = ['victim']
        if objects_path_value:
            objects_path = Path(objects_path_value).expanduser()
            self.names.extend(canonical_label(label) for label in object_labels)
            if objects_path.is_file():
                backend = 'opencv' if objects_path.suffix.lower() == '.onnx' else 'auto'
                try:
                    self.objects_detector = YoloDetector(
                        objects_path, backend=backend, conf_threshold=.40,
                        input_size=objects_input_size, class_names=object_labels,
                        require_victim=False)
                    self.get_logger().info(f'Модель объектов для превью: {objects_path}')
                except ValueError as error:
                    self.get_logger().warning(f'YOLO объектов недоступен: {error}')
            else:
                self.get_logger().warning(f'Модель объектов отсутствует: {objects_path}')
        self.latest: CompressedImage | None = None
        self.model_path = str(path)
        self.status = self.create_publisher(String, '/navigation/camera/yolo_status', 10)
        self.output = self.create_publisher(
            CompressedImage, '/navigation/camera/image/compressed', qos_profile_sensor_data)
        self.create_subscription(CompressedImage, '/camera/preview/image_raw/compressed',
                                 self.receive, qos_profile_sensor_data)
        self.create_timer(.2, self.publish_preview)

    def receive(self, msg: CompressedImage) -> None:
        self.latest = msg

    def publish_preview(self) -> None:
        message, self.latest = self.latest, None
        if message is None or not message.data or not self.output.get_subscription_count():
            return
        try:
            image = cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                return
            detections = []
            started = perf_counter()
            error_text = None
            if self.detector is not None:
                try:
                    detections = self.detector.detect(image)
                except (cv2.error, ImportError, OSError, RuntimeError, ValueError) as error:
                    self.get_logger().warning(f'YOLO недоступен, QR остаётся активным: {error}')
                    self.detector = None
                    error_text = str(error)
            if self.objects_detector is not None:
                try:
                    detections.extend(YoloDetection(d.class_id + 1, d.label, d.confidence, d.bbox_xyxy)
                                      for d in self.objects_detector.detect(image))
                except (cv2.error, ImportError, OSError, RuntimeError, ValueError) as error:
                    self.get_logger().warning(f'YOLO объектов недоступен: {error}')
                    self.objects_detector = None
                    error_text = str(error)
            inference_ms = round((perf_counter() - started) * 1000)
            qr = decode_image(image, render_jpeg=False, upscale=False)
            decorated = annotate_frame(image, detections, qr)
            jpeg = encode_observation_jpeg(decorated, max_height=480, quality=75)
            self.output.publish(CompressedImage(header=message.header, format='bgr8; jpeg compressed bgr8', data=jpeg))
            height, width = image.shape[:2]
            self.status.publish(String(data=json.dumps({
                'ready': self.detector is not None and (not self.objects_model_path or self.objects_detector is not None),
                'model_path': self.model_path,
                'objects_model_path': self.objects_model_path,
                'names': self.names,
                'error': error_text,
                'inference_ms': inference_ms,
                'qr': {'text': qr.text, 'corners': qr.corners} if qr is not None else None,
                'detections': [{
                    'class_id': detection.class_id,
                    'label': detection.label,
                    'confidence': round(detection.confidence, 4),
                    'box': [max(0., min(1., coordinate)) for coordinate in (
                        detection.bbox_xyxy[0] / width, detection.bbox_xyxy[1] / height,
                        detection.bbox_xyxy[2] / width, detection.bbox_xyxy[3] / height,
                    )],
                } for detection in detections],
            })))
        except (cv2.error, RuntimeError, ValueError) as error:
            self.get_logger().warning(str(error), throttle_duration_sec=5.)


def main():
    rclpy.init()
    node = NavigationCamera()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
