"""Publish Ice Challenge YOLO, OpenCV gauge and ArUco evidence by station."""

import base64
import json
import time

import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from .core.aruco import ArucoDetector
from .core.victim_yolo import YoloDetector


CLASS_NAMES = ('victim', 'bus_stop', 'fuel_tanker', 'building_debris',
               'traffic_jam', 'trash_bin', 'fallen_tree', 'wolf', 'reindeer',
               'valve_A', 'valve_BE', 'valve_VE', 'gauge', 'gauge_needle')
LETTERS = {'valve_A': 'А', 'valve_BE': 'Б', 'valve_VE': 'В'}
SECTORS = {'gauge_red': 'red', 'gauge_middle': 'middle', 'gauge_green': 'green'}
ANIMALS = {'wolf': 'wolf', 'reindeer': 'deer'}


def evidence(frame, detections, markers, station):
    """Produce a dashboard result and compressed evidence from one camera frame."""
    height, width = frame.shape[:2]
    marker = min(markers, key=lambda item: sum((x - width / 2) ** 2 +
                                                  (y - height / 2) ** 2
                                                  for x, y in item.corners) / 4) if markers else None
    center = (sum(x for x, _ in marker.corners) / 4,
              sum(y for _, y in marker.corners) / 4) if marker else None

    def choose(labels, near_marker=False):
        candidates = [item for item in detections if item.label in labels]
        if not candidates:
            return None
        if near_marker and center:
            return min(candidates, key=lambda item: (
                ((sum(item.bbox_xyxy[::2]) / 2 - center[0]) ** 2 +
                 (sum(item.bbox_xyxy[1::2]) / 2 - center[1]) ** 2) /
                max(width, height) ** 2 - .15 * item.confidence))
        return max(candidates, key=lambda item: item.confidence)

    letter = choose(LETTERS, near_marker=True)
    gauge = choose(SECTORS, near_marker=True)
    animal = choose(ANIMALS)
    scaled = cv2.resize(frame, (round(width * min(1., 640 / width)),
                                round(height * min(1., 640 / width))))
    ok, jpeg = cv2.imencode('.jpg', scaled, [cv2.IMWRITE_JPEG_QUALITY, 75])
    if not ok:
        raise ValueError('Не удалось сжать кадр камеры')
    item = {'slot': station, 'frameJpegB64': base64.b64encode(jpeg).decode('ascii'),
            'cropJpegs': {}}

    def add_crop(name, box):
        x1, y1, x2, y2 = (int(round(v)) for v in box)
        x1, y1 = max(0, x1), max(0, y1)
        x2, y2 = min(width, x2), min(height, y2)
        if x2 <= x1 or y2 <= y1:
            return
        ok, image = cv2.imencode('.jpg', frame[y1:y2, x1:x2],
                                 [cv2.IMWRITE_JPEG_QUALITY, 78])
        if ok:
            item['cropJpegs'][name] = base64.b64encode(image).decode('ascii')
    if marker:
        item['arucoId'] = marker.marker_id
        xs, ys = zip(*marker.corners)
        add_crop('aruco', (min(xs), min(ys), max(xs), max(ys)))
    if letter:
        item['letter'] = LETTERS[letter.label]
        add_crop('letter', letter.bbox_xyxy)
    if gauge:
        item['gauge'] = {'sector': SECTORS[gauge.label], 'confidence': gauge.confidence}
        add_crop('gauge', gauge.bbox_xyxy)
    if animal:
        item['animal'] = {'type': ANIMALS[animal.label], 'confidence': animal.confidence}
        add_crop('animal', animal.bbox_xyxy)
    return item


class IceDetector(Node):
    def __init__(self):
        super().__init__('ice_detector')
        self.declare_parameter('model_path', '')
        self.declare_parameter('image_topic', '/camera/color/image_raw')
        path = self.get_parameter('model_path').value
        if not path:
            raise ValueError('Для ледяной миссии нужен путь к модели YOLO v6')
        self.detector = YoloDetector(path, backend='onnx', class_names=CLASS_NAMES,
                                     conf_threshold=.10, iou_threshold=.5, input_size=1280)
        self.aruco = ArucoDetector()
        self.bridge = CvBridge()
        self.station = None
        self.phase = 'idle'
        self.last_frame = 0.
        self.ready = False
        self.results = self.create_publisher(String, '/ice/vision/results', 1)
        self.health = self.create_publisher(String, '/ice/vision/status', 1)
        self.create_subscription(String, '/ice/mission/status', self.on_status, 1)
        self.create_subscription(Image, self.get_parameter('image_topic').value,
                                 self.on_image, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.create_timer(1., self.publish_health)
        self.get_logger().info(f'Ice YOLO/OpenCV: {path}')

    def on_status(self, msg):
        try:
            status = json.loads(msg.data)
            self.station = status.get('station')
            self.phase = status.get('phase', 'idle')
        except (ValueError, AttributeError):
            self.get_logger().warning('Некорректный статус ледяной миссии')

    def publish_health(self):
        self.health.publish(String(data=json.dumps({'ready': self.ready,
                                                     'lastFrameAge': time.monotonic() - self.last_frame
                                                     if self.last_frame else None})))

    def on_image(self, msg):
        now = time.monotonic()
        if now - self.last_frame < .5:
            return
        self.last_frame = now
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            detections = self.detector.detect(frame)
            markers = self.aruco.detect(frame)
            self.ready = True
            if self.phase not in ('watch_animal', 'watch_elements') or self.station not in (1, 2, 3, 4):
                return
            item = evidence(frame, detections, markers, self.station)
            self.results.publish(String(data=json.dumps({'armatures': [item]})))
            self.get_logger().info(f'Лунка {self.station}: ArUco={item.get("arucoId")}, '
                                   f'буква={item.get("letter")}, манометр={item.get("gauge")}, '
                                   f'животное={item.get("animal")}')
        except Exception as exc:
            self.ready = False
            self.get_logger().error(f'Ошибка ледяного детектора: {exc}', throttle_duration_sec=5.)


def main(args=None):
    rclpy.init(args=args)
    node = IceDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
