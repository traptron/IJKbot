"""ROS 2 transport for the Ice Challenge dashboard."""
import base64
import binascii
import json
import math
from threading import Event, Lock, Thread
from time import monotonic

FRESH_SECONDS = 2


class MissionROS:
    def __init__(self):
        self.lock = Lock()
        self.status = self.speed = None
        self.status_at = self.speed_at = -math.inf
        self.latched = False
        self.stop_confirmed = False
        self.command_pending = False
        self.vision = {}
        self.frames = {}
        self.crops = {}
        self.detector_ready = False
        self.detector_at = -math.inf
        self.node = None
        try:
            import rclpy
            from geometry_msgs.msg import Twist
            from std_msgs.msg import Float32, String
            from std_srvs.srv import Trigger
        except ImportError:
            return

        rclpy.init()
        self.node = rclpy.create_node("ice_dashboard")
        self.trigger = Trigger
        self.twist = Twist
        self.string = String
        self.start_client = self.node.create_client(Trigger, "/ice/mission/start")
        self.stop_client = self.node.create_client(Trigger, "/ice/mission/estop")
        self.results = self.node.create_publisher(String, "/ice/mission/results", 1)
        self.zero = self.node.create_publisher(Twist, "/cmd_vel_emergency", 1)
        self.brush = self.node.create_publisher(String, "/brushes/command", 1)
        self.node.create_subscription(String, "/ice/mission/status", self.on_status, 1)
        self.node.create_subscription(String, "/ice/vision/results", self.on_vision, 1)
        self.node.create_subscription(String, "/ice/vision/status", self.on_detector_status, 1)
        self.node.create_subscription(Float32, "/brushes/speed", self.on_speed, 1)
        self.node.create_timer(.1, self.enforce_stop)
        Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()

    def on_status(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(data, dict) or not isinstance(data.get("phase"), str):
            return
        with self.lock:
            if self.latched and data.get("stopped") is True:
                self.stop_confirmed = True
            self.status, self.status_at = data, monotonic()

    def on_speed(self, msg):
        if math.isfinite(msg.data):
            with self.lock:
                self.speed, self.speed_at = msg.data, monotonic()

    def on_detector_status(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.detector_ready = data.get('ready') is True and (data.get('lastFrameAge') or 0) < 3
            self.detector_at = monotonic()

    def on_vision(self, msg):
        try:
            items = json.loads(msg.data)['armatures']
            for item in items:
                slot = item['slot']
                if type(slot) is not int or slot not in (1, 2, 3, 4):
                    continue
                frame = base64.b64decode(item['frameJpegB64'], validate=True)
                if len(frame) > 500_000 or not frame.startswith(b'\xff\xd8'):
                    continue
                crops = {}
                for kind, encoded in item.get('cropJpegs', {}).items():
                    if kind not in ('aruco', 'letter', 'gauge', 'animal'):
                        continue
                    crop = base64.b64decode(encoded, validate=True)
                    if len(crop) <= 150_000 and crop.startswith(b'\xff\xd8'):
                        crops[kind] = crop
                with self.lock:
                    previous = self.vision.setdefault(slot, {'slot': slot})
                    self.frames[slot] = frame
                    previous['frameUrl'] = f'/api/frame/{slot}?v={int(monotonic() * 1000)}'
                    for kind in ('aruco', 'letter', 'gauge', 'animal'):
                        if kind in crops:
                            self.crops[slot, kind] = crops[kind]
                            previous.setdefault('crops', {})[kind] = {'url': f'/api/crop/{slot}/{kind}?v={int(monotonic() * 1000)}'}
                    for key in ('arucoId', 'letter', 'gauge', 'animal'):
                        if item.get(key) is not None:
                            previous[key] = item[key]
                compact = {'slot': slot}
                for key in ('arucoId', 'letter', 'gauge', 'animal'):
                    if item.get(key) is not None:
                        compact[key] = item[key]
                self.results.publish(self.string(data=json.dumps({'armatures': [compact]})))
        except (ValueError, KeyError, TypeError, binascii.Error):
            if self.node:
                self.node.get_logger().warning('Некорректный результат ледяного детектора')

    def vision_snapshot(self):
        with self.lock:
            return [dict(item) for item in self.vision.values()]

    def image(self, slot, kind=None):
        with self.lock:
            return self.frames.get(slot) if kind is None else self.crops.get((slot, kind))

    def enforce_stop(self):
        with self.lock:
            if self.latched:
                self.zero.publish(self.twist())
                self.brush.publish(self.string(data="off"))

    def snapshot(self):
        with self.lock:
            now = monotonic()
            status = self.status if now - self.status_at <= FRESH_SECONDS else None
            return {
                "ros": self.node is not None,
                "mission": status,
                "brushSpeed": self.speed if now - self.speed_at <= FRESH_SECONDS else None,
                "estopped": self.latched,
                "stopConfirmed": self.stop_confirmed,
                "detectorReady": self.detector_ready and now - self.detector_at <= FRESH_SECONDS,
                "canStart": bool(self.node and status and status["phase"] == "idle"
                                 and self.start_client.service_is_ready()
                                 and self.detector_ready and now - self.detector_at <= FRESH_SECONDS
                                 and not self.latched and not self.command_pending),
            }

    def command(self, name):
        if not self.node:
            return 503, "ROS 2 недоступен"
        if name == "estop":
            with self.lock:
                self.latched = True
                self.stop_confirmed = False
            self.enforce_stop()
            client = self.stop_client
        else:
            if not self.snapshot()["canStart"]:
                return 409, "Автомат не готов к старту"
            with self.lock:
                if self.latched or self.command_pending:
                    return 409, "Старт заблокирован"
                self.command_pending = True
            client = self.start_client

        try:
            if not client.service_is_ready():
                return 503, "Запрос остановки опубликован, автомат не подтвердил отмену" if name == "estop" else "Автомат недоступен"
            future = client.call_async(self.trigger.Request())
            done = Event()
            future.add_done_callback(lambda _: done.set())
            if not done.wait(2):
                return 504, "Автомат не подтвердил команду"
            reply = future.result()
            if name == "estop" and reply.success:
                with self.lock:
                    self.stop_confirmed = True
            return (200 if reply.success else 409), (reply.message or ("Команда принята" if reply.success else "Команда отклонена"))
        finally:
            if name == "start":
                with self.lock:
                    self.command_pending = False
