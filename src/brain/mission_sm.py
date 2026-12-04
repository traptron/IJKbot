#!/usr/bin/env python3
"""
mission_sm.py — Главный модуль координации миссии (Mission State Machine) и Web Dashboard
для мобильного робота IJKbot (Хакатон «Эвакуация», Кубок РТК Высшая Лига).

Объединяет все подсистемы робота в единый процесс:
1. LLM интерпретатор судейских заданий (Qwen 3.5 9B через Ollama)
2. Навигация Nav2 / одометрия к ориентирам полигона
3. Компьютерное зрение: детекция пострадавшего человека
4. Удержание робота в ячейке не менее 5 секунд по регламенту
5. Распознавание QR-кода состояния пострадавшего
6. Эвакуация и возврат в стартовую ячейку [0, 0]
7. Интерактивный судейский Web Dashboard на NiceGUI с протоколом и хронологией событий
"""

import os
import sys
import time
import math
import json
import html
import signal
import base64
import subprocess
import threading
from pathlib import Path
from enum import Enum
from typing import Dict, Any, Optional, List, Tuple, Callable
from dataclasses import dataclass, asdict
from datetime import datetime

# ROS 2 импорты (с graceful fallback для автономного тестирования)
ROS2_AVAILABLE = False
try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist, PoseStamped, PoseWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String as RosString, Bool as RosBool
    ROS2_AVAILABLE = True
except ImportError:
    pass

# TF2 импорты
TF2_AVAILABLE = False
try:
    from tf2_ros import Buffer, TransformListener
    TF2_AVAILABLE = True
except ImportError:
    pass

# Nav2 Action импорты
NAV2_ACTION_AVAILABLE = False
try:
    from nav2_msgs.action import FollowPath, NavigateToPose
    from nav_msgs.msg import Path as NavPath
    NAV2_ACTION_AVAILABLE = True
except ImportError:
    class NavigateToPose:
        """Fallback mock action class if nav2_msgs is not installed."""
        class Goal:
            pass
        class Result:
            pass
        class Feedback:
            pass
        class Impl:
            pass

try:
    from action_msgs.msg import GoalStatus
except ImportError:
    class GoalStatus:
        STATUS_UNKNOWN = 0
        STATUS_ACCEPTED = 1
        STATUS_EXECUTING = 2
        STATUS_CANCELING = 3
        STATUS_SUCCEEDED = 4
        STATUS_CANCELED = 5
        STATUS_ABORTED = 6

try:
    from rclpy.action import ActionClient
except ImportError:
    ActionClient = None


# Локальный LLM клиент
try:
    from brain.llm_client import (
        LLMClient,
        LandmarkID,
        target_details,
        CommandInterpretation
    )
except ImportError:
    from llm_client import (
        LLMClient,
        LandmarkID,
        target_details,
        CommandInterpretation
    )

from brain.evacuation import Evacuation, ros_time_seconds

from brain.route_planner import shortest_path, order_inspection_cells

# NiceGUI
NICEGUI_AVAILABLE = False
try:
    from nicegui import ui
    NICEGUI_AVAILABLE = True
except ImportError:
    pass


# ============================================================================
# 1. СОСТОЯНИЯ И КОНТРАКТЫ МИССИИ
# ============================================================================

class MissionState(str, Enum):
    """Состояния конечного автомата миссии согласно PLAN.md (Этап 5)."""
    PREPARATION = "PREPARATION"                      # Ожидание ввода задания от судей
    LLM_PARSING = "LLM_PARSING"                      # Преобразование текста в JSON команду
    READY_TO_START = "READY_TO_START"                # Ожидание сигнала старта
    NAVIGATING_TO_LANDMARK = "NAVIGATING_TO_LANDMARK"# Движение к ориентиру полигона
    SEARCHING_VICTIM = "SEARCHING_VICTIM"            # Поиск пострадавшего камерой
    APPROACHING_VICTIM = "APPROACHING_VICTIM"        # Подъезд к пострадавшему
    WAIT_5_SECONDS = "WAIT_5_SECONDS"                # Удержание в ячейке не менее 5 сек (по регламенту)
    READING_QR = "READING_QR"                        # Считывание QR-кода состояния
    RETURNING_HOME = "RETURNING_HOME"                # Навигация в стартовую ячейку [0, 0]
    MISSION_COMPLETE = "MISSION_COMPLETE"            # Завершение миссии, фиксация итогов
    EMERGENCY_STOP = "EMERGENCY_STOP"                # Аварийная остановка (E-STOP)
    PAUSED = "PAUSED"                                # Пауза миссии


@dataclass
class Waypoint:
    """Целевая путевая точка в системе координат карты (map)."""
    x: float
    y: float
    yaw: float = 0.0
    cell: Optional[Tuple[int, int]] = None
    name: str = ""

    def __post_init__(self) -> None:
        if self.cell is None:
            self.cell = (math.floor(self.x / ARENA_CELL_SIZE), math.floor(self.y / ARENA_CELL_SIZE))


@dataclass
class LogEntry:
    """Запись протокола с миллисекундной точностью."""
    timestamp: str
    elapsed_sec: float
    category: str  # STATE, NAV, VISION, QR, LLM, WARN, ERROR, EMERGENCY, SYS
    message: str


# Конфигурация ячеек полигона 5x5 (ячейка 800x800 мм)
# X: 0..4 (0.0..4.0 м), Y: 0..4 (0.0..4.0 м)
# Старт: [0, 0] -> центр (0.4, 0.4)
ARENA_CELL_SIZE = 0.8  # метров
ARENA_GRID_DIM = 5     # 5x5 ячеек

# Статичные элементы арены (по регламенту: 0:0, 1:1, 1:2, 1:3, 3:1, 3:3, 3:4, 4:3)
STATIC_ARENA_CELLS: Dict[Tuple[int, int], Dict[str, Any]] = {
    (0, 0): {
        "title": "СТАРТ",
        "subtitle": "Пункт сбора",
        "fill": "#064e3b",
        "stroke": "#10b981",
        "text_color": "#34d399",
        "type": "start",
    },
    (1, 1): {
        "title": "ПАРКОВКА",
        "subtitle": "Автомобили",
        "fill": "#78350f",
        "stroke": "#f59e0b",
        "text_color": "#fbbf24",
        "type": "parking",
    },
    (1, 2): {
        "title": "ЖЁЛТОЕ ЗДАНИЕ",
        "subtitle": "Секция 1 (1:2)",
        "fill": "#854d0e",
        "stroke": "#eab308",
        "text_color": "#fef08a",
        "type": "yellow_building",
    },
    (1, 3): {
        "title": "ЖЁЛТОЕ ЗДАНИЕ",
        "subtitle": "Секция 2 (1:3)",
        "fill": "#854d0e",
        "stroke": "#eab308",
        "text_color": "#fef08a",
        "type": "yellow_building",
    },
    (3, 1): {
        "title": "СИНЕЕ ЗДАНИЕ",
        "subtitle": "Капитальный макет (3:1)",
        "fill": "#1e3a8a",
        "stroke": "#3b82f6",
        "text_color": "#93c5fd",
        "type": "blue_building",
    },
    (3, 3): {
        "title": "РЕКА",
        "subtitle": "Водная преграда",
        "fill": "#075985",
        "stroke": "#0284c7",
        "text_color": "#38bdf8",
        "type": "river",
    },
    (3, 4): {
        "title": "МОСТ ЧЕРЕЗ РЕКУ",
        "subtitle": "Северный переход (3:4)",
        "fill": "#3f3f46",
        "stroke": "#a1a1aa",
        "text_color": "#f4f4f5",
        "type": "bridge",
    },
    (4, 3): {
        "title": "МОСТ ЧЕРЕЗ РЕКУ",
        "subtitle": "Восточный переход (4:3)",
        "fill": "#3f3f46",
        "stroke": "#a1a1aa",
        "text_color": "#f4f4f5",
        "type": "bridge",
    },
}

LANDMARK_WAYPOINTS: Dict[str, Waypoint] = {
    LandmarkID.SMOKE_TOWER.value: Waypoint(
        x=0.4, y=2.8, yaw=0.0, cell=(0, 3), name="Здание «Стакан»"
    ),
    LandmarkID.PANEL_HOUSE.value: Waypoint(
        x=2.0, y=2.8, yaw=3.141593, cell=(2, 3), name="Панельный дом"
    ),
    LandmarkID.BRIDGES.value: Waypoint(
        x=2.8, y=3.6, yaw=0.0, cell=(3, 4), name="Мосты через реку"
    ),
    LandmarkID.TANKER_TRUCK.value: Waypoint(
        x=2.0, y=1.2, yaw=0.0, cell=(2, 1), name="Аварийный бензовоз"
    ),
    LandmarkID.FALLEN_TREE.value: Waypoint(
        x=1.2, y=0.4, yaw=math.pi / 2, cell=(1, 0), name="Упавшее дерево"
    ),
    LandmarkID.CAR_JAM.value: Waypoint(
        x=2.8, y=0.4, yaw=math.pi / 2, cell=(3, 0), name="Транспортный затор"
    ),
    LandmarkID.DEBRIS_PVC.value: Waypoint(
        x=0.4, y=1.2, yaw=0.0, cell=(0, 1), name="Завал из ПВХ"
    ),
    # Статичные элементы арены
    "blue_building": Waypoint(
        x=2.0, y=0.4, yaw=math.pi / 4, cell=(2, 0), name="Синее здание"
    ),
    "yellow_building": Waypoint(
        x=0.4, y=1.2, yaw=math.atan2(1.2, 0.8), cell=(0, 1), name="Жёлтое здание"
    ),
    "parking": Waypoint(
        x=0.4, y=1.2, yaw=0.0, cell=(0, 1), name="Парковка автомобилей"
    ),
    "yellow_building_debris": Waypoint(
        x=0.4, y=1.2, yaw=0.0, cell=(0, 1), name="Обломки жёлтого здания"
    ),
    "river": Waypoint(
        x=2.0, y=3.6, yaw=-math.pi / 4, cell=(2, 4), name="Река"
    ),
    "start": Waypoint(
        x=0.4, y=0.4, yaw=0.0, cell=(0, 0), name="Пункт сбора (Старт)"
    ),
}

START_WAYPOINT = Waypoint(
    x=0.4, y=0.4, yaw=0.0, cell=(0, 0), name="Пункт сбора (Старт)"
)

DEFAULT_TASK_EXAMPLE = "Пострадавший не может выбраться из автомобильного затора, образовавшегося на мосту. Необходимо найти его среди автомобилей"


class SystemLauncher:
    """Управление единым мастером запуска robot_bringup + Nav2 (system.launch.py)."""
    def __init__(self):
        self.process: Optional[subprocess.Popen] = None
        self.is_running: bool = False
        self.log_lines: List[str] = []
        self.lock = threading.Lock()
        self.ssh_host: str = os.environ.get("ROBOT_IP", os.environ.get("PI_HOST", "10.197.37.154"))
        self.ssh_user: str = "otmorozki"

    def is_alive(self) -> bool:
        if self.process is not None:
            if self.process.poll() is None:
                self.is_running = True
                return True
            self.is_running = False
            self.process = None
        return False

    @staticmethod
    def check_safe_to_launch(mock_hardware: bool, use_ssh: bool) -> Tuple[bool, str]:
        """Защита от ошибочного локального запуска на ноутбуке (D25).

        Если режим не симуляция (mock_hardware == False) и SSH не включен (use_ssh == False),
        блокировать локальный запуск драйвера моторов на ноутбуке (где нет /dev/ttyUSB0),
        требуя включения SSH или раздельного запуска.
        """
        if not mock_hardware and not use_ssh:
            return False, (
                "Локальный запуск реального стека на ноутбуке заблокирован (отсутствует /dev/ttyUSB0). "
                "Включите переключатель SSH для запуска на роботе или запустите стек на роботе раздельно."
            )
        return True, ""

    def start(self, mock_hardware: bool = False, use_ssh: bool = False,
              initial_x: float = 0.4, initial_y: float = 0.4, initial_yaw: float = 0.0) -> Tuple[bool, str]:
        if self.is_alive():
            assert self.process
            return True, f"Система уже работает (PID {self.process.pid})"

        safe, reason = self.check_safe_to_launch(mock_hardware=mock_hardware, use_ssh=use_ssh)
        if not safe:
            with self.lock:
                self.log_lines.append(f"[WARN] {reason}")
            return False, reason

        mock_str = "true" if mock_hardware else "false"

        if use_ssh:
            remote_cmd = (
                f"bash -c 'source /opt/ros/jazzy/setup.bash 2>/dev/null || true; "
                f"source /home/{self.ssh_user}/IJKbot/install/setup.bash 2>/dev/null || true; "
                f"ros2 launch bringup system.launch.py "
                f"mock_hardware:={mock_str} initial_x:={initial_x} initial_y:={initial_y} initial_yaw:={initial_yaw}'"
            )
            cmd = [
                "ssh", "-tt", "-o", "ConnectTimeout=5",
                f"{self.ssh_user}@{self.ssh_host}",
                remote_cmd
            ]
            desc = f"SSH ({self.ssh_user}@{self.ssh_host})"
        else:
            cmd = [
                "ros2", "launch", "bringup", "system.launch.py",
                f"mock_hardware:={mock_str}",
                f"initial_x:={initial_x}",
                f"initial_y:={initial_y}",
                f"initial_yaw:={initial_yaw}",
            ]
            desc = "локальный процесс"

        try:
            self.process = subprocess.Popen(
                cmd,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                preexec_fn=os.setsid
            )
            self.is_running = True

            def _reader():
                assert self.process and self.process.stdout
                for line in iter(self.process.stdout.readline, ""):
                    if not line:
                        break
                    with self.lock:
                        self.log_lines.append(line.rstrip())
                        if len(self.log_lines) > 500:
                            self.log_lines.pop(0)

            t = threading.Thread(target=_reader, daemon=True)
            t.start()
            return True, f"Запущен {desc} (PID {self.process.pid})"
        except Exception as e:
            self.is_running = False
            self.process = None
            err_msg = f"Ошибка запуска system.launch.py: {e}"
            with self.lock:
                self.log_lines.append(f"[ERROR] {err_msg}")
            return False, err_msg

    def stop(self) -> str:
        if self.process is not None:
            pid = self.process.pid
            try:
                os.killpg(os.getpgid(pid), signal.SIGINT)
                self.process.wait(timeout=3)
            except Exception:
                try:
                    os.killpg(os.getpgid(pid), signal.SIGKILL)
                except Exception:
                    pass
            self.process = None
            self.is_running = False
            return f"Система остановлена (PID {pid})"
        return "Система не была запущена"


# ============================================================================
# 2. КОНЕЧНЫЙ АВТОМАТ МИССИИ (MISSION STATE MACHINE)
# ============================================================================

class MissionStateMachine:
    """
    Потокобезопасный конечный автомат миссии.
    Управляет жизненным циклом попытки, логированием и взаимодействием подсистем.
    """

    SCAN_OFFSETS = tuple(math.radians(deg) for deg in (-45, -15, 15, 45))
    SCAN_SETTLE_SECONDS = 2.0
    SCAN_CHECK_SECONDS = 1.5
    SCAN_YAW_TOLERANCE = math.radians(1.0)

    def __init__(self, llm_client: Optional[LLMClient] = None, mock_mode: bool = True):
        self.lock = threading.RLock()
        self.state = MissionState.PREPARATION
        self.previous_state = MissionState.PREPARATION
        self.mock_mode = mock_mode

        # Менеджер единого лаунча (Bringup + Nav2)
        self.system_launcher = SystemLauncher()

        # LLM клиент
        self.llm_client = llm_client or LLMClient()
        self.current_task_text: str = DEFAULT_TASK_EXAMPLE
        self.command_interpretation: Optional[CommandInterpretation] = None
        self._preparation_generation = 0

        # Токены LLM (стриминг и сохранение всех токенов)
        self.llm_raw_tokens: str = ""
        self.llm_token_count: int = 0
        self.llm_is_generating: bool = False

        # Статусы выполнения ключевых этапов
        self.llm_parsed: bool = False
        self.victim_found: bool = False
        self.qr_scanned: bool = False
        self.evacuated_home: bool = False

        # Хронология событий (протокол)
        self.logs: List[LogEntry] = []

        # Временные метки
        self.mission_start_time: Optional[float] = None
        self.mission_end_time: Optional[float] = None
        self.wait_timer_start: Optional[float] = None
        self.wait_duration_required: float = 5.0

        # Навигация и координаты робота (в системе map)
        self.initial_x: float = 0.4
        self.initial_y: float = 0.4
        self.initial_yaw: float = 0.0
        self.robot_x: float = 0.4
        self.robot_y: float = 0.4
        self.robot_yaw: float = 0.0
        self.path_history: List[Tuple[float, float]] = [(0.4, 0.4)]
        self.current_waypoint: Optional[Waypoint] = None
        self.inspection_waypoints: List[Waypoint] = []

        # Очередь целевых ячеек поиска (до 4 точек по регламенту)
        self.waypoints_queue: List[Waypoint] = []
        self.current_waypoint_idx: int = 0

        # Состояние пошагового осмотра сектора 90° в сторону ориентира (4 направления)
        self.spin_step: int = 0  # 0..3
        self.spin_phase: str = "ROTATE"  # "ROTATE", "PAUSE", "CHECK"
        self.spin_timer: float = 0.0
        self.spin_start_yaw: float = 0.0
        self.scan_center_yaw: float = 0.0

        # Состояние зрения и QR-кода
        self.blocked_cells = set()
        self.dynamic_blocked_cells = set()
        self.route_cells = []
        self.route_index = 0
        self.nav_waypoint = None
        self.person_detector_status: str = "unknown"
        self.detector_classes: set[str] = set()
        self.detector_classes_ready: bool = False
        self.detector_classes_at: float = 0.0
        self.victim_detected: bool = False
        self.latest_victim_image_bytes: Optional[bytes] = None
        self.latest_victim_image_b64: Optional[str] = None
        self.qr_code_data: Optional[str] = None
        self.latest_qr_text: Optional[str] = None
        self.latest_qr_received_at: Optional[str] = None
        self.latest_qr_image_bytes: Optional[bytes] = None
        self.latest_qr_image_b64: Optional[str] = None

        # Состояние стриминга токенов LLM
        self.streaming_tokens: str = ""
        self.is_streaming: bool = False

        # ROS 2 узел (если инициализирован)
        self.ros_node: Optional[Any] = None

        self.evacuation = Evacuation(self)

        # Инициализация первого лога
        self._log("SYS", "Конечный автомат миссии IJKbot инициализирован. Режим: " +
                  ("СИМУЛЯЦИЯ (Mock)" if self.mock_mode else "РЕАЛЬНОЕ ЖЕЛЕЗО"))

    # ------------------------------------------------------------------------
    # Логирование и таймстемпы
    # ------------------------------------------------------------------------
    def _now_str(self) -> str:
        now = datetime.now()
        return now.strftime("%H:%M:%S") + f".{int(now.microsecond / 1000):03d}"

    def get_elapsed_mission_sec(self) -> float:
        if self.mission_start_time is None:
            return 0.0
        if self.mission_end_time is not None:
            return max(0.0, self.mission_end_time - self.mission_start_time)
        return max(0.0, time.time() - self.mission_start_time)

    def _log(self, category: str, message: str) -> None:
        elapsed = self.get_elapsed_mission_sec()
        entry = LogEntry(
            timestamp=self._now_str(),
            elapsed_sec=elapsed,
            category=category,
            message=message
        )
        self.logs.append(entry)
        if len(self.logs) > 1000:
            self.logs.pop(0)

        # Вывод в ROS 2 логгер при наличии
        if self.ros_node and hasattr(self.ros_node, "node") and self.ros_node.node:
            try:
                self.ros_node.node.get_logger().info(f"[{category}] {message}")
            except Exception:
                pass

    # ------------------------------------------------------------------------
    # Внешние действия пользователя и судей
    # ------------------------------------------------------------------------
    def set_llm_config(self, host: str, model: Optional[str] = None) -> bool:
        """Динамическое изменение адреса хоста и модели Ollama (например с другого ПК в сети)."""
        with self.lock:
            h = host.strip()
            if not h.startswith("http://") and not h.startswith("https://"):
                h = f"http://{h}"
            self.llm_client.host = h.rstrip("/")
            if model and model.strip():
                self.llm_client.model = model.strip()
            is_ok = self.llm_client.is_available()
            self._log("LLM", f"Настройки Ollama обновлены: {self.llm_client.host} (модель: {self.llm_client.model}). Связь: {'OK' if is_ok else 'НЕТ СВЯЗИ'}")
            return is_ok

    def set_task_description(self, task_text: str) -> None:
        with self.lock:
            self.current_task_text = task_text.strip()
            self._log("LLM", f"Задано задание от судей: «{self.current_task_text}»")

    def parse_task_with_llm(self, on_token: Optional[Callable[[str], None]] = None) -> CommandInterpretation:
        """
        Запуск анализа задания моделью Qwen 3.5 9B.
        """
        with self.lock:
            if self.state not in (MissionState.PREPARATION, MissionState.READY_TO_START, MissionState.MISSION_COMPLETE):
                raise ValueError('Завершите текущую попытку перед новым заданием')
            if not self.current_task_text:
                raise ValueError("Текст задания судей не может быть пустым")

            self._preparation_generation += 1
            generation = self._preparation_generation
            self.previous_state = self.state
            self.state = MissionState.LLM_PARSING
            self.command_interpretation = None
            self.llm_parsed = False
            self.is_streaming = True
            self.streaming_tokens = "Инициализация Qwen 3.5 9B и получение токенов...\n"
            self._log("LLM", "Запуск инференса языковой модели Qwen 3.5 9B...")

        first_token = [True]
        def _token_handler(token: str):
            with self.lock:
                if first_token[0]:
                    self.streaming_tokens = token
                    first_token[0] = False
                else:
                    self.streaming_tokens += token
            if on_token:
                try:
                    on_token(token)
                except Exception:
                    pass

        try:
            try:
                interp = self.llm_client.interpret(self.current_task_text, on_token=_token_handler)
            except TypeError:
                interp = self.llm_client.interpret(self.current_task_text)
            if getattr(interp, 'nav2_goals', None):
                self.inspection_waypoints = [
                    Waypoint(
                        x=g['x'], y=g['y'], yaw=g['yaw'],
                        cell=(int(g['x'] / 0.8), int(g['y'] / 0.8)),
                        name=f"{interp.target_landmark_id}_pt_{i+1}"
                    )
                    for i, g in enumerate(interp.nav2_goals)
                ]
            else:
                self.inspection_waypoints = []

            if interp.nav2_goal is not None:
                from brain.llm_client import load_arena, validate_nav2_goal
                arena = getattr(self.llm_client, 'arena', None) or load_arena()
                goal = validate_nav2_goal(interp.nav2_goal, interp.target_landmark_id, arena)
                waypoint = Waypoint(
                    x=goal['x'], y=goal['y'], yaw=goal['yaw'],
                    cell=(int(goal['x'] / 0.8), int(goal['y'] / 0.8)),
                    name=interp.target_landmark_id)
            else:
                if not self.mock_mode:
                    raise ValueError('Нет доступных точек осмотра выбранного ориентира')
                waypoint = LANDMARK_WAYPOINTS.get(interp.target_landmark_id, START_WAYPOINT)
                interp.nav2_goal = {
                    "frame_id": "map",
                    "x": waypoint.x,
                    "y": waypoint.y,
                    "yaw": waypoint.yaw
                }
        except Exception as e:
            with self.lock:
                self.is_streaming = False
                if self.state == MissionState.LLM_PARSING:
                    self.state = MissionState.PREPARATION
                self._log("ERROR", f"Сбой обработки LLM: {str(e)}")
            raise e
        finally:
            with self.lock:
                self.is_streaming = False

        with self.lock:
            if generation != self._preparation_generation or self.state != MissionState.LLM_PARSING:
                raise ValueError('Интерпретация отменена сменой состояния')
            if not getattr(interp, "raw_text", None):
                interp.raw_text = json.dumps(interp.to_dict(), ensure_ascii=False, indent=2)
                interp.token_count = len(interp.raw_text.split())
            if not self.streaming_tokens or self.streaming_tokens.startswith("Инициализация"):
                self.streaming_tokens = interp.raw_text
            else:
                self.streaming_tokens = interp.raw_text or self.streaming_tokens
            from brain.llm_client import VALID_LOCAL_OBJECT_IDS
            valid_unknown_sweep = (
                interp.target_landmark_id == 'unknown'
                and getattr(interp, 'local_object_id', None) in VALID_LOCAL_OBJECT_IDS
            )
            if not self.mock_mode and (
                    interp.source != 'llm'
                    or (interp.target_landmark_id not in self.llm_client.arena.get('objects', {})
                        and not valid_unknown_sweep)
                    or interp.nav2_goal is None):
                self.state = MissionState.PREPARATION
                raise ValueError('LLM должна выбрать известный ориентир из проверенной карты')
            self.command_interpretation = interp
            self.llm_parsed = True
            lm_id = interp.target_landmark_id
            lm_info = target_details(lm_id)
            lm_name = lm_info.get("name_ru", lm_id)

            self._log(
                "LLM",
                f"Задание успешно распознано ({interp.source}, задержка: {interp.latency_sec:.2f}с, токенов: {interp.token_count}). "
                f"Целевой ориентир: «{lm_name}» [{lm_id}], тактика: {interp.search_strategy}"
            )
            self._log("LLM", f"Обоснование модели: {interp.reasoning}")
            if getattr(interp, 'nav2_goals', None) and len(interp.nav2_goals) > 1:
                self._log("LLM", f"Сформировано {len(interp.nav2_goals)} точек осмотра ориентира (nav2_goals):")
                for i, g in enumerate(interp.nav2_goals, 1):
                    yaw_deg = int(math.degrees(g['yaw'])) % 360
                    self._log("LLM", f"  Точка {i}: X={g['x']:.2f}м, Y={g['y']:.2f}м, Yaw={yaw_deg}°")
            elif interp.nav2_goal:
                self._log("LLM", f"Сформирован nav2_goal: X={interp.nav2_goal['x']:.2f}м, Y={interp.nav2_goal['y']:.2f}м, Yaw={interp.nav2_goal['yaw']:.2f}")

            # Формирование очереди целевых ячеек поиска (до 4 точек по регламенту)
            raw_waypoints: List[Waypoint] = []
            pts_src = getattr(interp, "nav2_goals", None) or getattr(interp, "target_waypoints", None) or []
            if pts_src:
                for i, wp_dict in enumerate(pts_src):
                    wx = float(wp_dict.get("x", 0.4))
                    wy = float(wp_dict.get("y", 0.4))
                    wyaw = float(wp_dict.get("yaw", 0.0))
                    cx = math.floor(wx / ARENA_CELL_SIZE)
                    cy = math.floor(wy / ARENA_CELL_SIZE)
                    raw_waypoints.append(
                        Waypoint(
                            x=wx,
                            y=wy,
                            yaw=wyaw,
                            cell=(cx, cy),
                            name=f"{interp.target_landmark_id}_{i+1} [{cx}:{cy}]"
                        )
                    )

            if not raw_waypoints:
                raw_waypoints = [waypoint]

            from brain.llm_client import load_arena
            arena = getattr(self.llm_client, 'arena', None) or load_arena()
            self.blocked_cells = {tuple(c) for c in arena.get('blocked_cells', [])}
            self.dynamic_blocked_cells = set()
            ordered_wps = self._order_waypoints_from_robot(raw_waypoints)
            self.waypoints_queue = ordered_wps if valid_unknown_sweep else ordered_wps[:4]
            if not self.waypoints_queue:
                self.state = MissionState.PREPARATION
                self.llm_parsed = False
                raise ValueError('Нет достижимых точек осмотра выбранного ориентира')
            reference = getattr(self.ros_node, 'bridge_reference', None)
            if reference:
                bridge_cells = {tuple(cell) for cell in self.llm_client.arena['objects']['bridges']['cells']}
                self.waypoints_queue = [p for p in self.waypoints_queue if p.cell not in bridge_cells]
                if interp.target_landmark_id == 'bridges':
                    x, y, yaw = reference['corner_view']
                    self.waypoints_queue.insert(0, Waypoint(x, y, yaw, (4, 4), 'Угловая клетка'))
                if not self.waypoints_queue:
                    self.state = MissionState.PREPARATION
                    self.llm_parsed = False
                    self.command_interpretation = None
                    raise ValueError('Для ориентира требуется точка осмотра вне настила')
                self.waypoints_queue = self.waypoints_queue[:4]

            self.inspection_waypoints = list(self.waypoints_queue)

            self.current_waypoint_idx = 0
            self.current_waypoint = self.waypoints_queue[0]
            self.spin_step = 0
            self.spin_phase = "ROTATE"
            self.spin_timer = 0.0
            self.spin_start_yaw = self.robot_yaw
            self.state = MissionState.READY_TO_START
            self._log("LLM", f"Сформирована очередь из {len(self.waypoints_queue)} точек поиска для обхода.")
            return interp

    def publish_nav2_goal(self) -> bool:
        """Передача текущей цели nav2_goal в ROS 2 стек Nav2 (/goal_pose)."""
        with self.lock:
            if not self.current_waypoint:
                self._log("WARN", "Целевая путевая точка еще не определена. Сначала выполните анализ задания LLM.")
                return False
            if not self._navigation_odometry_ready():
                return False

            if self.state not in (MissionState.NAVIGATING_TO_LANDMARK, MissionState.APPROACHING_VICTIM, MissionState.RETURNING_HOME):
                self._log("WARN", "Движение разрешается отдельным сигналом старта")
                return False
            self._publish_goal_pose(self.current_waypoint)
            yaw_deg = int(math.degrees(self.current_waypoint.yaw)) % 360
            total_wp = len(self.waypoints_queue) if self.waypoints_queue else 1
            self._log(
                "NAV",
                f"Цель nav2_goal [{self.current_waypoint_idx + 1}/{total_wp}] передана в Nav2 (/goal_pose): "
                f"X={self.current_waypoint.x:.2f}м, Y={self.current_waypoint.y:.2f}м, Yaw={yaw_deg}°"
            )
            return True

    def _navigation_odometry_ready(self) -> bool:
        """Не отправлять реальные цели Nav2 по устаревшей позе робота."""
        check = getattr(self.ros_node, "has_fresh_odometry", None)
        if not self.mock_mode and callable(check) and not check():
            self._log("ERROR", "Нет свежей одометрии /odom: цель Nav2 не отправлена")
            return False
        return True

    def start_mission(self) -> None:
        """Старт выполнения миссии по кнопке судей/оператора."""
        with self.lock:
            if not self._navigation_odometry_ready():
                return
            if self.state != MissionState.READY_TO_START or not self.command_interpretation:
                self._log("WARN", "Старт доступен после интерпретации задания")
                return
            if not self.mock_mode:
                if not self.evacuation.is_in_official_start_cell(self.robot_x, self.robot_y):
                    self._log(
                        "ERROR",
                        f"Старт отклонён: робот ({self.robot_x:.2f}, {self.robot_y:.2f}) вне официальной стартовой ячейки"
                    )
                    return
                arena = self.llm_client.arena
                from brain.semantic_map import validate_snapshot
                try:
                    validate_snapshot(arena)
                except (ValueError, OSError, KeyError) as error:
                    self._log('ERROR', str(error))
                    return
                if (arena.get('training_state') != 'MAP_READY' or not arena.get('version') or
                        self.command_interpretation.source != 'llm'):
                    self._log("ERROR", "Нужны проверенная карта и ответ локальной LLM")
                    return
                movable_id = self.command_interpretation.local_object_id
                if movable_id and (not self.detector_classes_ready or
                                   time.monotonic() - self.detector_classes_at > 2.0 or
                                   movable_id not in self.detector_classes):
                    self._log('ERROR', f'YOLO не готова распознавать {movable_id}; '
                              'проверьте модель и свежие кадры до старта')
                    return
            self.evacuation.begin()

            self.mission_start_time = time.time()
            self.mission_end_time = None
            self.current_waypoint_idx = 0
            self.spin_step = 0
            self.spin_phase = "ROTATE"
            self.spin_timer = 0.0
            self.spin_start_yaw = self.robot_yaw

            if self.waypoints_queue:
                self.current_waypoint = self.waypoints_queue[0]
                first_cell = self.current_waypoint.cell
                if first_cell in self.blocked_cells or not shortest_path(self.robot_cell(), first_cell, self.blocked_cells):
                    self.state = MissionState.NAVIGATING_TO_LANDMARK
                    self._log("STATE", f"СТАРТ МИССИИ! Точка {self.current_waypoint.name} недоступна; перепланирование маршрута")
                    self._next_inspection(include_current=True)
                    return

            self.state = MissionState.NAVIGATING_TO_LANDMARK
            total_wp = len(self.waypoints_queue) if self.waypoints_queue else 1
            wp_name = self.current_waypoint.name if self.current_waypoint else "Цель"
            self._log("STATE", f"СТАРТ МИССИИ! Движение к точке [1/{total_wp}]: {wp_name}")

            # Публикация цели Nav2 в ROS 2
            if self.current_waypoint:
                self._publish_goal_pose(self.current_waypoint)

    def _cancel_nav_goal(self) -> None:
        """Явная отмена активной цели Nav2 при смене состояний миссии."""
        if self.ros_node and hasattr(self.ros_node, "cancel_nav_goal"):
            try:
                self.ros_node.cancel_nav_goal()
            except Exception as e:
                self._log("WARN", f"Ошибка при отмене цели Nav2: {e}")

    def trigger_emergency_stop(self) -> None:
        """Аварийная остановка робота (E-STOP)."""
        with self.lock:
            self.previous_state = self.state
            self._preparation_generation += 1
            self.evacuation.clear_pre_read_qr()
            self.state = MissionState.EMERGENCY_STOP
            self._cancel_nav_goal()
            if self.ros_node and hasattr(self.ros_node, "send_emergency_stop"):
                self.ros_node.send_emergency_stop()
            else:
                self._publish_zero_velocity()
            self._log("EMERGENCY", "ВНИМАНИЕ: АКТИВИРОВАН E-STOP! Движение мгновенно остановлено.")

    def reset_emergency_stop(self) -> None:
        """Сброс аварийной остановки."""
        with self.lock:
            if self.state == MissionState.EMERGENCY_STOP:
                self.state = self.previous_state or MissionState.PREPARATION
                if self.state == MissionState.LLM_PARSING:
                    self.state = MissionState.PREPARATION
                self._log("SYS", f"E-STOP сброшен. Возврат в состояние: {self.state}")
                if self.state in [
                    MissionState.NAVIGATING_TO_LANDMARK,
                    MissionState.APPROACHING_VICTIM,
                    MissionState.RETURNING_HOME
                ] and self.current_waypoint:
                    self._publish_goal_pose(self.current_waypoint)

    def toggle_pause(self) -> None:
        """Пауза / возобновление миссии."""
        with self.lock:
            if self.state == MissionState.PAUSED:
                self.state = self.previous_state or MissionState.READY_TO_START
                self._log("STATE", f"Миссия возобновлена. Состояние: {self.state}")
                if self.state in [
                    MissionState.NAVIGATING_TO_LANDMARK,
                    MissionState.APPROACHING_VICTIM,
                    MissionState.RETURNING_HOME
                ] and self.current_waypoint:
                    self._publish_goal_pose(self.current_waypoint)
            elif self.state not in [MissionState.PREPARATION, MissionState.MISSION_COMPLETE, MissionState.EMERGENCY_STOP]:
                self.previous_state = self.state
                self.state = MissionState.PAUSED
                self.evacuation.stationary_since = None
                self._cancel_nav_goal()
                self._publish_zero_velocity()
                self._log("STATE", "Миссия приостановлена (ПАУЗА)")

    def reset_mission(self) -> None:
        """Полный сброс автомата миссии к исходному состоянию."""
        with self.lock:
            self._cancel_nav_goal()
            self.evacuation = Evacuation(self)
            self._preparation_generation += 1
            self.state = MissionState.PREPARATION
            self.previous_state = MissionState.PREPARATION
            self.llm_parsed = False
            self.victim_found = False
            self.qr_scanned = False
            self.evacuated_home = False
            self.mission_start_time = None
            self.mission_end_time = None
            self.wait_timer_start = None
            self.command_interpretation = None
            self.robot_x = self.initial_x
            self.robot_y = self.initial_y
            self.robot_yaw = self.initial_yaw
            self.path_history = [(self.initial_x, self.initial_y)]
            self.current_waypoint = None
            self.waypoints_queue = []
            self.current_waypoint_idx = 0
            self.spin_step = 0
            self.spin_phase = "ROTATE"
            self.spin_timer = 0.0
            self.spin_start_yaw = 0.0
            self.blocked_cells = set()
            self.dynamic_blocked_cells = set()
            self.route_cells = []
            self.nav_waypoint = None
            self.victim_detected = False
            self.latest_victim_image_bytes = None
            self.latest_victim_image_b64 = None
            self.qr_code_data = None
            self.latest_qr_text = None
            self.latest_qr_received_at = None
            self.latest_qr_image_bytes = None
            self.latest_qr_image_b64 = None
            self._publish_zero_velocity()
            self._log("SYS", "Сброс миссии выполнен. Все состояния и координаты возвращены в исходное положение.")

    # ------------------------------------------------------------------------
    # Внутренний цикл автомата (вызывается с шагом dt)
    # ------------------------------------------------------------------------
    def step(self, dt: float = 0.1) -> None:
        with self.lock:
            self.evacuation.tick(dt)
            if self.ros_node and hasattr(self.ros_node, 'publish_mission_status'):
                self.ros_node.publish_mission_status()

    # ------------------------------------------------------------------------
    # Обработчики конкретных состояний
    # ------------------------------------------------------------------------
    @staticmethod
    def _yaw_error(target: float, actual: float) -> float:
        return (target - actual + math.pi) % (2 * math.pi) - math.pi

    def _landmark_bearing(self) -> float:
        """Aim from the actual arrival pose to the semantic landmark's centre."""
        from brain.llm_client import load_arena
        movable = getattr(self.evacuation, 'movable_object', None)
        if movable is not None:
            dx = movable.position[0] - self.robot_x
            dy = movable.position[1] - self.robot_y
            if math.hypot(dx, dy) > 1e-6:
                return math.atan2(dy, dx)
        if (getattr(self.ros_node, 'bridge_reference', None) and self.current_waypoint
                and self.current_waypoint.cell == (4, 4)):
            return self.current_waypoint.yaw
        obj = self.evacuation.target_object
        if obj and getattr(self.command_interpretation, 'local_object_id', None):
            return math.atan2(obj.position[1] - self.robot_y, obj.position[0] - self.robot_x)
        arena = getattr(self.llm_client, 'arena', None) or load_arena()
        target = self.command_interpretation.target_landmark_id if self.command_interpretation else ''
        cells = arena.get('objects', {}).get(target, {}).get('cells', [])
        if cells:
            size = float(arena.get('cell_size_m', ARENA_CELL_SIZE))
            x = sum((cell[0] + 0.5) * size for cell in cells) / len(cells)
            y = sum((cell[1] + 0.5) * size for cell in cells) / len(cells)
            if math.hypot(x - self.robot_x, y - self.robot_y) > 1e-6:
                return math.atan2(y - self.robot_y, x - self.robot_x)
        # For a landmark without mapped cells, the approach pose supplies its viewing bearing.
        return self.current_waypoint.yaw if self.current_waypoint else self.robot_yaw

    def _scan_view_ready(self) -> bool:
        """Only accept a view after alignment, inside the landmark's sector."""
        return self.spin_phase == 'CHECK' and self._scan_in_sector()

    def _scan_in_sector(self) -> bool:
        return abs(self._yaw_error(self.robot_yaw, self.scan_center_yaw)) <= math.pi / 4

    def _handle_spin_and_scan(self, dt: float) -> None:
        """
        Пошаговый осмотр сектора 90° с биссектрисой в сторону ориентира.
        Четыре направления: -45°, -15°, +15°, +45° относительно биссектрисы.
        Каждый шаг:
          1. ROTATE: наведение по обратной связи yaw, не быстрее 0.4 рад/с.
          2. PAUSE: полная остановка на 2.0 сек для стабилизации камеры.
          3. CHECK: снимок и ожидание QR до 1.0 сек.
             - Наблюдение фигурки обрабатывается отдельно через /vision/observations.
             - Если нет: следующий шаг (spin_step += 1).
        Если все направления проверены без фигурки: следующая ячейка из waypoints_queue.
        Если все ячейки исчерпаны: возврат на базу [0.4, 0.4].
        """
        TURN_SPEED = 0.4  # рад/с
        total_wp = len(self.waypoints_queue) if self.waypoints_queue else 1
        # If the chassis drifts outside the sector, realign before taking another photo.
        if self.spin_phase in ('PAUSE', 'CHECK') and not self._scan_in_sector():
            self._publish_zero_velocity()
            self.spin_phase = 'ROTATE'
            self.spin_timer = 0.0
            self.qr_code_data = None
            return

        if self.spin_phase == "ROTATE":
            self.spin_timer += dt
            # Aim just inside each boundary so feedback convergence cannot stall outside it.
            edge = math.pi / 4 - self.SCAN_YAW_TOLERANCE / 2
            offset = max(-edge, min(edge, self.SCAN_OFFSETS[self.spin_step]))
            target = self.scan_center_yaw + offset
            error = self._yaw_error(target, self.robot_yaw)
            speed = max(-TURN_SPEED, min(TURN_SPEED, 1.5 * error))
            if self.mock_mode:
                change = math.copysign(min(abs(error), abs(speed) * dt), error)
                self.robot_yaw = self._yaw_error(self.robot_yaw + change, 0.0)
                error = self._yaw_error(target, self.robot_yaw)
            # Угол подтверждается обратной связью, таймаут не заменяет достижение цели.
            nominal_error = self._yaw_error(
                self.scan_center_yaw + self.SCAN_OFFSETS[self.spin_step], self.robot_yaw)
            if (abs(error) <= self.SCAN_YAW_TOLERANCE and
                    abs(nominal_error) <= self.SCAN_YAW_TOLERANCE and self._scan_in_sector()):
                self._publish_zero_velocity()
                self.spin_phase = "PAUSE"
                self.spin_timer = 0.0
                self._log(
                    "VISION",
                    f"Ячейка [{self.current_waypoint_idx + 1}/{total_wp}], "
                    f"направление {self.spin_step + 1}/4: наведение завершено. Стабилизация камеры 2.0с..."
                )
            elif self.spin_timer >= 12.0:
                self._publish_zero_velocity()
                self.spin_timer = 0.0
                self._log("ERROR", "Не удалось навестись в сектор ориентира за 12с. Осмотр приостановлен.")
                self.toggle_pause()
            elif not self.mock_mode and self.ros_node:
                self.ros_node.send_cmd_vel(0.0, speed)

        elif self.spin_phase == "PAUSE":
            self._publish_zero_velocity()
            self.spin_timer += dt
            if self.spin_timer >= self.SCAN_SETTLE_SECONDS:
                self.spin_phase = "CHECK"
                self.spin_timer = 0.0
                deg_turned = math.degrees(self.SCAN_OFFSETS[self.spin_step])
                self._log(
                    "VISION",
                    f"Ячейка [{self.current_waypoint_idx + 1}/{total_wp}], "
                    f"шаг {self.spin_step + 1}/4 ({deg_turned}°): остановка 2.0с выдержана. Делаем снимок и проверяем наличие фигурки..."
                )
                self._trigger_photo_snapshot()

        elif self.spin_phase == "CHECK":
            self._publish_zero_velocity()
            self.spin_timer += dt

            # Даем ноде QR-детектора 1.0с на обработку снимка перед переходом к следующему повороту
            if self.spin_timer < self.SCAN_CHECK_SECONDS and not self.mock_mode:
                return

            # QR не обнаружен — переход к следующему шагу осмотра
            self.spin_step += 1
            if self.spin_step >= len(self.SCAN_OFFSETS):
                looking_for_object = (self.command_interpretation and
                                      self.command_interpretation.local_object_id and
                                      self.evacuation.movable_object is None)
                missing = ('Перемещаемый объект не обнаружен' if looking_for_object
                           else 'Фигурка не обнаружена')
                self._log(
                    "VISION",
                    f"В ячейке [{self.current_waypoint_idx + 1}/{total_wp}] "
                    f"({self.current_waypoint.name}) {missing} в секторе 90°."
                )
                if self.current_waypoint_idx + 1 < len(self.waypoints_queue):
                    self._next_inspection()
                    if self.state == MissionState.NAVIGATING_TO_LANDMARK and self.current_waypoint:
                        self._log(
                            "NAV",
                            f"Переход к следующей ячейке поиска [{self.current_waypoint_idx + 1}/{len(self.waypoints_queue)}]: "
                            f"{self.current_waypoint.name} (X={self.current_waypoint.x:.2f}м, Y={self.current_waypoint.y:.2f}м)..."
                        )
                else:
                    if self.evacuation.expand_search_to_arena():
                        return
                    self._log("NAV", "Все ячейки проверены, QR-код не найден. Возврат на базу в стартовую ячейку [0.4, 0.4]...")
                    self.evacuation.return_home('Область поиска осмотрена; фигурка не найдена')
            else:
                self.spin_phase = "ROTATE"
                self.spin_start_yaw = self.robot_yaw
                self.spin_timer = 0.0

    def _handle_victim_search(self, dt: float) -> None:
        """Совместимость — делегирует в _handle_spin_and_scan."""
        self._handle_spin_and_scan(dt)

    def _handle_qr_reading(self, dt: float) -> None:
        """Ожидание результата отдельной ноды ijkbot_vision/qr_reader_node."""
        self._publish_zero_velocity()

    def _handle_mission_completion(self) -> None:
        """Фиксация успешной эвакуации и завершения миссии."""
        self.evacuation.finish()

    # ------------------------------------------------------------------------
    # Кинематика симулятора (Mock Differential Drive)
    # ------------------------------------------------------------------------
    def _step_mock_kinematics(self, dt: float) -> None:
        """Моделирование дифференциального движения со скоростью V <= 0.24 м/с."""
        wp = self.nav_waypoint or self.current_waypoint
        if not wp:
            return

        dx = wp.x - self.robot_x
        dy = wp.y - self.robot_y
        dist = math.hypot(dx, dy)
        target_yaw = math.atan2(dy, dx)

        yaw_diff = (target_yaw - self.robot_yaw + math.pi) % (2 * math.pi) - math.pi
        max_v = 0.24
        max_w = 0.8

        if dist > 0.05:
            if abs(yaw_diff) > 0.35:
                w = math.copysign(min(max_w, abs(yaw_diff) * 1.5), yaw_diff)
                v = 0.0
            else:
                v = min(max_v, dist * 1.2)
                w = math.copysign(min(max_w, abs(yaw_diff) * 1.2), yaw_diff)

            self.robot_yaw = (self.robot_yaw + w * dt) % (2 * math.pi)
            self.robot_x += v * math.cos(self.robot_yaw) * dt
            self.robot_y += v * math.sin(self.robot_yaw) * dt

            last_x, last_y = self.path_history[-1]
            if math.hypot(self.robot_x - last_x, self.robot_y - last_y) > 0.05:
                self.path_history.append((self.robot_x, self.robot_y))
        else:
            final_yaw_diff = (wp.yaw - self.robot_yaw + math.pi) % (2 * math.pi) - math.pi
            if abs(final_yaw_diff) > 0.08:
                w = math.copysign(min(max_w, abs(final_yaw_diff) * 1.5), final_yaw_diff)
                self.robot_yaw = (self.robot_yaw + w * dt) % (2 * math.pi)

    def _check_reached_waypoint(self, wp: Optional[Waypoint]) -> bool:
        if not wp:
            return False
        if not self.mock_mode:
            if not self.ros_node or self.ros_node.goal_status != GoalStatus.STATUS_SUCCEEDED:
                return False
        dist = math.hypot(wp.x - self.robot_x, wp.y - self.robot_y)
        yaw_diff = abs((wp.yaw - self.robot_yaw + math.pi) % (2 * math.pi) - math.pi)
        tol_dist = 0.06 if self.mock_mode else 0.15
        tol_yaw = 0.20 if self.mock_mode else 0.35

        # Проверка завершения цели через ActionClient Nav2
        action_succeeded = False
        if not self.mock_mode and self.ros_node and getattr(self.ros_node, "goal_status", None) == GoalStatus.STATUS_SUCCEEDED:
            if dist < 0.25:
                action_succeeded = True
            # Keep success until a new goal is issued; stationary confirmation may arrive later.

        # Для ячеек поиска (где выполняется осмотр сектора 90°), подъезда к пострадавшему
        # и эвакуации на базу [0.4, 0.4] конечная ориентация робота не имеет значения:
        # Nav2 RegulatedPurePursuitController отслеживает только (x, y) геометрию пути
        # и не разворачивает робота в произвольный угол целевой точки на финише.
        if self.state in [
            MissionState.NAVIGATING_TO_LANDMARK,
            MissionState.APPROACHING_VICTIM,
            MissionState.RETURNING_HOME,
        ]:
            return dist < tol_dist or action_succeeded

        return (dist < tol_dist and yaw_diff < tol_yaw) or action_succeeded

    # ------------------------------------------------------------------------
    # ROS 2 интеграция (публикация команд и целей)
    # ------------------------------------------------------------------------
    def robot_cell(self) -> Tuple[int, int]:
        return (math.floor(self.robot_x / ARENA_CELL_SIZE),
                math.floor(self.robot_y / ARENA_CELL_SIZE))

    def _order_waypoints_from_robot(self, waypoints: List[Waypoint]) -> List[Waypoint]:
        """Deduplicate by cell, drop unreachable waypoints, and order by shortest grid tour."""
        by_cell: Dict[Tuple[int, int], Waypoint] = {}
        for wp in waypoints:
            by_cell.setdefault(wp.cell, wp)
        start = self.robot_cell()
        reachable: List[Tuple[int, Tuple[int, int]]] = []
        for cell in by_cell:
            path = shortest_path(start, cell, self.blocked_cells)
            if path:
                reachable.append((len(path) - 1, cell))
        if not reachable:
            return []
        if len(reachable) > 8:
            reachable.sort(key=lambda item: (item[0], item[1]))
            reachable = reachable[:8]
        ordered_cells = order_inspection_cells(start, [cell for _, cell in reachable], self.blocked_cells)
        return [by_cell[cell] for cell in ordered_cells]

    def _publish_goal_pose(self, wp: Optional[Waypoint]) -> None:
        """Follow adjacent free cells; Nav2 handles metric obstacle clearance."""
        if wp is None:
            return
        if self.state == MissionState.APPROACHING_VICTIM:
            # Approach is validated by the metric costmap and victim clearance checker.
            path = shortest_path(self.robot_cell(), wp.cell, self.blocked_cells)
            if path:
                self.route_cells = path
                self.route_index = 1 if len(path) > 1 else 0
            else:
                self.route_cells = [wp.cell]
                self.route_index = 0
            self._send_route_cell(wp)
            return
        self.route_cells = shortest_path(self.robot_cell(), wp.cell, self.blocked_cells)
        self.route_index = 1 if len(self.route_cells) > 1 else 0
        if not self.route_cells:
            self._log('ERROR', f'Нет безопасного пути в {wp.cell}; миссия приостановлена')
            self.toggle_pause()
            return
        self._send_route_cell(wp)

    def _send_route_cell(self, target_wp: Optional[Waypoint] = None) -> None:
        cell = self.route_cells[self.route_index]
        last = self.route_index == len(self.route_cells) - 1
        self.nav_waypoint = (target_wp or self.current_waypoint) if last else Waypoint(
            (cell[0] + .5) * ARENA_CELL_SIZE, (cell[1] + .5) * ARENA_CELL_SIZE,
            cell=cell, name=f'Транзит {cell}')
        if self.ros_node and ROS2_AVAILABLE and hasattr(self.ros_node, 'send_nav_goal'):
            try:
                wp = self.nav_waypoint
                if wp is not None:
                    self.ros_node.send_nav_goal(wp.x, wp.y, wp.yaw)
            except Exception as exc:
                if self.mock_mode:
                    self._log('WARN', f'Ошибка отправки цели Nav2: {exc}')
                else:
                    self._log('ERROR', f'Ошибка отправки цели Nav2: {exc}')
                    self.toggle_pause()

    def _route_arrived(self) -> bool:
        if (self.current_waypoint is not None
                and self.nav_waypoint is not self.current_waypoint
                and self._check_reached_waypoint(self.current_waypoint)):
            return True
        if not self._check_reached_waypoint(self.nav_waypoint or self.current_waypoint):
            return False
        if self.route_cells and self.route_index + 1 < len(self.route_cells):
            self.route_index += 1
            self._send_route_cell()
            return False
        return True

    def mark_blocked_cells(self, cells) -> None:
        """Latch obstacles until mission reset and replan from the current cell."""
        with self.lock:
            added = set(cells) - self.blocked_cells
            if not added:
                return
            self.blocked_cells.update(added)
            self.dynamic_blocked_cells.update(added)
            self._log('NAV', f'Исключены занятые клетки: {sorted(added)}')
            if self.state not in (MissionState.NAVIGATING_TO_LANDMARK,
                                  MissionState.RETURNING_HOME, MissionState.APPROACHING_VICTIM):
                return
            if self.robot_cell() in added:
                self._log('ERROR', 'Препятствие в текущей клетке: остановка для проверки')
                self.toggle_pause()
                return
            if not added.intersection(self.route_cells[self.route_index:]):
                return
            self._cancel_nav_goal()
            self._publish_zero_velocity()
            if self.state == MissionState.RETURNING_HOME:
                if self.evacuation.home is None:
                    self.evacuation.return_home(self.evacuation.reason or 'Перепланирование возврата')
                else:
                    self._publish_goal_pose(self.evacuation.home)
            elif self.state == MissionState.APPROACHING_VICTIM:
                self.state = MissionState.SEARCHING_VICTIM
                self.evacuation.request_paths()
            else:
                self._next_inspection(include_current=True)

    def _next_inspection(self, include_current: bool = False) -> None:
        if not self.waypoints_queue:
            if (include_current and self.current_waypoint is not None
                    and shortest_path(self.robot_cell(), self.current_waypoint.cell, self.blocked_cells)):
                self.state = MissionState.NAVIGATING_TO_LANDMARK
                self._publish_goal_pose(self.current_waypoint)
                return
            if self.evacuation.expand_search_to_arena():
                return
            self.evacuation.return_home('Все доступные точки осмотрены или заблокированы')
            return
        index = self.current_waypoint_idx + (0 if include_current else 1)
        prefix = list(self.waypoints_queue[:index])
        remaining = list(self.waypoints_queue[index:])
        reordered = self._order_waypoints_from_robot(remaining)
        reachable_cells = {wp.cell for wp in reordered}
        for wp in remaining:
            if wp.cell not in reachable_cells:
                self._log('NAV', f'Пропуск недоступной точки {wp.cell}')
        self.waypoints_queue = prefix + reordered
        if not reordered:
            if self.evacuation.expand_search_to_arena():
                return
            self.evacuation.return_home('Все доступные точки осмотрены или заблокированы')
            return
        self.current_waypoint_idx = index
        self.current_waypoint = self.waypoints_queue[index]
        self.state = MissionState.NAVIGATING_TO_LANDMARK
        self._publish_goal_pose(self.current_waypoint)

    def _publish_zero_velocity(self) -> None:
        if self.ros_node and ROS2_AVAILABLE:
            try:
                if self.state == MissionState.EMERGENCY_STOP and hasattr(self.ros_node, "send_emergency_stop"):
                    self.ros_node.send_emergency_stop()
                elif hasattr(self.ros_node, "send_cmd_vel"):
                    self.ros_node.send_cmd_vel(0.0, 0.0)
            except Exception:
                pass

    def _trigger_photo_snapshot(self) -> None:
        if self.ros_node and hasattr(self.ros_node, "trigger_photo_snapshot"):
            try:
                self.ros_node.trigger_photo_snapshot()
            except Exception as e:
                self._log("WARN", f"Ошибка отправки триггера фотосъемки: {e}")

    # ------------------------------------------------------------------------
    # Экспорт и сохранение протокола
    # ------------------------------------------------------------------------
    def export_protocol_dict(self) -> Dict[str, Any]:
        with self.lock:
            return {
                "document": "Протокол и хронология событий миссии IJKbot",
                "competition": "Кубок РТК Высшая Лига — Хакатон «Эвакуация» (Ижевск)",
                "timestamp": datetime.now().isoformat(),
                "attempt": self.evacuation.protocol(),
                "blocked_cells": sorted(self.blocked_cells),
                "dynamic_blocked_cells": sorted(self.dynamic_blocked_cells),
                "route_cells": self.route_cells,
                "inspection_cells": [wp.cell for wp in self.inspection_waypoints],
                "task_text": self.current_task_text,
                "command_interpretation": self.command_interpretation.to_dict() if self.command_interpretation else None,
                "execution_status": {
                    "llm_parsed": self.llm_parsed,
                    "victim_found": self.victim_found,
                    "qr_scanned": self.qr_scanned,
                    "evacuated_home": self.evacuated_home,
                    "final_state": self.state.value,
                },
                "person_detector_status": self.person_detector_status,
                "qr_code_data": self.qr_code_data,
                "latest_qr_text": self.latest_qr_text,
                "latest_qr_received_at": self.latest_qr_received_at,
                "has_qr_snapshot": self.latest_qr_image_bytes is not None,
                "has_victim_snapshot": self.latest_victim_image_bytes is not None,
                "chronology": [asdict(l) for l in self.logs]
            }

    def export_protocol_json(self) -> str:
        return json.dumps(self.export_protocol_dict(), ensure_ascii=False, indent=2)

    def save_protocol_to_disk(self) -> Optional[str]:
        """Сохранение протокола в директорию log/."""
        try:
            log_dir = Path(os.environ.get("IJKBOT_LOG_DIR", Path.cwd() / "log"))
            log_dir.mkdir(parents=True, exist_ok=True)
            ts = datetime.now().strftime("%Y%m%d_%H%M%S")
            file_path = log_dir / f"protocol_{ts}_{self.evacuation.attempt_id or 'preparation'}.json"
            file_path.write_text(self.export_protocol_json(), encoding="utf-8")
            return str(file_path)
        except Exception as e:
            print(f"[PROTOCOL] Ошибка сохранения протокола на диск: {e}")
            return None


# ============================================================================
# 3. ROS 2 НОДА ДЛЯ MISSION_SM
# ============================================================================

class MissionROSNode:
    """Обёртка ROS 2 узла для связи State Machine с Nav2, драйвером и топиками."""

    def __init__(self, sm: MissionStateMachine):
        self.sm = sm
        self.node: Optional[Any] = None
        self.cmd_vel_pub: Optional[Any] = None
        self.cmd_vel_sm_pub: Optional[Any] = None
        self.cmd_vel_emergency_pub: Optional[Any] = None
        self.goal_pub: Optional[Any] = None
        self.nav_action_client: Optional[Any] = None
        self.current_goal_handle: Optional[Any] = None
        self.goal_status: Optional[Any] = None
        self.tf_buffer: Optional[Any] = None
        self.tf_listener: Optional[Any] = None
        self.state_pub: Optional[Any] = None
        self.photo_trigger_pub: Optional[Any] = None

        self._nav_goal_seq: int = 0
        self._nav_goal_pending: bool = False
        self._desired_goal = None
        self._cancel_requested = False
        self._canceling_goal: bool = False
        self.last_odom_received_at: Optional[float] = None
        self.terrain_status: Optional[tuple[float, dict]] = None
        self.bridge_reference = None
        self.bridge_action_client = None
        self.bridge_stage = None
        self.bridge_route = None
        self.bridge_options = []
        self.bridge_destination = None
        self.bridge_stopped = None

        if ROS2_AVAILABLE:
            try:
                if not rclpy.ok():
                    rclpy.init()
                self.node = Node("mission_state_machine")
                if reference := os.environ.get('IJKBOT_BRIDGE_REFERENCE'):
                    with Path(reference).open() as stream:
                        data = json.load(stream)
                    if data['arena_version'] != sm.llm_client.arena['version']:
                        raise ValueError('Эталон мостов не соответствует карте миссии')
                    self.bridge_reference = data
                    self.bridge_action_client = ActionClient(self.node, FollowPath, '/follow_path')

                from brain.mission_navigation import MissionNavigation
                self.navigation = MissionNavigation(self)
                self.node.create_subscription(RosString, '/vision/observations', self._observation_callback, 10)
                self.node.create_subscription(RosString, '/vision/person_detector/status', self._person_detector_status_callback, 10)
                self.node.create_subscription(RosString, '/vision/detector/classes', self._detector_classes_callback, 10)
                self.node.create_subscription(RosString, '/terrain/status', self._terrain_status_callback, 10)
                self.protocol_pub = self.node.create_publisher(RosString, '/mission/protocol', 10)
                self.attempt_pub = self.node.create_publisher(RosString, '/mission/attempt_id', 10)

                # Публикаторы скоростей для twist_mux (/cmd_vel_sm, /cmd_vel_emergency)
                self.cmd_vel_sm_pub = self.node.create_publisher(Twist, "/cmd_vel_sm", 10)
                self.cmd_vel_emergency_pub = self.node.create_publisher(Twist, "/cmd_vel_emergency", 10)
                self.cmd_vel_pub = self.cmd_vel_sm_pub

                # TF2 буфер и слушатель для отслеживания трансформа map -> base_footprint
                if TF2_AVAILABLE:
                    self.tf_buffer = Buffer()
                    self.tf_listener = TransformListener(self.tf_buffer, self.node)

                # Nav2 ActionClient для NavigateToPose
                if ActionClient is not None and NAV2_ACTION_AVAILABLE:
                    try:
                        self.nav_action_client = ActionClient(self.node, NavigateToPose, '/navigate_to_pose')
                    except Exception as e:
                        self.nav_action_client = None
                        self.sm._log("WARN", f"Не удалось инициализировать ActionClient NavigateToPose: {e}")
                else:
                    self.nav_action_client = None

                self.node.declare_parameter('goal_topic', '/goal_pose')
                self.goal_pub = self.node.create_publisher(
                    PoseStamped, self.node.get_parameter('goal_topic').value, 10)
                self.state_pub = self.node.create_publisher(RosString, "/mission/state", 10)
                self.photo_trigger_pub = self.node.create_publisher(RosBool, "/vision/take_photo", 10)

                # Подписки на сенсоры и топики
                self.node.create_subscription(Odometry, "/odom", self._odom_callback, 10)
                self.node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._amcl_callback, 10)
                self.node.create_subscription(RosString, "/victim_status", self._qr_callback, 10)
                self.node.create_subscription(CompressedImage, "/vision/qr/image/compressed", self._qr_image_callback, 10)
                self.node.create_subscription(
                    CompressedImage, "/vision/victim/image/compressed", self._victim_image_callback, 10
                )
                self.node.create_subscription(RosBool, "/victim_detected", self._victim_detected_callback, 10)
                self.node.create_subscription(RosBool, "/vision/qr/detected", self._qr_detected_callback, 10)
                self.node.create_subscription(RosString, "/mission/judge_task", self._judge_task_callback, 10)
                self.node.create_subscription(RosBool, '/mission/start', lambda msg: self.sm.start_mission() if msg.data else None, 10)
                self.node.create_subscription(RosBool, "/emergency_stop", self._estop_callback, 10)

                self.sm.ros_node = self
                self.node.get_logger().info("MissionROSNode успешно запущен")
            except Exception as e:
                print(f"[ROS2] Ошибка запуска ROS 2 ноды: {e}")

    def _terrain_status_callback(self, msg: Any) -> None:
        try:
            status = json.loads(msg.data)
            if isinstance(status, dict):
                self.terrain_status = (time.monotonic(), status)
        except ValueError:
            pass

    def _person_detector_status_callback(self, msg: Any) -> None:
        status = (getattr(msg, 'data', '') or '').strip()
        if not status:
            return
        with self.sm.lock:
            prev = getattr(self.sm, 'person_detector_status', 'unknown')
            if status != prev:
                self.sm.person_detector_status = status
                level = 'VISION' if status == 'ready' else 'WARN'
                self.sm._log(level, f'Статус детектора пострадавшего: {status}')

    def _detector_classes_callback(self, msg: Any) -> None:
        try:
            data = json.loads(msg.data)
            classes = data.get('classes', [])
            if not isinstance(classes, list) or not all(isinstance(item, str) for item in classes):
                return
            with self.sm.lock:
                self.sm.detector_classes = set(classes)
                self.sm.detector_classes_ready = data.get('ready') is True
                self.sm.detector_classes_at = time.monotonic()
        except (ValueError, TypeError, AttributeError):
            pass

    def _observation_callback(self, msg: Any) -> None:
        try:
            with self.sm.lock:
                now = ros_time_seconds(self.node.get_clock().now())
                if now is not None:
                    self.sm.evacuation.observe(json.loads(msg.data), now)
        except (ValueError, TypeError, KeyError) as error:
            self.sm._log('WARN', f'Наблюдение отклонено: {error}')

    def plan_cells(self, attempt_id: str) -> None:
        self.navigation.plan_cells(attempt_id)

    def plan_home(self, attempt_id: str) -> None:
        self.navigation.plan_home(attempt_id)

    def has_fresh_odometry(self, max_age: float = 0.5) -> bool:
        """Проверить, что колёсная одометрия поступает в реальном времени."""
        received_at = self.last_odom_received_at
        return received_at is not None and time.monotonic() - received_at <= max_age

    def update_pose_from_tf(self) -> bool:
        """Определение позы робота на карте через TF2 lookup_transform('map', 'base_footprint')."""
        if not ROS2_AVAILABLE or not self.node or self.tf_buffer is None:
            return False
        try:
            t = self.tf_buffer.lookup_transform(
                'map',
                'base_footprint',
                rclpy.time.Time()
            )
            stamp = t.header.stamp.sec + t.header.stamp.nanosec / 1e9
            now = ros_time_seconds(self.node.get_clock().now())
            if now is None or now - stamp > .5:
                return False
            with self.sm.lock:
                self.sm.robot_x = t.transform.translation.x
                self.sm.robot_y = t.transform.translation.y
                q = t.transform.rotation
                siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
                cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
                self.sm.robot_yaw = math.atan2(siny_cosp, cosy_cosp)
                if not self.sm.path_history or math.hypot(
                    self.sm.robot_x - self.sm.path_history[-1][0],
                    self.sm.robot_y - self.sm.path_history[-1][1]
                ) > 0.05:
                    self.sm.path_history.append((self.sm.robot_x, self.sm.robot_y))
            return True
        except Exception:
            return False

    def _amcl_callback(self, msg: Any) -> None:
        with self.sm.lock:
            if not self.sm.mock_mode:
                self.sm.robot_x = msg.pose.pose.position.x
                self.sm.robot_y = msg.pose.pose.position.y
                q = msg.pose.pose.orientation
                siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
                cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
                self.sm.robot_yaw = math.atan2(siny_cosp, cosy_cosp)
                if not self.sm.path_history or math.hypot(
                    self.sm.robot_x - self.sm.path_history[-1][0],
                    self.sm.robot_y - self.sm.path_history[-1][1]
                ) > 0.05:
                    self.sm.path_history.append((self.sm.robot_x, self.sm.robot_y))

    def _odom_callback(self, msg: Any) -> None:
        with self.sm.lock:
            if self.sm.mock_mode:
                return
        self.last_odom_received_at = time.monotonic()
        with self.sm.lock:
            if hasattr(msg, 'twist'):
                v = msg.twist.twist
                self.sm.evacuation.odometry(v.linear.x, v.linear.y, v.angular.z)

        # Попытка получить координаты из TF2 map -> base_footprint
        if self.update_pose_from_tf():
            return

        # Fallback при отсутствии TF2: учет смещения стартовой точки на карте и начального угла
        with self.sm.lock:
            init_x = getattr(self.sm, 'initial_x', 0.4)
            init_y = getattr(self.sm, 'initial_y', 0.4)
            init_yaw = getattr(self.sm, 'initial_yaw', 0.0)
            cos_y = math.cos(init_yaw)
            sin_y = math.sin(init_yaw)
            ox = msg.pose.pose.position.x
            oy = msg.pose.pose.position.y
            self.sm.robot_x = init_x + ox * cos_y - oy * sin_y
            self.sm.robot_y = init_y + ox * sin_y + oy * cos_y
            q = msg.pose.pose.orientation
            siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
            self.sm.robot_yaw = math.atan2(siny_cosp, cosy_cosp) + init_yaw
            if not self.sm.path_history or math.hypot(
                self.sm.robot_x - self.sm.path_history[-1][0],
                self.sm.robot_y - self.sm.path_history[-1][1]
            ) > 0.05:
                self.sm.path_history.append((self.sm.robot_x, self.sm.robot_y))

    def _victim_detected_callback(self, msg: Any) -> None:
        # Coordinates and stamped evidence arrive through /vision/observations.
        pass

    def _qr_detected_callback(self, msg: Any) -> None:
        # Presence of a QR is independent of victim evidence.
        pass

    def _judge_task_callback(self, msg: Any) -> None:
        text = msg.data.strip()
        if not text:
            return
        with self.sm.lock:
            if self.sm.state not in (MissionState.PREPARATION, MissionState.READY_TO_START, MissionState.MISSION_COMPLETE):
                self.sm._log('WARN', 'Новое задание отклонено во время попытки')
                return
            pending = getattr(self, '_llm_thread', None)
            if pending is not None and pending.is_alive():
                return
            self.sm.set_task_description(text)
            def interpret():
                try:
                    self.sm.parse_task_with_llm()
                except Exception as error:
                    self.sm._log('ERROR', f'Ошибка интерпретации задания: {error}')
            self._llm_thread = threading.Thread(target=interpret, daemon=True)
            self._llm_thread.start()

    def _qr_callback(self, msg: Any) -> None:
        with self.sm.lock:
            self.sm.evacuation.qr(msg.data, time.monotonic())

    def _qr_image_callback(self, msg: Any) -> None:
        try:
            data = bytes(msg.data)
            if not data.startswith(b'\xff\xd8') or len(data) > 2_000_000:
                return
            with self.sm.lock:
                header = msg.header.stamp
                captured = header.sec + header.nanosec / 1e9
                now = ros_time_seconds(self.node.get_clock().now())
                if now is None:
                    return
                if self.sm.state == MissionState.READING_QR:
                    started = self.sm.evacuation.qr_source_started
                    if (self.sm.evacuation.has_qr_evidence() or started is None
                            or captured < started or not 0 <= now-captured <= 1):
                        return
                    self.sm.evacuation.qr_image_stamp = time.monotonic()
                    self.sm.latest_qr_image_bytes = data
                    self.sm.latest_qr_image_b64 = base64.b64encode(data).decode('ascii')
                    return
                if 0 <= now - captured <= self.sm.evacuation.pre_read_qr_max_age_sec:
                    self.sm.evacuation.cache_qr_image(data, time.monotonic(), source_stamp=captured)
        except Exception as e:
            self.sm._log("WARN", f"Ошибка обработки снимка QR: {e}")

    def _victim_image_callback(self, msg: Any) -> None:
        try:
            data = bytes(msg.data)
            if not data:
                return
            with self.sm.lock:
                self.sm.latest_victim_image_bytes = data
                self.sm.latest_victim_image_b64 = base64.b64encode(data).decode('ascii')
        except Exception as e:
            self.sm._log("WARN", f"Ошибка обработки снимка пострадавшего: {e}")

    def _estop_callback(self, msg: Any) -> None:
        if msg.data:
            self.send_emergency_stop()
            self.sm.trigger_emergency_stop()

    def publish_mission_status(self) -> None:
        if self.state_pub:
            s_msg = RosString()
            s_msg.data = self.sm.state.value
            self.state_pub.publish(s_msg)
            self.attempt_pub.publish(RosString(data=self.sm.evacuation.attempt_id))
            now = time.monotonic()
            if now - getattr(self, '_last_protocol_at', 0.) >= 1.:
                self.protocol_pub.publish(RosString(data=self.sm.export_protocol_json()))
                self._last_protocol_at = now

    def send_cmd_vel(self, linear_x: float, angular_z: float) -> None:
        if not all(math.isfinite(v) for v in (linear_x, angular_z)):
            linear_x = angular_z = 0.0
        if abs(linear_x) > 1e-4 or abs(angular_z) > 1e-4:
            if (getattr(self, 'current_goal_handle', None) is not None
                    or getattr(self, '_nav_goal_pending', False)):
                if hasattr(self, 'cancel_nav_goal'):
                    self.cancel_nav_goal()
                else:
                    MissionROSNode.cancel_nav_goal(self)
        target_pub = self.cmd_vel_sm_pub or self.cmd_vel_pub
        if target_pub:
            msg = Twist()
            msg.linear.x = max(-0.25, min(0.25, float(linear_x)))
            msg.angular.z = float(angular_z)
            target_pub.publish(msg)

    def send_emergency_stop(self) -> None:
        """Отправка нулевой скорости в топик /cmd_vel_emergency (приоритет 100 в twist_mux)."""
        if hasattr(self, 'cancel_nav_goal'):
            self.cancel_nav_goal()
        else:
            MissionROSNode.cancel_nav_goal(self)
        if self.cmd_vel_emergency_pub:
            msg = Twist()
            msg.linear.x = 0.0
            msg.angular.z = 0.0
            self.cmd_vel_emergency_pub.publish(msg)

    def _check_odom_ready(self) -> bool:
        if self.sm.mock_mode:
            return True
        check = getattr(self, 'has_fresh_odometry', None)
        if callable(check):
            return check()
        return MissionROSNode.has_fresh_odometry(self)

    def send_nav_goal(self, x: float, y: float, yaw: float, *, bridge_segment: bool = False) -> None:
        """Отправка цели в Nav2 через ActionClient NavigateToPose или fallback в топик /goal_pose."""
        check = getattr(self, "has_fresh_odometry", None)
        if not self.sm.mock_mode and callable(check) and not check():
            self.sm._log("ERROR", "Нет свежей одометрии /odom: цель Nav2 не отправлена")
            return
        with self.sm.lock:
            if not bridge_segment and getattr(self, 'bridge_reference', None):
                from brain.bridge_route import route_options

                if not self.update_pose_from_tf():
                    self._pause_bridge('Для нового маршрута нужна подтверждённая поза на ровной площадке')
                    return
                start = self.sm.robot_x, self.sm.robot_y
                if self.bridge_stopped:
                    safe_poses = (self.bridge_stopped.entry, self.bridge_stopped.exit,
                                  self.bridge_reference['start_pose'][:2])
                    if all(math.dist(start, pose) > .05 for pose in safe_poses):
                        self._pause_bridge('После остановки на мосту движение доступно с ровной площадки')
                        return
                    self.bridge_stopped = None
                routes = route_options(self.bridge_reference, start, (x, y))
                if routes:
                    self.bridge_options = routes
                    self.bridge_destination = (x, y, yaw)
                    self._approach_bridge()
                    return
            MissionROSNode._send_pose_goal(self, x, y, yaw)

    def _send_pose_goal(self, x: float, y: float, yaw: float) -> None:
        """Serialize replacement goals after the previous action's terminal result."""
        with self.sm.lock:
            if not all(math.isfinite(v) for v in (x, y, yaw)):
                raise ValueError('Navigation coordinates must be finite')
            if not MissionROSNode._check_odom_ready(self):
                self.sm._log('ERROR', 'Нет свежей одометрии /odom')
                return
            if self.nav_action_client is None:
                if (getattr(self, 'current_goal_handle', None) is not None
                        or getattr(self, '_nav_goal_pending', False)):
                    MissionROSNode.cancel_nav_goal(self)
                self._desired_goal = None
                if getattr(self, 'goal_pub', None) and getattr(self, 'node', None):
                    msg = PoseStamped()
                    msg.header.frame_id = 'map'
                    msg.header.stamp = self.node.get_clock().now().to_msg()
                    msg.pose.position.x = float(x)
                    msg.pose.position.y = float(y)
                    msg.pose.position.z = 0.0
                    msg.pose.orientation.z = math.sin(yaw / 2.0)
                    msg.pose.orientation.w = math.cos(yaw / 2.0)
                    self.goal_status = None
                    self.goal_pub.publish(msg)
                elif not self.sm.mock_mode:
                    self.sm._log('ERROR', 'Nav2 ActionServer и /goal_pose недоступны; цель не отправлена')
                    MissionROSNode._navigation_failed(self)
                return
            self._desired_goal = (x, y, yaw)
            handle = getattr(self, 'current_goal_handle', None)
            if handle is not None and not hasattr(handle, 'get_result_async'):
                # Mock goal handles do not emit terminal result futures, so replace immediately.
                self.current_goal_handle = None
                self._canceling_goal = False
                self._cancel_requested = False
                if not MissionROSNode._safe_cancel_handle(self, handle):
                    self._desired_goal = None
                    return
                if not getattr(self, '_nav_goal_pending', False):
                    MissionROSNode._dispatch_desired_goal(self)
                    return
            if (getattr(self, 'current_goal_handle', None) is not None
                    or getattr(self, '_nav_goal_pending', False)
                    or getattr(self, '_canceling_goal', False)):
                MissionROSNode._request_cancel(self)
                return
            MissionROSNode._dispatch_desired_goal(self)

    def _dispatch_desired_goal(self, from_callback: bool = False) -> None:
        desired = getattr(self, '_desired_goal', None)
        if desired is None:
            return
        if self.sm.state in (MissionState.EMERGENCY_STOP, MissionState.PAUSED) or (
            from_callback and self.sm.state not in (
                MissionState.NAVIGATING_TO_LANDMARK,
                MissionState.APPROACHING_VICTIM,
                MissionState.RETURNING_HOME,
            )
        ):
            self._desired_goal = None
            return
        if not MissionROSNode._check_odom_ready(self):
            MissionROSNode._navigation_failed(self)
            return
        self._desired_goal = None
        if not self.nav_action_client:
            self.sm._log('ERROR', 'Nav2 ActionServer недоступен; цель не отправлена')
            MissionROSNode._navigation_failed(self)
            return
        is_ready = (
            self.nav_action_client.server_is_ready()
            if hasattr(self.nav_action_client, 'server_is_ready')
            else True
        )
        if not is_ready:
            self.sm._log('ERROR', 'Nav2 ActionServer недоступен; цель не отправлена')
            MissionROSNode._navigation_failed(self)
            return
        x, y, yaw = desired
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        self.goal_status = None
        self._nav_goal_pending = True
        self._cancel_requested = False
        self._canceling_goal = False
        self._nav_goal_seq = getattr(self, '_nav_goal_seq', 0) + 1
        seq = self._nav_goal_seq
        try:
            future = self.nav_action_client.send_goal_async(goal)
            if future is not None and hasattr(future, 'add_done_callback'):
                cb = getattr(self, '_goal_response_callback', None)
                future.add_done_callback(
                    lambda f, s=seq: cb(f, s) if cb else MissionROSNode._goal_response_callback(self, f, s)
                )
        except Exception as exc:
            self._nav_goal_pending = False
            self.sm._log('ERROR', f'Ошибка отправки Nav2: {exc}')
            MissionROSNode._navigation_failed(self)

    def _pause_bridge(self, reason):
        self.cancel_nav_goal()
        self.goal_status = None
        self.sm.previous_state = self.sm.state
        self.sm.state = MissionState.PAUSED
        self.sm.evacuation.reason = reason
        self.sm._publish_zero_velocity()
        self.sm._log('ERROR', reason)

    def _approach_bridge(self):
        if not self.bridge_options:
            self._pause_bridge('Доступные въезды на мост перекрыты')
            return
        self.bridge_route = self.bridge_options.pop(0)
        self.bridge_stage = 'approach'
        route = self.bridge_route
        self.sm._log('NAV', f'Подъезд к мосту {route.identifier}')
        self.send_nav_goal(*route.entry, route.yaw, bridge_segment=True)

    def _follow_bridge(self):
        route = self.bridge_route
        if not self.bridge_action_client.server_is_ready():
            self._pause_bridge('Nav2 FollowPath для моста недоступен')
            return
        goal = FollowPath.Goal()
        goal.path = NavPath()
        goal.path.header.frame_id = 'map'
        goal.path.header.stamp = self.node.get_clock().now().to_msg()
        for x, y, yaw in route.poses():
            pose = PoseStamped()
            pose.header = goal.path.header
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            goal.path.poses.append(pose)
        goal.controller_id = 'CrossBridge'
        goal.goal_checker_id = 'bridge_goal_checker'
        goal.progress_checker_id = 'progress_checker'
        self.bridge_stage = 'crossing'
        self._cancel_requested = False
        self._canceling_goal = False
        self.goal_status = None
        self._nav_goal_seq += 1
        seq = self._nav_goal_seq
        self._nav_goal_pending = True
        self.sm._log('NAV', f'Проезд моста {route.identifier} по измеренной оси')
        try:
            future = self.bridge_action_client.send_goal_async(goal)
            future.add_done_callback(lambda f, s=seq: self._goal_response_callback(f, s))
        except Exception as error:
            self._nav_goal_pending = False
            self.sm._log('WARN', str(error))
            self._finish_bridge_segment(GoalStatus.STATUS_ABORTED)

    def _finish_bridge_segment(self, status):
        stage = getattr(self, 'bridge_stage', None)
        if stage is None:
            return
        self.goal_status = None
        route = self.bridge_route
        pose_ready = self.has_fresh_odometry() and self.update_pose_from_tf()
        if not pose_ready:
            self._pause_bridge('Потеря позы на маршруте через мост')
            return
        position = self.sm.robot_x, self.sm.robot_y
        if stage == 'approach':
            aligned = abs(self.sm._yaw_error(route.yaw, self.sm.robot_yaw)) <= .15
            if status == GoalStatus.STATUS_SUCCEEDED and aligned and math.dist(position, route.entry) <= .05:
                self._follow_bridge()
            else:
                self._approach_bridge()
        elif status == GoalStatus.STATUS_SUCCEEDED and math.dist(position, route.exit) <= .05:
            target = self.bridge_destination
            self.sm._log('NAV', f'Съезд с моста {route.identifier} подтверждён')
            self.bridge_stage = None
            self.send_nav_goal(*target, bridge_segment=True)
        elif math.dist(position, route.entry) <= .05:
            self._approach_bridge()
        else:
            terrain = self.terrain_status
            reason = terrain[1].get('reason') if terrain and time.monotonic()-terrain[0] <= 1 else None
            self._pause_bridge(f'Остановка на мосту {route.identifier}. {reason or "Проезд прерван"}')

    def _goal_response_callback(self, future: Any, seq: Optional[int] = None) -> None:
        with self.sm.lock:
            try:
                handle = future.result()
                cur_seq = getattr(self, '_nav_goal_seq', 0)
                is_current = (seq is None or seq == cur_seq)
                if is_current:
                    self._nav_goal_pending = False
                cancel_req = getattr(self, '_cancel_requested', False)
                if not handle.accepted:
                    if is_current and not cancel_req:
                        self.sm._log('ERROR', 'Nav2 отклонил цель')
                        MissionROSNode._navigation_failed(self)
                    else:
                        if is_current:
                            self._cancel_requested = False
                        if not getattr(self, '_canceling_goal', False):
                            MissionROSNode._dispatch_desired_goal(self, from_callback=True)
                    return
                stale = (
                    not is_current
                    or cancel_req
                    or self.sm.state not in (
                        MissionState.NAVIGATING_TO_LANDMARK,
                        MissionState.APPROACHING_VICTIM,
                        MissionState.RETURNING_HOME,
                    )
                )
                if stale:
                    if is_current:
                        self._cancel_requested = False
                    if hasattr(handle, 'get_result_async'):
                        result_future = handle.get_result_async()
                        if result_future is not None and hasattr(result_future, 'add_done_callback'):
                            self._canceling_goal = True
                            cb = getattr(self, '_goal_result_callback', None)
                            result_future.add_done_callback(
                                lambda res, s=seq: cb(res, s) if cb else MissionROSNode._goal_result_callback(self, res, s)
                            )
                    MissionROSNode._safe_cancel_handle(self, handle)
                    if not getattr(self, '_canceling_goal', False) and is_current:
                        MissionROSNode._dispatch_desired_goal(self, from_callback=True)
                    return
                self.current_goal_handle = handle
                if hasattr(handle, 'get_result_async'):
                    result_future = handle.get_result_async()
                    if result_future is not None and hasattr(result_future, 'add_done_callback'):
                        cb = getattr(self, '_goal_result_callback', None)
                        result_future.add_done_callback(
                            lambda res, s=seq: cb(res, s) if cb else MissionROSNode._goal_result_callback(self, res, s)
                        )
            except Exception as exc:
                self._nav_goal_pending = False
                self.sm._log('ERROR', f'Ошибка ответа Nav2: {exc}')
                MissionROSNode._navigation_failed(self)

    def _goal_result_callback(self, future: Any, seq: Optional[int] = None) -> None:
        with self.sm.lock:
            cur_seq = getattr(self, '_nav_goal_seq', 0)
            canceling = getattr(self, '_canceling_goal', False)
            if seq is not None and seq != cur_seq:
                if (canceling
                        and getattr(self, 'current_goal_handle', None) is None
                        and not getattr(self, '_nav_goal_pending', False)):
                    try:
                        future.result()
                    except Exception:
                        pass
                    self._canceling_goal = False
                    self._cancel_requested = False
                    MissionROSNode._dispatch_desired_goal(self, from_callback=True)
                return
            try:
                result = future.result()
                canceled = getattr(self, '_cancel_requested', False) or canceling
                self.current_goal_handle = None
                self._nav_goal_pending = False
                self._cancel_requested = False
                self._canceling_goal = False
                self.goal_status = None if canceled else result.status
                if not canceled and getattr(getattr(result, 'result', None), 'error_code', 0):
                    self.goal_status = GoalStatus.STATUS_ABORTED
                self.sm._log('NAV', f'Nav2 завершён: {result.status}')
                if not canceled and getattr(self, 'bridge_stage', None):
                    self._finish_bridge_segment(self.goal_status)
                MissionROSNode._dispatch_desired_goal(self, from_callback=True)
            except Exception as exc:
                self._canceling_goal = False
                self._cancel_requested = False
                self.current_goal_handle = None
                self._nav_goal_pending = False
                self.sm._log('ERROR', f'Ошибка результата Nav2: {exc}')
                MissionROSNode._navigation_failed(self)

    def _safe_cancel_handle(self, handle: Any) -> bool:
        """Cancel an action handle, attaching a callback only when a future is returned."""
        if handle is None:
            return True
        try:
            cancel_future = handle.cancel_goal_async()
            if cancel_future is not None and hasattr(cancel_future, 'add_done_callback'):
                cancel_future.add_done_callback(lambda f: MissionROSNode._cancel_response(self, f))
            return True
        except Exception as exc:
            self.sm._log('ERROR', f'Ошибка отмены Nav2: {exc}')
            self.sm.trigger_emergency_stop()
            return False

    def _request_cancel(self) -> None:
        if getattr(self, '_cancel_requested', False):
            return
        self._cancel_requested = True
        handle = getattr(self, 'current_goal_handle', None)
        if handle is not None:
            if hasattr(handle, 'get_result_async'):
                self._canceling_goal = True
            MissionROSNode._safe_cancel_handle(self, handle)

    def _cancel_response(self, future: Any) -> None:
        try:
            if not future.result().goals_canceling:
                self.sm._log('WARN', 'Nav2 не подтвердил отмену; ожидаем терминальный результат')
        except Exception as exc:
            self.sm._log('ERROR', f'Ошибка отмены Nav2: {exc}')

    def cancel_nav_goal(self, *, keep_bridge: bool = False) -> None:
        """Never release action ownership before its terminal result."""
        with self.sm.lock:
            if not keep_bridge and getattr(self, 'bridge_stage', None):
                if self.bridge_stage == 'crossing':
                    self.bridge_stopped = self.bridge_route
                self.bridge_stage = None
                self.bridge_options = []
            self._nav_goal_seq = getattr(self, '_nav_goal_seq', 0) + 1
            self._nav_goal_pending = False
            self._desired_goal = None
            handle = getattr(self, 'current_goal_handle', None)
            self.current_goal_handle = None
            if handle is not None:
                self._cancel_requested = True
                self._canceling_goal = hasattr(handle, 'get_result_async')
                MissionROSNode._safe_cancel_handle(self, handle)
            else:
                self._cancel_requested = False

    def _navigation_failed(self) -> None:
        """Keep failed actions from restarting a paused or stopped mission."""
        self._desired_goal = None
        if getattr(self, 'bridge_stage', None):
            self._finish_bridge_segment(GoalStatus.STATUS_ABORTED)
            return
        self.goal_status = GoalStatus.STATUS_ABORTED
        if self.sm.state not in (MissionState.PAUSED, MissionState.EMERGENCY_STOP,
                                 MissionState.PREPARATION, MissionState.MISSION_COMPLETE):
            self.sm.toggle_pause()

    def trigger_photo_snapshot(self) -> None:
        if self.photo_trigger_pub and self.node:
            msg = RosBool()
            msg.data = True
            self.photo_trigger_pub.publish(msg)

    def spin_in_background(self) -> None:
        if self.node:
            def _spin():
                try:
                    rclpy.spin(self.node)
                except Exception:
                    pass
            t = threading.Thread(target=_spin, daemon=True)
            t.start()


# ============================================================================
# 4. СУДЕЙСКИЙ WEB DASHBOARD (NICEGUI)
# ============================================================================

STATE_COLORS = {
    MissionState.PREPARATION: "bg-gray-700 text-gray-200",
    MissionState.LLM_PARSING: "bg-blue-600 text-white animate-pulse",
    MissionState.READY_TO_START: "bg-purple-600 text-white",
    MissionState.NAVIGATING_TO_LANDMARK: "bg-amber-600 text-white",
    MissionState.SEARCHING_VICTIM: "bg-yellow-600 text-black animate-pulse",
    MissionState.APPROACHING_VICTIM: "bg-lime-600 text-black",
    MissionState.WAIT_5_SECONDS: "bg-cyan-600 text-white animate-pulse",
    MissionState.READING_QR: "bg-sky-500 text-black",
    MissionState.RETURNING_HOME: "bg-indigo-600 text-white",
    MissionState.MISSION_COMPLETE: "bg-emerald-600 text-white font-bold",
    MissionState.EMERGENCY_STOP: "bg-rose-700 text-white font-bold animate-bounce",
    MissionState.PAUSED: "bg-orange-500 text-black",
}

MOVABLE_OBJECT_NAMES_RU = {
    'car_jam': 'автомобильный затор',
    'debris_pvc': 'обломки здания',
    'tanker_truck': 'бензовоз',
    'fallen_tree': 'упавшее дерево',
    'trash_bin': 'мусорный бак',
    'bus_stop': 'автобусная остановка',
    'victim': 'пострадавший',
    'qr_stand': 'стойка с QR-кодом',
}


def build_judge_dashboard(sm: MissionStateMachine):
    """Создание интерфейса NiceGUI без баллов и видеопотока."""
    if not NICEGUI_AVAILABLE:
        print("[DASHBOARD] Пакет nicegui не установлен. Работает в headless-режиме.")
        return

    ui.page_title("IJKbot — Центр Управления Миссией")
    ui.dark_mode().enable()

    # ------------------------------------------------------------------------
    # ШАПКА ИНТЕРФЕЙСА
    # ------------------------------------------------------------------------
    with ui.header().classes("bg-slate-900 border-b border-slate-700 px-6 py-3 flex justify-between items-center"):
        with ui.row().classes("items-center gap-4"):
            ui.icon("smart_toy", size="2.4rem").classes("text-emerald-400")
            with ui.column().classes("gap-0"):
                ui.label("IJKbot • Судейский Центр Управления Миссией").classes("text-xl font-bold text-slate-100")
                ui.label("Хакатон «Эвакуация» • Кубок РТК Высшая Лига (Ижевск)").classes("text-xs text-slate-400")

        with ui.row().classes("items-center gap-4"):
            mock_switch = ui.switch("Режим симуляции (Mock)", value=sm.mock_mode).classes("text-sm text-slate-300")
            mock_switch.on_value_change(lambda e: setattr(sm, "mock_mode", e.value))
            mission_timer_badge = ui.badge("ТАЙМЕР: 00:00 / 05:00").classes("px-3 py-1.5 text-xs font-mono font-bold rounded bg-slate-700 text-slate-300")
            state_badge = ui.badge("PREPARATION").classes("px-4 py-2 text-sm font-bold rounded-lg shadow-md uppercase")

    # ------------------------------------------------------------------------
    # ОСНОВНОЙ КОНТЕНТ
    # ------------------------------------------------------------------------
    with ui.column().classes("w-full max-w-7xl mx-auto p-4 gap-4"):

        with ui.card().classes("w-full"):
            ui.label('Подтверждения попытки')
            attempt_summary = ui.label('Подготовка')
            victim_evidence = ui.image().classes('max-w-sm')

        # Судьи видят отдельно смысл задания от LLM и визуальное подтверждение YOLO.
        with ui.card().classes("w-full bg-slate-800/80 border border-slate-700 rounded-xl p-4 shadow-lg"):
            with ui.row().classes("w-full justify-between items-center"):
                ui.label('Перемещаемый объект: задание и подтверждение').classes('text-base font-semibold text-slate-100')
                movable_status_badge = ui.badge('Ожидание задания', color='gray-600')
            movable_llm_label = ui.label('LLM: перемещаемый объект пока не указан').classes('text-sm text-blue-300')
            movable_yolo_label = ui.label('YOLO: подтверждённого наблюдения нет').classes('text-sm text-slate-300')
            movable_evidence = ui.image().classes('w-full max-w-sm max-h-64 object-contain rounded-lg border border-slate-700 bg-slate-950')
            movable_evidence.visible = False

        # 0. ПАНЕЛЬ УПРАВЛЕНИЯ БОРТОВЫМ СТЕКОМ (system.launch.py)
        with ui.card().classes("w-full bg-slate-800/80 border border-slate-700 rounded-xl p-4 shadow-lg"):
            with ui.row().classes("w-full justify-between items-center"):
                with ui.row().classes("items-center gap-3"):
                    ui.icon("rocket_launch", size="1.4rem").classes("text-cyan-400")
                    ui.label("Бортовой стек робота (Bringup + Nav2)").classes("text-base font-semibold text-slate-200")
                    launch_status_badge = ui.badge("ОСТАНОВЛЕН", color="gray-600").classes("px-3 py-1 text-xs font-bold rounded uppercase")

                with ui.row().classes("items-center gap-3"):
                    ssh_switch = ui.switch(f"Запуск по SSH на робота ({sm.system_launcher.ssh_host})", value=False).classes("text-xs text-slate-300")

                    def handle_launch_system():
                        safe, reason = sm.system_launcher.check_safe_to_launch(
                            mock_hardware=sm.mock_mode,
                            use_ssh=ssh_switch.value
                        )
                        if not safe:
                            sm._log("WARN", reason)
                            ui.notify(reason, type="warning")
                            return

                        ok, msg = sm.system_launcher.start(
                            mock_hardware=sm.mock_mode,
                            use_ssh=ssh_switch.value
                        )
                        sm._log("SYS", f"Запуск стека: {msg}")
                        ui.notify(msg, type="positive" if ok else "negative")

                    def handle_stop_system():
                        msg = sm.system_launcher.stop()
                        sm._log("SYS", msg)
                        ui.notify(msg, type="info")

                    ui.button("Запустить стек", on_click=handle_launch_system, icon="play_arrow").classes(
                        "bg-cyan-600 hover:bg-cyan-500 font-semibold px-4 text-xs"
                    )
                    ui.button("Остановить", on_click=handle_stop_system, icon="stop").classes(
                        "bg-slate-700 hover:bg-rose-700 font-semibold px-3 text-xs text-slate-200"
                    )

                    with ui.dialog() as launch_log_dialog, ui.card().classes("w-[800px] max-w-4xl bg-slate-900 border border-slate-700"):
                        ui.label("Консольный вывод system.launch.py").classes("text-sm font-bold text-cyan-300 mb-2")
                        launch_log_view = ui.column().classes("w-full max-h-96 overflow-y-auto font-mono text-xs bg-black p-3 rounded border border-slate-800 gap-0.5")
                        ui.button("Закрыть", on_click=launch_log_dialog.close).classes("mt-3 self-end text-xs")

                    def open_launch_log():
                        launch_log_view.clear()
                        with launch_log_view:
                            for line in sm.system_launcher.log_lines[-200:]:
                                ui.label(line).classes("text-slate-300 whitespace-pre-wrap")
                        launch_log_dialog.open()

                    ui.button("Логи стека", on_click=open_launch_log, icon="terminal").classes(
                        "bg-slate-700 hover:bg-slate-600 text-xs text-slate-200"
                    )

                    def handle_check_clock():
                        try:
                            from scripts.check_clock_sync import check_clock_sync
                        except ImportError:
                            repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
                            if repo_root not in sys.path:
                                sys.path.insert(0, repo_root)
                            from scripts.check_clock_sync import check_clock_sync

                        host = sm.system_launcher.ssh_host
                        res = check_clock_sync(
                            host=host,
                            user=sm.system_launcher.ssh_user,
                            mock=sm.mock_mode,
                        )
                        sm._log("NTP", res.message)
                        ui.notify(
                            res.message,
                            type="positive" if res.passed else (
                                "warning" if res.status == "FAIL" else "negative"
                            )
                        )

                    ui.button("Проверка часов", on_click=handle_check_clock, icon="schedule").classes(
                        "bg-slate-700 hover:bg-indigo-600 text-xs text-slate-200 font-semibold"
                    )

        # 1. ПАНЕЛЬ ВВОДА ЗАДАНИЯ И КНОПКИ УПРАВЛЕНИЯ
        with ui.card().classes("w-full bg-slate-800/80 border border-slate-700 rounded-xl p-4 shadow-lg"):
            with ui.row().classes("w-full items-center gap-2 mb-2"):
                ui.icon("gavel", size="1.3rem").classes("text-amber-400")
                ui.label("Судейское задание").classes("text-base font-semibold text-slate-200")

            # Свободное поле ввода с возможностью быстрой очистки
            task_input = ui.input(
                label="Текст задания для робота (русский язык)",
                value=sm.current_task_text,
                placeholder="Введите текст задания судей...",
            ).props("clearable").classes("w-full text-sm font-sans")

            with ui.row().classes("w-full justify-between items-center mt-3 pt-3 border-t border-slate-700/60"):
                with ui.row().classes("gap-3 items-center"):
                    # 1. Шаг 1: Распознать задание (со стримингом токенов)
                    def handle_llm_parse():
                        text = task_input.value or ""
                        if not text.strip():
                            ui.notify("Пожалуйста, введите текст задания судей!", type="warning")
                            return
                        sm.set_task_description(text)
                        llm_parse_btn.props("loading")
                        sm.streaming_tokens = "Инициализация Qwen 3.5 9B и получение токенов...\n"
                        requesting_client = ui.context.client
                        first_chunk = [True]

                        def on_token_cb(token: str):
                            if first_chunk[0]:
                                sm.streaming_tokens = token
                                first_chunk[0] = False
                            else:
                                sm.streaming_tokens += token

                        def _worker():
                            try:
                                interp = sm.parse_task_with_llm(on_token=on_token_cb)
                                with requesting_client:
                                    ui.notify(
                                        f"Задание успешно распознано ({interp.source}, токенов: {interp.token_count})! "
                                        f"Нажмите «2. СТАРТ МИССИИ» для начала движения.",
                                        type="positive"
                                    )
                            except Exception as ex:
                                with requesting_client:
                                    ui.notify(f"Ошибка LLM: {ex}", type="negative")
                            finally:
                                llm_parse_btn.props(remove="loading")

                        threading.Thread(target=_worker, daemon=True).start()

                    llm_parse_btn = ui.button("1. Распознать (LLM)", on_click=handle_llm_parse, icon="psychology").classes(
                        "bg-blue-600 hover:bg-blue-500 font-bold px-5 text-base shadow-md"
                    )

                    # 2. Шаг 2: СТАРТ МИССИИ / ПЛАНЕРА
                    def handle_start():
                        text = task_input.value or ""
                        if text:
                            sm.set_task_description(text)
                        if not sm.command_interpretation:
                            try:
                                sm.parse_task_with_llm()
                            except Exception as ex:
                                ui.notify(f"Ошибка LLM анализа: {ex}", type="negative")
                                return
                        sm.start_mission()
                        ui.notify("МИССИЯ ЗАПУЩЕНА! Цель передана в Nav2, робот следует к ячейке поиска.", type="positive")

                    ui.button("2. СТАРТ МИССИИ", on_click=handle_start, icon="play_arrow").classes(
                        "bg-emerald-600 hover:bg-emerald-500 font-black px-7 text-base shadow-lg tracking-wide"
                    )

                    # Кнопка прямой передачи nav2_goal (повторная отправка)
                    def handle_send_goal_direct():
                        if sm.command_interpretation and sm.current_waypoint:
                            if sm.publish_nav2_goal():
                                ui.notify(
                                    f"Цель nav2_goal передана в Nav2 (/goal_pose): X={sm.current_waypoint.x:.2f}м, Y={sm.current_waypoint.y:.2f}м",
                                    type="positive"
                                )
                            else:
                                ui.notify("Ошибка публикации цели в топик /goal_pose", type="negative")
                        else:
                            ui.notify("Целевая точка nav2_goal еще не определена. Нажмите «1. Распознать (LLM)»!", type="warning")

                    ui.button("Передать nav2_goal", on_click=handle_send_goal_direct, icon="send").classes(
                        "bg-purple-700 hover:bg-purple-600 text-purple-100 font-semibold px-3"
                    )

                    # Пауза
                    ui.button("Пауза", on_click=sm.toggle_pause, icon="pause").classes(
                        "bg-slate-700 hover:bg-slate-600 text-slate-200"
                    )

                    # Сброс
                    ui.button("Сброс", on_click=sm.reset_mission, icon="replay").classes(
                        "bg-slate-700 hover:bg-slate-600 text-slate-200"
                    )

                    # Кнопка «ВСЁ В 1 КЛИК: Распознать и Поехать»
                    def handle_all_in_one():
                        text = task_input.value or ""
                        if not text.strip():
                            ui.notify("Пожалуйста, введите текст задания судей!", type="warning")
                            return
                        sm.set_task_description(text)

                        # Шаг 1: LLM
                        try:
                            sm.parse_task_with_llm()
                            ui.notify("1/3 Задание успешно распознано LLM!", type="positive")
                        except Exception as ex:
                            ui.notify(f"Ошибка LLM: {ex}", type="negative")
                            return

                        # Шаг 2: System Launch (если ещё не запущен)
                        if not sm.system_launcher.is_alive():
                            safe, reason = sm.system_launcher.check_safe_to_launch(
                                mock_hardware=sm.mock_mode,
                                use_ssh=ssh_switch.value
                            )
                            if not safe:
                                sm._log("WARN", f"Автозапуск стека отклонён: {reason}")
                                ui.notify(f"2/3 {reason}", type="warning")
                                return

                            ok, msg = sm.system_launcher.start(
                                mock_hardware=sm.mock_mode,
                                use_ssh=ssh_switch.value
                            )
                            if not ok:
                                sm._log("WARN", f"Автозапуск стека отклонён: {msg}")
                                ui.notify(f"2/3 {msg}", type="warning")
                                return
                            sm._log("SYS", f"Автозапуск стека: {msg}")
                            ui.notify(f"2/3 {msg}", type="info")

                        # Шаг 3: Старт миссии
                        sm.start_mission()
                        ui.notify("3/3 МИССИЯ ЗАПУЩЕНА! Робот следует к цели.", type="positive")

                    ui.button(
                        "ВСЁ В 1 КЛИК",
                        on_click=handle_all_in_one,
                        icon="bolt"
                    ).classes(
                        "bg-gradient-to-r from-teal-700 to-cyan-700 hover:from-teal-600 hover:to-cyan-600 text-white font-semibold px-4 text-sm"
                    )

                # Кнопка E-STOP
                ui.button(
                    "E-STOP",
                    on_click=lambda: (sm.trigger_emergency_stop(), ui.notify("АВАРИЙНАЯ ОСТАНОВКА АКТИВИРОВАНА!", type="negative")),
                    icon="stop"
                ).classes("bg-rose-700 hover:bg-rose-600 text-white font-black px-6 text-base tracking-wider")

        # 2. СРЕДНИЙ БЛОК: КАРТА ПОЛИГОНА (СЛЕВА) И КАРТОЧКИ LLM + QR (СПРАВА)
        with ui.row().classes("w-full gap-4 items-start"):

            # ЛЕВАЯ КОЛОНКА: ВЕКТОРНАЯ КАРТА ПОЛИГОНА 5x5
            with ui.column().classes("w-7/4 gap-4"):
                with ui.card().classes("w-full bg-slate-800/80 border border-slate-700 rounded-xl p-4 shadow-lg"):
                    with ui.row().classes("w-full justify-between items-center mb-2"):
                        with ui.row().classes("items-center gap-2"):
                            ui.icon("map", size="1.4rem").classes("text-emerald-400")
                            ui.label("Карта арены 5×5 (4.0 × 4.0 м)").classes("text-base font-semibold text-slate-200")
                        coords_label = ui.label("X: 0.40 м | Y: 0.40 м | Yaw: 0°").classes(
                            "text-xs font-mono text-cyan-300 bg-slate-900 px-3 py-1 rounded"
                        )

                    map_html = ui.html("").classes("w-full flex justify-center")

                    # Статичные элементы арены (легенда)
                    with ui.row().classes("w-full justify-center gap-2 text-[11px] text-slate-300 pt-2 border-t border-slate-700/60 flex-wrap"):
                        for label, obj in sm.evacuation.map.get('objects', {}).items():
                            ui.label(f"{label} · {obj.get('cells', [])} · {obj['description']}")

                # Один снимок найденного пострадавшего (/vision/victim/image/compressed)
                with ui.card().classes("w-full bg-slate-800/80 border border-slate-700 rounded-xl p-4 shadow-lg"):
                    with ui.row().classes("w-full justify-between items-center mb-2"):
                        with ui.row().classes("items-center gap-2"):
                            ui.icon("person_search", size="1.4rem").classes("text-amber-400")
                            ui.label("Найденный пострадавший (1 кадр)").classes("text-base font-semibold text-slate-200")
                        victim_status_badge = ui.badge("Не обнаружен", color="gray-600").classes("text-xs font-mono px-2 py-0.5 rounded")
                    victim_image_preview = ui.image().classes(
                        "w-full max-h-64 object-contain rounded-lg border border-slate-700 bg-slate-950"
                    )
                    victim_empty_label = ui.label(
                        "Ожидание одного кадра при обнаружении (/vision/victim/image/compressed)..."
                    ).classes("text-xs font-mono text-slate-400 text-center w-full py-4")
                    victim_image_preview.visible = False

            # ПРАВАЯ КОЛОНКА: КАРТОЧКА LLM И КАРТОЧКА QR-КОДА
            with ui.column().classes("w-5/4 gap-4"):

                # Карточка анализа LLM
                with ui.card().classes("w-full bg-slate-800/90 border border-slate-700 rounded-xl p-4 shadow-lg flex flex-col gap-2.5"):
                    with ui.row().classes("w-full justify-between items-center mb-1"):
                        with ui.row().classes("items-center gap-2"):
                            ui.icon("psychology", size="1.4rem").classes("text-blue-400")
                            ui.label("Результат анализа LLM (Qwen 3.5 9B)").classes("text-base font-semibold text-slate-100")
                        llm_tokens_badge = ui.badge("0 токенов", color="slate-700").classes("text-xs font-mono px-2 py-0.5 rounded")

                    # 0. Настройки подключения к Ollama (на другом ПК / ноутбуке)
                    with ui.row().classes("w-full items-center justify-between gap-2 bg-slate-950/70 p-2 rounded-lg border border-slate-700/60"):
                        with ui.row().classes("items-center gap-2 flex-grow"):
                            ui.icon("lan", size="1.2rem").classes("text-blue-400")
                            llm_host_input = ui.input(
                                label="Хост Ollama (IP другого ПК)",
                                value=sm.llm_client.host,
                                placeholder="http://192.168.1.20:11434"
                            ).props("dense").classes("text-xs w-52 font-mono")
                            llm_model_input = ui.input(
                                label="Модель",
                                value=sm.llm_client.model,
                                placeholder="qwen3.5:9b"
                            ).props("dense").classes("text-xs w-32 font-mono")

                        def check_llm_connection():
                            h = llm_host_input.value or "http://localhost:11434"
                            m = llm_model_input.value or "qwen3.5:9b"
                            ok = sm.set_llm_config(h, m)
                            if ok:
                                llm_conn_badge.text = "СВЯЗЬ: OK"
                                llm_conn_badge.classes(replace="text-[10px] font-mono px-2 py-0.5 rounded bg-emerald-600 text-white font-bold")
                                ui.notify(f"Связь с Ollama установлена ({sm.llm_client.host})!", type="positive")
                            else:
                                llm_conn_badge.text = "НЕТ СВЯЗИ"
                                llm_conn_badge.classes(replace="text-[10px] font-mono px-2 py-0.5 rounded bg-rose-600 text-white font-bold")
                                ui.notify(f"Не удалось подключиться к Ollama на {sm.llm_client.host}. Убедитесь, что на том ПК запущен 'OLLAMA_HOST=0.0.0.0:11434 ollama serve'!", type="negative")

                        with ui.row().classes("items-center gap-1"):
                            llm_conn_badge = ui.badge("ПРОВЕРИТЬ", color="slate-700").classes("text-[10px] font-mono px-2 py-0.5 rounded")
                            ui.button("Ping", on_click=check_llm_connection, icon="sync").props("dense flat").classes("text-xs text-blue-300 hover:bg-blue-900/40")

                    # 1. Ориентир и тактика
                    with ui.row().classes("w-full items-center justify-between gap-2 bg-slate-900/80 p-2 rounded-lg border border-slate-700/60"):
                        landmark_name_label = ui.label("Ориентир: ожидание задания").classes("text-sm font-bold text-blue-300")
                        strategy_label = ui.label("Тактика: —").classes("text-xs font-mono text-slate-400")

                    # 2. Целевая точка Nav2 (nav2_goal из JSON)
                    with ui.column().classes("w-full bg-slate-950/80 p-2.5 rounded-lg border border-purple-800/50 gap-1.5"):
                        with ui.row().classes("w-full items-center justify-between"):
                            with ui.row().classes("items-center gap-1.5"):
                                ui.icon("explore", size="1.1rem").classes("text-purple-400")
                                ui.label("Целевая точка Nav2 (nav2_goal из JSON):").classes("text-xs font-bold text-purple-300 uppercase tracking-wider")
                            nav2_goal_status = ui.badge("Не задана", color="gray-700").classes("text-xs")
                        nav2_goal_coords_label = ui.label("frame_id: — | X: — | Y: — | Yaw: —").classes("text-xs font-mono text-slate-300")

                    # 2b. Очередь ячеек поиска (до 4 точек по регламенту)
                    with ui.column().classes("w-full bg-slate-950/80 p-2.5 rounded-lg border border-indigo-800/50 gap-1.5"):
                        with ui.row().classes("w-full items-center justify-between"):
                            with ui.row().classes("items-center gap-1.5"):
                                ui.icon("alt_route", size="1.1rem").classes("text-indigo-400")
                                ui.label("Очередь ячеек поиска (до 4 точек):").classes("text-xs font-bold text-indigo-300 uppercase tracking-wider")
                            waypoints_queue_badge = ui.badge("0/0", color="gray-700").classes("text-xs")
                        waypoints_list_label = ui.label("Маршрут не сформирован").classes("text-xs font-mono text-slate-300 whitespace-pre-wrap")

                    # 3. Обоснование модели
                    with ui.column().classes("w-full gap-1"):
                        ui.label("Обоснование модели:").classes("text-xs font-semibold text-slate-400")
                        reasoning_label = ui.label("Введите текст судейского задания и нажмите «Распознать (LLM)»").classes(
                            "text-xs text-slate-200 italic bg-slate-900/60 p-2 rounded-lg border border-slate-700/50 w-full"
                        )

                    # 4. ВСЕ ТОКЕНЫ ОТ LLM
                    with ui.column().classes("w-full gap-1"):
                        with ui.row().classes("w-full items-center justify-between"):
                            with ui.row().classes("items-center gap-1.5"):
                                ui.icon("terminal", size="1.1rem").classes("text-emerald-400")
                                ui.label("Все сгенерированные токены от LLM (JSON):").classes("text-xs font-bold text-emerald-400")
                            ui.label("Qwen 3.5 9B [Raw Tokens]").classes("text-[10px] font-mono text-slate-500")

                        tokens_display = ui.code("Ожидание запуска генерации...", language="json").classes(
                            "w-full max-h-48 overflow-y-auto font-mono text-xs bg-slate-950 p-2 rounded-lg border border-slate-800 text-emerald-300 select-all"
                        )

                # Карточка кругового осмотра ячейки (12x30°) и удержания
                with ui.card().classes("w-full bg-slate-800/80 border border-slate-700 rounded-xl p-4 shadow-lg"):
                    with ui.row().classes("w-full justify-between items-center mb-1"):
                        with ui.row().classes("items-center gap-2"):
                            ui.icon("radar", size="1.4rem").classes("text-amber-400")
                            ui.label("Осмотр ориентира: сектор 90°").classes("text-base font-semibold text-slate-200")
                        scan_step_badge = ui.badge("НЕАКТИВЕН", color="gray-700").classes("text-xs")
                    scan_info_label = ui.label("Осмотр запускается при прибытии в целевую ячейку").classes("text-xs font-mono text-slate-300")
                    hold_timer_label = ui.label("Удержание в ячейке: —").classes("text-xs font-mono text-cyan-300")

                # Карточка считанного QR-кода
                with ui.card().classes("w-full bg-slate-800/80 border border-slate-700 rounded-xl p-4 shadow-lg"):
                    with ui.row().classes("items-center gap-2 mb-2"):
                        ui.icon("qr_code_2", size="1.4rem").classes("text-cyan-400")
                        ui.label("Данные QR-кода пострадавшего").classes("text-base font-semibold text-slate-200")

                    qr_status_badge = ui.badge("QR не считан", color="gray-600").classes("text-xs w-fit mb-2")
                    qr_text_label = ui.label("Ожидание подтверждённого QR-кода с камеры...").classes(
                        "text-sm font-mono text-slate-100 whitespace-pre-wrap break-words bg-slate-900/60 p-2.5 rounded-lg border border-slate-700/50 w-full"
                    )
                    with ui.column().classes("w-full gap-1") as qr_snapshot:
                        ui.label("Последний снимок с QR-ридера").classes("text-xs text-slate-400")
                        qr_image_preview = ui.image().classes(
                            "w-full max-h-48 object-contain rounded-lg border border-slate-700 bg-slate-950"
                        )
                    qr_snapshot.visible = False

        # 3. НИЖНИЙ БЛОК: ПРОТОКОЛ И ХРОНОЛОГИЯ СОБЫТИЙ (ВО ВСЮ ШИРИНУ)
        with ui.card().classes("w-full bg-slate-800/80 border border-slate-700 rounded-xl p-4 shadow-lg"):
            with ui.row().classes("w-full justify-between items-center mb-2"):
                with ui.row().classes("items-center gap-2"):
                    ui.icon("format_list_bulleted", size="1.4rem").classes("text-indigo-400")
                    ui.label("Протокол и хронология событий").classes("text-base font-semibold text-slate-200")

                # Кнопка скачивания протокола в JSON
                def handle_download_protocol():
                    json_data = sm.export_protocol_json()
                    saved_path = sm.save_protocol_to_disk()
                    ui.download(json_data.encode("utf-8"), filename=f"protocol_{int(time.time())}.json")
                    ui.notify(f"Протокол скачан и сохранен: {saved_path}", type="positive")

                ui.button("Скачать протокол (JSON)", on_click=handle_download_protocol, icon="download").classes(
                    "bg-slate-700 hover:bg-slate-600 text-xs text-slate-200"
                )

            # Терминал логов
            log_container = ui.column().classes(
                "w-full max-h-72 overflow-y-auto font-mono text-xs bg-slate-950 p-3 rounded-lg border border-slate-800 gap-1"
            )

    # ------------------------------------------------------------------------
    # РЕНДЕРИНГ ИНТЕРАКТИВНОЙ SVG КАРТЫ ПОЛИГОНА
    # ------------------------------------------------------------------------
    def render_arena_svg() -> str:
        svg_size = 460
        scale = svg_size / 4.0  # 115 px на метр

        svg_parts = [
            f'<svg width="{svg_size}" height="{svg_size}" viewBox="0 0 {svg_size} {svg_size}" xmlns="http://www.w3.org/2000/svg" class="rounded-lg shadow-inner select-none">'
            f'<rect width="{svg_size}" height="{svg_size}" fill="#0f172a" stroke="#334155" stroke-width="3"/>'
        ]

        # 25 ячеек полигона 5x5 (статичные объекты и координатная сетка)
        display_cells = {}
        for label, obj in sm.evacuation.map.get('objects', {}).items():
            kind = 'bridge' if label == 'bridges' else label
            template = next((value for value in STATIC_ARENA_CELLS.values() if value['type'] == kind), None)
            if template:
                for cell in obj.get('cells', []):
                    display_cells[tuple(cell)] = dict(template, subtitle=html.escape(obj['description']), detail='')
        cell_px = 0.8 * scale
        for r in range(5):
            for c in range(5):
                x = c * cell_px
                y = svg_size - (r + 1) * cell_px
                coord_key = (c, r)

                if coord_key in display_cells:
                    st = display_cells[coord_key]
                    fill = st["fill"]
                    stroke = st["stroke"]
                    text_col = st["text_color"]

                    svg_parts.append(
                        f'<rect x="{x}" y="{y}" width="{cell_px}" height="{cell_px}" fill="{fill}" stroke="{stroke}" stroke-width="2"/>'
                    )

                    # Стилизованные графические элементы
                    if st["type"] == "river":
                        # Волна реки
                        w_y1 = y + cell_px * 0.38
                        w_y2 = y + cell_px * 0.68
                        svg_parts.append(
                            f'<path d="M {x+10} {w_y1} Q {x+cell_px*0.3} {w_y1-6}, {x+cell_px*0.5} {w_y1} T {x+cell_px-10} {w_y1}" fill="none" stroke="#38bdf8" stroke-width="2.5" opacity="0.9"/>'
                            f'<path d="M {x+10} {w_y2} Q {x+cell_px*0.3} {w_y2-6}, {x+cell_px*0.5} {w_y2} T {x+cell_px-10} {w_y2}" fill="none" stroke="#38bdf8" stroke-width="2.5" opacity="0.9"/>'
                        )
                    elif st["type"] == "bridge":
                        # Ограждения и настил моста
                        svg_parts.append(
                            f'<line x1="{x+6}" y1="{y+6}" x2="{x+cell_px-6}" y2="{y+6}" stroke="#facc15" stroke-dasharray="4,3" stroke-width="2.5"/>'
                            f'<line x1="{x+6}" y1="{y+cell_px-6}" x2="{x+cell_px-6}" y2="{y+cell_px-6}" stroke="#facc15" stroke-dasharray="4,3" stroke-width="2.5"/>'
                        )
                    elif st["type"] == "yellow_building":
                        # Контуры окон желтого здания
                        for ox in [x + 14, x + cell_px - 26]:
                            for oy in [y + 14, y + cell_px - 22]:
                                svg_parts.append(f'<rect x="{ox}" y="{oy}" width="12" height="9" fill="#fef08a" opacity="0.35" rx="1.5"/>')
                    elif st["type"] == "blue_building":
                        # Контуры окон синего здания
                        for ox in [x + 14, x + cell_px - 26]:
                            for oy in [y + 14, y + cell_px - 22]:
                                svg_parts.append(f'<rect x="{ox}" y="{oy}" width="12" height="9" fill="#93c5fd" opacity="0.4" rx="1.5"/>')
                    elif st["type"] == "parking":
                        # Разметка парковки и символические обломки
                        svg_parts.append(
                            f'<line x1="{x+10}" y1="{y+14}" x2="{x+10}" y2="{y+cell_px-14}" stroke="#f59e0b" stroke-dasharray="3,2" stroke-width="2"/>'
                            f'<line x1="{x+22}" y1="{y+14}" x2="{x+22}" y2="{y+cell_px-14}" stroke="#f59e0b" stroke-dasharray="3,2" stroke-width="2"/>'
                        )
                    elif st["type"] == "start":
                        # Мишень старта
                        cx = x + cell_px / 2
                        cy = y + cell_px / 2
                        svg_parts.append(
                            f'<circle cx="{cx}" cy="{cy}" r="22" fill="none" stroke="#10b981" stroke-width="1.5" stroke-dasharray="4,3"/>'
                        )

                    # Метка координат ячейки [c,r]
                    svg_parts.append(
                        f'<text x="{x + 6}" y="{y + 14}" fill="#cbd5e1" font-size="9" font-weight="bold" font-family="monospace">[{c}:{r}]</text>'
                    )

                    # Текстовые подписи объекта
                    cx = x + cell_px / 2
                    cy = y + cell_px / 2
                    svg_parts.append(
                        f'<text x="{cx}" y="{cy - 2}" fill="{text_col}" font-size="9" font-weight="bold" font-family="sans-serif" text-anchor="middle">{st["title"]}</text>'
                        f'<text x="{cx}" y="{cy + 12}" fill="{text_col}" font-size="7.5" font-family="sans-serif" text-anchor="middle" opacity="0.95">{st["subtitle"]}</text>'
                    )
                    if st.get("detail"):
                        svg_parts.append(
                            f'<text x="{cx}" y="{cy + 25}" fill="{text_col}" font-size="6.5" font-weight="bold" font-family="sans-serif" text-anchor="middle" opacity="0.95" textLength="78" lengthAdjust="spacingAndGlyphs">{st["detail"]}</text>'
                        )
                else:
                    # Обычная проходимая ячейка полигона
                    fill = "#1e293b"
                    stroke = "#334155"
                    svg_parts.append(
                        f'<rect x="{x}" y="{y}" width="{cell_px}" height="{cell_px}" fill="{fill}" stroke="{stroke}" stroke-width="1"/>'
                        f'<text x="{x + 6}" y="{y + 14}" fill="#64748b" font-size="9" font-family="monospace">[{c}:{r}]</text>'
                    )

        with sm.lock:
            dyn_blocked = sorted(getattr(sm, 'dynamic_blocked_cells', ()))
            route_remaining = list(sm.route_cells[sm.route_index:]) if getattr(sm, 'route_cells', None) else []
            robot_x, robot_y = sm.robot_x, sm.robot_y
            nav_active = sm.state in (
                MissionState.NAVIGATING_TO_LANDMARK,
                MissionState.APPROACHING_VICTIM,
                MissionState.RETURNING_HOME,
            )

        # Динамически заблокированные клетки (из глобального костмапа)
        for c, r in dyn_blocked:
            if 0 <= c < ARENA_GRID_DIM and 0 <= r < ARENA_GRID_DIM:
                bx = c * cell_px
                by = svg_size - (r + 1) * cell_px
                pad = 8
                svg_parts.append(
                    f'<rect x="{bx}" y="{by}" width="{cell_px}" height="{cell_px}" fill="#ef4444" fill-opacity="0.28" stroke="#f97316" stroke-width="2"/>'
                    f'<line x1="{bx + pad}" y1="{by + pad}" x2="{bx + cell_px - pad}" y2="{by + cell_px - pad}" stroke="#fb923c" stroke-width="2.5" stroke-linecap="round"/>'
                    f'<line x1="{bx + cell_px - pad}" y1="{by + pad}" x2="{bx + pad}" y2="{by + cell_px - pad}" stroke="#fb923c" stroke-width="2.5" stroke-linecap="round"/>'
                )

        # Траектория движения робота
        if len(sm.path_history) > 1:
            pts = []
            for px, py in sm.path_history:
                sx = px * scale
                sy = svg_size - py * scale
                pts.append(f"{sx:.1f},{sy:.1f}")
            path_str = " ".join(pts)
            svg_parts.append(
                f'<polyline points="{path_str}" fill="none" stroke="#38bdf8" stroke-width="2" stroke-dasharray="3,3" opacity="0.8"/>'
            )

        # Плановый маршрут по свободным ячейкам сетки
        if nav_active and route_remaining:
            route_pts = [f"{robot_x * scale:.1f},{svg_size - robot_y * scale:.1f}"]
            for rc, rr in route_remaining:
                cx = (rc + 0.5) * ARENA_CELL_SIZE * scale
                cy = svg_size - (rr + 0.5) * ARENA_CELL_SIZE * scale
                route_pts.append(f"{cx:.1f},{cy:.1f}")
            if len(route_pts) > 1:
                svg_parts.append(
                    f'<polyline points="{" ".join(route_pts)}" fill="none" stroke="#facc15" stroke-width="2.5" stroke-dasharray="6,3" opacity="0.9"/>'
                )

        # Очередь целевых точек Nav2 (до 4 точек)
        for idx, wp in enumerate(sm.waypoints_queue):
            gx = wp.x * scale
            gy = svg_size - wp.y * scale
            is_active = (idx == sm.current_waypoint_idx) and (sm.state != MissionState.RETURNING_HOME)

            if is_active:
                rx = sm.robot_x * scale
                ry = svg_size - sm.robot_y * scale
                svg_parts.append(
                    f'<line x1="{rx}" y1="{ry}" x2="{gx}" y2="{gy}" stroke="#c084fc" stroke-width="2" stroke-dasharray="5,4"/>'
                    f'<circle cx="{gx}" cy="{gy}" r="15" fill="#9333ea" fill-opacity="0.35" stroke="#c084fc" stroke-width="2.5"/>'
                    f'<circle cx="{gx}" cy="{gy}" r="4" fill="#f3e8ff"/>'
                    f'<text x="{gx}" y="{gy - 18}" fill="#f3e8ff" font-size="9" font-weight="bold" font-family="monospace" text-anchor="middle">[{idx+1}/{len(sm.waypoints_queue)}] {wp.x:.2f},{wp.y:.2f}</text>'
                )
            else:
                svg_parts.append(
                    f'<circle cx="{gx}" cy="{gy}" r="11" fill="#312e81" fill-opacity="0.5" stroke="#818cf8" stroke-width="1.5" stroke-dasharray="3,2"/>'
                    f'<text x="{gx}" y="{gy + 3}" fill="#c7d2fe" font-size="8" font-weight="bold" font-family="monospace" text-anchor="middle">{idx+1}</text>'
                )

        if not sm.waypoints_queue and sm.current_waypoint:
            gx = sm.current_waypoint.x * scale
            gy = svg_size - sm.current_waypoint.y * scale
            rx = sm.robot_x * scale
            ry = svg_size - sm.robot_y * scale
            svg_parts.append(
                f'<line x1="{rx}" y1="{ry}" x2="{gx}" y2="{gy}" stroke="#c084fc" stroke-width="2" stroke-dasharray="5,4"/>'
                f'<circle cx="{gx}" cy="{gy}" r="14" fill="#9333ea" fill-opacity="0.3" stroke="#c084fc" stroke-width="2.5"/>'
                f'<circle cx="{gx}" cy="{gy}" r="3.5" fill="#f3e8ff"/>'
                f'<text x="{gx}" y="{gy - 17}" fill="#f3e8ff" font-size="9" font-weight="bold" font-family="monospace" text-anchor="middle">nav2_goal [{sm.current_waypoint.x:.2f},{sm.current_waypoint.y:.2f}]</text>'
            )

        # Линия возврата на базу при эвакуации
        if sm.state == MissionState.RETURNING_HOME:
            hx = START_WAYPOINT.x * scale
            hy = svg_size - START_WAYPOINT.y * scale
            rx = sm.robot_x * scale
            ry = svg_size - sm.robot_y * scale
            svg_parts.append(
                f'<line x1="{rx}" y1="{ry}" x2="{hx}" y2="{hy}" stroke="#10b981" stroke-width="2.5" stroke-dasharray="4,3"/>'
                f'<circle cx="{hx}" cy="{hy}" r="14" fill="#059669" fill-opacity="0.3" stroke="#10b981" stroke-width="2"/>'
                f'<text x="{hx}" y="{hy - 18}" fill="#34d399" font-size="9" font-weight="bold" font-family="monospace" text-anchor="middle">БАЗА (Эвакуация)</text>'
            )

        # Робот: положение (X, Y) и стрелка ориентации (Yaw)
        rx = sm.robot_x * scale
        ry = svg_size - sm.robot_y * scale
        arrow_len = 18
        ax = rx + arrow_len * math.cos(sm.robot_yaw)
        ay = ry - arrow_len * math.sin(sm.robot_yaw)

        svg_parts.append(
            f'<circle cx="{rx}" cy="{ry}" r="14" fill="#0284c7" stroke="#38bdf8" stroke-width="2.5"/>'
            f'<line x1="{rx}" y1="{ry}" x2="{ax}" y2="{ay}" stroke="#f8fafc" stroke-width="3" stroke-linecap="round"/>'
            f'<circle cx="{ax}" cy="{ay}" r="3" fill="#38bdf8"/>'
        )

        svg_parts.append("</svg>")
        return "".join(svg_parts)

    # ------------------------------------------------------------------------
    # ПЕРИОДИЧЕСКИЙ ТАЙМЕР ОБНОВЛЕНИЯ ДАШБОРДА (10 Гц)
    # ------------------------------------------------------------------------
    last_rendered_log_count = 0
    last_victim_image = None
    last_movable_image = None

    def update_dashboard():
        nonlocal last_rendered_log_count, last_victim_image, last_movable_image

        evidence = sm.evacuation.protocol()
        attempt_summary.text = (
            f"Карта {evidence['map_version']} · ячейка {evidence['selected_cell']} · "
            f"стоянка {evidence['standing_seconds']:.1f} с · "
            f"этап {evidence['last_stage']} · итог {evidence['outcome'] or 'выполняется'}"
        )
        if sm.evacuation.victim is None and last_victim_image is not None:
            last_victim_image = None
            victim_evidence.set_source('')
        if sm.evacuation.victim and last_victim_image != sm.evacuation.victim.image_jpeg_b64:
            last_victim_image = sm.evacuation.victim.image_jpeg_b64
            victim_evidence.set_source('data:image/jpeg;base64,' + sm.evacuation.victim.image_jpeg_b64)

        interpretation = sm.command_interpretation
        requested_object = getattr(interpretation, 'local_object_id', None)
        movable_observation = getattr(sm.evacuation, 'movable_object', None)
        if requested_object:
            object_name = MOVABLE_OBJECT_NAMES_RU.get(requested_object, requested_object)
            landmark_id = interpretation.target_landmark_id
            landmark_name = target_details(landmark_id).get('name_ru', landmark_id)
            movable_llm_label.text = (
                f'LLM интерпретировала задание: искать «{object_name}» [{requested_object}] '
                f'рядом с ориентиром «{landmark_name}» [{landmark_id}]'
            )
            if movable_observation is None:
                movable_status_badge.text = 'Поиск YOLO'
                movable_status_badge.classes(replace='bg-amber-600 text-white')
            else:
                movable_status_badge.text = 'Объект подтверждён'
                movable_status_badge.classes(replace='bg-emerald-600 text-white')
        else:
            movable_llm_label.text = 'LLM: перемещаемый объект в задании не указан'
            movable_status_badge.text = 'Без перемещаемого объекта'
            movable_status_badge.classes(replace='bg-slate-600 text-white')

        if movable_observation is not None:
            label = movable_observation.label
            name_ru = MOVABLE_OBJECT_NAMES_RU.get(label, label)
            x, y, _ = movable_observation.position
            cell = (math.floor(x / ARENA_CELL_SIZE), math.floor(y / ARENA_CELL_SIZE))
            movable_yolo_label.text = (
                f'YOLO распознала «{name_ru}» [{label}], уверенность '
                f'{movable_observation.confidence:.0%}, ячейка {cell}, '
                f'координаты X={x:.2f} м, Y={y:.2f} м'
            )
            if last_movable_image != movable_observation.image_jpeg_b64:
                last_movable_image = movable_observation.image_jpeg_b64
                movable_evidence.set_source('data:image/jpeg;base64,' + last_movable_image)
            movable_evidence.visible = True
        else:
            movable_yolo_label.text = (
                'YOLO: подтверждённого наблюдения нет. После обнаружения объекта '
                'маршрут поиска пострадавшего перестроится вокруг его координат.'
            )
            if last_movable_image is not None:
                last_movable_image = None
                movable_evidence.set_source('')
            movable_evidence.visible = False

        # 1. Бейдж состояния
        st = sm.state
        state_badge.text = st.value
        state_badge.classes(replace=STATE_COLORS.get(st, "bg-gray-700 text-white"))

        # 1b. Статус запуска бортового стека
        if sm.system_launcher.is_alive():
            pid = sm.system_launcher.process.pid if sm.system_launcher.process else "?"
            launch_status_badge.text = f"АКТИВЕН (PID {pid})"
            launch_status_badge.classes(replace="bg-emerald-600 text-white px-3 py-1 text-xs font-bold rounded uppercase")
        else:
            launch_status_badge.text = "ОСТАНОВЛЕН"
            launch_status_badge.classes(replace="bg-gray-600 text-white px-3 py-1 text-xs font-bold rounded uppercase")

        # 1c. Таймер миссии (5 минут = 300 сек)
        elapsed_sec = sm.get_elapsed_mission_sec()
        mins = int(elapsed_sec // 60)
        secs = int(elapsed_sec % 60)
        rem_sec = max(0, 300 - int(elapsed_sec))
        rem_m = rem_sec // 60
        rem_s = rem_sec % 60

        if sm.mission_start_time is not None and sm.mission_end_time is None:
            if rem_sec < 50:
                mission_timer_badge.text = f"ТАЙМЕР: {mins:02d}:{secs:02d} (Осталось {rem_m:02d}:{rem_s:02d}!)"
                mission_timer_badge.classes(replace="px-3 py-1.5 text-xs font-mono font-bold rounded bg-rose-600 text-white animate-pulse")
            else:
                mission_timer_badge.text = f"ТАЙМЕР: {mins:02d}:{secs:02d} (Осталось {rem_m:02d}:{rem_s:02d})"
                mission_timer_badge.classes(replace="px-3 py-1.5 text-xs font-mono font-bold rounded bg-indigo-600 text-white")
        elif sm.mission_end_time is not None:
            mission_timer_badge.text = f"ИТОГ: {mins:02d}:{secs:02d}"
            mission_timer_badge.classes(replace="px-3 py-1.5 text-xs font-mono font-bold rounded bg-emerald-600 text-white")
        else:
            mission_timer_badge.text = "ТАЙМЕР: 00:00 / 05:00"
            mission_timer_badge.classes(replace="px-3 py-1.5 text-xs font-mono font-bold rounded bg-slate-700 text-slate-300")

        # 2. Координаты робота
        yaw_deg = int(math.degrees(sm.robot_yaw)) % 360
        coords_label.text = f"X: {sm.robot_x:.2f} м | Y: {sm.robot_y:.2f} м | Yaw: {yaw_deg}°"

        # 3. SVG карта
        map_html.content = render_arena_svg()

        # 4. Карточка LLM
        if sm.is_streaming:
            tokens_display.content = sm.streaming_tokens
            llm_tokens_badge.text = "Генерация..."
        elif sm.command_interpretation:
            lm_id = sm.command_interpretation.target_landmark_id
            lm_info = target_details(lm_id)
            landmark_name_label.text = f"Ориентир: {lm_info.get('name_ru', lm_id)} [{lm_id}]"
            strategy_label.text = f"Тактика: {sm.command_interpretation.search_strategy} (задержка: {sm.command_interpretation.latency_sec:.2f}с | {sm.command_interpretation.token_count} токенов)"
            reasoning_label.text = f"{sm.command_interpretation.reasoning}"

            # Данные nav2_goals / nav2_goal из JSON
            goals = getattr(sm.command_interpretation, 'nav2_goals', None) or []
            goal = sm.command_interpretation.nav2_goal
            if goals and len(goals) > 1:
                lines = []
                for i, g in enumerate(goals, 1):
                    yd = int(math.degrees(g.get('yaw', 0.0))) % 360
                    lines.append(f"#{i}: [{g.get('x',0.0):.2f}, {g.get('y',0.0):.2f}] {yd}°")
                nav2_goal_coords_label.text = "  •  ".join(lines)
                nav2_goal_status.text = f"{len(goals)} ТОЧКИ"
                nav2_goal_status.classes(replace="text-xs bg-purple-700 text-purple-100 font-bold")
            elif goal:
                yaw_deg = int(math.degrees(goal.get('yaw', 0.0))) % 360
                nav2_goal_coords_label.text = f"frame_id: {goal.get('frame_id','map')} | X: {goal.get('x',0.0):.2f} м | Y: {goal.get('y',0.0):.2f} м | Yaw: {yaw_deg}°"
                nav2_goal_status.text = "АКТИВНА"
                nav2_goal_status.classes(replace="text-xs bg-purple-700 text-purple-100 font-bold")
            else:
                nav2_goal_coords_label.text = "nav2_goal: null (не определена на карте)"
                nav2_goal_status.text = "NULL"
                nav2_goal_status.classes(replace="text-xs bg-slate-800 text-slate-400")

            # Очередь ячеек поиска (до 4 точек)
            if sm.waypoints_queue:
                waypoints_queue_badge.text = f"Точка {sm.current_waypoint_idx + 1} из {len(sm.waypoints_queue)}"
                waypoints_queue_badge.classes(replace="text-xs bg-indigo-700 text-indigo-100 font-bold")
                lines = []
                for idx, wp in enumerate(sm.waypoints_queue):
                    marker = "▶ " if idx == sm.current_waypoint_idx else "  "
                    lines.append(f"{marker}[{idx+1}] ({wp.x:.2f}, {wp.y:.2f}) {wp.name}")
                waypoints_list_label.text = "\n".join(lines)
            else:
                waypoints_queue_badge.text = "0/0"
                waypoints_list_label.text = "Маршрут не сформирован"

            # Все токены от LLM
            if sm.command_interpretation.raw_text:
                tokens_display.content = sm.command_interpretation.raw_text
                llm_tokens_badge.text = f"{sm.command_interpretation.token_count} токенов"

        # 4b. Карточка осмотра сектора 90° и удержания
        if sm.state == MissionState.SEARCHING_VICTIM:
            phase_ru = {"ROTATE": "Наведение в секторе", "PAUSE": "Стабилизация 2.0с", "CHECK": "Анализ QR"}.get(sm.spin_phase, sm.spin_phase)
            deg = round(math.degrees(sm.SCAN_OFFSETS[min(sm.spin_step, 3)]))
            scan_step_badge.text = f"ШАГ {sm.spin_step + 1}/4 ({deg}°)"
            scan_step_badge.classes(replace="text-xs bg-amber-600 text-black font-bold animate-pulse")
            scan_info_label.text = f"Фаза: {phase_ru} | Время фазы: {sm.spin_timer:.1f}с"
        elif sm.state == MissionState.WAIT_5_SECONDS:
            wait_el = (time.time() - sm.wait_timer_start) if sm.wait_timer_start else 0.0
            scan_step_badge.text = f"ФИКСАЦИЯ 5с ({min(5.0, wait_el):.1f}/5.0с)"
            scan_step_badge.classes(replace="text-xs bg-cyan-600 text-white font-bold animate-pulse")
            scan_info_label.text = "Фигурка найдена. Подтверждаем пять секунд неподвижности"
        else:
            scan_step_badge.text = "НЕАКТИВЕН"
            scan_step_badge.classes(replace="text-xs bg-gray-700 text-slate-400")
            scan_info_label.text = "Осмотр запускается при прибытии в целевую ячейку"

        if sm.wait_timer_start is not None and sm.state == MissionState.WAIT_5_SECONDS:
            wait_el = time.time() - sm.wait_timer_start
            hold_timer_label.text = f"Удержание: {wait_el:.1f} / 5.0 с {'(ГОТОВО)' if wait_el >= 5.0 else ''}"
        else:
            hold_timer_label.text = "Удержание в ячейке: —"

        # 5. Карточка QR-кода (текст + 1 снимок прочитанного QR)
        with sm.lock:
            confirmed_qr = sm.qr_code_data if sm.qr_scanned else None
            latest_qr = sm.latest_qr_text
            simulated = sm.mock_mode
            snapshot_b64 = sm.latest_qr_image_b64
            snapshot_bytes = sm.latest_qr_image_bytes
            victim_detected = sm.victim_detected
            victim_b64 = sm.latest_victim_image_b64
            victim_bytes = sm.latest_victim_image_bytes

        if confirmed_qr:
            qr_text_label.text = confirmed_qr
            if simulated:
                qr_status_badge.text = "QR: симуляция"
                qr_status_badge.classes(replace="bg-amber-600 text-white text-xs w-fit mb-2")
            else:
                qr_status_badge.text = "QR подтверждён"
                qr_status_badge.classes(replace="bg-emerald-600 text-white text-xs w-fit mb-2 font-bold")
        elif latest_qr and latest_qr.strip():
            qr_text_label.text = latest_qr
            qr_status_badge.text = "QR считан"
            qr_status_badge.classes(replace="bg-cyan-600 text-white text-xs w-fit mb-2 font-bold")
        else:
            qr_status_badge.text = "QR не считан"
            qr_status_badge.classes(replace="bg-gray-600 text-white text-xs w-fit mb-2")
            qr_text_label.text = "Ожидание подтверждённого QR-кода с камеры..."

        if snapshot_bytes and not snapshot_b64:
            snapshot_b64 = base64.b64encode(snapshot_bytes).decode('ascii')
        source = f"data:image/jpeg;base64,{snapshot_b64}" if snapshot_b64 else ""
        if qr_image_preview.source != source:
            qr_image_preview.set_source(source)
        qr_snapshot.visible = bool(source)

        # 5b. Один снимок найденного пострадавшего
        if victim_bytes and not victim_b64:
            victim_b64 = base64.b64encode(victim_bytes).decode('ascii')
        if victim_b64:
            victim_source = f"data:image/jpeg;base64,{victim_b64}"
            if victim_image_preview.source != victim_source:
                victim_image_preview.set_source(victim_source)
            victim_image_preview.visible = True
            victim_empty_label.visible = False
            victim_status_badge.text = "Пострадавший найден"
            victim_status_badge.classes(replace="text-xs font-mono px-2 py-0.5 rounded bg-emerald-600 text-white font-bold")
        elif victim_detected:
            victim_image_preview.visible = False
            victim_empty_label.text = "Пострадавший обнаружен, ожидание кадра (/vision/victim/image/compressed)..."
            victim_empty_label.visible = True
            victim_status_badge.text = "Обнаружен (без фото)"
            victim_status_badge.classes(replace="text-xs font-mono px-2 py-0.5 rounded bg-amber-600 text-white font-bold")
        else:
            victim_image_preview.visible = False
            victim_empty_label.text = "Ожидание одного кадра при обнаружении (/vision/victim/image/compressed)..."
            victim_empty_label.visible = True
            victim_status_badge.text = "Не обнаружен"
            victim_status_badge.classes(replace="text-xs font-mono px-2 py-0.5 rounded bg-gray-600 text-white")

        # 6. Добавление новых строк в судейский лог
        current_len = len(sm.logs)
        if current_len > last_rendered_log_count:
            new_entries = sm.logs[last_rendered_log_count:current_len]
            last_rendered_log_count = current_len

            with log_container:
                for entry in new_entries:
                    color_class = "text-slate-300"
                    if entry.category == "EMERGENCY":
                        color_class = "text-rose-400 font-bold"
                    elif entry.category == "WARN":
                        color_class = "text-yellow-400"
                    elif entry.category == "NAV":
                        color_class = "text-cyan-300"
                    elif entry.category == "LLM":
                        color_class = "text-blue-300 font-semibold"
                    elif entry.category == "VISION":
                        color_class = "text-emerald-300 font-semibold"
                    elif entry.category == "QR":
                        color_class = "text-sky-300 font-bold"
                    elif entry.category == "STATE":
                        color_class = "text-amber-300 font-semibold"

                    ui.label(f"[{entry.timestamp}] [{entry.category:8s}] {entry.message}").classes(color_class)

    ui.timer(0.1, update_dashboard)


# ============================================================================
# 5. ТОЧКА ВХОДА (MAIN)
# ============================================================================

def main(args=None):
    """Точка запуска Mission Orchestrator и Web Dashboard."""
    import argparse
    parser = argparse.ArgumentParser(description="IJKbot Mission State Machine & Judge Dashboard")
    parser.add_argument("--port", type=int, default=8080, help="Порт NiceGUI веб-сервера (по умолчанию 8080)")
    parser.add_argument("--host", type=str, default="0.0.0.0", help="Хост веб-сервера")
    parser.add_argument("--mock", action="store_true", default=True, help="Запуск в режиме симуляции (по умолчанию True)")
    parser.add_argument("--no-mock", dest="mock", action="store_false", help="Запуск с реальным ROS 2 железом")
    parser.add_argument("--llm-host", type=str, default=os.environ.get("OLLAMA_HOST", "http://localhost:11434"), help="URL хоста Ollama (по умолчанию http://localhost:11434)")
    parser.add_argument("--llm-model", type=str, default=os.environ.get("OLLAMA_MODEL", "qwen3.5:9b"), help="Имя модели Ollama")
    parser.add_argument("--headless", action="store_true", help="Запуск без Web GUI (только ROS 2)")

    clean_args = []
    raw_args = list(args if args is not None else sys.argv[1:])
    i = 0
    while i < len(raw_args):
        a = raw_args[i]
        if a.startswith("--ros-args") or a.startswith("-r"):
            i += 1
            continue
        if a == "--mock" and i + 1 < len(raw_args) and raw_args[i + 1].lower() in {"false", "0", "no"}:
            clean_args.append("--no-mock")
            i += 2
            continue
        if a == "--mock" and i + 1 < len(raw_args) and raw_args[i + 1].lower() in {"true", "1", "yes"}:
            clean_args.append("--mock")
            i += 2
            continue
        if a.lower() in {"--mock=false", "--mock=0", "--mock=no"}:
            clean_args.append("--no-mock")
            i += 1
            continue
        if a.lower() in {"--mock=true", "--mock=1", "--mock=yes"}:
            clean_args.append("--mock")
            i += 1
            continue
        clean_args.append(a)
        i += 1

    parsed_args, _ = parser.parse_known_args(clean_args)

    print("=" * 70)
    print("IJKbot — Mission State Machine & Judge Web Dashboard (Этап 5)")
    print(f"Режим: {'СИМУЛЯЦИЯ (Mock)' if parsed_args.mock else 'ФИЗИЧЕСКОЕ ЖЕЛЕЗО (Hardware)'}")
    print(f"Ollama Хост: {parsed_args.llm_host} | Модель: {parsed_args.llm_model}")
    print(f"Веб-интерфейс: http://{parsed_args.host}:{parsed_args.port}")
    print("=" * 70)

    llm_client = LLMClient(host=parsed_args.llm_host, model=parsed_args.llm_model)
    sm = MissionStateMachine(llm_client=llm_client, mock_mode=parsed_args.mock)

    if ROS2_AVAILABLE:
        ros_wrapper = MissionROSNode(sm)
        ros_wrapper.spin_in_background()

    if parsed_args.headless or not NICEGUI_AVAILABLE:
        print("[HEADLESS] Запуск в консольном режиме.")
        try:
            while True:
                sm.step(0.1)
                time.sleep(0.1)
        except KeyboardInterrupt:
            print("Остановка по сигналу.")
    else:
        # Миссия не должна зависеть от открытой вкладки судейского интерфейса.
        stop_mission_loop = threading.Event()

        def run_mission_loop() -> None:
            while not stop_mission_loop.is_set():
                try:
                    sm.step(0.1)
                except Exception as error:
                    sm._log('ERROR', f'Ошибка цикла миссии: {error}')
                stop_mission_loop.wait(0.1)

        mission_thread = threading.Thread(target=run_mission_loop, daemon=True)
        mission_thread.start()

        @ui.page('/')
        def index():
            build_judge_dashboard(sm)

        try:
            ui.run(
                host=parsed_args.host,
                port=parsed_args.port,
                title="IJKbot — Центр Управления Миссией",
                favicon="🤖",
                reload=False,
                show=False
            )
        finally:
            stop_mission_loop.set()
            mission_thread.join(timeout=2.0)


if __name__ in {"__main__", "__mp_main__"}:
    main()
