#!/usr/bin/env python3
"""
llm_client.py — Модуль взаимодействия с локальной LLM (Qwen 3.5 9B через Ollama)
для мобильного робота IJKbot (Хакатон «Эвакуация», Кубок РТК Высшая Лига).

Реализует:
1. Строгую типизацию ориентиров полигона (7 допустимых ID)
2. Запросы к Ollama API в режиме Structured Outputs (JSON Schema)
3. Парсинг, валидацию ответа и расчёт задержки инференса (<2 сек на RTX 5060)
4. Детерминированный fallback-парсер по семантическим ключевым словам на случай сбоя сети/LLM
5. ROS 2 ноду для интеграции в общую шину робота
"""

import os
import sys
import json
import time
import re
import math
from pathlib import Path
from enum import Enum
from typing import Dict, Any, Optional, List, Callable, Tuple
from dataclasses import dataclass, asdict, field

try:
    import requests
    HAS_REQUESTS = True
except ImportError:
    import urllib.request
    import urllib.error
    HAS_REQUESTS = False


class LandmarkID(str, Enum):
    """Строго определенные ориентиры и препятствия полигона регламента."""
    SMOKE_TOWER = "smoke_tower"      # Здание «Стакан» с динамической имитацией задымления/огня
    PANEL_HOUSE = "panel_house"      # Разрушенный двухсекционный панельный дом
    BRIDGES = "bridges"              # Мостовые переходы (2 моста с бортиками)
    TANKER_TRUCK = "tanker_truck"    # Аварийный опрокинутый бензовоз / разлив топлива
    FALLEN_TREE = "fallen_tree"      # Упавшее дерево (макет искусственной берёзы 450 мм)
    CAR_JAM = "car_jam"              # Транспортный затор из легковых машин 1:32
    DEBRIS_PVC = "debris_pvc"        # Завал из фрагментов ПВХ (строительные обломки)


# Описание ориентиров для формирования промпта и судейских отчетов
LANDMARK_DETAILS: Dict[LandmarkID, Dict[str, Any]] = {
    LandmarkID.SMOKE_TOWER: {
        "name_ru": "Макет здания типа «Стакан»",
        "description": "Цилиндрическое строение диаметром 660 мм и высотой 800 мм с ультразвуковым задымлением и светодиодной подсветкой очага пожара.",
        "default_strategy": "inspect_perimeter",
        "aliases": ["стакан", "башня", "дым", "задымление", "пожар", "возгорание", "пар", "очаг", "круглое здание", "цилиндр"]
    },
    LandmarkID.PANEL_HOUSE: {
        "name_ru": "Макет разрушенного панельного дома",
        "description": "Разрушенный панельный дом габаритами 1400х500х720 мм, занимающий две ячейки полигона.",
        "default_strategy": "approach_and_scan_facade",
        "aliases": ["панельный дом", "панелька", "разрушенный дом", "обрушившееся здание", "плиты", "руины", "многоэтажка"]
    },
    LandmarkID.BRIDGES: {
        "name_ru": "Мостовые переходы",
        "description": "Два мостовых перехода с высотой проезжей части 55 мм и боковыми защитными ограждениями.",
        "default_strategy": "cross_and_inspect_underpass",
        "aliases": ["мост", "мостовой переход", "мосты", "эстакада", "путепровод", "пандус", "ограждения"]
    },
    LandmarkID.TANKER_TRUCK: {
        "name_ru": "Макет аварийного бензовоза",
        "description": "Аварийный бензовоз, опрокинутый на бок, с имитацией разлива топлива.",
        "default_strategy": "approach_cautiously_check_leak",
        "aliases": ["бензовоз", "автоцистерна", "цистерна", "разлив топлива", "разлив бензина", "перевернутый грузовик", "горючее"]
    },
    LandmarkID.FALLEN_TREE: {
        "name_ru": "Упавшее дерево",
        "description": "Макет искусственной берёзы высотой 450 мм, перекрывающий проезд.",
        "default_strategy": "inspect_around_branches",
        "aliases": ["упавшее дерево", "поваленная береза", "березка", "ствол", "бревно", "ветки", "дерево на дороге"]
    },
    LandmarkID.CAR_JAM: {
        "name_ru": "Транспортный затор",
        "description": "Затор на дороге, сформированный из моделей легковых автомобилей масштаба 1:32.",
        "default_strategy": "scan_adjacent_cells",
        "aliases": ["затор", "пробка", "скопление автомобилей", "скопление машин", "брошенные машины", "легковые авто"]
    },
    LandmarkID.DEBRIS_PVC: {
        "name_ru": "Завал из фрагментов ПВХ",
        "description": "Завал из фрагментов поливинилхлорида, имитирующий строительные обломки.",
        "default_strategy": "inspect_debris_perimeter",
        "aliases": ["завал", "пвх", "поливинилхлорид", "строительные обломки", "обломки конструкций", "строительный мусор", "пластиковые трубы"]
    }
}


MAP_OBJECT_DETAILS: Dict[str, Dict[str, Any]] = {
    "start": {"name_ru": "Старт / пункт сбора", "aliases": ["старт", "пункт сбора"]},
    "parking": {"name_ru": "Парковка", "aliases": ["парковк"]},
    "yellow_building_debris": {"name_ru": "Обломки жёлтого здания", "aliases": ["обломки жёлтого здания", "обломки желтого здания"]},
    "yellow_building": {"name_ru": "Жёлтое здание", "aliases": ["жёлт", "желт"]},
    "blue_building": {"name_ru": "Синее здание", "aliases": ["синее", "синего", "синему"]},
    "river": {"name_ru": "Река", "aliases": ["река", "реке", "реку", "берег"]},
}

ALLOWED_TARGET_IDS = [
    # Статичные ориентиры арены (главные приоритетные объекты)
    "blue_building",
    "yellow_building",
    "yellow_building_debris",
    "bridges",
    "parking",
    "river",
    # Регламентные ориентиры
    "smoke_tower",
    "panel_house",
    "tanker_truck",
    "fallen_tree",
    "car_jam",
    "debris_pvc",
    "start",
]


STATIC_TARGET_IDS = ["yellow_building", "parking", "blue_building", "river", "bridges"]
MOVABLE_OBJECT_DETAILS: Dict[str, Dict[str, Any]] = {
    'tanker_truck': {'name_ru': 'Бензовоз', 'pattern': r'\b(?:бензовоз\w*|автоцистерн\w*|цистерн\w*)\b'},
    'fallen_tree': {'name_ru': 'Упавшее дерево', 'pattern': r'\b(?:упавш\w*|повален\w*)\s+(?:дерев\w*|берез\w*)\b'},
    'car_jam': {'name_ru': 'Автомобильный затор', 'pattern': r'\b(?:затор\w*|пробк\w*)\b'},
    'debris_pvc': {'name_ru': 'Завал', 'pattern': r'\b(?:завал\w*|обломк\w*)\b'},
    'trash_bin': {'name_ru': 'Мусорный бак', 'pattern': r'\b(?:мусорн\w*\s+(?:бак\w*|контейнер\w*)|урн\w*)\b'},
    'bus_stop': {'name_ru': 'Автобусная остановка', 'pattern': r'\b(?:автобусн\w*\s+остановк\w*|остановк\w*\s+автобус\w*)\b'},
}


def movable_mentions(text: str) -> List[str]:
    """Find explicit movable-object names; location is never inferred here."""
    normalized = text.lower().replace('ё', 'е')
    return [key for key, details in MOVABLE_OBJECT_DETAILS.items()
            if re.search(details['pattern'], normalized)]


VALID_LOCAL_OBJECT_IDS = [
    "tanker_truck",
    "fallen_tree",
    "car_jam",
    "debris_pvc",
    "bus_stop",
    "trash_bin",
    "yellow_building_debris",
]
STATIC_PATTERNS = {
    "blue_building": r"\b(?:(?:син\w*|голуб\w*)\s+(?:здани\w*|дом\w*)|(?:здани\w*|дом\w*)\s+(?:син\w*|голуб\w*))\b",
    "yellow_building": r"\b(?:желт\w*\s+(?:здани\w*|дом\w*)|(?:здани\w*|дом\w*)\s+желт\w*)\b",
    "parking": r"\b(?:парков\w*)\b",
    "river": r"\b(?:рек(?:а|и|е|у|ой|ою)|речк\w*)\b",
    "bridges": r"\b(?:мост(?:а|у|ом|е|ы|ов|ам|ами|ах|овой|ового|овым|овые|овых)?|эстакад\w*|путепровод\w*)\b",
}


def static_mentions(text: str) -> List[str]:
    """Explicit map anchors; colors must describe a house/building, not a car."""
    normalized = text.lower().replace('ё', 'е')
    return [key for key, pattern in STATIC_PATTERNS.items() if re.search(pattern, normalized)]


def target_details(target_id: str) -> Dict[str, Any]:
    """Return a description for either a regulation landmark or a map object."""
    try:
        return LANDMARK_DETAILS[LandmarkID(target_id)]
    except (ValueError, KeyError):
        return MAP_OBJECT_DETAILS.get(target_id, {})


def load_arena(path: Optional[str] = None) -> Dict[str, Any]:
    """Load the same editable semantic map in source and installed workspaces."""
    if path is None:
        path = os.environ.get('IJKBOT_ARENA_FILE')
    if path is None:
        source = Path(__file__).resolve().parent / 'config' / 'arena.json'
        if source.is_file():
            path = str(source)
        else:
            from ament_index_python.packages import get_package_share_directory
            path = str(Path(get_package_share_directory('brain')) / 'config/arena.json')
    with open(path, encoding='utf-8') as stream:
        return json.load(stream)


def validate_nav2_goal(goal: Any, _landmark_id: str, arena: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    """Accept only one of the configured approach poses on the semantic map."""
    if goal is None:
        return None
    if not isinstance(goal, dict) or set(goal) != {'frame_id', 'x', 'y', 'yaw'}:
        raise ValueError('nav2_goal must contain frame_id, x, y, yaw')
    if goal['frame_id'] != 'map':
        raise ValueError('nav2_goal must be in map')
    values = [goal[k] for k in ('x', 'y', 'yaw')]
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) for v in values):
        raise ValueError('nav2_goal coordinates must be finite numbers')
    if _landmark_id == "unknown":
        candidates = [
            p
            for static_id in STATIC_TARGET_IDS
            for p in arena.get('objects', {}).get(static_id, {}).get('goals', [])
        ]
    else:
        candidates = arena.get('objects', {}).get(_landmark_id, {}).get('goals', [])
    match = next((p for p in candidates if all(abs(a-b) < 1e-4 for a, b in zip(values, p))), None)
    if match is None:
        raise ValueError('nav2_goal is not an allowed approach pose on the map')
    x, y, yaw = match
    if not (0 < x < arena['size_m'][0] and 0 < y < arena['size_m'][1]):
        raise ValueError('Goal outside the arena')
    cell = [int(x / arena['cell_size_m']), int(y / arena['cell_size_m'])]
    if cell in arena['blocked_cells']:
        raise ValueError('Goal inside a blocked cell')
    return dict(frame_id='map', x=x, y=y, yaw=yaw)


def validate_nav2_goals(goals: Any, target_id: str, arena: Dict[str, Any]) -> List[Dict[str, Any]]:
    """Accept candidate approach poses on the semantic map."""
    if not goals or not isinstance(goals, list):
        return []
    res = []
    for g in goals:
        try:
            v = validate_nav2_goal(g, target_id, arena)
            if v:
                res.append(v)
        except Exception:
            pass
    return res


def arena_sweep_goals(arena: Dict[str, Any]) -> List[Dict[str, Any]]:
    """Return deduplicated valid inspection poses covering all static landmarks on the arena."""
    goals: List[Dict[str, Any]] = []
    seen_cells: set[Tuple[int, int]] = set()
    cell_size = float(arena.get('cell_size_m', 0.8))
    for static_id in STATIC_TARGET_IDS:
        for g in default_nav2_goals(static_id, arena):
            try:
                valid = validate_nav2_goal(g, static_id, arena)
            except Exception:
                valid = None
            if valid is None:
                continue
            cell = (int(valid['x'] / cell_size), int(valid['y'] / cell_size))
            if cell not in seen_cells:
                seen_cells.add(cell)
                goals.append(valid)
    return goals


def default_nav2_goals(target_id: str, arena: Dict[str, Any]) -> List[Dict[str, Any]]:
    """Return all configured approach poses for the target object (e.g. all 4 inspection points)."""
    if target_id == "unknown":
        return arena_sweep_goals(arena)
    goals = arena.get('objects', {}).get(target_id, {}).get('goals', [])
    if not goals and target_id == LandmarkID.PANEL_HOUSE.value:
        goals = arena.get('objects', {}).get('yellow_building', {}).get('goals', [])
    res = []
    for p in goals:
        if len(p) >= 3:
            res.append(dict(frame_id='map', x=float(p[0]), y=float(p[1]), yaw=float(p[2])))
    return res


def default_nav2_goal(target_id: str, arena: Dict[str, Any]) -> Optional[Dict[str, Any]]:
    """Return the first configured approach pose, or no pose for an unmapped target."""
    goals = default_nav2_goals(target_id, arena)
    return goals[0] if goals else None


LANDMARK_CANDIDATE_WAYPOINTS: Dict[str, List[List[float]]] = {
    LandmarkID.SMOKE_TOWER.value: [
        [0.4, 2.8, 0.0],
        [0.4, 3.6, 0.0],
        [1.2, 3.6, -1.570796],
        [0.4, 2.0, 1.570796],
    ],
    LandmarkID.PANEL_HOUSE.value: [
        [2.0, 2.8, 3.141593],
        [2.0, 3.6, -1.570796],
        [2.0, 2.0, 1.570796],
        [1.2, 3.6, 0.0],
    ],
    LandmarkID.BRIDGES.value: [
        [2.8, 3.6, 0.0],
        [3.6, 2.8, 1.570796],
        [2.8, 2.0, 1.570796],
        [3.6, 3.6, 3.141593],
    ],
    LandmarkID.TANKER_TRUCK.value: [
        [2.0, 1.2, 0.0],
        [2.0, 0.4, 1.570796],
        [2.0, 2.0, -1.570796],
        [3.6, 1.2, 3.141593],
    ],
    LandmarkID.FALLEN_TREE.value: [
        [1.2, 0.4, 1.570796],
        [2.0, 0.4, 3.141593],
        [0.4, 2.0, 0.0],
        [2.0, 1.2, -1.570796],
    ],
    LandmarkID.CAR_JAM.value: [
        [2.8, 0.4, 1.570796],
        [2.0, 0.4, 0.0],
        [3.6, 0.4, 3.141593],
        [2.8, 2.0, -1.570796],
    ],
    LandmarkID.DEBRIS_PVC.value: [
        [0.4, 1.2, 0.0],
        [2.0, 0.4, 1.570796],
        [0.4, 2.0, -1.570796],
        [2.0, 1.2, 3.141593],
    ],
}


def get_target_waypoints(target_id: str, arena: Dict[str, Any], max_points: int = 4) -> List[Dict[str, Any]]:
    """Return up to max_points candidate approach goals on the semantic map."""
    goals = list(arena.get('objects', {}).get(target_id, {}).get('goals', []))
    if target_id in LANDMARK_CANDIDATE_WAYPOINTS:
        for g in LANDMARK_CANDIDATE_WAYPOINTS[target_id]:
            if not any(abs(g[0] - ex[0]) < 1e-4 and abs(g[1] - ex[1]) < 1e-4 for ex in goals):
                goals.append(g)

    blocked = arena.get('blocked_cells', [])
    cell_size = arena.get('cell_size_m', 0.8)
    waypoints = []
    for g in goals:
        try:
            val = validate_nav2_goal({'frame_id': 'map', 'x': g[0], 'y': g[1], 'yaw': g[2]}, target_id, arena)
            if val and val not in waypoints:
                waypoints.append(val)
        except Exception:
            cx = int(g[0] / cell_size)
            cy = int(g[1] / cell_size)
            if [cx, cy] not in blocked and 0 < g[0] < 4.0 and 0 < g[1] < 4.0:
                item = {'frame_id': 'map', 'x': g[0], 'y': g[1], 'yaw': g[2]}
                if item not in waypoints:
                    waypoints.append(item)
        if len(waypoints) >= max_points:
            break

    if not waypoints:
        default_wp = default_nav2_goal(target_id, arena)
        if default_wp:
            waypoints.append(default_wp)
        elif target_id in LANDMARK_CANDIDATE_WAYPOINTS and LANDMARK_CANDIDATE_WAYPOINTS[target_id]:
            g0 = LANDMARK_CANDIDATE_WAYPOINTS[target_id][0]
            waypoints.append({'frame_id': 'map', 'x': g0[0], 'y': g0[1], 'yaw': g0[2]})

    return waypoints[:max_points]


@dataclass
class CommandInterpretation:
    """Структурированная команда и семантический результат работы LLM."""
    target_landmark_id: str
    search_strategy: str
    reasoning: str
    confidence: float = 1.0
    source: str = "llm"               # "llm" или "heuristic_fallback"
    latency_sec: float = 0.0
    raw_response: Optional[Dict[str, Any]] = None
    nav2_goal: Optional[Dict[str, Any]] = None
    nav2_goals: Optional[List[Dict[str, Any]]] = None
    target_waypoints: List[Dict[str, Any]] = field(default_factory=list)
    raw_text: str = ""
    token_count: int = 0
    local_object_id: Optional[str] = None

    def to_dict(self) -> Dict[str, Any]:
        """Конвертация в словарь."""
        return asdict(self)

    def to_json(self, indent: int = 2) -> str:
        """Сериализация в форматированный JSON."""
        return json.dumps(self.to_dict(), ensure_ascii=False, indent=indent)

    def is_valid(self) -> bool:
        """Проверка валидности ориентира или объекта карты."""
        if self.target_landmark_id in STATIC_TARGET_IDS:
            return True
        return self.target_landmark_id == "unknown" and self.local_object_id in VALID_LOCAL_OBJECT_IDS


# Системный промпт с описанием правил и ориентиров полигона
SYSTEM_PROMPT = (
    'Определи район поиска по сохранённой семантической карте. Верни JSON по схеме. '
    'Статичные ориентиры: yellow_building, blue_building, bridges, river, parking. '
    'Парковка — постоянный ориентир. Автобусная остановка (bus_stop), обломки (debris_pvc), '
    'бензовоз (tanker_truck), дерево (fallen_tree), затор (car_jam), мусорный бак (trash_bin) '
    'могут перемещаться, поэтому выбирай их как local_object_id рядом со статичным ориентиром. '
    'Если назван бензовоз, local_object_id=tanker_truck; упавшее дерево=fallen_tree; '
    'затор/пробка=car_jam; завал/обломки=debris_pvc; мусорный бак=trash_bin; '
    'автобусная остановка=bus_stop. Никогда не опускай явно названный перемещаемый объект. '
    'Координаты и описание объектов бери из карты, не придумывай положение перемещаемых объектов. '
    'Учитывай отрицания и исправления. При неоднозначном районе верни unknown. '
    'search_strategy=inspect_perimeter. reasoning — краткое объяснение на русском.'
)

# JSON Schema для Structured Outputs Ollama
OLLAMA_JSON_SCHEMA = {
    "type": "object",
    "properties": {
        "target_landmark_id": {
            "type": "string",
            "enum": STATIC_TARGET_IDS + ["unknown"]
        },
        "search_strategy": {
            "type": "string"
        },
        "reasoning": {
            "type": "string"
        },
        "local_object_id": {
            "type": ["string", "null"],
            "enum": VALID_LOCAL_OBJECT_IDS + [None]
        },
    },
    "required": ["target_landmark_id", "search_strategy", "reasoning", "local_object_id"],
    "additionalProperties": False
}


class LLMClient:
    """Клиент локальной LLM через Ollama API с поддержкой JSON-режима и отказоустойчивости."""

    def __init__(
        self,
        host: Optional[str] = None,
        model: Optional[str] = None,
        timeout: float = 120.0,
        temperature: float = 0.0,
        arena_file: Optional[str] = None
    ):
        if host is None:
            host = os.environ.get("OLLAMA_HOST", "http://localhost:11434")
        if not host.startswith("http://") and not host.startswith("https://"):
            host = f"http://{host}"
        self.host = host.rstrip("/")
        self.model = model or os.environ.get("OLLAMA_MODEL", "qwen3.5:9b")
        self.timeout = timeout
        self.temperature = temperature
        self.arena = load_arena(arena_file)

    def is_available(self) -> bool:
        """Проверка доступности сервера Ollama."""
        url = f"{self.host}/api/tags"
        try:
            if HAS_REQUESTS:
                resp = requests.get(url, timeout=2.0)
                return resp.status_code == 200
            else:
                req = urllib.request.Request(url)
                with urllib.request.urlopen(req, timeout=2.0) as r:
                    return r.status == 200
        except Exception:
            return False

    def warmup(self) -> bool:
        """Предзагрузка модели в VRAM с бесконечным keep_alive для мгновенного отклика."""
        url = f"{self.host}/api/generate"
        payload = {
            "model": self.model,
            "prompt": "",
            "options": {"num_ctx": 4096},
            "keep_alive": -1,
            "stream": False
        }
        try:
            if HAS_REQUESTS:
                resp = requests.post(url, json=payload, timeout=self.timeout)
                return resp.status_code == 200
            else:
                req = urllib.request.Request(
                    url,
                    data=json.dumps(payload).encode("utf-8"),
                    headers={"Content-Type": "application/json"}
                )
                with urllib.request.urlopen(req, timeout=self.timeout) as r:
                    return r.status == 200
        except Exception:
            return False

    def interpret(
        self,
        task_description: str,
        use_fallback: bool = True,
        on_token: Optional[Callable[[str], None]] = None
    ) -> CommandInterpretation:
        """
        Преобразует текстовое описание задания в структурированную команду.

        :param task_description: Текст судейского задания (русский язык)
        :param use_fallback: Включить ли эвристический fallback при недоступности LLM
        :param on_token: Опциональный коллбэк для стриминга токенов модели
        :return: CommandInterpretation объект с валидированным target_landmark_id
        """
        cleaned_text = task_description.strip()
        if not cleaned_text:
            raise ValueError("Укажите задание и статичный ориентир поиска")
        if len(movable_mentions(cleaned_text)) > 1:
            raise ValueError('Укажите одно задание с одним перемещаемым объектом за раз')

        t_start = time.time()
        try:
            if on_token is not None:
                query_res = self._query_ollama(cleaned_text, on_token=on_token)
            else:
                query_res = self._query_ollama(cleaned_text)

            if isinstance(query_res, tuple):
                raw_result, token_count = query_res
            else:
                raw_result = query_res
                token_count = len(raw_result.split())

            latency = time.time() - t_start

            parsed_json = self._extract_json(raw_result)
            explicit_objects = movable_mentions(cleaned_text)
            explicit_landmarks = static_mentions(cleaned_text)
            expected_object = explicit_objects[0] if len(explicit_objects) == 1 else None
            expected_landmark = explicit_landmarks[0] if len(explicit_landmarks) == 1 else None
            object_mismatch = expected_object is not None and parsed_json.get('local_object_id') != expected_object
            landmark_mismatch = (expected_landmark is not None and
                                 parsed_json.get('target_landmark_id') != expected_landmark)
            if object_mismatch or landmark_mismatch:
                # Retry a contradictory model answer once. The validator below
                # still rejects the answer if the LLM does not correct itself.
                constraints = []
                if expected_landmark:
                    constraints.append(f'статичный ориентир: {expected_landmark}')
                if expected_object:
                    constraints.append(f'перемещаемый объект: {expected_object}')
                correction = (cleaned_text + '\nПредыдущий JSON противоречил явным словам задания. '
                              'Проверь поля: ' + '; '.join(constraints) + '. '
                              'Верни исправленный JSON по той же схеме.')
                retry_result = self._query_ollama(correction)
                raw_result, extra_tokens = (retry_result if isinstance(retry_result, tuple)
                                            else (retry_result, len(retry_result.split())))
                token_count += extra_tokens
                parsed_json = self._extract_json(raw_result)
                latency = time.time() - t_start
            landmark_id = parsed_json.get("target_landmark_id", "").strip().lower()
            strategy = parsed_json.get("search_strategy", "inspect_perimeter_4_points").strip()
            reasoning = parsed_json.get("reasoning", "").strip()

            local_object = parsed_json.get('local_object_id')
            if isinstance(local_object, str):
                local_object = local_object.strip().lower() or None
            if local_object is not None and local_object not in VALID_LOCAL_OBJECT_IDS:
                raise ValueError("Неизвестный локальный объект")
            if expected_object and local_object != expected_object:
                raise ValueError('LLM не подтвердила явно названный перемещаемый объект')

            # Валидация ID ориентира (поддерживает статичные элементы арены или 'unknown' с подвижным объектом)
            if landmark_id == "unknown":
                if expected_landmark:
                    raise ValueError('LLM выбрала ориентир, противоречащий явному тексту задания')
                if not local_object:
                    raise ValueError("target_landmark_id='unknown' допустим только при заданном local_object_id")
                valid_goals = arena_sweep_goals(self.arena)
                if not valid_goals:
                    raise ValueError("На карте нет доступных точек обзора арены")
            else:
                if landmark_id not in STATIC_TARGET_IDS:
                    raise ValueError(f"Неизвестный target_landmark_id: '{landmark_id}'")
                if expected_landmark and landmark_id != expected_landmark:
                    raise ValueError('LLM выбрала ориентир, противоречащий явному тексту задания')
                # Точки осмотра берутся только из карты выбранного статичного объекта.
                valid_goals = default_nav2_goals(landmark_id, self.arena)
                if not valid_goals:
                    raise ValueError("У ориентира нет точек осмотра на карте")
                valid_goals = [validate_nav2_goal(g, landmark_id, self.arena) for g in valid_goals]
            goal = valid_goals[0]
            waypoints = list(valid_goals)
            strategy = "inspect_perimeter"
            # Дашборд показывает итоговый маршрут, а не выдуманные моделью координаты.
            parsed_json.update(search_strategy=strategy, nav2_goals=valid_goals,
                               nav2_goal=goal, target_waypoints=waypoints)
            raw_result = json.dumps(parsed_json, ensure_ascii=False, indent=2)

            return CommandInterpretation(
                target_landmark_id=landmark_id,
                local_object_id=local_object,
                search_strategy=strategy,
                reasoning=reasoning,
                confidence=0.98,
                source="llm",
                latency_sec=round(latency, 3),
                raw_response=parsed_json,
                nav2_goal=goal,
                nav2_goals=valid_goals,
                target_waypoints=waypoints,
                raw_text=raw_result,
                token_count=token_count
            )

        except Exception as e:
            latency = time.time() - t_start
            if use_fallback:
                fallback_res = self.fallback_heuristic_parse(cleaned_text)
                fallback_res.latency_sec = round(latency, 3)
                fallback_res.reasoning = (
                    f"[Внимание: активирован fallback из-за сбоя LLM: {e}]. "
                    + fallback_res.reasoning
                )
                fallback_res.raw_response['reasoning'] = fallback_res.reasoning
                fallback_res.raw_response['source'] = fallback_res.source
                fallback_res.raw_text = json.dumps(fallback_res.raw_response, ensure_ascii=False, indent=2)
                return fallback_res
            else:
                raise RuntimeError(f"Ошибка вызова LLM: {e}") from e

    def _query_ollama(self, prompt: str, on_token: Optional[Callable[[str], None]] = None) -> Tuple[str, int]:
        """Отправка HTTP запроса к Ollama /api/chat с JSON Schema."""
        url = f"{self.host}/api/chat"
        payload = {
            "model": self.model,
            "messages": [
                {"role": "system", "content": self.navigation_prompt()},
                {"role": "user", "content": prompt}
            ],
            "format": OLLAMA_JSON_SCHEMA,
            "think": False,
            "stream": bool(on_token and HAS_REQUESTS),
            "keep_alive": -1,
            "options": {
                "temperature": self.temperature,
                "num_predict": 512,
                "num_ctx": 4096
            }
        }

        if on_token and HAS_REQUESTS:
            response = requests.post(
                url,
                json=payload,
                headers={"Content-Type": "application/json"},
                timeout=self.timeout,
                stream=True
            )
            response.raise_for_status()
            collected = []
            eval_count = 0
            for line in response.iter_lines():
                if line:
                    chunk = json.loads(line.decode("utf-8"))
                    token = chunk.get("message", {}).get("content", "")
                    if token:
                        collected.append(token)
                        on_token(token)
                    if chunk.get("done"):
                        eval_count = chunk.get("eval_count", len(collected))
            full_str = "".join(collected)
            return full_str, eval_count

        data_bytes = json.dumps(payload).encode("utf-8")

        if HAS_REQUESTS:
            response = requests.post(
                url,
                json=payload,
                headers={"Content-Type": "application/json"},
                timeout=self.timeout
            )
            response.raise_for_status()
            res_data = response.json()
        else:
            req = urllib.request.Request(
                url,
                data=data_bytes,
                headers={"Content-Type": "application/json"}
            )
            with urllib.request.urlopen(req, timeout=self.timeout) as resp:
                res_data = json.loads(resp.read().decode("utf-8"))

        raw_content = res_data["message"]["content"]
        eval_count = res_data.get("eval_count", len(raw_content.split()))
        return raw_content, eval_count

    def navigation_prompt(self) -> str:
        """Ground interpretation in an explicit coordinate grid and allowed poses."""
        return SYSTEM_PROMPT

    def _extract_json(self, raw_content: str) -> Dict[str, Any]:
        """Извлечение и парсинг JSON из ответа модели."""
        # Удаление возможных markdown блоков ```json ... ```
        content = raw_content.strip()
        if "```" in content:
            match = re.search(r"```(?:json)?\s*(\{.*?\})\s*```", content, re.DOTALL)
            if match:
                content = match.group(1)

        return json.loads(content)

    def fallback_heuristic_parse(self, text: str) -> CommandInterpretation:
        """
        Детерминированный сопоставитель по семантическим ключевым словам.
        Выбирает только единственный явно указанный статичный ориентир.
        Приоритет отдаётся статичным элементам арены (здания, мосты, парковка).
        """
        mentions = static_mentions(text)
        # Эвристика не разрешает отрицания/сравнения нескольких мест: здесь нужна LLM.
        if len(mentions) != 1 or re.search(
                r"\b(?:не|нет|либо|или|кроме)\b|проверен|осмотрен|ошибоч|отмен", text.lower()):
            raise ValueError("Не удалось однозначно выбрать статичный ориентир. "
                             "Уточните здание, парковку, реку или мосты; проверьте Ollama.")
        best_landmark = mentions[0]
        movable = movable_mentions(text)
        if len(movable) > 1:
            raise ValueError('В задании указано несколько перемещаемых объектов; нужна LLM')
        goals = default_nav2_goals(best_landmark, self.arena)
        if not goals:
            raise ValueError("У статичного ориентира нет точек осмотра на карте")
        goals = [validate_nav2_goal(g, best_landmark, self.arena) for g in goals]
        reasoning = (f"Статичный ориентир '{best_landmark}' и перемещаемый объект "
                     f"'{movable[0] if movable else 'не задан'}' определены резервной эвристикой. "
                     "Точки осмотра взяты из конфигурации карты.")
        fallback_dict = dict(target_landmark_id=best_landmark,
            local_object_id=movable[0] if movable else None,
            search_strategy="inspect_perimeter", reasoning=reasoning,
            nav2_goals=goals, nav2_goal=goals[0], target_waypoints=goals,
            source="heuristic_fallback")
        raw_json_str = json.dumps(fallback_dict, ensure_ascii=False, indent=2)
        return CommandInterpretation(
            target_landmark_id=best_landmark, search_strategy="inspect_perimeter",
            local_object_id=movable[0] if movable else None,
            reasoning=reasoning, confidence=0.6, source="heuristic_fallback",
            raw_response=fallback_dict, nav2_goal=goals[0], nav2_goals=goals,
            target_waypoints=list(goals), raw_text=raw_json_str,
            token_count=len(raw_json_str.split()))


# ==============================================================================
# Сохранение судейского отчета в формате JSON
# ==============================================================================
def save_judge_report(
    cmd: CommandInterpretation,
    task_description: str,
    log_dir: Optional[str] = None
) -> str:
    """
    Сохраняет структурированный судейский отчет в формате JSON в папку log/.
    Создает файл с временной меткой (напр. log/llm_report_2026-09-19_20-45-00.json)
    и обновляет файл log/latest_llm_report.json.

    :param cmd: Результат интерпретации CommandInterpretation
    :param task_description: Исходный текст судейского задания
    :param log_dir: Опциональный путь к папке log (по умолчанию ищет /home/xaten/IJKbot/log)
    :return: Абсолютный путь к сохраненному файлу
    """
    if log_dir is None or not log_dir.strip():
        candidates = [
            "/home/xaten/IJKbot/log",
            os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", "log")),
            os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "log")),
            os.path.abspath("log"),
        ]
        log_dir = None
        for cand in candidates:
            if os.path.isdir(cand):
                log_dir = cand
                break
        if log_dir is None:
            log_dir = "/home/xaten/IJKbot/log"

    os.makedirs(log_dir, exist_ok=True)

    timestamp_iso = time.strftime("%Y-%m-%dT%H:%M:%S")
    timestamp_file = time.strftime("%Y-%m-%d_%H-%M-%S")

    try:
        details = target_details(cmd.target_landmark_id)
        name_ru = details["name_ru"]
        desc_ru = details.get("description", name_ru)
    except Exception:
        name_ru = "Неизвестный ориентир"
        desc_ru = ""

    report = {
        "timestamp": timestamp_iso,
        "task_description": task_description,
        "target_landmark_id": cmd.target_landmark_id,
        "landmark_name_ru": name_ru,
        "landmark_description": desc_ru,
        "search_strategy": cmd.search_strategy,
        "reasoning": cmd.reasoning,
        "confidence": cmd.confidence,
        "source": cmd.source,
        "latency_sec": cmd.latency_sec,
        "local_object_id": cmd.local_object_id,
        "nav2_goals": cmd.nav2_goals,
        "raw_response": cmd.raw_response,
        "nav2_goal": cmd.nav2_goal,
    }

    # 1. Файл с временной меткой в имени
    report_filename = f"llm_report_{timestamp_file}.json"
    report_path = os.path.join(log_dir, report_filename)
    with open(report_path, "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)

    # 2. Постоянный файл latest_llm_report.json для быстрой демонстрации судьям
    latest_path = os.path.join(log_dir, "latest_llm_report.json")
    with open(latest_path, "w", encoding="utf-8") as f:
        json.dump(report, f, ensure_ascii=False, indent=2)

    return report_path


# ==============================================================================
# ROS 2 Нода
# ==============================================================================
def create_ros_node():
    """Создает ROS 2 ноду для обработки текстовых заданий."""
    try:
        from rclpy.node import Node
        from std_msgs.msg import String
        from geometry_msgs.msg import PoseStamped
    except ImportError:
        return None

    class LLMInterpreterNode(Node):
        def __init__(self):
            super().__init__("llm_interpreter_node")
            self.declare_parameter("host", os.environ.get("OLLAMA_HOST", "http://localhost:11434"))
            self.declare_parameter("model", os.environ.get("OLLAMA_MODEL", "qwen3.5:9b"))
            self.declare_parameter("timeout", 120.0)
            self.declare_parameter("log_dir", "")
            self.declare_parameter("arena_file", "")
            self.declare_parameter("goal_topic", "/goal_pose")

            host = self.get_parameter("host").get_parameter_value().string_value
            model = self.get_parameter("model").get_parameter_value().string_value
            timeout = self.get_parameter("timeout").get_parameter_value().double_value
            log_dir_param = self.get_parameter("log_dir").get_parameter_value().string_value
            self.log_dir = log_dir_param if log_dir_param else None

            self.client = LLMClient(
                host=host, model=model, timeout=timeout,
                arena_file=self.get_parameter('arena_file').value or None)
            self.pub_goal = self.create_publisher(
                PoseStamped, self.get_parameter('goal_topic').value, 10)
            self.client.warmup()
            self.get_logger().info(
                f"LLM Interpreter Node инициализирована (Ollama: {host}, модель: {model})"
            )

            # Подписка на текстовое задание судьи
            self.sub_task = self.create_subscription(
                String,
                "/mission/judge_task",
                self.task_callback,
                10
            )

            # Публикация структурированной команды в автомат состояний
            self.pub_command = self.create_publisher(
                String,
                "/mission/target_command",
                10
            )

        def task_callback(self, msg: String):
            task_text = msg.data
            self.get_logger().info(f"Получено задание: '{task_text}'")
            cmd = self.client.interpret(task_text)
            if cmd.nav2_goal is not None:
                goal = validate_nav2_goal(cmd.nav2_goal, cmd.target_landmark_id, self.client.arena)
                pose = PoseStamped()
                pose.header.frame_id = goal['frame_id']
                pose.header.stamp = self.get_clock().now().to_msg()
                pose.pose.position.x = float(goal['x'])
                pose.pose.position.y = float(goal['y'])
                pose.pose.orientation.z = math.sin(goal['yaw'] / 2)
                pose.pose.orientation.w = math.cos(goal['yaw'] / 2)
                self.pub_goal.publish(pose)
                self.get_logger().info(f'Опубликована цель Nav2: {goal}')
            else:
                self.get_logger().warning('Цель не отправлена: нет подтверждённых координат LLM')

            self.get_logger().info(
                f"Распознан ориентир: {cmd.target_landmark_id} "
                f"(время: {cmd.latency_sec}с, источник: {cmd.source})"
            )
            self.get_logger().info(f"Обоснование: {cmd.reasoning}")

            # Сохранение судейского JSON-отчета в папку log/
            try:
                saved_file = save_judge_report(cmd, task_text, log_dir=self.log_dir)
                self.get_logger().info(f"Судейский отчет сохранен в: {saved_file}")
            except Exception as e:
                self.get_logger().warn(f"Не удалось сохранить отчет в log/: {e}")

            out_msg = String()
            out_msg.data = cmd.to_json()
            self.pub_command.publish(out_msg)

    return LLMInterpreterNode


def main():
    """Точка входа CLI / ROS 2."""
    if len(sys.argv) > 1 and not sys.argv[1].startswith("--ros-args"):
        # Прямой CLI запуск с текстом задания
        prompt_text = " ".join(sys.argv[1:])
        client = LLMClient()
        print(f"=== IJKbot LLM Interpreter CLI ===")
        print(f"Входное задание: {prompt_text}")
        print(f"Обработка через Ollama ({client.model})...")
        result = client.interpret(prompt_text)
        print("\n--- Результат распознавания ---")
        print(result.to_json(indent=2))

        # Сохранение JSON в папку log/
        saved_path = save_judge_report(result, prompt_text)
        print(f"\n[INFO] Судейский отчет успешно сохранен:")
        print(f"  -> {saved_path}")
        print(f"  -> {os.path.join(os.path.dirname(saved_path), 'latest_llm_report.json')}")
        return

    # Запуск в качестве ROS 2 ноды
    try:
        import rclpy
        rclpy.init()
        node_class = create_ros_node()
        if node_class is not None:
            node = node_class()
            rclpy.spin(node)
            node.destroy_node()
        rclpy.shutdown()
    except Exception as e:
        print(f"Ошибка запуска ROS 2 ноды: {e}", file=sys.stderr)


if __name__ == "__main__":
    main()
