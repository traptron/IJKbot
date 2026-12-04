"""Event-driven Ice Challenge mission. Outputs are requests to robot adapters."""
from dataclasses import dataclass, field
from enum import StrEnum
import math
import time
from pathlib import Path

import yaml
from typing import Callable


class Phase(StrEnum):
    IDLE = 'idle'
    TRANSIT = 'to_observation'
    AIM_ANIMAL = 'aim_animal'
    WATCH_ANIMAL = 'watch_animal'
    STAGE = 'to_staging'
    AIM_ELEMENTS = 'aim_elements'
    WATCH_ELEMENTS = 'watch_elements'
    AIM_CLEAN = 'aim_clean'
    BRUSH_MIN = 'brush_min'
    APPROACH = 'approach'
    RAMP_UP = 'ramp_up'
    CLEAN = 'clean'
    BRUSH_OFF = 'brush_off'
    COAST = 'coast'
    RETREAT = 'retreat'
    RETURN = 'return'
    DONE = 'done'
    ABORT = 'abort'


STATION_NAMES = ('L1', 'L2', 'R1', 'R2')
STATION_BY_CELL = {'A2': 1, 'A4': 2, 'D2': 3, 'D4': 4}
STATION_IDS = {name: index for index, name in enumerate(STATION_NAMES, 1)}


@dataclass(frozen=True)
class Request:
    phase: Phase
    sequence: int
    station: int | None
    motion: str
    brush: str
    target_xy: tuple[float, float] | None = None
    heading_rad: float | None = None


@dataclass
class Survey:
    letter: str | None = None
    aruco_id: int | None = None
    gauge: str | None = None
    animals: set[str] = field(default_factory=set)
    cleaning_cycle_completed: bool = False


class IceMission:
    """One instance per attempt. Call tick continuously with a monotonic clock.

    Execute each motion once per sequence. Hold means stop/cancel motion.
    Send the requested brush mode once on entry and refresh the driver with
    'keep' during active phases. Feed confirmed arrival at rest to motion_done.
    Station numbers 1..4 refer to calibrated staging, cleaning and retreat
    poses on the arena. Retreat is a backwards movement.
    """

    outputs = {
        Phase.IDLE: ('hold', 'off'), Phase.TRANSIT: ('to_observation', 'off'),
        Phase.AIM_ANIMAL: ('turn', 'off'), Phase.WATCH_ANIMAL: ('hold', 'off'),
        Phase.STAGE: ('to_staging', 'off'), Phase.AIM_ELEMENTS: ('turn', 'off'),
        Phase.WATCH_ELEMENTS: ('hold', 'off'), Phase.AIM_CLEAN: ('turn', 'off'),
        Phase.BRUSH_MIN: ('hold', 'min'), Phase.APPROACH: ('approach', 'keep'),
        Phase.RAMP_UP: ('hold', 'max'), Phase.CLEAN: ('hold', 'keep'),
        Phase.BRUSH_OFF: ('hold', 'off'), Phase.COAST: ('hold', 'off'),
        Phase.RETREAT: ('back_up', 'off'), Phase.RETURN: ('to_start', 'off'),
        Phase.DONE: ('hold', 'off'), Phase.ABORT: ('hold', 'off'),
    }

    def __init__(self, *, coast_seconds: float, clock: Callable[[], float] = time.monotonic,
                 map_path: Path | None = None):
        if not math.isfinite(coast_seconds) or coast_seconds <= 0:
            raise ValueError('Specify measured brush coast time in seconds')
        if map_path is None:
            map_path = Path(__file__).resolve().parents[1] / 'nav2/maps/ice.armatures.yaml'
            if not map_path.is_file():
                from ament_index_python.packages import get_package_share_directory
                map_path = Path(get_package_share_directory('nav2')) / 'maps/ice.armatures.yaml'
        self.map = yaml.safe_load(Path(map_path).read_text())
        self.clock = clock
        self.coast_seconds = coast_seconds
        self.phase = Phase.IDLE
        self.sequence = 0
        self.station = None
        self.surveys = {i: Survey() for i in STATION_IDS.values()}
        self.history = []
        self.feedback_at = -math.inf
        self.feedback = None
        self.started = self.entered = 0.0

    def _enter(self, phase: Phase, reason: str = ''):
        self.phase = phase
        self.sequence += 1
        self.entered = self.clock()
        self.history.append((self.entered, self.station, phase, reason))

    @property
    def request(self) -> Request:
        motion, brush = self.outputs[self.phase]
        xy = heading = None
        if self.phase == Phase.RETURN:
            xy = self.map['start_xy']
        elif self.station and motion != 'hold':
            name = STATION_NAMES[self.station - 1]
            pair = self.map['pairs'][name[0]]
            observation = pair['animal_observation']
            if self.phase in (Phase.TRANSIT, Phase.AIM_ANIMAL):
                xy = observation['xy']
                heading = observation['heading_to_pipe_rad'][name]
            else:
                xy = pair['approach_xy']
                heading = pair['pipes'][name]['heading_from_approach_rad']
                if self.phase == Phase.APPROACH:
                    xy = (xy[0] + .20 * math.cos(heading), xy[1] + .20 * math.sin(heading))
        return Request(self.phase, self.sequence, self.station, motion, brush,
                       tuple(xy) if xy is not None else None, heading)

    def brush_state(self, mode: str, speed: float, target: float, ramping: bool):
        """Forward each newly received /brushes/state sample, in receipt order."""
        if self.phase not in (Phase.IDLE, Phase.DONE, Phase.ABORT) and self.clock() - self.feedback_at > .75:
            self.abort("brush feedback lost")
        self.feedback_at = self.clock()
        self.feedback = (mode, speed, target, ramping)
        self.tick()

    def start(self):
        if self.phase != Phase.IDLE:
            raise RuntimeError('Attempt already started')
        if self.clock() - self.feedback_at > .75 or self.feedback != ('off', 0, 0, False):
            raise RuntimeError('Fresh disarmed brush feedback required')
        self.started = self.clock()
        self.station = 1
        self._enter(Phase.TRANSIT)

    def abort(self, reason: str):
        if self.phase not in (Phase.DONE, Phase.ABORT):
            self._enter(Phase.ABORT, reason)

    def observe(self, station: int | str, *, letter=None, aruco_id=None, gauge=None, animal=None):
        """Associate by object cell (or previously validated station ID), never camera cell."""
        if self.phase in (Phase.IDLE, Phase.DONE, Phase.ABORT):
            return
        if isinstance(station, str):
            key = station.strip().upper()
            station = STATION_IDS.get(key, STATION_BY_CELL.get(key))
        if station not in self.surveys:
            return
        survey = self.surveys[station]
        if letter is not None:
            survey.letter = letter
        if aruco_id is not None:
            survey.aruco_id = aruco_id
        if gauge is not None:
            survey.gauge = gauge
        if animal is not None:
            if animal:
                survey.animals.add(animal)
        self.tick()

    def motion_done(self, sequence: int, success: bool):
        self.tick()
        if sequence != self.sequence:
            return
        following = {Phase.TRANSIT: Phase.AIM_ANIMAL, Phase.AIM_ANIMAL: Phase.WATCH_ANIMAL,
                     Phase.STAGE: Phase.AIM_ELEMENTS, Phase.AIM_ELEMENTS: Phase.WATCH_ELEMENTS,
                     Phase.AIM_CLEAN: Phase.BRUSH_MIN, Phase.APPROACH: Phase.RAMP_UP,
                     Phase.RETREAT: Phase.TRANSIT, Phase.RETURN: Phase.DONE}
        if self.phase not in following:
            return
        if not success:
            self.abort('motion failed')
            return
        next_phase = following[self.phase]
        if self.phase == Phase.RETREAT:
            if self.station == 4:
                self.station = None
                next_phase = Phase.RETURN
            else:
                if self.station in (1, 3):
                    next_phase = Phase.AIM_CLEAN
                self.station += 1
        self._enter(next_phase)

    def tick(self):
        if self.phase in (Phase.IDLE, Phase.DONE, Phase.ABORT):
            return
        now = self.clock()
        elapsed = now - self.entered
        if now - self.started >= 300:
            self.abort('mission timeout')
            return
        if now - self.feedback_at > .75 or self.feedback[0] == 'offline':
            self.abort('brush feedback lost')
            return
        off = self.feedback == ('off', 0, 0, False)
        minimum = self.feedback == ('running', 10, 10, False)
        working = self.feedback == ('running', 200, 200, False)
        if self.outputs[self.phase][1] == 'off' and self.phase != Phase.BRUSH_OFF and not off:
            self.abort('brushes must be disarmed')
        elif self.phase in (Phase.WATCH_ANIMAL, Phase.WATCH_ELEMENTS):
            survey = self.surveys[self.station]
            animal_scan = self.phase == Phase.WATCH_ANIMAL
            complete = bool(survey.animals) if animal_scan else (
                bool(survey.letter) and survey.aruco_id is not None and bool(survey.gauge))
            if complete or elapsed >= 5:
                if self.station in (1, 3):
                    self.station += 1
                    self._enter(Phase.AIM_ANIMAL if animal_scan else Phase.AIM_ELEMENTS)
                else:
                    self.station -= 1
                    self._enter(Phase.STAGE if animal_scan else Phase.AIM_CLEAN)
        elif self.phase == Phase.BRUSH_MIN and minimum:
            self._enter(Phase.APPROACH)
        elif self.phase == Phase.APPROACH and not minimum:
            self.abort('minimum brush setting lost')
        elif self.phase == Phase.RAMP_UP and working:
            self._enter(Phase.CLEAN)
        elif self.phase == Phase.CLEAN:
            if not working:
                self.abort('working brush setting lost')
            elif elapsed >= 3:
                self._enter(Phase.BRUSH_OFF)
        elif self.phase == Phase.BRUSH_OFF and off:
            self.surveys[self.station].cleaning_cycle_completed = True
            self._enter(Phase.COAST)
        elif self.phase == Phase.COAST and elapsed >= self.coast_seconds:
            self._enter(Phase.RETREAT)
        elif self.phase in (Phase.BRUSH_MIN, Phase.RAMP_UP, Phase.BRUSH_OFF) and elapsed >= 6:
            self.abort('brush command timed out')
