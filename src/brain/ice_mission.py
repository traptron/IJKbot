"""Event-driven Ice Challenge mission. Outputs are requests to robot adapters."""
from dataclasses import dataclass, field
from enum import StrEnum
import math
import time
from typing import Callable


class Phase(StrEnum):
    IDLE = 'idle'
    TRANSIT = 'transit'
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


@dataclass(frozen=True)
class Armature:
    pipe_cell: str
    staging_cell: str

    @property
    def animal_side(self) -> int:
        """Direction inside the pipe cell: +1 toward increasing row numbers."""
        return 1 if self.pipe_cell[1] > self.staging_cell[1] else -1

    @property
    def snow_side(self) -> int:
        return -self.animal_side


# Fixed stations in visit order on the A1..D4 Ice Challenge grid.
ARMATURES = {
    1: Armature('A2', 'A3'),
    2: Armature('A4', 'A3'),
    3: Armature('D2', 'D3'),
    4: Armature('D4', 'D3'),
}
STATION_BY_CELL = {site.pipe_cell: slot for slot, site in ARMATURES.items()}


@dataclass(frozen=True)
class Request:
    phase: Phase
    sequence: int
    station: int | None
    motion: str
    brush: str
    site: Armature | None = None

    @property
    def target_cell(self) -> str | None:
        """Approach ends on the snow side, at the calibrated brush reach."""
        if self.site and self.phase in (Phase.TRANSIT, Phase.RETREAT):
            return self.site.staging_cell
        if self.site and self.phase == Phase.APPROACH:
            return self.site.pipe_cell
        return None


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
        Phase.IDLE: ('hold', 'off'), Phase.TRANSIT: ('to_station', 'off'),
        Phase.BRUSH_MIN: ('hold', 'min'), Phase.APPROACH: ('approach', 'keep'),
        Phase.RAMP_UP: ('hold', 'max'), Phase.CLEAN: ('hold', 'keep'),
        Phase.BRUSH_OFF: ('hold', 'off'), Phase.COAST: ('hold', 'off'),
        Phase.RETREAT: ('back_up', 'off'), Phase.RETURN: ('to_start', 'off'),
        Phase.DONE: ('hold', 'off'), Phase.ABORT: ('hold', 'off'),
    }

    def __init__(self, *, coast_seconds: float, clock: Callable[[], float] = time.monotonic):
        if not math.isfinite(coast_seconds) or coast_seconds <= 0:
            raise ValueError('Specify measured brush coast time in seconds')
        self.clock = clock
        self.coast_seconds = coast_seconds
        self.phase = Phase.IDLE
        self.sequence = 0
        self.station = None
        self.surveys = {i: Survey() for i in ARMATURES}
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
        return Request(self.phase, self.sequence, self.station, *self.outputs[self.phase],
                       site=ARMATURES.get(self.station))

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
            station = STATION_BY_CELL.get(station.strip().upper())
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
            survey.animals.add(animal)

    def motion_done(self, sequence: int, success: bool):
        self.tick()
        if sequence != self.sequence:
            return
        following = {Phase.TRANSIT: Phase.BRUSH_MIN, Phase.APPROACH: Phase.RAMP_UP,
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
        if self.phase in (Phase.TRANSIT, Phase.COAST, Phase.RETREAT, Phase.RETURN) and not off:
            self.abort('brushes must be disarmed')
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
