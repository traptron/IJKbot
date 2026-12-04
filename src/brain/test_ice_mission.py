import math

from brain.ice_mission import IceMission, Phase


def test_four_stations_and_home():
    now = [0.]
    mission = IceMission(coast_seconds=.5, clock=lambda: now[0])
    off = ('off', 0, 0, False)
    working = ('running', 200, 200, False)

    def sample(data):
        now[0] += .25
        mission.brush_state(*data)

    sample(off)
    mission.start()
    for station in range(1, 5):
        if station in (1, 3):
            assert mission.phase == Phase.TRANSIT
            mission.motion_done(mission.sequence, True)
            for phase in (Phase.AIM_ANIMAL, Phase.AIM_ELEMENTS):
                for target in (station, station + 1):
                    assert mission.phase == phase and mission.station == target
                    mission.motion_done(mission.sequence, True)
                    if target == station:
                        for _ in range(19):
                            sample(off)
                        assert mission.phase in (Phase.WATCH_ANIMAL, Phase.WATCH_ELEMENTS)
                        sample(off)
                    elif phase == Phase.AIM_ANIMAL:
                        mission.observe(target, animal='wolf')
                    else:
                        mission.observe(target, letter='A', aruco_id=0)
                        assert mission.phase == Phase.WATCH_ELEMENTS
                        mission.observe(target, gauge='red')
                if phase == Phase.AIM_ANIMAL:
                    assert mission.phase == Phase.STAGE
                    mission.motion_done(mission.sequence, True)
        assert mission.phase == Phase.AIM_CLEAN and mission.station == station
        staging = mission.request.target_xy
        mission.motion_done(mission.sequence, True)
        assert mission.request.brush == 'min'
        sample(('running', 10, 10, False))
        assert abs(math.dist(mission.request.target_xy, staging) - .20) < 1e-8
        assert mission.phase == Phase.APPROACH
        mission.motion_done(mission.sequence, True)
        for _ in range(12):
            sample(('running', 100, 200, True))
            assert mission.phase == Phase.RAMP_UP
        sample(working)
        for _ in range(11):
            sample(working)
            assert mission.phase == Phase.CLEAN
        sample(working)
        assert mission.phase == Phase.BRUSH_OFF
        sample(off)
        sample(off)
        assert mission.phase == Phase.COAST
        sample(off)
        assert mission.request.target_xy == staging
        assert mission.request.motion == 'back_up'
        mission.motion_done(mission.sequence, True)
    assert mission.request.target_xy == (0.13, 0.12)
    assert mission.phase == Phase.RETURN
    mission.motion_done(mission.sequence, True)
    assert mission.phase == Phase.DONE
    assert all(s.cleaning_cycle_completed for s in mission.surveys.values())


def test_feedback_loss_cancels_motion_and_ignores_late_arrival():
    now = [0.]
    mission = IceMission(coast_seconds=1, clock=lambda: now[0])
    mission.brush_state('off', 0, 0, False)
    mission.start()
    sequence = mission.sequence
    now[0] += 1
    mission.motion_done(sequence, True)
    assert mission.phase == Phase.ABORT
    assert (mission.request.motion, mission.request.brush) == ('hold', 'off')
