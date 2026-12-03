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
    route = [('A3', 'A2', -1), ('A3', 'A4', 1), ('D3', 'D2', -1), ('D3', 'D4', 1)]
    for station, (staging, pipe, animal_side) in enumerate(route, 1):
        assert mission.request.target_cell == staging
        assert mission.request.site.animal_side == animal_side
        assert mission.request.site.snow_side == -animal_side
        assert mission.request.station == station
        assert mission.phase == Phase.TRANSIT
        mission.observe(staging, animal='deer')
        mission.observe(pipe.lower(), letter='A', aruco_id=0, gauge='red', animal='wolf')
        mission.motion_done(mission.sequence, True)
        assert mission.request.brush == 'min'
        sample(('running', 10, 10, False))
        assert mission.request.target_cell == pipe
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
        assert mission.request.target_cell == staging
        assert mission.request.motion == 'back_up'
        mission.motion_done(mission.sequence, True)
    assert mission.phase == Phase.RETURN
    mission.motion_done(mission.sequence, True)
    assert mission.phase == Phase.DONE
    assert all(s.animals == {'wolf'} for s in mission.surveys.values())
    assert all(s.cleaning_cycle_completed and s.aruco_id == 0 for s in mission.surveys.values())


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
