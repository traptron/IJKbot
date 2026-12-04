"""Evacuation regressions using stamped D435 observations and controlled clocks."""
import base64
import copy
import json
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from brain.llm_client import CommandInterpretation, load_arena
from brain.mission_sm import MissionState, MissionStateMachine, MissionROSNode
from brain.semantic_map import SemanticTraining, STATIC_IDS, validate_snapshot
from brain.bridge_route import route_options

JPEG = base64.b64encode(b'\xff\xd8test\xff\xd9').decode()


def test_bridge_route_reverses_for_return_and_only_retries_from_flat_entry():
    reference = {'crossings': [
        {'id': 'west', 'entry': [2.4, 3.6], 'exit': [3.6, 3.6]},
        {'id': 'south', 'entry': [3.6, 2.4], 'exit': [3.6, 3.6]},
    ]}
    routes = route_options(reference, (2.4, 3.6), (3.6, 3.6))
    assert [route.identifier for route in routes] == ['west', 'south']
    assert route_options(reference, (3.6, 3.6), (2.4, 3.6))[0].exit == routes[0].entry
    assert route_options(reference, (2.4, 3.6), (1.6, 3.6)) == []
    assert list(routes[0].poses())[-1][:2] == routes[0].exit

    node = MissionROSNode.__new__(MissionROSNode)
    node.bridge_stage = 'crossing'
    node.bridge_route = routes[0]
    node.bridge_destination = (3.65, 3.65, .5)
    node.has_fresh_odometry = Mock(return_value=True)
    node.update_pose_from_tf = Mock(return_value=True)
    node._approach_bridge = Mock()
    node._pause_bridge = Mock()
    node.send_nav_goal = Mock()
    node.terrain_status = None
    node.sm = SimpleNamespace(robot_x=2.4, robot_y=3.6)
    node._finish_bridge_segment(6)
    node._approach_bridge.assert_called_once()
    node.sm.robot_x = 3.05
    node._finish_bridge_segment(6)
    node._approach_bridge.assert_called_once()
    node._pause_bridge.assert_called_once()
    node.sm.robot_x = 3.6
    node.sm._log = Mock()
    node._finish_bridge_segment(4)
    node.send_nav_goal.assert_called_once_with(3.65, 3.65, .5, bridge_segment=True)
    assert node.bridge_stage is None


class LLM:
    def __init__(self, landmark='blue_building'):
        self.arena = load_arena()
        self.landmark = landmark

    def interpret(self, text, **kwargs):
        obj = self.arena['objects'][self.landmark]
        goals = [{'x': x, 'y': y, 'yaw': yaw, 'frame_id': 'map'}
                 for x, y, yaw in obj['goals']]
        reasoning = 'Голубое здание' if self.landmark == 'blue_building' else obj.get('description', self.landmark)
        return CommandInterpretation(self.landmark, 'inspect_perimeter', reasoning,
                                     nav2_goal=goals[0], nav2_goals=goals, source='llm')


def _started_sm(tmp_path, monkeypatch, landmark='blue_building'):
    monkeypatch.setenv('IJKBOT_LOG_DIR', str(tmp_path))
    model = MissionStateMachine(LLM(landmark), mock_mode=True)
    model.parse_task_with_llm()
    model.start_mission()
    return model


@pytest.fixture
def sm(tmp_path, monkeypatch):
    return _started_sm(tmp_path, monkeypatch)


def observation(sm, label='victim', position=(2.1, .5, .1), stamp=100.):
    return dict(attempt_id=sm.evacuation.attempt_id, label=label, stamp=stamp,
                frame_id='map', position=position, confidence=.95, image_jpeg_b64=JPEG)


def found(sm, position=(2.1, .5, .1)):
    sm.state = MissionState.SEARCHING_VICTIM
    interp = sm.command_interpretation
    obj_label = getattr(interp, 'local_object_id', None) or getattr(interp, 'target_landmark_id', None) or 'blue_building'
    sm.evacuation.observe(observation(sm, label=obj_label, position=position), 100.)
    sm.state = MissionState.SEARCHING_VICTIM
    sm.evacuation.observe(observation(sm, label='victim', position=position, stamp=100.1), 100.1)


def at_victim(sm):
    found(sm)
    sm.evacuation.select_cell()
    sm.robot_x, sm.robot_y = sm.current_waypoint.x, sm.current_waypoint.y
    sm.step(0)
    assert sm.state == MissionState.WAIT_5_SECONDS


def test_begin_accepts_ros_time_exposed_as_a_message(sm):
    stamp = SimpleNamespace(sec=100, nanosec=125_000_000)
    clock = SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: stamp))
    sm.ros_node = SimpleNamespace(node=SimpleNamespace(get_clock=lambda: clock))

    sm.evacuation.begin()

    assert sm.evacuation.attempt_source_started == 100.125


def test_qr_before_figure_does_not_complete_search(sm):
    sm.state = MissionState.SEARCHING_VICTIM
    MissionROSNode._qr_callback(SimpleNamespace(sm=sm), SimpleNamespace(data='Стабилен'))
    MissionROSNode._qr_detected_callback(SimpleNamespace(sm=sm), SimpleNamespace(data=True))
    assert not sm.victim_found and not sm.qr_scanned
    found(sm)
    assert sm.victim_found and sm.state == MissionState.SEARCHING_VICTIM


def test_victim_requires_requested_movable_object_first(sm):
    sm.state = MissionState.SEARCHING_VICTIM
    sm.command_interpretation.local_object_id = 'tanker_truck'
    sm.evacuation.observe(observation(sm, stamp=95.), 95.)
    assert not sm.victim_found
    assert not sm.evacuation.landmark_confirmed
    sm.evacuation.observe(observation(sm, 'tanker_truck', stamp=100.), 100.)
    assert sm.evacuation.movable_object is not None
    assert sm.evacuation.landmark_confirmed
    assert sm.current_waypoint.name.startswith('tanker_truck_')
    sm.state = MissionState.SEARCHING_VICTIM
    sm.evacuation.observe(observation(sm, stamp=100.1), 100.1)
    assert sm.victim_found


def test_dynamic_object_requires_subsequent_victim_frame(sm):
    sm.state = MissionState.SEARCHING_VICTIM
    sm.command_interpretation.local_object_id = 'tanker_truck'
    sm.evacuation.observe(observation(sm, label='victim', position=(2.1, .5, .1), stamp=100.), 100.)
    assert not sm.victim_found
    assert not sm.evacuation.landmark_confirmed
    assert sm.evacuation.pending_victim is None

    # A new frame near the confirmed object is required.
    sm.evacuation.observe(observation(sm, label='tanker_truck', position=(2.3, .5, .1), stamp=100.2), 100.2)
    assert sm.evacuation.landmark_confirmed
    assert sm.evacuation.movable_object is not None
    assert not sm.victim_found
    sm.evacuation.observe(observation(sm, label='victim', position=(2.1, .5, .1), stamp=100.3), 100.3)
    assert sm.victim_found
    assert sm.evacuation.last_stage == 'VICTIM_FOUND'
    with pytest.raises(ValueError):
        sm.evacuation.observe(observation(sm, stamp=95), 100)
    with pytest.raises(ValueError):
        sm.evacuation.observe(dict(observation(sm), image_jpeg_b64='invalid'), 100)


def test_repeated_yolo_observations_keep_completed_cell_plans(sm):
    found(sm)
    original = sm.evacuation.victim
    sm.evacuation.paths = {(2, 1): 1.0}
    sm.evacuation.request_paths = Mock()
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=101_000_000_000))
    wrapper = SimpleNamespace(sm=sm, node=SimpleNamespace(get_clock=lambda: clock))
    msg = SimpleNamespace(data=json.dumps(observation(sm, position=(2.2, .5, .1), stamp=101)))

    MissionROSNode._observation_callback(wrapper, msg)

    assert sm.evacuation.victim is original
    assert sm.evacuation.paths == {(2, 1): 1.0}
    sm.evacuation.request_paths.assert_not_called()


def test_confidence_threshold_06_accepts_and_059_rejects(sm):
    sm.state = MissionState.SEARCHING_VICTIM
    sm.evacuation.observe(observation(sm, label='blue_building'), 100)
    sm.state = MissionState.SEARCHING_VICTIM
    low = dict(observation(sm), confidence=0.59)
    with pytest.raises(ValueError):
        sm.evacuation.observe(low, 100)
    assert not sm.victim_found

    edge = dict(observation(sm), confidence=0.6)
    sm.evacuation.observe(edge, 100)
    assert sm.victim_found
    assert sm.evacuation.victim.confidence == pytest.approx(0.6)


def test_blocked_closest_cell_is_excluded(sm):
    found(sm)
    sm.evacuation.paths = {(0, 0): 3., (2, 0): 1., (2, 1): 2.}
    sm.evacuation.select_cell()
    # Victim is within the chassis clearance of cell 2,0.
    assert sm.evacuation.selected_cell == (2, 1)
    assert sm.current_waypoint.cell == (2, 1)


def test_equal_distance_prefers_shorter_path(sm):
    found(sm)
    sm.evacuation.victim = sm.evacuation.observations['victim'].__class__(**observation(sm, position=(1.6, .4, .1)))
    sm.evacuation.paths = {(1, 0): 4., (2, 0): 1.}
    sm.evacuation.select_cell()
    assert sm.evacuation.selected_cell == (2, 0)


def test_five_continuous_seconds_before_qr(sm):
    at_victim(sm)
    start = sm.evacuation.started
    with patch('time.monotonic', return_value=start+1):
        sm.step(0)
    with patch('time.monotonic', return_value=start+5.9):
        sm.step(0)
        assert sm.state == MissionState.WAIT_5_SECONDS
    with patch('time.monotonic', return_value=start+6):
        sm.step(0)
    assert sm.state == MissionState.READING_QR
    assert sm.evacuation.standing_done
    assert not sm.qr_scanned


def test_move_on_fourth_second_restarts_hold(sm):
    at_victim(sm)
    start = sm.evacuation.started
    with patch('time.monotonic', return_value=start+1):
        sm.step(0)
    sm.robot_x += .3
    with patch('time.monotonic', return_value=start+5):
        sm.step(0)
    assert sm.evacuation.stationary_since is None
    sm.robot_x -= .3
    with patch('time.monotonic', return_value=start+6):
        sm.step(0)
    with patch('time.monotonic', return_value=start+10):
        sm.step(0)
    assert not sm.evacuation.standing_done


def test_stale_odometry_restarts_hold(sm):
    rt = sm.evacuation
    with patch('time.monotonic', return_value=10):
        rt.odometry(0., 0., 0.)
    rt.stationary_since = 10
    with patch('time.monotonic', return_value=11):
        rt.odometry(0., 0., 0.)
    assert rt.stationary_since is None


def test_no_qr_preserves_return_and_partial_result(sm):
    found(sm)
    sm.robot_x, sm.robot_y = 2., 2.
    sm.evacuation.home_length = 3
    with patch('time.monotonic', return_value=sm.evacuation.started+270):
        sm.step(0)
    assert sm.state == MissionState.RETURNING_HOME
    sm.robot_x, sm.robot_y = sm.evacuation.home.x, sm.evacuation.home.y
    sm.step(0)
    assert sm.evacuated_home and sm.evacuation.outcome == 'PARTIAL'
    assert not sm.qr_scanned


def test_full_attempt_and_evidence_export(sm):
    at_victim(sm)
    sm.evacuation.stationary_since = sm.evacuation.started-6
    sm.step(0)
    assert sm.state == MissionState.READING_QR
    sm.evacuation.qr('Стабилен', sm.evacuation.qr_started+.1)
    assert not sm.qr_scanned
    sm.latest_qr_image_b64 = JPEG
    sm.latest_qr_image_bytes = base64.b64decode(JPEG)
    sm.evacuation.qr_image_stamp = sm.evacuation.qr_started+.1
    sm.step(0)
    assert sm.state == MissionState.RETURNING_HOME
    sm.robot_x, sm.robot_y = sm.evacuation.home.x, sm.evacuation.home.y
    sm.step(0)
    assert sm.evacuation.outcome == 'COMPLETE'
    protocol = sm.export_protocol_dict()
    assert protocol['attempt']['victim']['image_jpeg_b64'] == JPEG
    assert protocol['attempt']['qr_image_jpeg_b64'] == JPEG
    assert protocol['qr_code_data'] == 'Стабилен'


def test_new_attempt_clears_movable_evidence(sm):
    found(sm)
    previous = observation(sm)
    sm.state = MissionState.READY_TO_START
    sm.start_mission()
    assert not sm.victim_found and not sm.evacuation.observations
    assert sm.latest_qr_image_b64 is None
    with pytest.raises(ValueError):
        sm.evacuation.observe(previous, 100)


def test_optional_qualifier_is_still_recorded_in_protocol(sm):
    sm.command_interpretation.local_object_id = 'tanker_truck'
    found(sm)
    assert sm.victim_found
    assert 'tanker_truck' in sm.evacuation.observations
    assert sm.evacuation.protocol()['movable_object_confirmed']


def test_victim_far_from_confirmed_movable_is_ignored(sm):
    sm.command_interpretation.local_object_id = 'tanker_truck'
    sm.state = MissionState.SEARCHING_VICTIM
    sm.evacuation.observe(observation(sm, 'tanker_truck'), 100)
    sm.evacuation.observe(observation(sm, 'victim', (3.8, 3.8, .1), stamp=100.1), 100.1)
    assert not sm.victim_found


def test_pre_read_qr_2s_old_is_accepted_after_full_5s_hold(sm):
    at_victim(sm)
    start = sm.evacuation.started
    jpeg_raw = b'\xff\xd8preread\xff\xd9'
    # Robot stands still starting at start+1
    with patch('time.monotonic', return_value=start + 1.0):
        sm.step(0)
    # Valid QR + snapshot arrive 2.0s before 5s hold finishes (at start+4.0)
    with patch('time.monotonic', return_value=start + 4.0):
        sm.evacuation.qr('Пульс 75', start + 4.0)
        sm.evacuation.cache_qr_image(jpeg_raw, start + 4.0)
    # At 4.9s of hold (start+5.9), 5s hold must NOT be skipped
    with patch('time.monotonic', return_value=start + 5.9):
        sm.step(0)
        assert sm.state == MissionState.WAIT_5_SECONDS
        assert not sm.evacuation.standing_done
        assert not sm.qr_scanned
    # At 5.0s of hold (start+6.0), enters READING_QR cleanly
    with patch('time.monotonic', return_value=start + 6.0):
        sm.step(0)
        assert sm.state == MissionState.READING_QR
        assert sm.evacuation.standing_done
    # Next step in READING_QR immediately validates the 2.0s-old pre-read QR
    with patch('time.monotonic', return_value=start + 6.1):
        sm.step(0)
    assert sm.qr_scanned
    assert sm.qr_code_data == 'Пульс 75'
    assert sm.latest_qr_image_bytes == jpeg_raw
    assert sm.state == MissionState.RETURNING_HOME


def test_pre_read_qr_4s_old_and_previous_attempt_are_rejected(sm):
    # Case 1: 4.0s-old pre-read QR (> 3.0s window) is rejected
    at_victim(sm)
    start = sm.evacuation.started
    with patch('time.monotonic', return_value=start + 1.0):
        sm.step(0)
    with patch('time.monotonic', return_value=start + 2.0):
        sm.evacuation.qr('Старый QR', start + 2.0)
        sm.evacuation.cache_qr_image(b'\xff\xd8stale\xff\xd9', start + 2.0)
    with patch('time.monotonic', return_value=start + 6.0):
        sm.step(0)
    assert sm.state == MissionState.READING_QR
    with patch('time.monotonic', return_value=start + 6.1):
        sm.step(0)
    assert sm.state == MissionState.READING_QR
    assert not sm.qr_scanned
    assert sm.qr_code_data is None

    # Case 2: previous attempt pre-read QR is cleared on new attempt start
    sm.state = MissionState.WAIT_5_SECONDS
    sm.evacuation.qr('От прошлой попытки', 500.0)
    sm.evacuation.cache_qr_image(b'\xff\xd8prev\xff\xd9', 500.0)
    assert sm.evacuation.pre_read_qr_text == 'От прошлой попытки'
    sm.state = MissionState.READY_TO_START
    sm.start_mission()
    assert sm.evacuation.pre_read_qr_text is None
    assert sm.evacuation.pre_read_qr_image_bytes is None


def test_qr_photo_retries_leave_time_for_decoder_confirmation(sm):
    at_victim(sm)
    sm._trigger_photo_snapshot = Mock()
    start = sm.evacuation.started
    sm.evacuation.stationary_since = start
    with patch('time.monotonic', return_value=start + 5.0):
        sm.step(0)
    assert sm.state == MissionState.READING_QR
    assert sm._trigger_photo_snapshot.call_count == 1

    for elapsed in (8.25, 8.5, 9.0, 9.5):
        with patch('time.monotonic', return_value=start + elapsed):
            sm.step(0)
    assert sm._trigger_photo_snapshot.call_count == 2
    with patch('time.monotonic', return_value=start + 9.75):
        sm.step(0)
    assert sm._trigger_photo_snapshot.call_count == 3


def test_separate_start_signal(sm):
    sm.reset_mission()
    sm._publish_goal_pose = Mock()
    sm.start_mission()
    sm._publish_goal_pose.assert_not_called()
    sm.parse_task_with_llm()
    assert not sm.publish_nav2_goal()
    sm._publish_goal_pose.assert_not_called()


def test_localization_loss_cancels_and_pauses(sm):
    sm.mock_mode = False
    sm.ros_node = SimpleNamespace(has_fresh_odometry=lambda: True, update_pose_from_tf=lambda: False)
    sm._cancel_nav_goal = Mock()
    sm.step(0)
    assert sm.state == MissionState.PAUSED
    sm._cancel_nav_goal.assert_called_once()


def test_pause_does_not_count_as_hold(sm):
    at_victim(sm)
    sm.evacuation.stationary_since = sm.evacuation.started
    sm.toggle_pause()
    sm.step(0)
    assert sm.evacuation.stationary_since is None
    sm.toggle_pause()
    assert sm.state == MissionState.WAIT_5_SECONDS


def test_training_snapshot_and_version(tmp_path):
    arena = load_arena()
    training = SemanticTraining(arena)
    assert training.state == 'TRAINING'
    for label in STATIC_IDS:
        training.observe(dict(label=label, frame_id='map', position=[1, 1, 0], stamp=100,
                              image_jpeg_b64=JPEG))
    training.review()
    for label in STATIC_IDS:
        info = arena['objects'][label]
        training.approve(label, info['cells'], info['goals'], info['description'])
    image = tmp_path/'occupancy.pgm'
    image.write_bytes(b'P5\n1 1\n255\n\xff')
    meta = tmp_path/'occupancy.yaml'
    meta.write_text('image: occupancy.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n')
    output = training.save(tmp_path/'arena.json', meta)
    validate_snapshot(output)
    assert training.state == 'MAP_READY'
    assert 'bus_stop' not in output['objects']
    assert 'остановка' not in output['objects']['parking']['description']
    changed = copy.deepcopy(output)
    changed['legend']['parking'] = 'changed'
    with pytest.raises(ValueError):
        validate_snapshot(changed)
    image.write_bytes(b'changed')
    with pytest.raises(ValueError):
        validate_snapshot(output)


def test_training_requires_sensor_evidence():
    training = SemanticTraining(load_arena())
    training.review()
    with pytest.raises(ValueError):
        training.approve('parking', [[1, 1]], [[.4, 1.2, 0]], 'Парковка')


def test_navigation_failures_are_bounded(sm):
    sm.ros_node = SimpleNamespace(goal_status=6)
    sm._publish_goal_pose = Mock()
    for _ in range(3):
        sm.ros_node.goal_status = 6
        sm.step(0)
    assert sm.state == MissionState.NAVIGATING_TO_LANDMARK
    sm.ros_node.goal_status = 6
    sm.step(0)
    assert sm.state == MissionState.PAUSED
    assert sm._publish_goal_pose.call_count == 3


def test_estop_cannot_be_overwritten_by_late_llm(sm):
    def stopped(text, **kwargs):
        sm.trigger_emergency_stop()
        return LLM().interpret(text)
    sm.reset_mission()
    sm.llm_client.interpret = stopped
    with pytest.raises(ValueError, match='отменена'):
        sm.parse_task_with_llm()
    assert sm.state == MissionState.EMERGENCY_STOP


def test_early_qr_evidence_image_is_rejected(sm):
    sm.state = MissionState.READING_QR
    sm.evacuation.qr_source_started = 100
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=101_000_000_000))
    wrapper = SimpleNamespace(sm=sm, node=SimpleNamespace(get_clock=lambda: clock))
    frame = SimpleNamespace(data=b'\xff\xd8old', header=SimpleNamespace(stamp=SimpleNamespace(sec=99, nanosec=0)))
    MissionROSNode._qr_image_callback(wrapper, frame)
    assert sm.latest_qr_image_bytes is None


def test_pre_read_qr_keeps_latest_image_from_current_attempt(sm):
    clock = SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=101_000_000_000))
    wrapper = SimpleNamespace(sm=sm, node=SimpleNamespace(get_clock=lambda: clock))
    sm.evacuation.attempt_source_started = 99
    sm.state = MissionState.APPROACHING_VICTIM

    def receive(captured, data):
        header = SimpleNamespace(stamp=SimpleNamespace(sec=captured, nanosec=0))
        MissionROSNode._qr_image_callback(wrapper, SimpleNamespace(data=data, header=header))

    receive(98, b'\xff\xd8previous')
    assert sm.evacuation.pre_read_qr_image_bytes is None
    receive(101, b'\xff\xd8current')
    receive(100, b'\xff\xd8out-of-order')
    assert sm.evacuation.pre_read_qr_image_bytes == b'\xff\xd8current'


def test_nav_success_survives_stationary_settling(sm):
    sm.mock_mode = False
    sm.state = MissionState.RETURNING_HOME
    sm.current_waypoint = sm.evacuation.home
    sm.robot_x, sm.robot_y = sm.evacuation.home.x, sm.evacuation.home.y
    sm.ros_node = SimpleNamespace(goal_status=4)
    assert sm._check_reached_waypoint(sm.evacuation.home)
    assert sm._check_reached_waypoint(sm.evacuation.home)
    assert sm.ros_node.goal_status == 4


def test_already_in_selected_cell_stops_without_new_goal(sm):
    found(sm)
    sm.evacuation.paths = {(0, 0): 0.}
    sm._publish_goal_pose = Mock()
    sm.evacuation.select_cell()
    assert sm.state == MissionState.WAIT_5_SECONDS
    assert sm.evacuation.selected_cell == (0, 0)
    sm._publish_goal_pose.assert_not_called()


def test_fragment_blocks_nearest_approach(sm):
    found(sm)
    sm.evacuation.paths = {(2, 1): 1., (3, 0): 2.}
    sm.evacuation.select_cell()
    assert sm.evacuation.selected_cell == (2, 1)
    sm.state = MissionState.SEARCHING_VICTIM
    sm.evacuation.map['blocked_cells'].append([2, 1])
    sm.evacuation.request_paths()
    sm.evacuation.select_cell()
    assert sm.evacuation.selected_cell != (2, 1)


def _step_until(model, clock, target_state, max_steps=600, dt=0.1):
    for _ in range(max_steps):
        if model.state == target_state:
            return
        clock[0] += dt
        model.step(dt)
    assert model.state == target_state


def test_victim_detected_while_navigating_to_yellow_building_midpoint(tmp_path, monkeypatch):
    clock = [100.0]
    with patch('time.monotonic', side_effect=lambda: clock[0]):
        model = _started_sm(tmp_path, monkeypatch, 'yellow_building')
        assert model.state == MissionState.NAVIGATING_TO_LANDMARK
        for _ in range(5):
            clock[0] += 0.1
            model.step(0.1)
        assert model.state == MissionState.NAVIGATING_TO_LANDMARK

        model.evacuation.observe(
            observation(model, label='yellow_building', position=(1.2, 2.0, 0.1), stamp=clock[0]),
            clock[0],
        )
        assert model.evacuation.landmark_confirmed
        assert model.state == MissionState.NAVIGATING_TO_LANDMARK

        with (
            patch.object(model, '_cancel_nav_goal', wraps=model._cancel_nav_goal) as cancel_spy,
            patch.object(model, '_publish_zero_velocity', wraps=model._publish_zero_velocity) as stop_spy,
        ):
            model.evacuation.observe(
                observation(model, position=(0.6, 2.4, 0.1), stamp=clock[0]),
                clock[0],
            )
            cancel_spy.assert_called_once()
            stop_spy.assert_called_once()

        assert model.state == MissionState.SEARCHING_VICTIM
        assert model.victim_found
        assert model.evacuation.landmark_confirmed

        clock[0] += 0.1
        model.step(0.1)
        assert model.state == MissionState.APPROACHING_VICTIM
        assert model.evacuation.selected_cell == (0, 2)
        assert model.current_waypoint.cell == (0, 2)

        _step_until(model, clock, MissionState.WAIT_5_SECONDS, max_steps=200)
        _step_until(model, clock, MissionState.READING_QR, max_steps=60)
        assert model.evacuation.standing_done

        clock[0] += 0.1
        model.evacuation.qr('Пульс 72, стабилен', clock[0])
        model.latest_qr_image_b64 = JPEG
        model.latest_qr_image_bytes = base64.b64decode(JPEG)
        model.evacuation.qr_image_stamp = clock[0]
        clock[0] += 0.1
        model.step(0.1)
        assert model.qr_scanned
        assert model.state == MissionState.RETURNING_HOME
        assert model.current_waypoint == model.evacuation.home

        _step_until(model, clock, MissionState.MISSION_COMPLETE, max_steps=300)
        assert model.evacuated_home
        assert model.evacuation.outcome == 'COMPLETE'


def test_dynamic_obstacle_detours_and_reorders_inspection_route(tmp_path, monkeypatch):
    model = _started_sm(tmp_path, monkeypatch, 'blue_building')
    static_blocked = {tuple(c) for c in model.evacuation.map['blocked_cells']}
    assert model.state == MissionState.NAVIGATING_TO_LANDMARK
    assert [wp.cell for wp in model.waypoints_queue] == [(2, 0), (2, 2), (4, 2), (4, 0)]
    assert model.current_waypoint.cell == (2, 0)
    assert model.route_cells == [(0, 0), (1, 0), (2, 0)]

    model.mark_blocked_cells({(1, 0)})

    assert (1, 0) in model.dynamic_blocked_cells
    assert (1, 0) in model.blocked_cells
    assert static_blocked <= model.blocked_cells
    assert model.state == MissionState.NAVIGATING_TO_LANDMARK
    assert [wp.cell for wp in model.waypoints_queue] == [(2, 2), (2, 0), (4, 0), (4, 2)]
    assert model.current_waypoint.cell == (2, 2)
    assert model.route_cells[0] == model.robot_cell()
    assert model.route_cells[-1] == (2, 2)
    assert (1, 0) not in model.route_cells
    assert static_blocked.isdisjoint(model.route_cells)
    assert all(
        abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1
        for a, b in zip(model.route_cells, model.route_cells[1:])
    )


def test_dynamic_obstacle_on_target_and_return_home(tmp_path, monkeypatch):
    model = _started_sm(tmp_path, monkeypatch, 'blue_building')
    assert model.current_waypoint.cell == (2, 0)

    model.mark_blocked_cells({(2, 0)})
    assert model.state == MissionState.NAVIGATING_TO_LANDMARK
    assert (2, 0) not in [wp.cell for wp in model.waypoints_queue]
    assert model.current_waypoint.cell == (2, 2)
    assert (2, 0) not in model.route_cells

    remaining_cells = {wp.cell for wp in model.waypoints_queue[model.current_waypoint_idx:]}
    model.mark_blocked_cells(remaining_cells)
    assert model.state == MissionState.RETURNING_HOME
    assert model.current_waypoint == model.evacuation.home

    clock = [200.0]
    with patch('time.monotonic', side_effect=lambda: clock[0]):
        model2 = _started_sm(tmp_path, monkeypatch, 'blue_building')
        model2.robot_x, model2.robot_y, model2.robot_yaw = 2.0, 0.4, math.pi
        model2.evacuation.return_home('Возврат для теста объезда')
        assert model2.state == MissionState.RETURNING_HOME
        assert model2.route_cells == [(2, 0), (1, 0), (0, 0)]

        model2.mark_blocked_cells({(1, 0)})
        assert (1, 0) in model2.dynamic_blocked_cells
        assert model2.state == MissionState.RETURNING_HOME
        assert (1, 0) not in model2.route_cells
        assert model2.route_cells[0] == (2, 0)
        assert model2.route_cells[-1] == (0, 0)
        assert len(model2.route_cells) - 1 == 10
        assert all(cell not in model2.blocked_cells for cell in model2.route_cells)
        assert all(
            abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1
            for a, b in zip(model2.route_cells, model2.route_cells[1:])
        )

        _step_until(model2, clock, MissionState.MISSION_COMPLETE, max_steps=600)
        assert model2.evacuated_home


def test_dynamic_obstacle_during_victim_approach_selects_alternative_cell(tmp_path, monkeypatch):
    model = _started_sm(tmp_path, monkeypatch, 'blue_building')
    model.state = MissionState.SEARCHING_VICTIM
    model.evacuation.observe(observation(model, label='blue_building', position=(2.4, 1.2, 0.1), stamp=100.0), 100.0)
    model.state = MissionState.SEARCHING_VICTIM
    model.evacuation.observe(observation(model, position=(2.1, 0.5, 0.1), stamp=100.0), 100.0)
    assert model.victim_found
    assert model.evacuation.selected_cell is None

    model.step(0.1)
    assert model.state == MissionState.APPROACHING_VICTIM
    initial_cell = model.evacuation.selected_cell
    assert initial_cell == (2, 1)
    assert initial_cell in model.route_cells
    assert initial_cell in model.evacuation.paths

    with patch.object(model, '_cancel_nav_goal', wraps=model._cancel_nav_goal) as cancel_spy:
        model.mark_blocked_cells({initial_cell})
        cancel_spy.assert_called_once()

    assert model.state == MissionState.SEARCHING_VICTIM
    assert initial_cell in model.dynamic_blocked_cells
    assert initial_cell not in model.evacuation.paths

    model.step(0.1)
    assert model.state == MissionState.APPROACHING_VICTIM
    alternative_cell = model.evacuation.selected_cell
    assert alternative_cell is not None
    assert alternative_cell != initial_cell
    assert alternative_cell == (3, 0)
    assert model.current_waypoint.cell == alternative_cell
    assert initial_cell not in model.route_cells


def test_relocated_movable_object_rebuilds_search_and_finds_victim(tmp_path, monkeypatch):
    clock = [100.0]
    with patch('time.monotonic', side_effect=lambda: clock[0]):
        model = _started_sm(tmp_path, monkeypatch, 'river')
        model.command_interpretation.local_object_id = 'tanker_truck'
        # Victim seen near river without tanker_truck must NOT confirm object or victim.
        model.state = MissionState.SEARCHING_VICTIM
        model.evacuation.observe(observation(model, label='victim', position=(2.1, 2.1, 0.1), stamp=100.0), 100.0)
        assert not model.evacuation.landmark_confirmed
        assert not model.victim_found

        # Finish initial river waypoints -> expands once to arena sweep vantage points.
        model.current_waypoint_idx = len(model.waypoints_queue) - 1
        assert model.evacuation.expand_search_to_arena()
        assert model.evacuation.arena_sweep_expanded
        assert not model.evacuation.expand_search_to_arena()

        # Judges relocated tanker_truck to (0.4, 2.8) near yellow_building.
        model.evacuation.observe(observation(model, label='tanker_truck', position=(0.5, 2.8, 0.1), stamp=101.0), 101.0)
        assert model.evacuation.landmark_confirmed
        assert model.evacuation.last_stage == 'OBJECT_FOUND'
        assert model.evacuation.target_object.label == 'tanker_truck'
        assert not model.victim_found
        # Remaining waypoints rebuilt around relocated tanker_truck within 1.6 m.
        rebuilt = model.waypoints_queue[model.current_waypoint_idx:]
        assert rebuilt
        assert all(math.hypot(wp.x - 0.5, wp.y - 2.8) <= 1.6 for wp in rebuilt)

        # Victim far (> 1.6 m) from tanker_truck is rejected; victim within 1.6 m is accepted.
        model.state = MissionState.SEARCHING_VICTIM
        model.evacuation.observe(observation(model, label='victim', position=(3.5, 0.5, 0.1), stamp=102.0), 102.0)
        assert not model.victim_found
        model.evacuation.observe(observation(model, label='victim', position=(0.6, 2.2, 0.1), stamp=102.5), 102.5)
        assert model.victim_found


def test_official_start_cell_validation_and_forced_home(tmp_path, monkeypatch):
    monkeypatch.setenv('IJKBOT_LOG_DIR', str(tmp_path))
    model = MissionStateMachine(LLM('blue_building'), mock_mode=True)
    model.parse_task_with_llm()
    # Launch outside official start cell [0, 0].
    model.robot_x, model.robot_y, model.robot_yaw = 1.2, 0.4, 0.5
    model.start_mission()
    assert not model.evacuation.started_in_official_cell
    assert (model.evacuation.home.x, model.evacuation.home.y, model.evacuation.home.yaw) == pytest.approx((0.4, 0.4, 0.0))
    assert any(entry.category == 'WARN' for entry in model.logs)

    # Arriving outside official start cell does NOT set evacuated_home = True.
    model.state = MissionState.RETURNING_HOME
    model.current_waypoint = model.evacuation.home
    model.robot_x, model.robot_y = 0.05, 0.4  # Within 0.12 m margin of wall -> outside interior
    with patch.object(model, '_route_arrived', return_value=True):
        model.step(0.1)
    assert model.state == MissionState.MISSION_COMPLETE
    assert not model.evacuated_home

    # Returning inside official start cell [0, 0] sets evacuated_home = True.
    model.state = MissionState.READY_TO_START
    model.robot_x, model.robot_y = 0.4, 0.4
    model.start_mission()
    assert model.evacuation.started_in_official_cell
    model.state = MissionState.RETURNING_HOME
    model.current_waypoint = model.evacuation.home
    with patch.object(model, '_route_arrived', return_value=True):
        model.step(0.1)
    assert model.evacuated_home


def test_2026_final_score_breakdown_in_protocol(tmp_path, monkeypatch):
    clock = [100.0]
    with patch('time.monotonic', side_effect=lambda: clock[0]):
        model = _started_sm(tmp_path, monkeypatch, 'blue_building')
        model.state = MissionState.SEARCHING_VICTIM
        model.evacuation.observe(observation(model, label='blue_building', position=(2.4, 1.2, 0.1), stamp=100.0), 100.0)
        model.state = MissionState.SEARCHING_VICTIM
        model.evacuation.observe(observation(model, label='victim', position=(2.1, 0.5, 0.1), stamp=100.0), 100.0)
        model.evacuation.standing_done = True
        model.qr_scanned = True
        model.evacuated_home = True
        model.robot_x, model.robot_y = 0.4, 0.4
        model.evacuation.collisions = 1
        clock[0] = 160.0  # 60s elapsed -> 240s remaining
        model.evacuation.finish()

        score = model.export_protocol_dict()['attempt']['score']
        assert score['llm'] == 100
        assert score['object_found'] == 120
        assert score['hold_5s'] == 100
        assert score['qr_read'] == 50
        assert score['evacuation'] == 130
        assert score['collision_penalty'] == -50
        assert score['base_score'] == 450
        assert score['remaining_time_sec'] == pytest.approx(240.0)
        assert score['time_bonus'] == pytest.approx(240.0 * (450.0 / 500.0) * (1.0 / 6.0), abs=0.01)
        assert score['total'] == pytest.approx(450.0 + score['time_bonus'], abs=0.01)

        # LLM gate: if llm_parsed is False, all positive points are 0.
        model.llm_parsed = False
        gated = model.evacuation.protocol()['score']
        assert gated['llm'] == 0
        assert gated['object_found'] == 0
        assert gated['hold_5s'] == 0
        assert gated['qr_read'] == 0
        assert gated['evacuation'] == 0
        assert gated['base_score'] == -50
        assert gated['time_bonus'] == 0.0
