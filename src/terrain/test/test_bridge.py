"""Regression scenes for bridge traversal with centimetre-scale depth evidence."""

from pathlib import Path
import hashlib
import json
import sys
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from bridge_snapshot import bake, build
from surface import BLOCKED, CLEAR, UNKNOWN, Surface, navigation_map, project_depth, read_reference

CALIBRATION = {
    'residual_m': .012, 'max_pose_error_m': .02, 'braking_decel_m_s2': .2,
    'angular_decel_rad_s2': .8, 'reaction_sec': .6, 'max_speed_m_s': .10,
    'clear_ttl_sec': 2., 'footprint_margin_m': .05,
}


@pytest.fixture
def ramp():
    axis = (np.arange(200) + .5) * .02
    x, y = np.meshgrid(axis, axis)
    z = np.minimum(np.clip((x - 1.) * .275, 0, .055), np.clip((1.6-x)*.55, 0, .055))
    lane = (x >= .88) & (x < 1.6) & (y >= 1.7) & (y < 2.3)
    heights = np.where(lane, z, np.nan)
    reference = {'heights': heights, 'calibration': CALIBRATION,
                 'keepout': ((x >= 1.) & (x < 1.6) & (y >= 2.3) & (y < 2.4))}
    points = np.column_stack([x[lane], y[lane], z[lane]])
    return reference, np.repeat(points, 3, axis=0)


def test_empty_ramp_becomes_passable_and_expires(ramp):
    ref, points = ramp
    surface = Surface(ref)
    pose = (.8, 2., 0.)
    assert not surface.permits(surface.grid(0., False), pose, .1, 0.)
    for now in (.1, .2, .3):
        surface.observe(points, now)
    assert surface.permits(surface.grid(.3, True), pose, .1, 0.)
    assert not surface.permits(surface.grid(.6, False), pose, .1, 0.)
    assert not surface.permits(surface.grid(2.4, True), pose, .1, 0.)


@pytest.mark.parametrize('obstacle_x', [1.01, 1.35, 1.55])
def test_fallen_car_overrides_ramp_and_deck(ramp, obstacle_x):
    ref, points = ramp
    surface = Surface(ref)
    pose = (obstacle_x - .2, 2., 0.)
    for now in (.1, .2, .3):
        surface.observe(points, now)
    grid = surface.grid(.3, True)
    assert surface.permits(grid, pose, .1, 0.)
    mask = np.isclose(points[:, 0], obstacle_x) & np.isclose(points[:, 1], 2.01)
    obstructed = points.copy()
    obstructed[mask, 2] += .030
    surface.observe(obstructed, .4)
    assert surface.grid(.4, True)[100, int(obstacle_x/.02)] == BLOCKED
    assert not surface.permits(surface.grid(.4, True), pose, .1, 0.)
    assert not surface.confirmed_returns(points[mask], surface.grid(.4, True)).any()
    for now in (.5, .6):
        surface.observe(points, now)
        assert not surface.permits(surface.grid(now, True), pose, .1, 0.)
    surface.observe(points, .7)
    assert surface.permits(surface.grid(.7, True), pose, .1, 0.)
    surface.reset()
    assert surface.grid(.8, True)[100, int(obstacle_x/.02)] == UNKNOWN


def test_occlusion_does_not_prove_support(ramp):
    ref, points = ramp
    surface = Surface(ref)
    scene = points[points[:, 1] > 2.]
    for now in (.1, .2, .3):
        surface.observe(scene, now)
    assert surface.grid(.3, True)[101, 50] == CLEAR
    assert not surface.permits(surface.grid(.3, True), (.8, 2., 0.), .1, 0.)


def test_reference_in_map_frame(ramp):
    ref, points = ramp
    offset = np.array([.2, .5, .03])
    anchors = [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]]
    review = {
        'calibration': CALIBRATION,
        'floor_anchors': [{'rgbd_map': (anchor-offset).tolist(), 'map': anchor} for anchor in anchors],
        'lane_polygons': [[[.88, 1.7], [1.6, 1.7], [1.6, 2.3], [.88, 2.3]]],
        'keepout_polygons': [[[1., 2.3], [1.6, 2.3], [1.6, 2.4], [1., 2.4]]],
        'deck_checks': [{'polygon': [[1.3, 1.9], [1.5, 1.9], [1.5, 2.1], [1.3, 2.1]],
                         'height_m': .11}],
    }
    points = points.copy()
    points[:, 2] *= 2
    heights, keepout = bake(points-offset, review)
    assert np.allclose(heights, 2*ref['heights'], equal_nan=True)
    assert np.array_equal(keepout, np.flatnonzero(ref['keepout']))
    with pytest.raises(ValueError, match='Unobserved'):
        bake(points[points[:, 1] > 2.]-offset, review)


def test_map_correction_preserves_unreviewed_and_unknown_cells(tmp_path):
    import cv2
    import yaml

    image = np.array([[0, 0, 205]], dtype=np.uint8)
    original = tmp_path / 'approved.pgm'
    assert cv2.imwrite(str(original), image)
    source = tmp_path / 'approved.yaml'
    metadata = {'image': original.name, 'resolution': .04, 'origin': [0., 0., 0.],
                'occupied_thresh': .65, 'free_thresh': .25, 'negate': 0}
    source.write_text(yaml.safe_dump(metadata))
    heights = np.full((200, 200), np.nan)
    heights[:2, :6] = 0.
    reference = tmp_path / 'bridge.json'
    payload = {'frame_id': 'map', 'resolution': .02, 'shape': [200, 200],
               'heights': [None if np.isnan(z) else z for z in heights.flat],
               'keepout': [2000], 'calibration': CALIBRATION, 'start_pose': [0., 0., 0.],
               'occupancy_sha256': hashlib.sha256(source.read_bytes()+original.read_bytes()).hexdigest(),
               'static_surface_cells': [0, 1, 2, 4, 5, 200, 201, 202, 204, 205]}
    reference.write_text(json.dumps(payload))
    derived = navigation_map(source, reference, tmp_path / 'derived')
    result_path = derived.parent / yaml.safe_load(derived.read_text())['image']
    assert np.array_equal(cv2.imread(str(result_path), cv2.IMREAD_GRAYSCALE), [[254, 0, 205]])
    assert np.array_equal(cv2.imread(str(original), cv2.IMREAD_GRAYSCALE), image)
    source.write_text(yaml.safe_dump(dict(metadata, origin=[.1, 0., 0.])))
    with pytest.raises(ValueError, match='different source map'):
        navigation_map(source, reference, tmp_path / 'derived')


def test_build_crossing_with_measured_deck_and_portable_map(tmp_path):
    import yaml

    def rectangle(x1, y1, x2, y2):
        return [[x1, y1], [x2, y1], [x2, y2], [x1, y2]]

    axis = (np.arange(200) + .5) * .02
    x, y = np.meshgrid(axis, axis)
    height = np.clip(np.minimum(x-2.85, 3.27-x), 0, .11)
    lane = (x > 2.4) & (x < 3.9) & (y > 3.32) & (y < 3.88)
    cloud = tmp_path / 'cloud.npz'
    np.savez(cloud, points=np.repeat(np.column_stack((x[lane], y[lane], height[lane])), 3, axis=0))
    db = tmp_path / 'rtabmap.db'
    db.write_bytes(b'placeholder')
    image = tmp_path / 'occupancy.pgm'
    image.write_bytes(b'P5\n1 1\n255\n\x00')
    source = tmp_path / 'occupancy.yaml'
    source.write_text(f'image: {image}\n')
    arena = tmp_path / 'arena.json'
    arena.write_text(json.dumps({
        'training_state': 'MAP_READY', 'version': 'field', 'occupancy_map': str(source),
        'occupancy_sha256': hashlib.sha256(source.read_bytes()+image.read_bytes()).hexdigest(),
        'objects': {'start': {'goals': [[.4, .4, 0.]]}},
    }))
    review = tmp_path / 'review.json'
    review.write_text(json.dumps({
        'floor_anchors': [{'map': p, 'rgbd_map': p} for p in [[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]]],
        'lane_polygons': [rectangle(2.4, 3.32, 3.9, 3.88)],
        'keepout_polygons': [rectangle(2.83, 3.26, 3.29, 3.32)],
        'deck_checks': [{'polygon': rectangle(2.98, 3.5, 3.12, 3.7), 'height_m': .11}],
        'calibration': CALIBRATION,
        'crossings': [{'id': 'west', 'entry': [2.50, 3.60], 'exit': [3.65, 3.60],
                       'span_polygon': rectangle(2.85, 3.32, 3.27, 3.88)}],
        'corner_view': [3.65, 3.60, 0.],
    }))
    output = tmp_path / 'bridge.json'
    build(SimpleNamespace(arena=arena, review=review, cloud=cloud, database=db, output=output))
    reference = read_reference(output)
    assert reference['crossings'][0]['id'] == 'west'
    assert np.nanmax(reference['heights']) == pytest.approx(.11)
    source.write_text(yaml.safe_dump({'image': image.name}))
    assert navigation_map(source, output, tmp_path / 'derived') == source


def test_depth_projection_handles_invalid_pixels_and_row_stride():
    depths = np.array([[1000, 0, 1234], [500, 1500, 1234]], dtype='<u2')
    points = project_depth(depths.tobytes(), 2, 2, 6, '16UC1', False,
                           [100, 0, 0, 0, 100, 0, 0, 0, 1])
    expected = [[0, 0, 1], [0, .005, .5], [.015, .015, 1.5]]
    assert np.allclose(points, expected)
