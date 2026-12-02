"""Regression tests for a map-bound ramp with a 3 cm obstacle."""

import json
from pathlib import Path
import sys

import cv2
import numpy as np
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from ramp_profile import build_ramp
from surface import BLOCKED, RESOLUTION, Surface, at_reference_start, digest, read_reference


def test_only_surveyed_ramp_is_opened_and_requires_live_depth(tmp_path):
    original = np.full((80, 80), 254, dtype=np.uint8)
    original[26:34, 28:42] = 0
    original[31, 34] = 205  # Unknown static cells must remain unknown.
    original[8, 10] = 0
    image_path = tmp_path / 'map.pgm'
    assert cv2.imwrite(str(image_path), original)
    map_config = {
        'image': image_path.name, 'origin': [0., 0., 0.], 'resolution': .05,
        'mode': 'trinary', 'negate': 0, 'occupied_thresh': .65, 'free_thresh': .196,
    }
    map_path = tmp_path / 'map.yaml'
    map_path.write_text(yaml.safe_dump(map_config))
    profile = tmp_path / 'map.ramp.json'
    specification = {
        'toe': [1.75, 2.2], 'top': [1.75, 2.85], 'width_m': .70, 'rise_m': .12,
        'image_sha256': digest(image_path), 'map_origin': map_config['origin'], 'map_resolution': .05,
    }
    profile.write_text(json.dumps(specification))
    nav_map, reference_file = build_ramp(map_path, profile, tmp_path)
    new_config = yaml.safe_load(nav_map.read_text())
    corrected = cv2.imread(str(tmp_path / new_config['image']), cv2.IMREAD_GRAYSCALE)
    assert corrected[30, 35] == 254
    assert corrected[31, 34] == 205
    assert corrected[8, 10] == 0
    assert digest(image_path) == specification['image_sha256']

    reference = read_reference(reference_file)
    assert at_reference_start(1.75, 1.86, reference)
    assert not at_reference_start(1.75, 1.94, reference)
    assert not at_reference_start(1.89, 1.70, reference)
    surface = Surface(reference)
    row, col = np.nonzero(surface.mask)
    points = np.column_stack((surface.origin + (np.column_stack((col, row))+.5)*RESOLUTION,
                              surface.heights[row, col])).repeat(3, axis=0)
    pose = (1.75, 2.46, np.pi/2)
    for time in (.1, .2, .3):
        surface.observe(points, time)
    assert surface.permits(surface.grid(.3, True), pose, .05, 0.)
    assert not surface.permits(surface.grid(.3, False), pose, .05, 0.)
    assert not surface.permits(surface.grid(.3, True), (1.75, 2.71, np.pi/2), .05, 0.)
    assert not surface.permits(surface.grid(.3, True), (1.99, 2.46, np.pi/2), .05, 0.)

    nearest = np.argmin(np.linalg.norm(points[::3, :2]-[1.75, 2.62], axis=1))
    points[nearest*3:nearest*3+3, 2] += .03
    surface.observe(points, .4)
    assert surface.grid(.4, True)[row[nearest], col[nearest]] == BLOCKED
    assert not surface.permits(surface.grid(.4, True), pose, .05, 0.)

    specification['image_sha256'] = 'bad hash'
    profile.write_text(json.dumps(specification))
    with pytest.raises(ValueError, match='different map revision'):
        build_ramp(map_path, profile, tmp_path)
