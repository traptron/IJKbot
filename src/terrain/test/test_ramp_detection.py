"""Measure the slope from depth independently of the map pose."""

from pathlib import Path
import sys

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from ramp_detection import fit_ramp


@pytest.mark.parametrize('toe,yaw', [(.37, 0.), (.52, .22)])
def test_fit_keeps_a_three_centimeter_obstacle(toe, yaw):
    x, y = np.meshgrid(np.arange(.20, 1.25, .012), np.arange(-.43, .43, .012))
    along = np.cos(yaw)*x + np.sin(yaw)*y - toe
    obstacle = (abs(y)<.04) & (along>.19) & (along<.25)
    z = .18*np.clip(along, 0., .65) + .03*obstacle
    sample = np.column_stack((x.ravel(), y.ravel(), z.ravel()))
    ramp = fit_ramp(sample)
    assert ramp is not None
    assert ramp.toe == pytest.approx(toe, abs=.02)
    assert ramp.grade == pytest.approx(.18, abs=.015)
    assert np.mean(ramp.residual(sample)[obstacle.ravel()]>=.025) > .90


def test_disconnected_and_narrow_surfaces_stay_unknown():
    x, y = np.meshgrid(np.arange(.22, 1.1, .012), np.arange(-.3, .3, .012))
    z = .18*np.maximum(x-.42, 0.)
    points = np.column_stack((x.ravel(), y.ravel(), z.ravel()))
    forward = points[:, 0] > .43
    assert fit_ramp(points[forward]) is None
    assert fit_ramp(points[~forward | (abs(points[:, 1])<.085)]) is None
