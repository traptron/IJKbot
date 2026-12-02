"""Estimate a connected ramp from depth in the robot frame at a level approach."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class RampEstimate:
    direction: np.ndarray
    toe: float
    grade: float

    def coordinates(self, points):
        cross = np.array([-self.direction[1], self.direction[0]])
        return points[:, :2] @ self.direction - self.toe, points[:, :2] @ cross

    def residual(self, points):
        along, _ = self.coordinates(points)
        return points[:, 2] - self.grade * np.maximum(along, 0.)


def fit_ramp(points: np.ndarray) -> RampEstimate | None:
    """Fit an ascending surface with visible width and a connection to a flat approach."""
    x, y, z = points.T
    points = points[np.isfinite(points).all(axis=1) & (x>.16) & (x<1.40)
                    & (abs(y)<.52) & (z>-.035) & (z<.20)]
    if len(points) < 120:
        return None
    cells = np.floor(points[:, :2]/.02).astype(np.int32)
    _, indices, counts = np.unique(cells, axis=0, return_inverse=True, return_counts=True)
    samples = np.column_stack([np.bincount(indices, weights=axis)/counts for axis in points.T])
    raised = samples[samples[:, 2] > .021]
    if len(raised) < 80:
        return None
    predictors = np.column_stack((raised[:, :2], np.ones(len(raised))))
    rng = np.random.default_rng(0)
    groups = rng.integers(len(raised), size=(120, 3))
    matrix = predictors[groups]
    good = abs(np.linalg.det(matrix)) > .002
    if not np.any(good):
        return None
    fits = np.linalg.solve(matrix[good], raised[groups[good], 2, None]).squeeze(axis=-1)
    grade = np.linalg.norm(fits[:, :2], axis=1)
    plausible = (grade >= .06) & (grade <= .23) & (fits[:, 0] >= .91*grade)
    if not np.any(plausible):
        return None
    fits = fits[plausible]
    errors = abs(predictors@fits.T - raised[:, 2, None])
    # Prefer close support over grazing points near the crest or an object.
    scores = np.maximum(0., 1. - errors/.010).sum(axis=0)
    best = errors[:, np.argmax(scores)] <= .006
    if np.count_nonzero(best) < 80:
        return None
    ax, ay, intercept = np.linalg.lstsq(predictors[best], raised[best, 2], rcond=None)[0]
    grade = np.hypot(ax, ay)
    if not .06 <= grade <= .23 or ax < .91*grade:
        return None
    toe = -intercept/grade
    if not .24 <= toe <= 1.05:
        return None
    result = RampEstimate(np.asarray([ax, ay])/grade, toe, grade)
    along, across = result.coordinates(samples)
    near = abs(result.residual(samples)) <= .010
    # Require observed surface across the lane and at the transition. Missing
    # cells stay unknown. A good plane fit alone cannot establish a ramp.
    coverage = np.histogram2d(along[near], across[near], bins=(
        [-.12, -.06, 0., .05, .10, .15, .20, .25], np.linspace(-.18, .18, 7),
    ))[0] > 0
    if (coverage[:2].sum() < 9 or coverage[2:].sum() < 23
            or np.any(coverage[2:].sum(axis=0) < 3)):
        return None
    return result
