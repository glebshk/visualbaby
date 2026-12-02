"""Path comparison behind scripts/lio_accuracy.py (no ROS needed)."""

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from aufdeckung_ros.trajectory import align_yaw_translation, match_times


def _lawnmower(n: int = 400) -> np.ndarray:
    t = np.linspace(0.0, 1.0, n)
    return np.column_stack([20 * t, 4 * np.sin(12 * t), 8 + 0.5 * np.sin(5 * t)])


def test_recovers_rotation_and_offset_of_an_exact_path():
    truth = _lawnmower()
    yaw = math.radians(37.0)
    rot = np.array([[math.cos(yaw), -math.sin(yaw)], [math.sin(yaw), math.cos(yaw)]])
    # Estimate = truth seen from a frame turned by -37 deg and shifted (as Point-LIO's start frame).
    est = truth.copy()
    est[:, :2] = (truth[:, :2] - [3.0, -18.0]) @ rot  # inverse rotation
    est[:, 2] -= 0.2
    a = align_yaw_translation(est, truth)
    assert a.yaw_deg == pytest.approx(37.0, abs=1e-6)
    assert a.ate_xy_rms < 1e-9 and a.ate_z_rms < 1e-9


def test_reports_noise_as_error():
    rng = np.random.default_rng(0)
    truth = _lawnmower()
    est = truth + rng.normal(0.0, 0.05, truth.shape)
    a = align_yaw_translation(est, truth)
    # 5 cm per axis -> about 7 cm horizontally (sqrt(2) x 5 cm), 5 cm vertically.
    assert 0.05 < a.ate_xy_rms < 0.09
    assert 0.03 < a.ate_z_rms < 0.07
    assert a.samples == len(truth)


def test_drift_shows_up_at_the_end():
    truth = _lawnmower()
    est = truth.copy()
    est[:, 0] += np.linspace(0.0, 0.6, len(truth))  # 0.6 m creep over the flight
    a = align_yaw_translation(est, truth)
    assert a.end_error_xy > 0.15  # alignment hides part of a creep, not all of it


def test_match_times_pairs_nearest_and_drops_gaps():
    t_est = np.array([0.0, 0.1, 0.2, 0.3, 5.0])
    t_ref = np.array([0.04, 0.21, 2.0, 5.02])
    i_est, i_ref = match_times(t_est, t_ref, max_gap=0.05)
    assert i_est.tolist() == [0, 2, 4]
    assert i_ref.tolist() == [0, 1, 3]


def test_rejects_too_few_samples():
    with pytest.raises(ValueError):
        align_yaw_translation(np.zeros((2, 3)), np.zeros((2, 3)))
