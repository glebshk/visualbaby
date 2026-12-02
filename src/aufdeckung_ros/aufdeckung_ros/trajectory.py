"""Compare an odometry path with the true path (no ROS; used by scripts/lio_accuracy.py).

Point-LIO's frame starts where the lidar was at start-up, z up, x/y turned by the heading at that
moment. The truth (PX4 / Gazebo) has its own origin and axes. So before comparing, the estimate is
moved onto the truth by the best yaw rotation and translation (2D Umeyama / Kabsch in x, y, a
constant offset in z). What remains is the estimator's error: absolute trajectory error (ATE).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Alignment:
    yaw_deg: float  # rotation applied to the estimate
    shift: tuple[float, float, float]  # translation applied after the rotation, m
    ate_xy_rms: float  # horizontal error after alignment, root mean square, m
    ate_xy_max: float
    ate_z_rms: float
    end_error_xy: float  # horizontal error at the last sample, m
    samples: int


def match_times(t_est: np.ndarray, t_ref: np.ndarray, max_gap: float) -> tuple[np.ndarray, np.ndarray]:
    """Indices (i_est, i_ref) pairing each reference sample with the nearest estimate in time,
    keeping only pairs closer than ``max_gap`` seconds."""
    t_est = np.asarray(t_est, dtype=float)
    t_ref = np.asarray(t_ref, dtype=float)
    if len(t_est) == 0 or len(t_ref) == 0:
        return np.zeros(0, dtype=int), np.zeros(0, dtype=int)
    after = np.clip(np.searchsorted(t_est, t_ref), 0, len(t_est) - 1)
    before = np.clip(after - 1, 0, len(t_est) - 1)
    j = np.where(np.abs(t_ref - t_est[before]) < np.abs(t_est[after] - t_ref), before, after)
    keep = np.abs(t_est[j] - t_ref) <= max_gap
    return j[keep], np.nonzero(keep)[0]


def align_yaw_translation(est: np.ndarray, ref: np.ndarray) -> Alignment:
    """Best yaw + translation from ``est`` (N, 3) onto ``ref`` (N, 3), and the remaining error."""
    est = np.asarray(est, dtype=float).reshape(-1, 3)
    ref = np.asarray(ref, dtype=float).reshape(-1, 3)
    if len(est) != len(ref) or len(est) < 3:
        raise ValueError("need at least 3 matched samples of equal length")
    me, mr = est[:, :2].mean(axis=0), ref[:, :2].mean(axis=0)
    h = (est[:, :2] - me).T @ (ref[:, :2] - mr)
    u, _s, vt = np.linalg.svd(h)
    r = vt.T @ u.T
    if np.linalg.det(r) < 0:  # a reflection is not a rigid motion
        vt[-1] *= -1
        r = vt.T @ u.T
    t_xy = mr - r @ me
    t_z = float(np.mean(ref[:, 2] - est[:, 2]))
    moved_xy = est[:, :2] @ r.T + t_xy
    err_xy = np.linalg.norm(moved_xy - ref[:, :2], axis=1)
    err_z = est[:, 2] + t_z - ref[:, 2]
    return Alignment(
        yaw_deg=math.degrees(math.atan2(r[1, 0], r[0, 0])),
        shift=(float(t_xy[0]), float(t_xy[1]), t_z),
        ate_xy_rms=float(np.sqrt(np.mean(err_xy ** 2))),
        ate_xy_max=float(err_xy.max()),
        ate_z_rms=float(np.sqrt(np.mean(err_z ** 2))),
        end_error_xy=float(err_xy[-1]),
        samples=len(est),
    )
