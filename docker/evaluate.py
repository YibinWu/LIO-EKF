#!/usr/bin/env python3
"""Score an LIO-EKF run on M2DGR street_08 with the metrics of the paper.

usage: evaluate.py <ground truth> <output dir of the run>

KITTI relative errors and absolute trajectory errors come from KISS-ICP 0.2.10, which the
paper cites for the ATE; the author confirms this choice in issue #2 of LIO-EKF. The pass
limits are 1.25 times the values of Table I.
"""
import pathlib
import sys

import numpy as np
from kiss_icp.metrics import absolute_trajectory_error, sequence_error

SCANS = 4911                       # /velodyne_points messages in street_08
PAPER = (1.28, 1.85, 2.22, 1.88)   # Table I, m2dgr street 08, LIO-EKF
NAMES = ("rel. translation [%]", "rel. rotation [deg/100m]", "ATE translation [m]",
         "ATE rotation [deg]")
MARGIN = 1.25
MIN_COVERAGE = 0.95
ANTENNA = (0.174, 0.005, 0.906)    # Handsfree IMU -> GNSS antenna [m], M2DGR calibration file
A_ECEF, E2 = 6378137.0, 6.69437999014e-3


def ecef_to_enu(points):
    """Rotate ECEF points into the east-north-up frame at the first point."""
    x, y, z = points[0]
    lon, lat, dist = np.arctan2(y, x), np.arctan2(z, np.hypot(x, y)), np.hypot(x, y)
    for _ in range(10):
        radius = A_ECEF / np.sqrt(1 - E2 * np.sin(lat) ** 2)
        lat = np.arctan2(z + E2 * radius * np.sin(lat), dist)
    sl, cl, sp, cp = np.sin(lon), np.cos(lon), np.sin(lat), np.cos(lat)
    rot = np.array([[-sl, cl, 0], [-sp * cl, -sp * sl, cp], [cp * cl, cp * sl, sp]])
    return (points - points[0]) @ rot.T


def poses(position, quat):
    """Build 4x4 poses from positions and x, y, z, w quaternions."""
    x, y, z, w = (quat / np.linalg.norm(quat, axis=1, keepdims=True)).T
    out = np.tile(np.eye(4), (len(position), 1, 1))
    out[:, :3, :3] = np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]).transpose(2, 0, 1)
    out[:, :3, 3] = position
    return out


def position_ape(truth, estimate):
    """RMSE of the positions after the best rigid alignment (evo_ape -a)."""
    a, b = estimate[:, :3, 3], truth[:, :3, 3]
    ca, cb = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((b - cb).T @ (a - ca))
    rot = u @ np.diag([1, 1, np.sign(np.linalg.det(u @ vt))]) @ vt
    return np.sqrt((((a - ca) @ rot.T + cb - b) ** 2).sum(1).mean())


def scores(truth, estimate):
    """Return the four numbers of Table I."""
    rel_tra, rel_rot = sequence_error(list(truth), list(estimate))
    ate_rot, ate_tra = absolute_trajectory_error(list(truth), list(estimate))
    return rel_tra, rel_rot, ate_tra, np.degrees(ate_rot)


def main():
    """Evaluate one run and print the result line."""
    out = pathlib.Path(sys.argv[2])
    raw_truth, raw_est = np.loadtxt(sys.argv[1]), np.loadtxt(out / "odo_tum.txt")
    # Make the signs of consecutive GT quaternions agree before interpolating over 10 ms.
    quat = raw_truth[:, 4:8].copy()
    flips = np.cumprod(np.r_[1, np.where((quat[1:] * quat[:-1]).sum(1) < 0, -1, 1)])
    quat *= flips[:, None]
    time = raw_est[:, 0]
    inside = (time >= raw_truth[0, 0]) & (time <= raw_truth[-1, 0])
    time = time[inside]
    estimate = poses(raw_est[inside, 1:4], raw_est[inside, 4:8])
    position = np.stack([np.interp(time, raw_truth[:, 0], raw_truth[:, k] - raw_truth[0, k])
                         for k in (1, 2, 3)], 1) + raw_truth[0, 1:4]
    orientation = np.stack([np.interp(time, raw_truth[:, 0], q) for q in quat.T], 1)
    truth = poses(ecef_to_enu(position), orientation)

    coverage = len(raw_est) / SCANS
    length = np.linalg.norm(np.diff(truth[:, :3, 3], axis=0), axis=1).sum()
    print(f"[demo] scans with a pose: {len(raw_est)}/{SCANS} ({100 * coverage:.1f} %), "
          f"{len(time)} scored, {time[-1] - time[0]:.1f} s, {length:.0f} m")
    result = scores(truth, estimate)
    good = coverage >= MIN_COVERAGE
    for name, value, paper in zip(NAMES, result, PAPER):
        good &= bool(value <= MARGIN * paper)
        print(f"[demo] {name:26s} {value:6.2f}   paper {paper:.2f}   limit {MARGIN * paper:.2f}")
    print(f"[demo] extra: position APE RMSE (evo_ape -a) {position_ape(truth, estimate):.2f} m")
    arm = estimate.copy()
    arm[:, :3, 3] += estimate[:, :3, :3] @ np.array(ANTENNA)
    print("[demo] extra: with the IMU -> antenna offset "
          + " / ".join(f"{v:.2f}" for v in scores(truth, arm)))
    timing = out / "correction_ms.txt"
    if timing.exists():
        ms = np.loadtxt(timing)[:, 1]
        print(f"[demo] correction step per scan: mean {ms.mean():.2f} ms, median "
              f"{np.median(ms):.2f}, 95 % {np.percentile(ms, 95):.2f}, max {ms.max():.2f} "
              f"(paper: 13.65 ms on an i7-10700, not part of the result)")
    print(f"[demo] RESULT: {'PASS' if good else 'FAIL'}")


if __name__ == "__main__":
    main()
