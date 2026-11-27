#!/usr/bin/env python3
"""Quantitative evaluation (ATE, RPE, Return-to-Origin) & plotting for TUM trajectories.

Works directly on the .tum files written by trajectory_logger.py (gt.tum, odom.tum,
laser.tum, slam.tum) without requiring external dependencies beyond numpy/matplotlib.
"""

import argparse
import json
import math
import os
import numpy as np


def load_tum(path: str):
    """Returns (t[N], xy[N,2], yaw[N]) from a TUM file."""
    if not os.path.isfile(path) or os.path.getsize(path) == 0:
        return None
    data = np.loadtxt(path)
    if data.ndim == 1:
        data = data[None, :]
    if len(data) < 2:
        return None
    t = data[:, 0]
    # Ensure strictly increasing timestamps (deduplicate if needed)
    _, idx = np.unique(t, return_index=True)
    data = data[idx]
    t = data[:, 0]
    xy = data[:, 1:3]
    qx, qy, qz, qw = data[:, 4], data[:, 5], data[:, 6], data[:, 7]
    yaw = np.arctan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return t, xy, yaw


def wrap_angle(a):
    return np.arctan2(np.sin(a), np.cos(a))


def to_local_se2(xy, yaw):
    """Express trajectory relative to its initial pose (x0, y0, yaw0) -> starts at (0, 0, 0)."""
    x0, y0, th0 = xy[0, 0], xy[0, 1], yaw[0]
    c, s = math.cos(-th0), math.sin(-th0)
    dx = xy[:, 0] - x0
    dy = xy[:, 1] - y0
    lx = c * dx - s * dy
    ly = s * dx + c * dy
    lyaw = wrap_angle(yaw - th0)
    return np.column_stack([lx, ly]), lyaw


def interp_trajectory(t_ref, xy_ref, yaw_ref, t_query):
    """Interpolate reference SE(2) trajectory at query timestamps (within overlap range)."""
    mask = (t_query >= t_ref[0]) & (t_query <= t_ref[-1])
    tq = t_query[mask]
    x_i = np.interp(tq, t_ref, xy_ref[:, 0])
    y_i = np.interp(tq, t_ref, xy_ref[:, 1])
    unwrapped = np.unwrap(yaw_ref)
    yaw_i = wrap_angle(np.interp(tq, t_ref, unwrapped))
    return mask, np.column_stack([x_i, y_i]), yaw_i


def compute_metrics(gt_data, est_data, rpe_delta_sec: float = 1.0):
    """Compute ATE (origin-aligned SE(2)) and RPE (trans & rot) against Ground Truth."""
    t_gt, xy_gt, yaw_gt = gt_data
    t_est, xy_est, yaw_est = est_data

    # Align both trajectories to their shared start time
    t_start = max(t_gt[0], t_est[0])
    t_end = min(t_gt[-1], t_est[-1])
    if t_end <= t_start + 0.5:
        return None

    m_est = (t_est >= t_start) & (t_est <= t_end)
    t_e = t_est[m_est]
    xy_e_raw = xy_est[m_est]
    yaw_e_raw = yaw_est[m_est]

    _, xy_g_raw, yaw_g_raw = interp_trajectory(t_gt, xy_gt, yaw_gt, t_e)

    # Express both trajectories relative to their pose at t_start (no post-hoc cheating!)
    xy_g, yaw_g = to_local_se2(xy_g_raw, yaw_g_raw)
    xy_e, yaw_e = to_local_se2(xy_e_raw, yaw_e_raw)

    pos_err = np.linalg.norm(xy_e - xy_g, axis=1)
    yaw_err_deg = np.degrees(np.abs(wrap_angle(yaw_e - yaw_g)))

    # RPE over delta_t = rpe_delta_sec
    rpe_trans = []
    rpe_rot_deg = []
    j = 0
    n = len(t_e)
    for i in range(n):
        target_t = t_e[i] + rpe_delta_sec
        while j < n and t_e[j] < target_t:
            j += 1
        if j >= n:
            break
        # Relative SE(2) motion from i to j in frame i
        def rel_se2(xy, yaw, a, b):
            c, s = math.cos(-yaw[a]), math.sin(-yaw[a])
            dx, dy = xy[b, 0] - xy[a, 0], xy[b, 1] - xy[a, 1]
            return np.array([c * dx - s * dy, s * dx + c * dy]), wrap_angle(yaw[b] - yaw[a])

        dg_xy, dg_th = rel_se2(xy_g, yaw_g, i, j)
        de_xy, de_th = rel_se2(xy_e, yaw_e, i, j)
        rpe_trans.append(float(np.linalg.norm(de_xy - dg_xy)))
        rpe_rot_deg.append(abs(math.degrees(float(wrap_angle(de_th - dg_th)))))

    return {
        'samples': int(n),
        'duration_s': float(t_e[-1] - t_e[0]),
        'path_length_m': float(np.sum(np.linalg.norm(np.diff(xy_g, axis=0), axis=1))),
        'ate_rmse_m': float(np.sqrt(np.mean(pos_err ** 2))),
        'ate_mean_m': float(np.mean(pos_err)),
        'ate_max_m': float(np.max(pos_err)),
        'yaw_rmse_deg': float(np.sqrt(np.mean(yaw_err_deg ** 2))),
        'rpe_trans_rmse_m': float(np.sqrt(np.mean(np.square(rpe_trans)))) if rpe_trans else float('nan'),
        'rpe_rot_rmse_deg': float(np.sqrt(np.mean(np.square(rpe_rot_deg)))) if rpe_rot_deg else float('nan'),
        'final_err_m': float(pos_err[-1]),
        'final_yaw_err_deg': float(yaw_err_deg[-1]),
    }


def compute_return_to_origin(est_data):
    """For real-robot closed-loop tests (start == physical goal)."""
    t_est, xy_est, yaw_est = est_data
    xy_l, yaw_l = to_local_se2(xy_est, yaw_est)
    # Average last 0.5s stationary pose if available
    end_mask = t_est >= (t_est[-1] - 0.5)
    end_xy = np.mean(xy_l[end_mask], axis=0)
    end_yaw = math.atan2(float(np.mean(np.sin(yaw_l[end_mask]))),
                         float(np.mean(np.cos(yaw_l[end_mask]))))
    return {
        'return_dist_cm': float(np.linalg.norm(end_xy) * 100.0),
        'return_yaw_deg': abs(math.degrees(end_yaw)),
        'path_length_m': float(np.sum(np.linalg.norm(np.diff(xy_l, axis=0), axis=1))),
    }


def main():
    parser = argparse.ArgumentParser(description='Evaluate TUM trajectories from fusion_experiment')
    parser.add_argument('run_dir', help='Directory containing gt.tum, odom.tum, slam.tum, laser.tum')
    parser.add_argument('--rpe-delta', type=float, default=1.0)
    parser.add_argument('--json-out', default=None)
    args = parser.parse_args()

    gt = load_tum(os.path.join(args.run_dir, 'gt.tum'))
    results = {}

    for name in ('odom', 'laser', 'slam'):
        est = load_tum(os.path.join(args.run_dir, f'{name}.tum'))
        if est is None:
            continue
        if gt is not None:
            m = compute_metrics(gt, est, rpe_delta_sec=args.rpe_delta)
            if m:
                results[name] = m
        else:
            results[name] = compute_return_to_origin(est)

    print(json.dumps(results, indent=2))
    if args.json_out:
        with open(args.json_out, 'w') as f:
            json.dump(results, f, indent=2)


if __name__ == '__main__':
    main()
