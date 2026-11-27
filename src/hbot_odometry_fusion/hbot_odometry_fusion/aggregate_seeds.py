#!/usr/bin/env python3
"""Aggregate multi-seed benchmark metrics (Mean ± Std) for ICISN 2027 paper tables."""

import argparse
import json
import os
import numpy as np


MODES = [
    ('c0_clean',       'C0: Wheel clean (Reference)', True),
    ('c1_wheel',       'C1: Wheel noisy', False),
    ('c_laser_only',   'Laser-only (PL-ICP)', True),
    ('c2_wheel_imu',   'C2: Wheel + IMU (EKF)', False),
    ('c3_wheel_laser', 'C3: Wheel + PL-ICP (EKF)', False),
    ('c4_full',        'C4: 3-Source Static EKF', False),
    ('c5_adaptive',    'C5: Degeneracy-Aware Adaptive EKF (Proposed)', False),
]

ODOM_METRICS = [
    ('ate_rmse_m',       'ATE RMSE (m)',  3),
    ('ate_max_m',        'ATE Max (m)',   3),
    ('yaw_rmse_deg',     'Yaw RMSE (°)',  2),
    ('rpe_trans_rmse_m', 'RPE Trans (m)', 4),
    ('rpe_rot_rmse_deg', 'RPE Rot (°)',   3),
    ('final_err_m',      'Final Err (m)', 3),
]

SLAM_METRICS = [
    ('ate_rmse_m',        'SLAM ATE RMSE (m)',  3),
    ('ate_max_m',         'SLAM ATE Max (m)',   3),
    ('yaw_rmse_deg',      'SLAM Yaw RMSE (°)',  2),
    ('rpe_trans_rmse_m',  'SLAM RPE Trans (m)', 4),
    ('final_yaw_err_deg', 'Final Yaw Err (°)',  2),
]


def load_mode_metrics(eval_root: str, mode: str, seeds: list[int], deterministic: bool):
    runs = []
    for s in seeds:
        path = os.path.join(eval_root, f'{mode}_seed{s}', 'metrics.json')
        if os.path.isfile(path):
            with open(path, 'r') as f:
                runs.append((s, json.load(f)))
        if deterministic and runs:
            break
    return runs


def summarize_tier(runs, tier: str, metric_specs):
    out = {}
    for key, _, _ in metric_specs:
        vals = [d[tier][key] for _, d in runs if tier in d and key in d[tier]]
        if not vals:
            out[key] = None
            continue
        arr = np.asarray(vals, dtype=float)
        out[key] = {
            'n': int(len(arr)),
            'mean': float(np.mean(arr)),
            'std': float(np.std(arr, ddof=1)) if len(arr) > 1 else 0.0,
            'min': float(np.min(arr)),
            'max': float(np.max(arr)),
            'values': [float(v) for v in arr],
        }
    return out


def fmt_cell(stat, decimals: int, deterministic: bool) -> str:
    if stat is None:
        return 'N/A'
    if deterministic or stat['n'] <= 1:
        return f"`{stat['mean']:.{decimals}f}`"
    return f"`{stat['mean']:.{decimals}f} ± {stat['std']:.{decimals}f}`"


def build_markdown_table(summary: dict, tier: str, metric_specs) -> str:
    headers = ['Configuration'] + [lbl for _, lbl, _ in metric_specs]
    lines = [
        '| ' + ' | '.join(headers) + ' |',
        '|---|' + '|'.join(['---:'] * len(metric_specs)) + '|',
    ]
    for mode, label, det in MODES:
        entry = summary.get(mode, {})
        tier_stats = entry.get(tier, {})
        cells = [f'**{label}**']
        for key, _, dec in metric_specs:
            cells.append(fmt_cell(tier_stats.get(key), dec, det))
        lines.append('| ' + ' | '.join(cells) + ' |')
    return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(description='Aggregate multi-seed fusion benchmark results')
    parser.add_argument('eval_root', help='Root directory containing <mode>_seed<N>/metrics.json')
    parser.add_argument('--seeds', default='42,101,202,303,404', help='Comma-separated list of seeds')
    parser.add_argument('--json-out', default=None, help='Optional output JSON path')
    parser.add_argument('--md-out', default=None, help='Optional output Markdown path')
    args = parser.parse_args()

    seeds = [int(s.strip()) for s in args.seeds.split(',') if s.strip()]
    summary = {'seeds': seeds, 'modes': {}}

    for mode, label, det in MODES:
        runs = load_mode_metrics(args.eval_root, mode, seeds, det)
        summary['modes'][mode] = {
            'label': label,
            'deterministic': det,
            'found_seeds': [s for s, _ in runs],
            'odom': summarize_tier(runs, 'odom', ODOM_METRICS),
            'slam': summarize_tier(runs, 'slam', SLAM_METRICS),
        }

    # Compute relative reductions of C5 vs key baselines on mean ATE RMSE
    comparisons = {}
    for tier in ('odom', 'slam'):
        c5_stat = summary['modes'].get('c5_adaptive', {}).get(tier, {}).get('ate_rmse_m')
        if c5_stat:
            comparisons[tier] = {}
            for base in ('c1_wheel', 'c_laser_only', 'c2_wheel_imu', 'c3_wheel_laser', 'c4_full'):
                b_stat = summary['modes'].get(base, {}).get(tier, {}).get('ate_rmse_m')
                if b_stat and b_stat['mean'] > 0:
                    red_pct = (1.0 - c5_stat['mean'] / b_stat['mean']) * 100.0
                    comparisons[tier][f'c5_vs_{base}_pct'] = round(red_pct, 2)
    summary['comparisons'] = comparisons

    md_parts = [
        f'## Tier 1 — Odometry Frontend ({len(seeds)} seeds: {args.seeds})\n',
        build_markdown_table(summary['modes'], 'odom', ODOM_METRICS),
        f'\n## Tier 2 — Cartographer 2D SLAM ({len(seeds)} seeds: {args.seeds})\n',
        build_markdown_table(summary['modes'], 'slam', SLAM_METRICS),
        '\n## Relative ATE RMSE Reduction of C5 (%)\n',
        '```json\n' + json.dumps(comparisons, indent=2) + '\n```',
    ]
    md_text = '\n'.join(md_parts)
    print(md_text)

    if args.json_out:
        with open(args.json_out, 'w') as f:
            json.dump(summary, f, indent=2)
    if args.md_out:
        with open(args.md_out, 'w') as f:
            f.write(md_text + '\n')


if __name__ == '__main__':
    main()
