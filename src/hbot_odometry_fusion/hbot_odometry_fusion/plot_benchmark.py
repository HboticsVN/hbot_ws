#!/usr/bin/env python3
"""Publication-quality figure generator for ICISN 2027 odometry fusion experiments.

Generates (300 DPI PNG + vector PDF):
  1. fig2_benchmark_world  — Arena floorplan, 3 Slip Zones, GT closed-loop trajectory, zone labels
  2. fig3_odometry_compare — (a) 2D Odometry trajectories vs GT + (b) Position error e(t) over time
  3. fig4_cartographer_maps — Side-by-side Cartographer occupancy grids across key ablation modes
"""

import argparse
import json
import math
import os
import re
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
from matplotlib.ticker import MultipleLocator

from hbot_odometry_fusion.evaluate_fusion import (
    interp_trajectory,
    load_tum,
    to_local_se2,
)


SLIP_ZONES = [
    (4.5, 8.0, -1.9, 0.1, 'Slip Zone 1'),
    (17.7, 19.9, -1.9, 1.5, 'Slip Zone 2'),
    (9.0, 12.5, 5.7, 8.2, 'Slip Zone 3'),
]

MODE_STYLES = {
    'c1_wheel':       {'label': 'C1: Wheel (noisy)',                 'color': '#d62728', 'ls': '--', 'lw': 1.5},
    'c2_wheel_imu':   {'label': 'C2: Wheel + IMU',                   'color': '#ff7f0e', 'ls': '-.', 'lw': 1.7},
    'c3_wheel_laser': {'label': 'C3: Wheel + PL-ICP',                'color': '#9467bd', 'ls': ':',  'lw': 1.6},
    'c_laser_only':   {'label': 'Laser-only (PL-ICP)',               'color': '#17becf', 'ls': '--', 'lw': 1.5},
    'c4_full':        {'label': 'C4: 3-Source Static EKF',           'color': '#64748b', 'ls': '-.', 'lw': 1.8},
    'c5_adaptive':    {'label': 'C5: Degeneracy-Aware Adaptive EKF', 'color': '#16a34a', 'ls': '-',  'lw': 2.5},
}


def parse_world_geometry(world_sdf_path: str):
    boxes = []
    cyls = []
    if not world_sdf_path or not os.path.isfile(world_sdf_path):
        return boxes, cyls
    with open(world_sdf_path, 'r') as f:
        txt = f.read()
    # Extract icisn_arena model only
    m = re.search(r"<model name='icisn_arena'>(.*?)</model>", txt, re.S)
    if not m:
        return boxes, cyls
    arena = m.group(1)
    for link_m in re.finditer(r"<link name='([^']+)'>(.*?)</link>", arena, re.S):
        name, body = link_m.group(1), link_m.group(2)
        pm = re.search(r'<pose>([^<]+)</pose>', body)
        if not pm:
            continue
        p = [float(v) for v in pm.group(1).split()]
        bm = re.search(r'<box><size>([^<]+)</size></box>', body)
        cm = re.search(r'<cylinder><radius>([^<]+)</radius>', body)
        if bm:
            s = [float(v) for v in bm.group(1).split()]
            boxes.append((name, p[0], p[1], s[0], s[1]))
        elif cm:
            cyls.append((name, p[0], p[1], float(cm.group(1))))
    return boxes, cyls


def draw_arena(ax, boxes, cyls, origin_xy=(0.0, 0.0), alpha_wall=0.85, show_labels=False):
    ox, oy = origin_xy
    for name, cx, cy, sx, sy in boxes:
        color = '#4a5568' if 'wall' in name else '#6b7280'
        rect = Rectangle((cx - sx / 2.0 - ox, cy - sy / 2.0 - oy), sx, sy,
                         facecolor=color, edgecolor='#1a202c', lw=0.6, alpha=alpha_wall, zorder=2)
        ax.add_patch(rect)
    for name, cx, cy, r in cyls:
        circ = Circle((cx - ox, cy - oy), r, facecolor='#6b7280', edgecolor='#1a202c',
                      lw=0.6, alpha=alpha_wall, zorder=2)
        ax.add_patch(circ)
    for xmin, xmax, ymin, ymax, label in SLIP_ZONES:
        rect = Rectangle((xmin - ox, ymin - oy), xmax - xmin, ymax - ymin,
                         facecolor='#f59e0b', edgecolor='#b45309', lw=1.0,
                         alpha=0.28, linestyle='--', zorder=1)
        ax.add_patch(rect)
        if show_labels:
            short_lbl = label.replace('Slip Zone ', 'SZ')
            y_off = -0.55 if label == 'Slip Zone 1' else (0.75 if label == 'Slip Zone 3' else 0.70)
            x_off = 0.58 if label == 'Slip Zone 2' else 0.0
            ax.text((xmin + xmax) / 2.0 - ox + x_off, (ymin + ymax) / 2.0 - oy + y_off, short_lbl,
                    ha='center', va='center', fontsize=8.5, fontweight='bold', color='#92400e', zorder=6)


def save_fig(fig, out_prefix: str):
    fig.savefig(out_prefix + '.png', dpi=300, bbox_inches='tight')
    fig.savefig(out_prefix + '.pdf', bbox_inches='tight')
    plt.close(fig)
    print(f'Saved: {out_prefix}.png and .pdf')


def plot_fig2_world(gt_world, boxes, cyls, out_dir: str):
    t_gt, xy_gt, _ = gt_world
    fig, ax = plt.subplots(figsize=(9.8, 6.2))
    draw_arena(ax, boxes, cyls, origin_xy=(0.0, 0.0), alpha_wall=0.9, show_labels=True)

    h_path, = ax.plot(xy_gt[:, 0], xy_gt[:, 1], color='#111827', lw=2.1,
                      label='Ground-Truth Loop (53.1 m)', zorder=4)
    h_start = ax.scatter([xy_gt[0, 0]], [xy_gt[0, 1]], c='#16a34a', s=85, marker='o',
                         zorder=6, label='Start / Loop Closure')
    h_slip = Rectangle((0, 0), 1, 1, facecolor='#f59e0b', edgecolor='#b45309',
                       lw=1.0, alpha=0.28, linestyle='--', label='SZ1–SZ3: Spatial Wheel-Slip Zones')

    # Direction arrows along path
    for idx in np.linspace(len(xy_gt) // 10, int(len(xy_gt) * 0.9), 7, dtype=int):
        dx = xy_gt[min(idx + 15, len(xy_gt) - 1), 0] - xy_gt[idx, 0]
        dy = xy_gt[min(idx + 15, len(xy_gt) - 1), 1] - xy_gt[idx, 1]
        if math.hypot(dx, dy) > 0.05:
            ax.annotate('', xy=(xy_gt[idx, 0] + dx, xy_gt[idx, 1] + dy),
                        xytext=(xy_gt[idx, 0], xy_gt[idx, 1]),
                        arrowprops=dict(arrowstyle='->', color='#111827', lw=1.6), zorder=5)

    # Compact Zone A/B/C/D badges only inside the arena (zero clutter)
    badge_kw = dict(ha='center', va='center', fontsize=9.0, fontweight='bold',
                    bbox=dict(boxstyle='round,pad=0.25', fc='white', ec='#64748b', alpha=0.92), zorder=6)
    ax.text(2.10, 0.55, 'Zone A', color='#1e293b', **badge_kw)
    ax.text(12.2, -1.45, 'Zone B', color='#1d4ed8',
            ha='center', va='center', fontsize=9.0, fontweight='bold',
            bbox=dict(boxstyle='round,pad=0.25', fc='#eff6ff', ec='#3b82f6', alpha=0.95), zorder=6)
    ax.text(18.8, 4.20, 'Zone C', color='#1e293b', **badge_kw)
    ax.text(8.5, 9.15, 'Zone D', color='#1e293b', **badge_kw)

    ax.set_xlim(-2.6, 20.6)
    ax.set_ylim(-2.6, 10.6)
    ax.set_aspect('equal')
    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.set_title('ICISN Benchmark Simulation Arena (icisn_benchmark.world) & Closed-Loop Path', pad=10)
    ax.grid(True, linestyle=':', alpha=0.45)

    # Top legend outside plot for path / start / slip zones
    ax.legend(handles=[h_path, h_start, h_slip], loc='upper center',
              bbox_to_anchor=(0.5, -0.11), ncol=3, fontsize=8.5,
              frameon=True, framealpha=0.95, edgecolor='#cbd5e1')

    # Clean zone key box outside bottom of plot
    zone_key = (
        'Zone A: Lab Room (5.5 × 5.5 m, Start & Loop Closure)    |    '
        'Zone B: 16.5 m Featureless Corridor (> 8 m LiDAR range)\n'
        'Zone C: East Connector & 90° Turns    |    '
        'Zone D: Wide Open Hall (22 × 6.5 m, sparse pillars)'
    )
    fig.text(0.5, 0.015, zone_key, ha='center', va='bottom', fontsize=8.4, color='#1f2937',
             bbox=dict(boxstyle='round,pad=0.45', fc='#f8fafc', ec='#cbd5e1', lw=0.9))

    fig.tight_layout(rect=[0.0, 0.09, 1.0, 1.0])
    save_fig(fig, os.path.join(out_dir, 'fig2_benchmark_world'))


def plot_fig3_odometry(eval_root: str, seed: int, boxes, cyls, out_dir: str):
    # Reference GT from c4_full (or c0_clean)
    ref_dir = os.path.join(eval_root, f'c0_clean_seed{seed}')
    if not os.path.isdir(ref_dir):
        ref_dir = os.path.join(eval_root, f'c4_full_seed{seed}')
    gt_raw = load_tum(os.path.join(ref_dir, 'gt.tum'))
    t_gt, xy_gt_w, yaw_gt_w = gt_raw
    origin_xy = (xy_gt_w[0, 0], xy_gt_w[0, 1])
    xy_gt_l, _ = to_local_se2(xy_gt_w, yaw_gt_w)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.6, 5.6), gridspec_kw={'width_ratios': [1.25, 1.05]})

    # Left panel: 2D trajectories
    draw_arena(ax1, boxes, cyls, origin_xy=origin_xy, alpha_wall=0.35, show_labels=False)
    h_gt, = ax1.plot(xy_gt_l[:, 0], xy_gt_l[:, 1], color='black', lw=2.2, label='Ground Truth', zorder=6)

    # Identify slip time intervals from GT world coords
    t0 = t_gt[0]
    for xmin, xmax, ymin, ymax, label in SLIP_ZONES:
        in_z = (xy_gt_w[:, 0] >= xmin) & (xy_gt_w[:, 0] <= xmax) & (xy_gt_w[:, 1] >= ymin) & (xy_gt_w[:, 1] <= ymax)
        if np.any(in_z):
            ts = t_gt[in_z] - t0
            ax2.axvspan(ts[0], ts[-1], color='#f59e0b', alpha=0.22)
            ax2.text((ts[0] + ts[-1]) / 2.0, 0.97, label.replace('Slip Zone ', 'SZ'),
                     transform=ax2.get_xaxis_transform(), ha='center', va='top',
                     fontsize=8.0, fontweight='bold', color='#92400e')

    # Featureless mid-corridor band
    in_corr = (xy_gt_w[:, 0] >= 9.0) & (xy_gt_w[:, 0] <= 16.5) & (xy_gt_w[:, 1] <= 0.2)
    if np.any(in_corr):
        tc = t_gt[in_corr] - t0
        ax2.axvspan(tc[0], tc[-1], color='#3b82f6', alpha=0.14)
        ax2.text((tc[0] + tc[-1]) / 2.0, 0.97, 'Corridor',
                 transform=ax2.get_xaxis_transform(), ha='center', va='top',
                 fontsize=8.0, fontweight='bold', color='#1d4ed8')

    legend_handles = [h_gt]
    legend_labels = ['Ground Truth']
    max_err_val = 0.0

    for mode, st in MODE_STYLES.items():
        mdir = os.path.join(eval_root, f'{mode}_seed{seed}')
        est = load_tum(os.path.join(mdir, 'odom.tum'))
        if est is None:
            continue
        t_e, xy_e_r, yaw_e_r = est
        t_start = max(t_gt[0], t_e[0])
        t_end = min(t_gt[-1], t_e[-1])
        m = (t_e >= t_start) & (t_e <= t_end)
        t_e = t_e[m]
        xy_e, _ = to_local_se2(xy_e_r[m], yaw_e_r[m])
        _, xy_g_i, yaw_g_i = interp_trajectory(t_gt, xy_gt_w, yaw_gt_w, t_e)
        xy_g_loc, _ = to_local_se2(xy_g_i, yaw_g_i)
        err = np.linalg.norm(xy_e - xy_g_loc, axis=1)
        rmse = float(np.sqrt(np.mean(err ** 2)))
        max_err_val = max(max_err_val, float(np.max(err)))

        lbl = f"{st['label']} (RMSE={rmse:.2f} m)"
        h_line, = ax1.plot(xy_e[:, 0], xy_e[:, 1], color=st['color'], ls=st['ls'], lw=st['lw'], zorder=5)
        ax2.plot(t_e - t0, err, color=st['color'], ls=st['ls'], lw=st['lw'])
        legend_handles.append(h_line)
        legend_labels.append(lbl)

    ax1.set_aspect('equal')
    ax1.set_xlabel('X relative to start (m)')
    ax1.set_ylabel('Y relative to start (m)')
    ax1.set_title('(a) 2D Odometry Trajectories vs. Ground Truth', pad=8)
    ax1.grid(True, linestyle=':', alpha=0.45)

    ax2.set_ylim(-1.0, max_err_val * 1.14)
    ax2.set_xlabel('Elapsed Time (s)')
    ax2.set_ylabel('Position Error ||p_est - p_GT|| (m)')
    ax2.set_title('(b) Odometry Position Error Over Time', pad=8)
    ax2.grid(True, linestyle=':', alpha=0.45)

    # Single shared legend placed cleanly above both subplots (zero overlap with data or zone labels)
    fig.legend(legend_handles, legend_labels, loc='upper center',
               bbox_to_anchor=(0.5, 1.03), ncol=3, fontsize=8.5,
               frameon=True, framealpha=0.95, edgecolor='#cbd5e1')

    fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.89])
    save_fig(fig, os.path.join(out_dir, 'fig3_odometry_comparison'))


def plot_fig4_maps(eval_root: str, seed: int, out_dir: str, out_name: str = 'fig4_cartographer_maps'):
    c5_exists = os.path.isdir(os.path.join(eval_root, f'c5_adaptive_seed{seed}'))
    panels = [
        ('c1_wheel',       'C1: Wheel (noisy)'),
        ('c2_wheel_imu',   'C2: Wheel + IMU'),
        ('c4_full',        'C4: 3-Source Static EKF') if c5_exists else ('c_laser_only', 'Laser-only (PL-ICP)'),
        ('c5_adaptive',    'C5: Degeneracy-Aware Adaptive EKF (Proposed)') if c5_exists else ('c4_full', 'C4: Wheel + IMU + PL-ICP'),
    ]

    # Pre-load maps and compute shared global bounds so all 4 panels use the exact same physical scale
    panel_data = []
    xmins, xmaxs, ymins, ymaxs = [], [], [], []
    for mode, title in panels:
        mdir = os.path.join(eval_root, f'{mode}_seed{seed}')
        map_path = os.path.join(mdir, 'carto_map.npy')
        meta_path = os.path.join(mdir, 'carto_map_meta.json')
        metrics_path = os.path.join(mdir, 'metrics.json')
        slam_ate = ''
        if os.path.isfile(metrics_path):
            with open(metrics_path) as f:
                md = json.load(f)
            if 'slam' in md:
                slam_ate = f"\nSLAM ATE RMSE={md['slam']['ate_rmse_m']:.3f} m, Max={md['slam']['ate_max_m']:.3f} m"
        entry = {'title': title + slam_ate, 'img': None, 'extent': None, 'slam_tum': None}
        if os.path.isfile(map_path) and os.path.isfile(meta_path):
            grid = np.load(map_path)
            with open(meta_path) as f:
                meta = json.load(f)
            # Render occupancy grid: unknown=-1 -> gray(0.82), free=0 -> white(1.0), occ=100 -> black(0.0)
            img = np.full(grid.shape, 0.82, dtype=np.float32)
            img[grid == 0] = 1.0
            occ = grid > 0
            img[occ] = np.clip(1.0 - grid[occ] / 100.0, 0.0, 1.0)
            res = meta['resolution']
            ox, oy = meta['origin_x'], meta['origin_y']
            x0, x1 = ox, ox + meta['width'] * res
            y0, y1 = oy, oy + meta['height'] * res
            entry['img'] = img
            entry['extent'] = [x0, x1, y0, y1]
            entry['slam_tum'] = load_tum(os.path.join(mdir, 'slam.tum'))
            ys, xs = np.where(grid >= 0)
            if xs.size > 0 and ys.size > 0:
                xmins.append(ox + float(xs.min()) * res)
                xmaxs.append(ox + float(xs.max() + 1) * res)
                ymins.append(oy + float(ys.min()) * res)
                ymaxs.append(oy + float(ys.max() + 1) * res)
            else:
                xmins.append(x0)
                xmaxs.append(x1)
                ymins.append(y0)
                ymaxs.append(y1)
        panel_data.append(entry)

    has_bounds = len(xmins) > 0
    if has_bounds:
        pad = 0.8
        gx0 = math.floor((min(xmins) - pad) * 2.0) / 2.0
        gx1 = math.ceil((max(xmaxs) + pad) * 2.0) / 2.0
        gy0 = math.floor((min(ymins) - pad) * 2.0) / 2.0
        gy1 = math.ceil((max(ymaxs) + pad) * 2.0) / 2.0
        aspect = (gx1 - gx0) / max(gy1 - gy0, 1e-6)
        fig_w = 11.6
        fig_h = max(6.8, min(10.0, fig_w / aspect + 1.0))
    else:
        fig_w, fig_h = 11.5, 7.6

    fig, axes = plt.subplots(2, 2, figsize=(fig_w, fig_h), sharex=has_bounds, sharey=has_bounds)
    for ax, entry in zip(axes.flat, panel_data):
        ax.set_facecolor((0.82, 0.82, 0.82))
        if entry['img'] is not None:
            ax.imshow(entry['img'], cmap='gray', origin='lower', extent=entry['extent'],
                      vmin=0.0, vmax=1.0, zorder=1)
            if entry['slam_tum'] is not None:
                ax.plot(entry['slam_tum'][1][:, 0], entry['slam_tum'][1][:, 1],
                        color='#2563eb', lw=1.3, alpha=0.9, zorder=3)
        else:
            ax.text(0.5, 0.5, 'Map not recorded', ha='center', va='center', transform=ax.transAxes)
        if has_bounds:
            ax.set_xlim(gx0, gx1)
            ax.set_ylim(gy0, gy1)
            ax.xaxis.set_major_locator(MultipleLocator(5))
            ax.yaxis.set_major_locator(MultipleLocator(5))
            ax.grid(True, linestyle=':', color='#475569', alpha=0.25, zorder=2)
        ax.set_title(entry['title'], fontsize=9.5)
        ax.set_xlabel('X (m)', fontsize=8.5)
        ax.set_ylabel('Y (m)', fontsize=8.5)
        ax.tick_params(labelbottom=True, labelleft=True, labelsize=8.5)
        ax.set_aspect('equal', adjustable='box')
    fig.tight_layout()
    save_fig(fig, os.path.join(out_dir, out_name))


def main():
    parser = argparse.ArgumentParser(description='Generate ICISN benchmark figures')
    parser.add_argument('eval_root', help='Root directory containing <mode>_seed<N> folders')
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--world-sdf', default='/home/huy/Code/04_Personal/hbot_ws/src/hbot_simulation/worlds/icisn_benchmark.world')
    parser.add_argument('--out-dir', default=None)
    args = parser.parse_args()

    out_dir = args.out_dir or os.path.join(args.eval_root, 'figures')
    os.makedirs(out_dir, exist_ok=True)
    boxes, cyls = parse_world_geometry(args.world_sdf)

    ref_dir = os.path.join(args.eval_root, f'c0_clean_seed{args.seed}')
    if not os.path.isdir(ref_dir):
        ref_dir = os.path.join(args.eval_root, f'c4_full_seed{args.seed}')
    gt_world = load_tum(os.path.join(ref_dir, 'gt.tum'))
    if gt_world is not None:
        plot_fig2_world(gt_world, boxes, cyls, out_dir)
    plot_fig3_odometry(args.eval_root, args.seed, boxes, cyls, out_dir)
    plot_fig4_maps(args.eval_root, args.seed, out_dir)


if __name__ == '__main__':
    main()
