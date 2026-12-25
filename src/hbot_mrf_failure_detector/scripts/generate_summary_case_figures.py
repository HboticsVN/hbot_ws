#!/usr/bin/env python3
"""Generate crisp Vietnamese-annotated real-data case figures for the concise MRF-FCLV summary:
- Mục 1 (Báo sai / FP): heavy-clutter single-panel frames (no false alarm) + AMCL sharp-turn lag trace
- Mục 2 (Báo đúng / TP): 3 real-data spatial figures (0.50 m shift, 15 deg rotation, clutter + shift)
- Mục 3 (Lệch không báo / FN): 3 figures (0.15 m shift, 0.20 m parallel slip, 5 deg rotation)
- Mục 4 (Độ trễ phát hiện): 3 zoomed timeline figures (P3-A kidnap, P3-B slip, P3-C SLAM bad init)
"""

import argparse
import csv
import json
import math
import os
from typing import Dict, List, Optional, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.patches as patches
import matplotlib.pyplot as plt
import numpy as np
from scipy.ndimage import distance_transform_edt

import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import LaserScan


LASER_X = 0.0425
LASER_Y = 0.0
LASER_YAW = 0.0

# mrf_tuned_safe defaults (matches src/hbot_mrf_failure_detector/config/mrf_detector_params.yaml)
SIGMA = 0.060
LAMBDA = 7.5
EMAX = 0.60
RESO = 0.05
VOXEL = 0.10
UNK_TH = 0.70
MIS_TH = 0.10
MAX_PTS = 200
TM = np.array([
    [0.8, 0.0, 0.2],
    [0.0, 0.8, 0.2],
    [0.2, 0.2, 0.2],
], dtype=np.float64)


def yaw_from_q(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def stamp_to_sec(stamp) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def load_distance_field(yaml_path: str):
    cfg = {}
    with open(yaml_path, "r", encoding="utf-8") as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            k, v = line.split(":", 1)
            cfg[k.strip()] = v.strip()
    img_path = cfg["image"]
    if not os.path.isabs(img_path):
        img_path = os.path.join(os.path.dirname(yaml_path), img_path)
    res = float(cfg["resolution"])
    ox, oy, _ = [float(x) for x in cfg["origin"].strip("[]").split(",")]
    with open(img_path, "rb") as f:
        assert f.readline().strip() == b"P5"
        dims = f.readline().strip()
        while dims.startswith(b"#"):
            dims = f.readline().strip()
        w, h = [int(x) for x in dims.split()]
        _maxval = int(f.readline().strip())
        pgm = np.frombuffer(f.read(), dtype=np.uint8).reshape((h, w))
    # Flip vertically so row gy=0 corresponds to oy (bottom of map)
    occ = ((255.0 - np.flipud(pgm).astype(np.float64)) / 255.0) >= float(cfg.get("occupied_thresh", 0.65))
    dist_field = distance_transform_edt(~occ) * res
    extent = [ox, ox + w * res, oy, oy + h * res]
    return pgm, extent, dist_field, res, ox, oy, w, h


def query_residuals(pts: np.ndarray, df: np.ndarray, res: float, ox: float, oy: float, w: int, h: int, emax: float = EMAX) -> np.ndarray:
    gx = np.floor((pts[:, 0] - ox) / res).astype(int)
    gy = np.floor((pts[:, 1] - oy) / res).astype(int)
    in_b = (gx >= 0) & (gx < w) & (gy >= 0) & (gy < h)
    out = np.full(len(pts), emax, dtype=np.float64)
    out[in_b] = np.clip(df[gy[in_b], gx[in_b]], 0.0, emax)
    return out


def scan_to_base(msg: LaserScan) -> np.ndarray:
    ranges = np.asarray(msg.ranges, dtype=np.float64)
    idx = np.arange(len(ranges))
    valid = np.isfinite(ranges) & (ranges > msg.range_min) & (ranges < msg.range_max)
    r = ranges[valid]
    ang = msg.angle_min + idx[valid] * msg.angle_increment
    lx = r * np.cos(ang)
    ly = r * np.sin(ang)
    c, s = math.cos(LASER_YAW), math.sin(LASER_YAW)
    bx = LASER_X + c * lx - s * ly
    by = LASER_Y + s * lx + c * ly
    return np.column_stack([bx, by])


def transform_pts(pts: np.ndarray, pose: Tuple[float, float, float]) -> np.ndarray:
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    gx = x + c * pts[:, 0] - s * pts[:, 1]
    gy = y + s * pts[:, 0] + c * pts[:, 1]
    return np.column_stack([gx, gy])


def voxel_downsample(pts: np.ndarray, voxel_size: float = VOXEL) -> np.ndarray:
    keys = {}
    for p in pts:
        k = (int(math.floor(p[0] / voxel_size)), int(math.floor(p[1] / voxel_size)))
        if k not in keys:
            keys[k] = [p[0], p[1], 1]
        else:
            keys[k][0] += p[0]
            keys[k][1] += p[1]
            keys[k][2] += 1
    out = []
    for k in sorted(keys.keys()):
        sx, sy, cnt = keys[k]
        out.append([sx / cnt, sy / cnt])
    return np.asarray(out, dtype=np.float64)


def run_mrf_tuned_safe(residuals: np.ndarray, seed: int = 42, tm: Optional[np.ndarray] = None):
    if tm is None:
        tm = TM
    rng = np.random.default_rng(seed)
    valid_idx = np.where(np.isfinite(residuals) & (residuals >= 0.0) & (residuals <= EMAX))[0]
    if len(valid_idx) > MAX_PTS:
        chosen = rng.choice(valid_idx, size=MAX_PTS, replace=False)
    else:
        chosen = valid_idx
    e = residuals[chosen]
    k = len(e)

    nd_var = SIGMA * SIGMA
    nd_norm = 1.0 / math.sqrt(2.0 * math.pi * nd_var)
    ed_norm = LAMBDA / (1.0 - math.exp(-LAMBDA * EMAX))
    p0 = (0.95 * (2.0 * nd_norm * np.exp(-0.5 * (e ** 2) / nd_var)) + 0.05 / EMAX) * RESO
    p1 = (0.95 * (ed_norm * np.exp(-LAMBDA * e)) + 0.05 / EMAX) * RESO
    p2 = np.full(k, RESO / EMAX, dtype=np.float64)
    lik = np.column_stack([p0, p1, p2])
    lik /= lik.sum(axis=1, keepdims=True)

    b = lik.copy()
    for i in range(k):
        for j in range(k):
            if i == j:
                continue
            b[i] *= tm @ lik[j]
            s = b[i].sum()
            b[i] = (b[i] / s) if s > 0 else np.array([1.0 / 3.0] * 3)

    idx1 = int(rng.integers(0, k))
    msg = lik[idx1].copy()
    var = 0.0
    for it in range(1000):
        idx2 = int(rng.integers(0, k - 1))
        if idx2 >= idx1:
            idx2 += 1
        msg = lik[idx2] * (tm @ msg)
        prev = b[idx2].copy()
        b[idx2] *= msg
        s = b[idx2].sum()
        b[idx2] = (b[idx2] / s) if s > 0 else np.array([1.0 / 3.0] * 3)
        var += float(np.linalg.norm(b[idx2] - prev))
        if it >= 50 and it % 50 == 0:
            if var < 1e-5:
                break
            var = 0.0
        msg = b[idx2].copy()
        idx1 = idx2

    u = rng.random((1000, k))
    p_a = b[:, 0][None, :]
    p_v = (b[:, 0] + b[:, 1])[None, :]
    is_v = u <= p_v
    is_m = is_v & (u > p_a)
    n_v = is_v.sum(axis=1)
    n_m = is_m.sum(axis=1)
    unk_r = (k - n_v) / k
    mis_r = np.where(n_v > 0, n_m / np.maximum(n_v, 1), 0.0)
    p_fail = float(np.mean(((n_v > 0) & (mis_r >= MIS_TH)) | (unk_r >= UNK_TH)))

    cls = np.argmax(b, axis=1)
    pred_unk = float(np.mean(b[:, 2]))
    pred_mis = float(b[:, 1].sum() / max(1e-9, k - b[:, 2].sum()))
    return chosen, cls, p_fail, (p_fail > 0.5), pred_unk, pred_mis


def load_bag_synced(bag_path: str, target_indices: Optional[set] = None):
    reader = rosbag2_py.SequentialReader()
    storage_opts = rosbag2_py.StorageOptions(uri=bag_path, storage_id="mcap")
    conv_opts = rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr")
    reader.open(storage_opts, conv_opts)

    gt_list = []
    scans = []
    while reader.has_next():
        topic, data, _ts = reader.read_next()
        if topic == "/ground_truth/odom":
            m = deserialize_message(data, Odometry)
            p = m.pose.pose.position
            gt_list.append((stamp_to_sec(m.header.stamp), p.x, p.y, yaw_from_q(m.pose.pose.orientation)))
        elif topic == "/scan":
            m = deserialize_message(data, LaserScan)
            scans.append((stamp_to_sec(m.header.stamp), m))

    gt_list.sort(key=lambda x: x[0])
    scans.sort(key=lambda x: x[0])
    gt_t = np.array([g[0] for g in gt_list])
    gt_x = np.array([g[1] for g in gt_list])
    gt_y = np.array([g[2] for g in gt_list])
    gt_yaw = np.unwrap([g[3] for g in gt_list])

    out = {}
    for i, (ts, msg) in enumerate(scans):
        if target_indices is not None and i not in target_indices:
            continue
        if ts < gt_t[0] or ts > gt_t[-1]:
            continue
        px = float(np.interp(ts, gt_t, gt_x))
        py = float(np.interp(ts, gt_t, gt_y))
        pyaw = wrap(float(np.interp(ts, gt_t, gt_yaw)))
        out[i] = (ts, (px, py, pyaw), msg)
    return out


def draw_obstacles(ax, obstacles: List[dict]):
    n_mod = 11
    for i, obs in enumerate(obstacles):
        col = "#fb923c" if i < n_mod else "#38bdf8"
        if obs["type"] == "box":
            w, h = obs["sx"], obs["sy"]
            rect = patches.Rectangle(
                (obs["x"] - 0.5 * w, obs["y"] - 0.5 * h), w, h,
                linewidth=0.8, edgecolor="#334155", facecolor=col, alpha=0.45, zorder=2
            )
            ax.add_patch(rect)
        else:
            circ = patches.Circle(
                (obs["x"], obs["y"]), obs["r"],
                linewidth=0.8, edgecolor="#334155", facecolor=col, alpha=0.45, zorder=2
            )
            ax.add_patch(circ)


def plot_scan_overlay(
    out_path: str,
    pgm: np.ndarray,
    extent: list,
    gt_pose: Tuple[float, float, float],
    eval_pose: Tuple[float, float, float],
    map_pts: np.ndarray,
    cls: np.ndarray,
    title: str,
    subtitle: str,
    obstacles: Optional[List[dict]] = None,
    show_shift: bool = False,
):
    fig, ax = plt.subplots(figsize=(8.6, 6.2))
    ax.imshow(pgm, cmap="gray", extent=extent, origin="upper", vmin=0, vmax=255, zorder=1)
    if obstacles:
        draw_obstacles(ax, obstacles)
        ax.plot([], [], marker="s", linestyle="none", markersize=8, markerfacecolor="#fb923c",
                markeredgecolor="#334155", alpha=0.7, label="Vật cản lạ (không có trên map)")

    cls_meta = [
        (0, "Khớp (aligned)", "#16a34a"),
        (1, "Lệch (misaligned)", "#dc2626"),
        (2, "Vật lạ (unknown)", "#eab308"),
    ]
    for cid, lbl, col in cls_meta:
        sub = map_pts[cls == cid]
        if len(sub) > 0:
            ax.scatter(sub[:, 0], sub[:, 1], s=18, c=col, edgecolor="none", alpha=0.92,
                       zorder=4, label=f"{lbl}: {len(sub)} điểm")

    gx, gy, gyaw = gt_pose
    ex, ey, eyaw = eval_pose
    if show_shift:
        ax.scatter([gx], [gy], s=120, color="#16a34a", edgecolor="black", zorder=6, label="Vị trí thật (GT)")
        ax.scatter([ex], [ey], s=130, marker="X", color="#dc2626", edgecolor="black", zorder=7, label="Vị trí ước tính (bị lệch)")
        ax.arrow(gx, gy, 0.55 * math.cos(gyaw), 0.55 * math.sin(gyaw),
                 head_width=0.14, color="#16a34a", length_includes_head=True, zorder=6)
        ax.arrow(ex, ey, 0.55 * math.cos(eyaw), 0.55 * math.sin(eyaw),
                 head_width=0.14, color="#dc2626", length_includes_head=True, zorder=7)
    else:
        ax.scatter([gx], [gy], s=180, marker="*", color="#06b6d4", edgecolor="black", zorder=6, label="Vị trí robot (đúng 100%)")

    ax.set_aspect("equal")
    ax.set_xlim(extent[0], extent[1])
    ax.set_ylim(extent[2], extent[3])
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.set_title(f"{title}\n{subtitle}", fontsize=11, pad=8)
    ax.legend(loc="lower left", fontsize=8.4, framealpha=0.94)
    fig.tight_layout()
    fig.savefig(out_path, dpi=220)
    plt.close(fig)
    print(f"Saved {out_path}")


def load_p3_csv(path: str) -> Dict[str, np.ndarray]:
    with open(path, "r", encoding="utf-8") as f:
        rdr = csv.DictReader(f)
        rows = list(rdr)
    return {
        k: np.array([float(r[k]) if r[k] not in ("", "nan") else np.nan for r in rows], dtype=float)
        for k in rdr.fieldnames
    }


def load_events(path: str) -> Dict[str, dict]:
    with open(path, "r", encoding="utf-8") as f:
        return {e["event"]: e for e in json.load(f)}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--out-dir",
        default="/home/huy/Documents/Obsidian Vault/60-Personal-AI/03-AI-Outputs/PhD-Research/MRF-FCLV-Localization-Failure-Detection/figures/summary",
    )
    args = parser.parse_args()
    os.makedirs(args.out_dir, exist_ok=True)

    plt.rcParams.update({
        "font.size": 9.8,
        "axes.grid": True,
        "grid.alpha": 0.25,
        "axes.spines.top": False,
        "axes.spines.right": False,
    })

    pgm, extent, df, res, ox, oy, w, h = load_distance_field("src/hbot_mrf_failure_detector/maps/hbot_house_gt_map.yaml")
    obs_all = json.load(open("src/hbot_mrf_failure_detector/worlds/clutter_obstacles.json"))
    obs_heavy = obs_all["heavy"]
    obs_mod = obs_all["moderate"]

    # === Mục 1: Heavy clutter frames (single panel, no false alarm) ===
    heavy_data = load_bag_synced("bags/mrf_house_clutter_heavy", {81, 342})
    for idx_case, (sidx, true_unk_pct) in enumerate([(81, 57.9), (342, 54.0)], 1):
        _ts, pose, msg = heavy_data[sidx]
        mp = voxel_downsample(transform_pts(scan_to_base(msg), pose))
        rv = query_residuals(mp, df, res, ox, oy, w, h)
        ch, cls_c, pf_c, _, _unk_c, _ = run_mrf_tuned_safe(rv, tm=TM)
        wall_y = int(((rv[ch] < 0.06) & (cls_c == 2)).sum())
        out_fp = os.path.join(args.out_dir, f"m1_fp{idx_case}_heavy_clutter_case{idx_case}.png")
        plot_scan_overlay(
            out_fp,
            pgm, extent, pose, pose, mp[ch], cls_c,
            title=f"Phòng vật cản nặng ({true_unk_pct:.1f}% vật lạ, pose đúng) — KHÔNG báo sai (scan #{sidx})",
            subtitle=f"MRF-FCLV giữ p_fail = {pf_c:.2f} (điểm tường bám sát map, {wall_y} điểm tường bị báo lệch)",
            obstacles=obs_heavy,
            show_shift=False,
        )
        print(f"FP_CHECK scan={sidx}: aligned={(cls_c==0).sum()} mis={(cls_c==1).sum()} unk={(cls_c==2).sum()} wall_y={wall_y} p_fail={pf_c:.4f}")

    # === Mục 1 (#3): AMCL sharp-turn yaw lag in P3-A ===
    p3a = load_p3_csv("eval/mrf_fclv_phase3/p3a_static_kidnap.csv")
    ea = load_events("eval/mrf_fclv_phase3/p3a_events.json")
    ta = p3a["sim_time_s"]
    m_turn = (ta >= 19.0) & (ta <= 26.5)
    tt = ta[m_turn]

    fig, axes = plt.subplots(2, 1, figsize=(9.0, 5.8), sharex=True)
    ax1 = axes[0]
    ax1_r = ax1.twinx()
    l1, = ax1.plot(tt, p3a["pos_err_m"][m_turn], color="#1f77b4", lw=2.0, label="Sai số vị trí [m] (rất nhỏ: ~3–4 cm)")
    l2, = ax1_r.plot(tt, p3a["yaw_err_deg"][m_turn], color="#dc2626", lw=2.0, label="Sai số góc quay AMCL [độ]")
    ax1_r.axhline(5.0, color="#dc2626", ls=":", lw=1.0, alpha=0.7)
    ax1.set_ylabel("Sai số vị trí [m]", color="#1f77b4")
    ax1_r.set_ylabel("Sai số góc [độ]", color="#dc2626")
    ax1.set_ylim(0, 0.14)
    ax1_r.set_ylim(0, 10.5)
    ax1.legend([l1, l2], [l1.get_label(), l2.get_label()], loc="upper left", fontsize=8.4, framealpha=0.92)
    ax1.set_title("Báo sai #3 (P3-A) — Khi robot quay gắt tại chỗ, AMCL bị trễ góc thật 5°–8.4°")
    ax1_r.spines["top"].set_visible(False)

    ax2 = axes[1]
    ax2.plot(tt, p3a["reliability"][m_turn], color="#1f77b4", lw=2.1, label="Độ tin cậy r_t")
    ax2.step(tt, p3a["temporal_is_failed"][m_turn] * 0.96, where="post", color="#16a34a", ls="--", lw=1.5, label="Cảnh báo (temporal)")
    ax2.axhline(0.30, color="#666666", ls=":", lw=1.0)
    ax2.text(19.1, 0.33, "Ngưỡng báo = 0.30", fontsize=7.8, color="#555555")
    ax2.set_xlabel("Thời gian mô phỏng [s]")
    ax2.set_ylabel("r_t / Trạng thái")
    ax2.set_ylim(-0.04, 1.06)
    ax2.legend(loc="center left", fontsize=8.4, framealpha=0.92)

    fig.tight_layout()
    out_fp3 = os.path.join(args.out_dir, "m1_fp3_amcl_turn_lag.png")
    fig.savefig(out_fp3, dpi=220)
    plt.close(fig)
    print(f"Saved {out_fp3}")

    # === Mục 2: 3 distinct False Negative frames on static bag ===
    fn_by_lbl = {"t_0.15m": [], "par_0.20m": [], "r_5deg": []}
    with open("eval/mrf_fclv_phase2/exp2ab_clutter_results.csv") as f:
        for r in csv.DictReader(f):
            if r["world"] == "static" and r["config"] == "mrf_tuned_safe" and r["is_failed"] == "0":
                lbl = r["perturbation_label"]
                if lbl in fn_by_lbl:
                    fn_by_lbl[lbl].append(int(r["scan_idx"]))
    static_need = set(fn_by_lbl["t_0.15m"][:25] + fn_by_lbl["par_0.20m"][:25] + fn_by_lbl["r_5deg"][:25] + [51, 80, 120, 150, 200, 250, 300])
    static_data = load_bag_synced("bags/mrf_house_static", static_need)

    # === Mục 2 (True Positives): 3 crisp real-data "lệch → báo lệch" figures ===
    # TP1: 0.50 m translation shift on static bag
    tp1 = None
    tp_candidates = sorted(static_data.keys())
    for sidx in tp_candidates:
        _ts, pose, msg = static_data[sidx]
        bp = scan_to_base(msg)
        for deg in (90, -90, 0, 180, 45, -45, 135):
            ang = math.radians(deg)
            ep = (pose[0] + 0.50 * math.cos(ang), pose[1] + 0.50 * math.sin(ang), pose[2])
            mp = voxel_downsample(transform_pts(bp, ep))
            rv = query_residuals(mp, df, res, ox, oy, w, h)
            chosen, cls, p_fail, is_failed, _u, _m = run_mrf_tuned_safe(rv, tm=TM)
            n_red = int((cls == 1).sum())
            if is_failed and p_fail >= 0.99 and n_red >= 100:
                tp1 = (sidx, pose, ep, mp[chosen], cls, p_fail, float(rv.mean()), n_red, len(cls))
                break
        if tp1:
            break
    assert tp1 is not None, "Could not find clean TP1 (0.50 m shift) scan"
    plot_scan_overlay(
        os.path.join(args.out_dir, "tp1_shift_050m.png"),
        pgm, extent, tp1[1], tp1[2], tp1[3], tp1[4],
        title=f"Báo đúng #1 — Lệch tịnh tiến 0.50 m → BÁO LỆCH (scan #{tp1[0]})",
        subtitle=f"Sai số TB {tp1[6]*100:.1f} cm → MRF gắn {tp1[7]}/{tp1[8]} điểm màu đỏ misaligned (p_fail = {tp1[5]:.2f})",
        show_shift=True,
    )
    print(f"TP1 scan={tp1[0]}: aligned={(tp1[4]==0).sum()} mis={(tp1[4]==1).sum()} unk={(tp1[4]==2).sum()} p_fail={tp1[5]:.4f} mean_res_cm={tp1[6]*100:.1f}")

    # TP2: +15 deg yaw perturbation on static bag
    tp2 = None
    for sidx in tp_candidates:
        _ts, pose, msg = static_data[sidx]
        bp = scan_to_base(msg)
        for sign in (1.0, -1.0):
            ep = (pose[0], pose[1], wrap(pose[2] + sign * math.radians(15.0)))
            mp = voxel_downsample(transform_pts(bp, ep))
            rv = query_residuals(mp, df, res, ox, oy, w, h)
            chosen, cls, p_fail, is_failed, _u, _m = run_mrf_tuned_safe(rv, tm=TM)
            n_red = int((cls == 1).sum())
            if is_failed and p_fail >= 0.99 and n_red >= 100:
                tp2 = (sidx, pose, ep, mp[chosen], cls, p_fail, float(rv.mean()), n_red, len(cls))
                break
        if tp2:
            break
    assert tp2 is not None, "Could not find clean TP2 (15 deg rotation) scan"
    plot_scan_overlay(
        os.path.join(args.out_dir, "tp2_rot_15deg.png"),
        pgm, extent, tp2[1], tp2[2], tp2[3], tp2[4],
        title=f"Báo đúng #2 — Lệch góc quay 15° → BÁO LỆCH (scan #{tp2[0]})",
        subtitle=f"Các tia quét xoay lệch khỏi tường thật (sai số TB {tp2[6]*100:.1f} cm, p_fail = {tp2[5]:.2f})",
        show_shift=True,
    )
    print(f"TP2 scan={tp2[0]}: aligned={(tp2[4]==0).sum()} mis={(tp2[4]==1).sum()} unk={(tp2[4]==2).sum()} p_fail={tp2[5]:.4f} mean_res_cm={tp2[6]*100:.1f}")

    # TP3: (+0.45 m, -0.25 m, +20 deg) shift in moderate clutter bag
    mod_data = load_bag_synced("bags/mrf_house_clutter_moderate", {60, 100, 120, 150, 200, 250})
    tp3 = None
    for sidx in sorted(mod_data.keys()):
        _ts, pose, msg = mod_data[sidx]
        bp = scan_to_base(msg)
        ep = (pose[0] + 0.45, pose[1] - 0.25, wrap(pose[2] + math.radians(20.0)))
        mp = voxel_downsample(transform_pts(bp, ep))
        rv = query_residuals(mp, df, res, ox, oy, w, h)
        chosen, cls, p_fail, is_failed, _u, _m = run_mrf_tuned_safe(rv, tm=TM)
        n_red = int((cls == 1).sum())
        if is_failed and p_fail >= 0.99 and n_red >= 100:
            tp3 = (sidx, pose, ep, mp[chosen], cls, p_fail, float(rv.mean()), n_red, len(cls))
            break
    if tp3 is None:
        for sidx in sorted(mod_data.keys()):
            _ts, pose, msg = mod_data[sidx]
            bp = scan_to_base(msg)
            ep = (pose[0] + 0.45, pose[1] - 0.25, wrap(pose[2] + math.radians(20.0)))
            mp = voxel_downsample(transform_pts(bp, ep))
            rv = query_residuals(mp, df, res, ox, oy, w, h)
            chosen, cls, p_fail, is_failed, _u, _m = run_mrf_tuned_safe(rv, tm=TM)
            if is_failed and p_fail >= 0.99:
                tp3 = (sidx, pose, ep, mp[chosen], cls, p_fail, float(rv.mean()), int((cls == 1).sum()), len(cls))
                break
    assert tp3 is not None, "Could not find clean TP3 (clutter + shift) scan"
    plot_scan_overlay(
        os.path.join(args.out_dir, "tp3_clutter_shift.png"),
        pgm, extent, tp3[1], tp3[2], tp3[3], tp3[4],
        title=f"Báo đúng #3 — Lệch 0.51 m + 20° trong phòng có vật cản lạ → BÁO LỆCH (scan #{tp3[0]})",
        subtitle=f"Dù có vật cản lạ 18.2%, robot lệch thật vẫn bị bắt ngay (sai số TB {tp3[6]*100:.1f} cm, p_fail = {tp3[5]:.2f})",
        obstacles=obs_mod,
        show_shift=True,
    )
    print(f"TP3 scan={tp3[0]}: aligned={(tp3[4]==0).sum()} mis={(tp3[4]==1).sum()} unk={(tp3[4]==2).sum()} p_fail={tp3[5]:.4f} mean_res_cm={tp3[6]*100:.1f}")

    # FN1: 0.15 m translation shift
    fn1 = None
    for sidx in fn_by_lbl["t_0.15m"]:
        if sidx not in static_data:
            continue
        _ts, pose, msg = static_data[sidx]
        bp = scan_to_base(msg)
        for deg in (0, 45, 90, 135, 180, -45, -90):
            ang = math.radians(deg)
            ep = (pose[0] + 0.15 * math.cos(ang), pose[1] + 0.15 * math.sin(ang), pose[2])
            mp = voxel_downsample(transform_pts(bp, ep))
            rv = query_residuals(mp, df, res, ox, oy, w, h)
            chosen, cls, p_fail, is_failed, _u, _m = run_mrf_tuned_safe(rv)
            if not is_failed and p_fail < 0.05:
                fn1 = (sidx, pose, ep, mp[chosen], cls, p_fail, float(rv.mean()))
                break
        if fn1:
            break
    assert fn1 is not None
    plot_scan_overlay(
        os.path.join(args.out_dir, "m2_fn1_shift_015m.png"),
        pgm, extent, fn1[1], fn1[2], fn1[3], fn1[4],
        title=f"Bỏ sót #1 — Lệch tịnh tiến 0.15 m nhưng không báo (scan #{fn1[0]})",
        subtitle=f"Sai số TB chỉ {fn1[6]*100:.1f} cm → MRF gắn gần hết là aligned (p_fail = {fn1[5]:.2f})",
        show_shift=True,
    )

    # FN2: 0.20 m shift parallel to robot heading (partial overlap)
    fn2 = None
    for sidx in fn_by_lbl["par_0.20m"]:
        if sidx not in static_data:
            continue
        _ts, pose, msg = static_data[sidx]
        bp = scan_to_base(msg)
        for sign in (1.0, -1.0):
            ep = (pose[0] + sign * 0.20 * math.cos(pose[2]), pose[1] + sign * 0.20 * math.sin(pose[2]), pose[2])
            mp = voxel_downsample(transform_pts(bp, ep))
            rv = query_residuals(mp, df, res, ox, oy, w, h)
            chosen, cls, p_fail, is_failed, _u, _m = run_mrf_tuned_safe(rv)
            if not is_failed and p_fail < 0.05:
                fn2 = (sidx, pose, ep, mp[chosen], cls, p_fail, float(rv.mean()))
                break
        if fn2:
            break
    assert fn2 is not None
    plot_scan_overlay(
        os.path.join(args.out_dir, "m2_fn2_corridor_parallel_020m.png"),
        pgm, extent, fn2[1], fn2[2], fn2[3], fn2[4],
        title=f"Bỏ sót #2 — Trượt dọc 0.20 m song song hướng đi (scan #{fn2[0]})",
        subtitle=f"Các bức tường song song vẫn đè khít bản đồ (mean residual = {fn2[6]*100:.1f} cm, p_fail = {fn2[5]:.2f})",
        show_shift=True,
    )

    # FN3: 5 deg rotation error
    fn3 = None
    for sidx in fn_by_lbl["r_5deg"]:
        if sidx not in static_data:
            continue
        _ts, pose, msg = static_data[sidx]
        bp = scan_to_base(msg)
        for sign in (1.0, -1.0):
            ep = (pose[0], pose[1], wrap(pose[2] + sign * math.radians(5.0)))
            mp = voxel_downsample(transform_pts(bp, ep))
            rv = query_residuals(mp, df, res, ox, oy, w, h)
            chosen, cls, p_fail, is_failed, _u, _m = run_mrf_tuned_safe(rv)
            if not is_failed and p_fail < 0.05:
                fn3 = (sidx, pose, ep, mp[chosen], cls, p_fail, float(rv.mean()))
                break
        if fn3:
            break
    assert fn3 is not None
    plot_scan_overlay(
        os.path.join(args.out_dir, "m2_fn3_rot_5deg.png"),
        pgm, extent, fn3[1], fn3[2], fn3[3], fn3[4],
        title=f"Bỏ sót #3 — Lệch góc quay 5° nhưng không báo (scan #{fn3[0]})",
        subtitle=f"Phòng hẹp nên xoay 5° chỉ lệch vài cm (mean residual = {fn3[6]*100:.1f} cm, p_fail = {fn3[5]:.2f})",
        show_shift=True,
    )

    # === Mục 3: 3 zoomed detection latency figures ===
    # LAT1: P3-A Kidnap #1
    k1 = ea["kidnap_1_start"]["sim_time_s"]
    r1 = ea["relocalize_1"]["sim_time_s"]
    m1 = (ta >= k1 - 2.5) & (ta <= r1 + 3.5)
    t1 = ta[m1] - k1
    fig, axes = plt.subplots(2, 1, figsize=(9.0, 5.8), sharex=True)
    axes[0].plot(t1, p3a["pos_err_m"][m1], color="#dc2626", lw=2.0, label="Sai số AMCL vs GT [m]")
    axes[0].axvline(0.0, color="#ea580c", ls="--", lw=1.3, label="Bắt đầu bị nhấc lệch (t = 0 s)")
    axes[0].axvline(r1 - k1, color="#16a34a", ls="--", lw=1.3, label="Gửi lại pose đúng (relocalize)")
    axes[0].set_ylabel("Sai số vị trí [m]")
    axes[0].set_title("Độ trễ #1 (P3-A) — Lệch đột ngột (Kidnapped robot): báo sau 0.64 s")
    axes[0].legend(loc="upper right", fontsize=8.3, framealpha=0.92)

    axes[1].plot(t1, p3a["single_p_fail"][m1], color="#dc2626", lw=1.0, alpha=0.55, label="MRF từng khung (p_fail)")
    axes[1].plot(t1, p3a["reliability"][m1], color="#1f77b4", lw=2.2, label="Độ tin cậy r_t")
    axes[1].step(t1, p3a["temporal_is_failed"][m1] * 0.96, where="post", color="#16a34a", ls="--", lw=1.5, label="Cảnh báo (temporal)")
    axes[1].axvline(0.0, color="#ea580c", ls="--", lw=1.2)
    axes[1].axvline(0.373, color="#dc2626", ls=":", lw=1.2)
    axes[1].axvline(0.642, color="#1f77b4", ls=":", lw=1.2)
    axes[1].axvline(r1 - k1, color="#16a34a", ls="--", lw=1.2)
    axes[1].annotate("Single báo\n+0.37 s (3 f)", xy=(0.373, 0.95), xytext=(-2.3, 0.62),
                     arrowprops=dict(arrowstyle="->", color="#dc2626"), fontsize=8.0, color="#dc2626")
    axes[1].annotate("Temporal báo\n+0.64 s (5 f)", xy=(0.642, 0.25), xytext=(1.2, 0.20),
                     arrowprops=dict(arrowstyle="->", color="#1f77b4"), fontsize=8.0, color="#1f77b4")
    axes[1].annotate("Hết báo\n+1.49 s", xy=(r1 - k1 + 1.487, 0.72), xytext=(r1 - k1 - 1.95, 0.44),
                     arrowprops=dict(arrowstyle="->", color="#16a34a"), fontsize=8.0, color="#16a34a")
    axes[1].set_xlabel("Thời gian kể từ lúc bị nhấc lệch [s]")
    axes[1].set_ylabel("Xác suất / r_t")
    axes[1].set_ylim(-0.04, 1.06)
    axes[1].legend(loc="center", fontsize=8.1, framealpha=0.92)
    fig.tight_layout()
    out_l1 = os.path.join(args.out_dir, "m3_lat1_kidnap_abrupt.png")
    fig.savefig(out_l1, dpi=220)
    plt.close(fig)
    print(f"Saved {out_l1}")

    # LAT2: P3-B Cluttered Gradual Slip
    p3b = load_p3_csv("eval/mrf_fclv_phase3/p3b_clutter_drift.csv")
    eb = load_events("eval/mrf_fclv_phase3/p3b_events.json")
    tb = p3b["sim_time_s"]
    sl0, sl1, rlb = eb["slip_start"]["sim_time_s"], eb["slip_end"]["sim_time_s"], eb["relocalize"]["sim_time_s"]
    m2 = (tb >= sl0 - 2.0) & (tb <= rlb + 4.0)
    t2 = tb[m2] - sl0
    hits_b = np.where((tb >= sl0) & (tb <= rlb) & (p3b["temporal_is_failed"] == 1))[0]
    t_alarm_b = float(tb[hits_b[0]] - sl0)
    err_alarm_b = float(p3b["pos_err_m"][hits_b[0]])

    fig, axes = plt.subplots(2, 1, figsize=(9.0, 5.8), sharex=True)
    axes[0].plot(t2, p3b["pos_err_m"][m2], color="#dc2626", lw=2.0, label="Sai số AMCL vs GT [m]")
    axes[0].axvspan(0.0, sl1 - sl0, color="#fbbf24", alpha=0.25, label="Đang trượt bánh dần")
    axes[0].axhline(0.20, color="#555555", ls=":", lw=1.0, label="Mốc 0.20 m")
    axes[0].scatter([t_alarm_b], [err_alarm_b], s=90, color="#1f77b4", edgecolor="black", zorder=6)
    axes[0].annotate(f"Báo ngay khi lệch\n{err_alarm_b:.3f} m (sớm hơn 0.20 m)",
                     xy=(t_alarm_b, err_alarm_b), xytext=(t_alarm_b + 1.4, 0.04),
                     arrowprops=dict(arrowstyle="->", color="#1f77b4"), fontsize=8.2, color="#1f77b4",
                     bbox=dict(boxstyle="round,pad=0.25", fc="white", ec="#1f77b4", alpha=0.88))
    axes[0].axvline(rlb - sl0, color="#16a34a", ls="--", lw=1.2)
    axes[0].set_ylabel("Sai số vị trí [m]")
    axes[0].set_title("Độ trễ #2 (P3-B, 18.2% vật lạ) — Trượt bánh dần: bắt sớm ở 0.154 m")
    axes[0].legend(loc="upper left", fontsize=8.1, framealpha=0.92)

    axes[1].plot(t2, p3b["single_p_fail"][m2], color="#dc2626", lw=1.0, alpha=0.55, label="MRF từng khung (p_fail)")
    axes[1].plot(t2, p3b["reliability"][m2], color="#1f77b4", lw=2.2, label="Độ tin cậy r_t")
    axes[1].step(t2, p3b["temporal_is_failed"][m2] * 0.96, where="post", color="#16a34a", ls="--", lw=1.5, label="Cảnh báo (temporal)")
    axes[1].axvspan(0.0, sl1 - sl0, color="#fbbf24", alpha=0.25)
    axes[1].axvline(t_alarm_b, color="#1f77b4", ls=":", lw=1.2)
    axes[1].axvline(rlb - sl0, color="#16a34a", ls="--", lw=1.2)
    axes[1].annotate("Hết báo\n+1.46 s", xy=(rlb - sl0 + 1.462, 0.72), xytext=(rlb - sl0 - 3.6, 0.45),
                     arrowprops=dict(arrowstyle="->", color="#16a34a"), fontsize=8.0, color="#16a34a")
    axes[1].set_xlabel("Thời gian kể từ lúc bắt đầu trượt bánh [s]")
    axes[1].set_ylabel("Xác suất / r_t")
    axes[1].set_ylim(-0.04, 1.06)
    axes[1].legend(loc="center left", fontsize=8.1, framealpha=0.92)
    fig.tight_layout()
    out_l2 = os.path.join(args.out_dir, "m3_lat2_gradual_slip.png")
    fig.savefig(out_l2, dpi=220)
    plt.close(fig)
    print(f"Saved {out_l2}")

    # LAT3: P3-C Real SLAM map bad initial pose
    p3c = load_p3_csv("eval/mrf_fclv_phase3/p3c_slam_map.csv")
    ec = load_events("eval/mrf_fclv_phase3/p3c_events.json")
    tc = p3c["sim_time_s"]
    bc, rlc = ec["bad_init_pose"]["sim_time_s"], ec["relocalize"]["sim_time_s"]
    m3 = (tc >= bc - 3.0) & (tc <= rlc + 4.5)
    t3 = tc[m3] - bc

    fig, ax = plt.subplots(figsize=(9.0, 4.3))
    ax.plot(t3, p3c["single_p_fail"][m3], color="#dc2626", lw=1.1, alpha=0.60, label="MRF từng khung (p_fail)")
    ax.plot(t3, p3c["reliability"][m3], color="#1f77b4", lw=2.3, label="Độ tin cậy r_t")
    ax.step(t3, p3c["temporal_is_failed"][m3] * 0.96, where="post", color="#16a34a", ls="--", lw=1.6, label="Cảnh báo (temporal)")
    ax.axvline(0.0, color="#ea580c", ls="--", lw=1.3, label="Đặt sai /initialpose (+0.45 m, +0.25 m, 20°)")
    ax.axvline(1.367, color="#1f77b4", ls=":", lw=1.2)
    ax.axvline(rlc - bc, color="#16a34a", ls="--", lw=1.3, label="Đặt lại pose đúng")
    ax.annotate("Temporal báo\n+1.37 s (12 f)", xy=(1.367, 0.25), xytext=(2.0, 0.22),
                arrowprops=dict(arrowstyle="->", color="#1f77b4"), fontsize=8.3, color="#1f77b4")
    ax.annotate("Hết báo\n+1.50 s (13 f)", xy=(rlc - bc + 1.502, 0.72), xytext=(rlc - bc - 2.9, 0.48),
                arrowprops=dict(arrowstyle="->", color="#16a34a"), fontsize=8.3, color="#16a34a")
    ax.set_xlabel("Thời gian kể từ lúc đặt sai /initialpose [s]")
    ax.set_ylabel("Xác suất / r_t")
    ax.set_ylim(-0.04, 1.08)
    ax.set_title("Độ trễ #3 (P3-C, Map SLAM thật) — Đặt sai vị trí khởi đầu khi đứng yên: báo sau 1.37 s")
    ax.legend(loc="center left", fontsize=8.1, framealpha=0.92)
    fig.tight_layout()
    out_l3 = os.path.join(args.out_dir, "m3_lat3_slam_map_bad_init.png")
    fig.savefig(out_l3, dpi=220)
    plt.close(fig)
    print(f"Saved {out_l3}")


if __name__ == "__main__":
    main()
