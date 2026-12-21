#!/usr/bin/env python3
"""Analyze Phase 2 (Unknown Robustness + Temporal Reliability Mức 1) and generate 300-DPI figures."""

import argparse
import csv
import json
import os
from collections import defaultdict
from typing import Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.patches as patches
import numpy as np


CONFIG_LABELS = {
    "mrf_paper2019_als": "MRF-FCLV (Paper'19 + unk_th=0.70)",
    "mrf_paper2019_mis_only": "MRF-FCLV (Paper'19 MIS-only)",
    "mrf_tuned_safe": "MRF-FCLV (tuned safe: σ=0.06, λ=7.5)",
    "ablation_sigma_005": "MRF-FCLV (σ=0.05, λ=10.1)",
    "mrf_als_default": "MRF-FCLV (als_ros default)",
    "mean_res_004": "Baseline: Mean residual (th=0.04 m)",
    "mean_res_008": "Baseline: Mean residual (th=0.08 m)",
}

CONFIG_COLORS = {
    "mrf_paper2019_als": "#1f77b4",
    "mrf_paper2019_mis_only": "#ff7f0e",
    "mrf_tuned_safe": "#16a34a",
    "ablation_sigma_005": "#9467bd",
    "mrf_als_default": "#8c564b",
    "mean_res_004": "#d62728",
    "mean_res_008": "#7f7f7f",
}


def load_pgm_yaml(yaml_path: str):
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
    origin = [float(x) for x in cfg["origin"].strip("[]").split(",")]
    with open(img_path, "rb") as f:
        assert f.readline().strip() == b"P5"
        dims = f.readline().strip()
        while dims.startswith(b"#"):
            dims = f.readline().strip()
        w, h = [int(x) for x in dims.split()]
        _maxval = int(f.readline().strip())
        data = np.frombuffer(f.read(), dtype=np.uint8).reshape((h, w))
    extent = [origin[0], origin[0] + w * res, origin[1], origin[1] + h * res]
    return data, extent


def calc_metrics(rows: List[dict]) -> Dict[str, float]:
    y = np.array([r["gt"] for r in rows], dtype=int)
    p = np.array([r["pred"] for r in rows], dtype=int)
    tp = int(np.sum((p == 1) & (y == 1)))
    tn = int(np.sum((p == 0) & (y == 0)))
    fp = int(np.sum((p == 1) & (y == 0)))
    fn = int(np.sum((p == 0) & (y == 1)))
    prec = tp / (tp + fp) if (tp + fp) > 0 else 0.0
    rec = tp / (tp + fn) if (tp + fn) > 0 else 0.0
    fpr = fp / (fp + tn) if (fp + tn) > 0 else 0.0
    f1 = (2 * prec * rec / (prec + rec)) if (prec + rec) > 0 else 0.0
    acc = (tp + tn) / len(y) if len(y) > 0 else 0.0
    return {"accuracy": acc, "precision": prec, "recall": rec, "fpr": fpr, "f1": f1, "n": len(y)}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--in-dir", default="eval/mrf_fclv_phase2")
    parser.add_argument("--map", default="src/hbot_mrf_failure_detector/maps/hbot_house_gt_map.yaml")
    parser.add_argument("--obstacles", default="src/hbot_mrf_failure_detector/worlds/clutter_obstacles.json")
    parser.add_argument("--phase1-json", default="eval/mrf_fclv_phase1/trajectory_and_sample_scans.json")
    parser.add_argument("--fig-dir", required=True)
    args = parser.parse_args()

    os.makedirs(args.fig_dir, exist_ok=True)

    # === 1. Load Exp 2A/2B ===
    exp2ab = defaultdict(list)  # (world, cfg) -> rows
    world_unk = defaultdict(dict)  # world -> {scan_idx: true_unk}
    with open(os.path.join(args.in_dir, "exp2ab_clutter_results.csv"), "r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            row = {
                "world": r["world"],
                "config": r["config"],
                "scan_idx": int(r["scan_idx"]),
                "true_unk": float(r["true_unknown_frac"]),
                "group": r["scenario_group"],
                "label": r["perturbation_label"],
                "gt": int(r["gt_label"]),
                "prob": float(r["failure_prob"]),
                "pred": int(r["is_failed"]),
                "mis_ratio": float(r["expected_mis_ratio"]),
                "unk_ratio": float(r["expected_unk_ratio"]),
                "mean_res": float(r["mean_residual"]),
                "time_ms": float(r["compute_time_ms"]),
            }
            exp2ab[(row["world"], row["config"])].append(row)
            world_unk[row["world"]][row["scan_idx"]] = row["true_unk"]

    # Add mean_residual baselines from mrf_paper2019_als rows (same voxel=0.10, emax=0.60)
    for world in ("static", "clutter_moderate", "clutter_heavy"):
        ref = exp2ab[(world, "mrf_paper2019_als")]
        for bname, th in (("mean_res_004", 0.0397), ("mean_res_008", 0.0800)):
            exp2ab[(world, bname)] = [
                {**r, "config": bname, "pred": 1 if r["mean_res"] >= th else 0}
                for r in ref
            ]

    worlds_order = ["static", "clutter_moderate", "clutter_heavy"]
    cfgs_order = [
        "mrf_paper2019_als",
        "mrf_tuned_safe",
        "mrf_paper2019_mis_only",
        "ablation_sigma_005",
        "mrf_als_default",
        "mean_res_004",
        "mean_res_008",
    ]

    summary = {"world_clutter_stats": {}, "exp2ab": {}, "exp2c": {}, "exp2d": {}, "exp2d_ablation": []}
    print("=== World Unmapped Ray Statistics ===")
    for w in worlds_order:
        vals = np.array(list(world_unk[w].values()))
        summary["world_clutter_stats"][w] = {
            "num_scans": int(len(vals)),
            "mean_true_unknown_pct": float(vals.mean() * 100.0),
            "median_true_unknown_pct": float(np.median(vals) * 100.0),
            "p95_true_unknown_pct": float(np.percentile(vals, 95) * 100.0),
            "max_true_unknown_pct": float(vals.max() * 100.0),
        }
        print(
            f"  {w:18s}: scans={len(vals)}, mean_unk={vals.mean()*100:5.2f}%, "
            f"p95={np.percentile(vals,95)*100:5.2f}%, max={vals.max()*100:5.2f}%"
        )

    print("\n=== Exp 2A/2B Metrics ===")
    trans_labels = ["t_0.15m", "t_0.20m", "t_0.30m", "t_0.50m", "t_1.00m", "t_2.00m"]
    for w in worlds_order:
        summary["exp2ab"][w] = {}
        for c in cfgs_order:
            rows = exp2ab[(w, c)]
            m = calc_metrics(rows)
            z_rows = [r["pred"] for r in rows if r["group"] == "aligned_zero"]
            j_rows = [r["pred"] for r in rows if r["group"] == "aligned_jitter"]
            t_rates = {
                tl: float(np.mean([r["pred"] for r in rows if r["label"] == tl]))
                for tl in trans_labels
            }
            r_rates = {
                rl: float(np.mean([r["pred"] for r in rows if r["label"] == rl]))
                for rl in ["r_5deg", "r_10deg", "r_15deg", "r_30deg"]
            }
            p_rates = {
                pl: float(np.mean([r["pred"] for r in rows if r["label"] == pl]))
                for pl in ["par_0.20m", "par_0.30m"]
            }
            avg_unk_pred = float(np.mean([r["unk_ratio"] for r in rows if r["group"] == "aligned_zero"]))
            summary["exp2ab"][w][c] = {
                "overall": m,
                "aligned_zero_fpr": float(np.mean(z_rows)),
                "aligned_jitter_fpr": float(np.mean(j_rows)),
                "aligned_zero_pred_unk_ratio": avg_unk_pred,
                "trans_rates": t_rates,
                "rot_rates": r_rates,
                "partial_rates": p_rates,
            }
            print(
                f"  {w:16s} | {c:23s} | F1={m['f1']*100:5.2f}% Rec={m['recall']*100:5.2f}% "
                f"FPR={m['fpr']*100:5.2f}% zeroFPR={np.mean(z_rows)*100:5.2f}% predUnk={avg_unk_pred*100:4.1f}%"
            )

    # === 2. Load Exp 2C (Occlusion Cliff) ===
    exp2c = defaultdict(lambda: defaultdict(list))  # cfg -> pct -> [pred]
    exp2c_ref = defaultdict(list)
    with open(os.path.join(args.in_dir, "exp2c_occlusion_cliff.csv"), "r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            cfg = r["config"]
            pct = int(r["occ_pct"])
            pred = int(r["is_failed"])
            mr = float(r["mean_residual"])
            exp2c[cfg][pct].append(pred)
            if cfg == "mrf_paper2019_als":
                exp2c_ref[pct].append(mr)
    for pct, mrs in exp2c_ref.items():
        exp2c["mean_res_004"][pct] = [1 if v >= 0.0397 else 0 for v in mrs]
        exp2c["mean_res_008"][pct] = [1 if v >= 0.0800 else 0 for v in mrs]

    occ_pcts = sorted(exp2c["mrf_paper2019_als"].keys())
    print("\n=== Exp 2C Occlusion Cliff FPR [%] ===")
    for c in cfgs_order:
        rates = {str(pct): float(np.mean(exp2c[c][pct])) for pct in occ_pcts}
        summary["exp2c"][c] = rates
        line = " ".join(f"{pct}:{rates[str(pct)]*100:4.0f}" for pct in occ_pcts)
        print(f"  {c:23s} | {line}")

    # === 3. Load Exp 2D (Temporal Sequences) ===
    exp2d = defaultdict(list)  # (scenario, config) -> rows
    with open(os.path.join(args.in_dir, "exp2d_temporal_sequences.csv"), "r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            key = (r["scenario"], r["config"])
            exp2d[key].append({
                "t": float(r["rel_time_s"]),
                "gt": int(r["gt_failed"]),
                "err": float(r["injected_err_m"]),
                "occ": int(r["injected_occ_pct"]),
                "sp": float(r["single_p_fail"]),
                "sf": int(r["single_is_failed"]),
                "rel": float(r["reliability"]),
                "tf": int(r["temporal_is_failed"]),
            })

    print("\n=== Exp 2D Temporal Filter vs Single-Frame ===")
    for (sc, cfg), rows in sorted(exp2d.items()):
        sf_arr = np.array([r["sf"] for r in rows])
        tf_arr = np.array([r["tf"] for r in rows])
        gt_arr = np.array([r["gt"] for r in rows])
        t_arr = np.array([r["t"] for r in rows])
        info = {
            "num_frames": len(rows),
            "single_fp_frames": int(np.sum((sf_arr == 1) & (gt_arr == 0))),
            "temporal_fp_frames": int(np.sum((tf_arr == 1) & (gt_arr == 0))),
            "single_fn_frames": int(np.sum((sf_arr == 0) & (gt_arr == 1))),
            "temporal_fn_frames": int(np.sum((tf_arr == 0) & (gt_arr == 1))),
        }
        if sc == "S2_kidnapped_relocalize":
            for label, t_start, t_end, target in [
                ("det_jump1", 35.0, 55.0, 1),
                ("rec_jump1", 55.0, 90.0, 0),
                ("det_jump2", 90.0, 110.0, 1),
                ("rec_jump2", 110.0, 145.0, 0),
            ]:
                mask = (t_arr >= t_start) & (t_arr < t_end)
                ts_m = t_arr[mask]
                for mode, arr in (("single", sf_arr[mask]), ("temporal", tf_arr[mask])):
                    hits = np.where(arr == target)[0]
                    info[f"{mode}_{label}_s"] = float(ts_m[hits[0]] - t_start) if len(hits) > 0 else -1.0
        summary["exp2d"][f"{sc}__{cfg}"] = info
        print(
            f"  {sc:24s} | {cfg:18s} | FP_frames: single={info['single_fp_frames']:3d} -> "
            f"temporal={info['temporal_fp_frames']:3d} | FN_frames: single={info['single_fn_frames']:3d} -> "
            f"temporal={info['temporal_fn_frames']:3d}"
        )

    # === 4. Load Exp 2D Temporal Ablation ===
    with open(os.path.join(args.in_dir, "exp2d_temporal_ablation.csv"), "r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            summary["exp2d_ablation"].append({
                "sensor_fpr": float(r["sensor_fpr"]),
                "fail_threshold": float(r["fail_threshold"]),
                "s1_false_alarm_frames": int(r["s1_false_alarm_frames"]),
                "s1_absorbed_max_burst": int(r["s1_absorbed_max_burst"]),
                "s2_det_lat_jump1_frames": int(r["s2_det_lat_jump1_frames"]),
                "s2_rec_lat_jump1_frames": int(r["s2_rec_lat_jump1_frames"]),
                "s2_det_lat_jump2_frames": int(r["s2_det_lat_jump2_frames"]),
                "s2_rec_lat_jump2_frames": int(r["s2_rec_lat_jump2_frames"]),
            })

    with open(os.path.join(args.in_dir, "phase2_summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)

    plt.rcParams.update({
        "font.size": 10,
        "axes.grid": True,
        "grid.alpha": 0.25,
        "axes.spines.top": False,
        "axes.spines.right": False,
    })

    # === Figure 5: Cluttered World Layout + Aligned FPR vs Clutter Level ===
    map_img, extent = load_pgm_yaml(args.map)
    with open(args.obstacles, "r", encoding="utf-8") as f:
        obs_data = json.load(f)
    with open(args.phase1_json, "r", encoding="utf-8") as f:
        p1_traj = np.array(json.load(f)["trajectory"])

    fig, axes = plt.subplots(1, 2, figsize=(13.6, 5.4), gridspec_kw={"width_ratios": [1.25, 1.05]})
    ax = axes[0]
    ax.imshow(map_img, cmap="gray", extent=extent, origin="upper", vmin=0, vmax=255)
    ax.plot(p1_traj[:, 0], p1_traj[:, 1], color="#1f77b4", lw=1.4, alpha=0.85, label="Patrol route (17 waypoints)")
    n_mod = len(obs_data["moderate"])
    for idx, obs in enumerate(obs_data["heavy"]):
        is_mod = idx < n_mod
        col = "#ea580c" if is_mod else "#0284c7"
        lbl = None
        if idx == 0:
            lbl = f"Moderate clutter ({n_mod} obs)"
        elif idx == n_mod:
            lbl = f"Heavy extra ({len(obs_data['heavy']) - n_mod} obs)"
        if obs["type"] == "box":
            w_b, h_b = obs["sx"], obs["sy"]
            rect = patches.Rectangle(
                (obs["x"] - 0.5 * w_b, obs["y"] - 0.5 * h_b), w_b, h_b,
                linewidth=0.8, edgecolor="black", facecolor=col, alpha=0.88, label=lbl, zorder=5
            )
            ax.add_patch(rect)
        else:
            circ = patches.Circle(
                (obs["x"], obs["y"]), obs["r"],
                linewidth=0.8, edgecolor="black", facecolor=col, alpha=0.88, label=lbl, zorder=5
            )
            ax.add_patch(circ)
    ax.set_xlabel("X [m] (world / GT map)")
    ax.set_ylabel("Y [m] (world / GT map)")
    ax.set_title("Unmapped Clutter Obstacles (Moderate vs Heavy)")
    ax.set_aspect("equal")
    ax.legend(loc="lower left", fontsize=8.0, framealpha=0.92)

    ax = axes[1]
    fpr_cfgs = [
        "mrf_paper2019_als",
        "mrf_tuned_safe",
        "ablation_sigma_005",
        "mean_res_004",
        "mean_res_008",
    ]
    x_w = np.arange(3)
    bw = 0.16
    offsets = np.linspace(-0.32, 0.32, len(fpr_cfgs))
    for i, c in enumerate(fpr_cfgs):
        ys = [summary["exp2ab"][w][c]["aligned_zero_fpr"] * 100.0 for w in worlds_order]
        bars = ax.bar(x_w + offsets[i], ys, width=bw, color=CONFIG_COLORS[c], label=CONFIG_LABELS[c])
        for b, yv in zip(bars, ys):
            if yv >= 2.0:
                ax.text(b.get_x() + b.get_width() / 2, yv + 1.5, f"{yv:.0f}%", ha="center", va="bottom", fontsize=6.6)
    x_labels = [
        f"Static\n({summary['world_clutter_stats']['static']['mean_true_unknown_pct']:.1f}% unmapped)",
        f"Moderate\n({summary['world_clutter_stats']['clutter_moderate']['mean_true_unknown_pct']:.1f}% unmapped)",
        f"Heavy\n({summary['world_clutter_stats']['clutter_heavy']['mean_true_unknown_pct']:.1f}% unmapped)",
    ]
    ax.set_xticks(x_w)
    ax.set_xticklabels(x_labels)
    ax.set_ylabel("Aligned Zero-Perturbation FPR [%]")
    ax.set_ylim(0, 108)
    ax.set_title("False Alarm Rate Under Unmapped Real Clutter")
    ax.legend(loc="upper left", fontsize=7.6, framealpha=0.92)

    fig.tight_layout()
    fig.savefig(os.path.join(args.fig_dir, "fig5_cluttered_worlds_and_fpr.png"), dpi=300)
    plt.close(fig)

    # === Figure 6: Clutter TPR & Angular Occlusion Cliff ===
    fig, axes = plt.subplots(1, 2, figsize=(13.6, 5.0))
    ax = axes[0]
    x_d = np.arange(len(trans_labels))
    d_lbls = ["0.15", "0.20", "0.30", "0.50", "1.00", "2.00"]
    world_styles = [("static", "-", "o", "#1f77b4"), ("clutter_moderate", "--", "s", "#16a34a"), ("clutter_heavy", "-.", "^", "#ea580c")]
    for w, ls, mk, col in world_styles:
        ys = [summary["exp2ab"][w]["mrf_paper2019_als"]["trans_rates"][tl] * 100.0 for tl in trans_labels]
        ax.plot(x_d, ys, linestyle=ls, marker=mk, lw=2.0, markersize=6, color=col,
                label=f"Paper'19+als ({w.replace('clutter_', '')})")
    ys_tuned_h = [summary["exp2ab"]["clutter_heavy"]["mrf_tuned_safe"]["trans_rates"][tl] * 100.0 for tl in trans_labels]
    ax.plot(x_d, ys_tuned_h, linestyle=":", marker="D", lw=2.0, markersize=5.5, color="#9467bd",
            label="Tuned safe (heavy)")
    ax.set_xticks(x_d)
    ax.set_xticklabels(d_lbls)
    ax.set_xlabel("Injected translation error Δd [m]")
    ax.set_ylabel("Detection Rate / TPR [%]")
    ax.set_ylim(-3, 106)
    ax.set_title("MRF-FCLV Sensitivity Under Real Clutter")
    ax.legend(loc="lower right", fontsize=8.2, framealpha=0.92)

    ax = axes[1]
    cliff_cfgs = ["mrf_paper2019_als", "mrf_tuned_safe", "mrf_paper2019_mis_only", "mean_res_004", "mean_res_008"]
    c_styles = {"mrf_paper2019_als": ("-", "o"), "mrf_tuned_safe": ("--", "s"), "mrf_paper2019_mis_only": ("-.", "^"), "mean_res_004": (":", "x"), "mean_res_008": (":", "v")}
    for c in cliff_cfgs:
        ls, mk = c_styles[c]
        ys = [summary["exp2c"][c][str(pct)] * 100.0 for pct in occ_pcts]
        ax.plot(occ_pcts, ys, linestyle=ls, marker=mk, lw=2.0, markersize=5.5,
                color=CONFIG_COLORS[c], label=CONFIG_LABELS[c])
    ax.axvline(70, color="#333333", ls="--", lw=1.0, alpha=0.7)
    ax.text(71, 20, "unk_th = 70%", fontsize=8.2, color="#333333", rotation=90, va="bottom")
    ax.set_xlabel("Contiguous angular occlusion [% of 360° rays blocked]")
    ax.set_ylabel("False Positive Rate (Aligned Pose) [%]")
    ax.set_ylim(-3, 106)
    ax.set_title("Severe Angular Occlusion Cliff (Aligned Robot)")
    ax.legend(loc="upper left", fontsize=7.5, framealpha=0.92)

    fig.tight_layout()
    fig.savefig(os.path.join(args.fig_dir, "fig6_clutter_tpr_and_occlusion_cliff.png"), dpi=300)
    plt.close(fig)

    # === Figure 7: Temporal Reliability Filter (S1, S2, S3) ===
    fig, axes = plt.subplots(3, 1, figsize=(13.2, 8.6), sharex=False)
    panels = [
        ("S1_transient_occlusions", "S1: Transient 85% Occlusions (1, 2, 3, 5 frames @ t=25, 60, 100, 140 s) — Aligned Pose"),
        ("S2_kidnapped_relocalize", "S2: Kidnapped Robot (0.30 m @ 35–55 s, 1.00 m @ 90–110 s) & Relocalization"),
        ("S3_gradual_drift", "S3: Gradual Linear Drift (0.02 m/s @ 30–65 s, peak 0.70 m) & Relocalization"),
    ]
    for ax, (sc, title) in zip(axes, panels):
        rows = exp2d[(sc, "mrf_paper2019_als")]
        ts = np.array([r["t"] for r in rows])
        sp = np.array([r["sp"] for r in rows])
        rel = np.array([r["rel"] for r in rows])
        tf = np.array([r["tf"] for r in rows])
        gt = np.array([r["gt"] for r in rows])
        occ = np.array([r["occ"] for r in rows])

        # Highlight GT failure or transient occlusion windows
        if sc == "S1_transient_occlusions":
            ax.fill_between(ts, 0, 1.05, where=(occ > 0), color="#fbbf24", alpha=0.45, label="85% transient occlusion burst")
        else:
            ax.fill_between(ts, 0, 1.05, where=(gt > 0), color="#fca5a5", alpha=0.42, label="True failure window (GT=1)")

        ax.plot(ts, sp, color="#dc2626", lw=0.85, alpha=0.55, label="Single-frame MRF p_failure")
        ax.plot(ts, rel, color="#1f77b4", lw=2.0, label="Temporal filter reliability r_t")
        ax.step(ts, tf * 0.96, where="post", color="#16a34a", lw=1.4, ls="--", label="Temporal alarm latch (×0.96)")
        ax.axhline(0.30, color="#1f77b4", ls=":", lw=0.9, alpha=0.7)
        ax.axhline(0.70, color="#1f77b4", ls=":", lw=0.9, alpha=0.7)
        ax.set_ylabel("Prob / r_t")
        ax.set_ylim(-0.04, 1.06)
        ax.set_xlim(ts[0], ts[-1])
        ax.set_title(title)
        if sc == "S1_transient_occlusions":
            ax.legend(loc="lower left", ncol=4, fontsize=8.0, framealpha=0.92)
        else:
            ax.legend(loc="center right", ncol=2, fontsize=8.0, framealpha=0.92)
    axes[-1].set_xlabel("Relative simulation time [s] (8 Hz stream on clutter_moderate world)")
    fig.tight_layout()
    fig.savefig(os.path.join(args.fig_dir, "fig7_temporal_filter_scenarios.png"), dpi=300)
    plt.close(fig)

    # === Figure 8: Temporal Filter Trade-off & Tuned-Safe Comparison ===
    fig, axes = plt.subplots(1, 2, figsize=(13.2, 4.9))
    ax = axes[0]
    abl = summary["exp2d_ablation"]
    for fth, mk, col, yoff in [(0.20, "o", "#1f77b4", 14), (0.30, "s", "#16a34a", 4), (0.50, "^", "#ea580c", -12)]:
        sub = [a for a in abl if abs(a["fail_threshold"] - fth) < 1e-6]
        xs = [a["s2_det_lat_jump1_frames"] for a in sub]
        ys = [a["s1_false_alarm_frames"] for a in sub]
        ax.plot(xs, ys, marker=mk, lw=1.8, markersize=7.5, color=col, label=f"fail_th = {fth:.2f}")
        for idx_a, a in enumerate(sub):
            dy_adj = yoff + (6 if idx_a in (1, 3) else 0)
            ax.annotate(f"{a['sensor_fpr']:.2f}", (a["s2_det_lat_jump1_frames"], a["s1_false_alarm_frames"]),
                        textcoords="offset points", xytext=(5, dy_adj), fontsize=6.8, color=col)
    ax.set_ylim(-0.6, 4.7)
    ax.set_xlabel("S2 Jump-1 (0.30 m) Detection Latency [frames @ 8 Hz]")
    ax.set_ylabel("S1 Total False-Alarm Frames (out of ~1,476)")
    ax.set_title("Temporal Filter Trade-off: Latency vs False-Alarm Rejection")
    ax.legend(loc="upper right", fontsize=8.5, framealpha=0.92)

    ax = axes[1]
    comp_cfgs = ["mrf_paper2019_als", "mrf_tuned_safe", "ablation_sigma_005", "mean_res_004"]
    x_w = np.arange(3)
    bw = 0.19
    offsets = np.linspace(-0.285, 0.285, len(comp_cfgs))
    for i, c in enumerate(comp_cfgs):
        ys = [summary["exp2ab"][w][c]["overall"]["f1"] * 100.0 for w in worlds_order]
        bars = ax.bar(x_w + offsets[i], ys, width=bw, color=CONFIG_COLORS[c], label=CONFIG_LABELS[c])
        for b, yv in zip(bars, ys):
            ax.text(b.get_x() + b.get_width() / 2, yv + 0.8, f"{yv:.1f}", ha="center", va="bottom", fontsize=7.0)
    ax.set_xticks(x_w)
    ax.set_xticklabels(["Static", "Moderate clutter", "Heavy clutter"])
    ax.set_ylabel("Overall F1 Score [%]")
    ax.set_ylim(50, 106)
    ax.set_title("F1 Score Across Static & Real Cluttered Worlds")
    ax.legend(loc="lower left", fontsize=7.6, framealpha=0.92)

    fig.tight_layout()
    fig.savefig(os.path.join(args.fig_dir, "fig8_temporal_tradeoff_and_tuned_params.png"), dpi=300)
    plt.close(fig)

    print(f"Saved summary + 4 figures (fig5-fig8) to {args.fig_dir}")


if __name__ == "__main__":
    main()
