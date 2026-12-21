#!/usr/bin/env python3
"""Analyze Phase 1 MRF-FCLV C++ evaluation results and generate 300-DPI figures."""

import argparse
import csv
import json
import os
from collections import defaultdict
from typing import Dict, List, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


CONFIG_LABELS = {
    "mrf_paper2019_als": "MRF-FCLV (Paper'19 + unk_th=0.70)",
    "mrf_paper2019_mis_only": "MRF-FCLV (Paper'19 MIS-only)",
    "mrf_als_default": "MRF-FCLV (als_ros default)",
    "baseline_no_fclv": "Baseline: No FCLV (independent)",
    "baseline_mean_residual": "Baseline: Mean residual",
    "ablation_sigma_005": "Ablation: σ = 0.050 m",
    "ablation_sigma_010": "Ablation: σ = 0.100 m",
    "ablation_voxel_005": "Ablation: voxel = 0.05 m",
}

CONFIG_COLORS = {
    "mrf_paper2019_als": "#1f77b4",
    "mrf_paper2019_mis_only": "#ff7f0e",
    "mrf_als_default": "#2ca02c",
    "baseline_no_fclv": "#d62728",
    "baseline_mean_residual": "#7f7f7f",
    "ablation_sigma_005": "#9467bd",
    "ablation_sigma_010": "#8c564b",
    "ablation_voxel_005": "#17becf",
}

CONFIG_STYLES = {
    "mrf_paper2019_als": ("-", "o"),
    "mrf_paper2019_mis_only": ("--", "s"),
    "mrf_als_default": ("-.", "^"),
    "baseline_no_fclv": (":", "v"),
    "baseline_mean_residual": (":", "x"),
    "ablation_sigma_005": ("--", "D"),
    "ablation_sigma_010": ("-.", "P"),
    "ablation_voxel_005": ("-", "*"),
}


def compute_roc_auc(y_true: np.ndarray, scores: np.ndarray) -> Tuple[np.ndarray, np.ndarray, float]:
    """Exact ROC curve and AUC via threshold sweep (no sklearn required)."""
    order = np.argsort(-scores, kind="mergesort")
    y_sorted = y_true[order]
    s_sorted = scores[order]

    n_pos = int(np.sum(y_true == 1))
    n_neg = int(np.sum(y_true == 0))
    if n_pos == 0 or n_neg == 0:
        return np.array([0.0, 1.0]), np.array([0.0, 1.0]), float("nan")

    # Distinct score indices
    distinct = np.where(np.diff(s_sorted) != 0)[0]
    thresh_idxs = np.r_[distinct, y_sorted.size - 1]
    tps = np.cumsum(y_sorted == 1)[thresh_idxs]
    fps = np.cumsum(y_sorted == 0)[thresh_idxs]

    tpr = np.r_[0.0, tps / n_pos]
    fpr = np.r_[0.0, fps / n_neg]
    auc = float(np.trapz(tpr, fpr))
    return fpr, tpr, auc


def best_f1_threshold(y_true: np.ndarray, scores: np.ndarray) -> Tuple[float, float]:
    """Find score threshold maximizing F1 (used for simple mean_residual baseline)."""
    uniq = np.unique(scores)
    if len(uniq) > 400:
        uniq = np.quantile(scores, np.linspace(0.0, 1.0, 400))
    best_th = float(uniq[0])
    best_f1 = -1.0
    for th in uniq:
        pred = scores >= th
        tp = int(np.sum(pred & (y_true == 1)))
        fp = int(np.sum(pred & (y_true == 0)))
        fn = int(np.sum((~pred) & (y_true == 1)))
        denom = 2 * tp + fp + fn
        f1 = (2 * tp / denom) if denom > 0 else 0.0
        if f1 > best_f1:
            best_f1 = f1
            best_th = float(th)
    return best_th, best_f1


def classification_metrics(y_true: np.ndarray, y_pred: np.ndarray) -> Dict[str, float]:
    tp = int(np.sum((y_pred == 1) & (y_true == 1)))
    tn = int(np.sum((y_pred == 0) & (y_true == 0)))
    fp = int(np.sum((y_pred == 1) & (y_true == 0)))
    fn = int(np.sum((y_pred == 0) & (y_true == 1)))
    n = len(y_true)
    acc = (tp + tn) / n if n > 0 else 0.0
    prec = tp / (tp + fp) if (tp + fp) > 0 else 0.0
    rec = tp / (tp + fn) if (tp + fn) > 0 else 0.0
    spec = tn / (tn + fp) if (tn + fp) > 0 else 0.0
    fpr = fp / (fp + tn) if (fp + tn) > 0 else 0.0
    f1 = (2 * prec * rec / (prec + rec)) if (prec + rec) > 0 else 0.0
    return {
        "n": n,
        "tp": tp,
        "tn": tn,
        "fp": fp,
        "fn": fn,
        "accuracy": acc,
        "precision": prec,
        "recall": rec,
        "specificity": spec,
        "fpr": fpr,
        "f1": f1,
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
        magic = f.readline().strip()
        assert magic == b"P5", f"Expected P5 PGM, got {magic}"
        dims = f.readline().strip()
        while dims.startswith(b"#"):
            dims = f.readline().strip()
        w, h = [int(x) for x in dims.split()]
        _maxval = int(f.readline().strip())
        data = np.frombuffer(f.read(), dtype=np.uint8).reshape((h, w))
    extent = [origin[0], origin[0] + w * res, origin[1], origin[1] + h * res]
    return data, extent, res, origin


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--csv", default="eval/mrf_fclv_phase1/phase1_results.csv")
    parser.add_argument("--json", default="eval/mrf_fclv_phase1/trajectory_and_sample_scans.json")
    parser.add_argument("--map", default="src/hbot_mrf_failure_detector/maps/hbot_house_gt_map.yaml")
    parser.add_argument("--out-json", default="eval/mrf_fclv_phase1/phase1_summary.json")
    parser.add_argument("--fig-dir", required=True)
    args = parser.parse_args()

    os.makedirs(args.fig_dir, exist_ok=True)
    os.makedirs(os.path.dirname(args.out_json), exist_ok=True)

    rows_by_cfg: Dict[str, List[dict]] = defaultdict(list)
    with open(args.csv, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for r in reader:
            rows_by_cfg[r["config"]].append({
                "scan_idx": int(r["scan_idx"]),
                "group": r["scenario_group"],
                "label": r["perturbation_label"],
                "gt": int(r["gt_label"]),
                "trans_err": float(r["trans_err_m"]),
                "rot_err": float(r["rot_err_deg"]),
                "prob": float(r["failure_prob"]),
                "pred": int(r["is_failed"]),
                "mis_ratio": float(r["expected_mis_ratio"]),
                "unk_ratio": float(r["expected_unk_ratio"]),
                "mean_res": float(r["mean_residual"]),
                "median_res": float(r["median_residual"]),
                "num_pts": int(r["num_points"]),
                "lbp_iters": int(r["lbp_iters"]),
                "time_ms": float(r["compute_time_ms"]),
            })

    with open(args.json, "r", encoding="utf-8") as f:
        vis_data = json.load(f)

    # Also build baseline_mean_residual using rows from mrf_paper2019_als (identical voxel=0.10, emax=0.60)
    ref_rows = rows_by_cfg["mrf_paper2019_als"]
    ref_y = np.array([r["gt"] for r in ref_rows], dtype=int)
    ref_res = np.array([r["mean_res"] for r in ref_rows], dtype=float)
    best_res_th, _ = best_f1_threshold(ref_y, ref_res)
    mean_res_rows = []
    for r in ref_rows:
        rr = dict(r)
        rr["prob"] = r["mean_res"] / 0.60
        rr["pred"] = 1 if r["mean_res"] >= best_res_th else 0
        mean_res_rows.append(rr)
    rows_by_cfg["baseline_mean_residual"] = mean_res_rows

    cfg_order = [
        "mrf_paper2019_als",
        "mrf_paper2019_mis_only",
        "mrf_als_default",
        "baseline_no_fclv",
        "baseline_mean_residual",
        "ablation_sigma_005",
        "ablation_sigma_010",
        "ablation_voxel_005",
    ]
    cfg_order = [c for c in cfg_order if c in rows_by_cfg]

    summary = {
        "alignment_stats": vis_data["alignment_stats"],
        "mean_residual_optimal_threshold_m": best_res_th,
        "configs": {},
    }

    roc_curves = {}
    trans_levels = ["t_0.10m", "t_0.15m", "t_0.20m", "t_0.30m", "t_0.50m", "t_1.00m", "t_2.00m", "t_5.00m"]
    rot_levels = ["r_5deg", "r_10deg", "r_15deg", "r_30deg", "r_45deg"]
    comb_levels = ["c_0.15m_5deg", "c_0.20m_10deg", "c_0.30m_15deg"]
    par_levels = ["par_0.15m", "par_0.20m", "par_0.30m", "par_0.50m"]

    print("=== Phase 1 Summary Metrics ===")
    for cname in cfg_order:
        rows = rows_by_cfg[cname]
        y_true = np.array([r["gt"] for r in rows], dtype=int)
        y_pred = np.array([r["pred"] for r in rows], dtype=int)
        scores = np.array([r["prob"] for r in rows], dtype=float)
        times = np.array([r["time_ms"] for r in rows], dtype=float)

        m = classification_metrics(y_true, y_pred)
        fpr_curve, tpr_curve, auc = compute_roc_auc(y_true, scores)
        roc_curves[cname] = (fpr_curve, tpr_curve, auc)

        # Subset breakdowns
        def rate_of(lbl: str) -> float:
            sub = [r["pred"] for r in rows if r["label"] == lbl]
            return float(np.mean(sub)) if sub else float("nan")

        def group_rate(grp: str) -> float:
            sub = [r["pred"] for r in rows if r["group"] == grp]
            return float(np.mean(sub)) if sub else float("nan")

        # Separate non-huge failures (<= 0.5m) vs huge (>= 1.0m)
        sub_local = [r for r in rows if r["gt"] == 0 or (r["trans_err"] <= 0.51)]
        ml = classification_metrics(
            np.array([r["gt"] for r in sub_local], dtype=int),
            np.array([r["pred"] for r in sub_local], dtype=int),
        )
        _, _, auc_local = compute_roc_auc(
            np.array([r["gt"] for r in sub_local], dtype=int),
            np.array([r["prob"] for r in sub_local], dtype=float),
        )

        # Exclude 0.10m borderline translation
        sub_ge015 = [r for r in rows if r["gt"] == 0 or r["label"] != "t_0.10m"]
        m_ge015 = classification_metrics(
            np.array([r["gt"] for r in sub_ge015], dtype=int),
            np.array([r["pred"] for r in sub_ge015], dtype=int),
        )

        summary["configs"][cname] = {
            "overall": m,
            "roc_auc": auc,
            "local_le_050m": {**ml, "roc_auc": auc_local},
            "excl_t010": m_ge015,
            "aligned_zero_fpr": group_rate("aligned_zero"),
            "aligned_jitter_fpr": group_rate("aligned_jitter"),
            "trans_detection_rate": {lbl: rate_of(lbl) for lbl in trans_levels},
            "rot_detection_rate": {lbl: rate_of(lbl) for lbl in rot_levels},
            "combined_detection_rate": {lbl: rate_of(lbl) for lbl in comb_levels},
            "partial_overlap_detection_rate": {lbl: rate_of(lbl) for lbl in par_levels},
            "latency_ms": {
                "mean": float(np.mean(times)),
                "median": float(np.median(times)),
                "p95": float(np.percentile(times, 95)),
                "p99": float(np.percentile(times, 99)),
                "max_hz": float(1000.0 / np.mean(times)) if np.mean(times) > 0 else 0.0,
            },
            "avg_num_points": float(np.mean([r["num_pts"] for r in rows])),
            "avg_lbp_iters": float(np.mean([r["lbp_iters"] for r in rows])),
        }

        print(
            f"  {cname:24s} | Acc={m['accuracy']*100:5.2f}% Prec={m['precision']*100:5.2f}% "
            f"Rec={m['recall']*100:5.2f}% F1={m['f1']*100:5.2f}% FPR={m['fpr']*100:5.2f}% "
            f"AUC={auc:.4f} | zeroFPR={group_rate('aligned_zero')*100:5.2f}% "
            f"| t={np.mean(times):.3f} ms"
        )

    with open(args.out_json, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    print(f"Saved summary JSON: {args.out_json}")

    # Styling
    plt.rcParams.update({
        "font.size": 10,
        "axes.grid": True,
        "grid.alpha": 0.25,
        "axes.spines.top": False,
        "axes.spines.right": False,
    })

    # === Figure 1: GT Map + Patrol Trajectory + Classified Sample + Residual Hist ===
    map_img, extent, _res, _origin = load_pgm_yaml(args.map)
    traj = np.array(vis_data["trajectory"])
    samples = vis_data["sample_scans"]

    # Pick middle scan (index 1 of 3) aligned & t_0.20m
    mid_samples = [s for s in samples if s["case"] in ("zero", "t_0.20m")]
    mid_idx = mid_samples[len(mid_samples) // 2]["scan_idx"] if mid_samples else None
    sample_zero = next((s for s in samples if s["scan_idx"] == mid_idx and s["case"] == "zero"), None)
    sample_shift = next((s for s in samples if s["scan_idx"] == mid_idx and s["case"] == "t_0.20m"), None)

    fig, axes = plt.subplots(1, 2, figsize=(13.2, 5.4), gridspec_kw={"width_ratios": [1.35, 1.0]})

    ax = axes[0]
    ax.imshow(map_img, cmap="gray", extent=extent, origin="upper", vmin=0, vmax=255)
    ax.plot(traj[:, 0], traj[:, 1], color="#1f77b4", lw=1.6, alpha=0.85, label="Patrol GT trajectory")
    ax.scatter([traj[0, 0]], [traj[0, 1]], color="#2ca02c", s=70, zorder=5, label="Start / End")

    if sample_shift is not None:
        pts = np.array(sample_shift["points"])
        cls_names = {0: ("Aligned", "#16a34a"), 1: ("Misaligned", "#dc2626"), 2: ("Unknown", "#eab308")}
        for c_id, (lbl, col) in cls_names.items():
            sub = pts[pts[:, 3] == c_id]
            if len(sub) > 0:
                ax.scatter(sub[:, 0], sub[:, 1], s=14, c=col, alpha=0.9, zorder=6,
                           label=f"Sample Δd=0.20m: {lbl} ({len(sub)})")
        gx, gy, _ = sample_shift["gt_pose"]
        ax.scatter([gx], [gy], marker="*", s=160, color="cyan", edgecolor="black", zorder=7,
                   label=f"Sample pose (p_fail={sample_shift['failure_prob']:.2f})")

    ax.set_xlabel("X [m] (world / GT map)")
    ax.set_ylabel("Y [m] (world / GT map)")
    ax.set_title("hbot_house.world GT Map, Patrol & Classified Scan (Δd = 0.20 m)")
    ax.set_aspect("equal")
    ax.legend(loc="lower left", fontsize=7.6, framealpha=0.92)

    ax = axes[1]
    bins = np.arange(0.0, 0.60, 0.02) + 0.01
    h0 = np.array(vis_data["hist_zero_residuals"], dtype=float)
    h1 = np.array(vis_data["hist_shift020_residuals"], dtype=float)
    h0 = h0 / max(h0.sum(), 1.0)
    h1 = h1 / max(h1.sum(), 1.0)
    ax.bar(bins - 0.004, h0, width=0.009, alpha=0.75, color="#16a34a", label="Zero perturbation (aligned)")
    ax.bar(bins + 0.004, h1, width=0.009, alpha=0.75, color="#dc2626", label="Translation shift Δd = 0.20 m")
    ast = vis_data["alignment_stats"]
    ax.axvline(ast["raw_median_m"], color="#15803d", ls="--", lw=1.3,
               label=f"Raw median (zero) = {ast['raw_median_m']*100:.1f} cm")
    ax.set_xlabel("Residual error e_k [m] (voxel = 0.10 m, clamped at 0.60 m)")
    ax.set_ylabel("Normalized frequency")
    ax.set_title("Residual Error Distribution: Aligned vs Shifted")
    ax.set_xlim(0.0, 0.60)
    ax.legend(loc="upper right", fontsize=8.5, framealpha=0.92)

    fig.tight_layout()
    fig.savefig(os.path.join(args.fig_dir, "fig1_gt_map_patrol_alignment.png"), dpi=300)
    plt.close(fig)

    # === Figure 2: Detection Rate Sweeps (Translation & Rotation) ===
    main_cfgs = [
        "mrf_paper2019_als",
        "mrf_paper2019_mis_only",
        "mrf_als_default",
        "baseline_no_fclv",
        "baseline_mean_residual",
    ]
    main_cfgs = [c for c in main_cfgs if c in summary["configs"]]

    fig, axes = plt.subplots(1, 2, figsize=(13.2, 5.0), sharey=True)
    x_trans = [0.10, 0.15, 0.20, 0.30, 0.50, 1.00, 2.00, 5.00]
    x_pos = np.arange(len(x_trans))
    for cname in main_cfgs:
        ls, mk = CONFIG_STYLES[cname]
        ys = [summary["configs"][cname]["trans_detection_rate"][lbl] * 100.0 for lbl in trans_levels]
        axes[0].plot(x_pos, ys, linestyle=ls, marker=mk, lw=2.0, markersize=6,
                     color=CONFIG_COLORS[cname], label=CONFIG_LABELS[cname])
    axes[0].set_xticks(x_pos)
    axes[0].set_xticklabels([f"{v:.2f}" for v in x_trans])
    axes[0].set_xlabel("Injected translation error Δd [m] (log-spaced labels)")
    axes[0].set_ylabel("Detection Rate / TPR [%]")
    axes[0].set_ylim(-3, 105)
    axes[0].set_title("Detection Rate vs Translation Error (Δd)")
    axes[0].axvline(4.5, color="gray", ls=":", lw=1.0, alpha=0.7)
    axes[0].text(4.6, 12, "Large offset\n(> e_max = 0.6 m)", fontsize=8, color="#555555")

    x_rot = [5, 10, 15, 30, 45]
    for cname in main_cfgs:
        ls, mk = CONFIG_STYLES[cname]
        ys = [summary["configs"][cname]["rot_detection_rate"][lbl] * 100.0 for lbl in rot_levels]
        axes[1].plot(x_rot, ys, linestyle=ls, marker=mk, lw=2.0, markersize=6,
                     color=CONFIG_COLORS[cname], label=CONFIG_LABELS[cname])
    axes[1].set_xticks(x_rot)
    axes[1].set_xlabel("Injected rotation error |Δθ| [deg]")
    axes[1].set_title("Detection Rate vs Rotation Error (|Δθ|)")
    handles, labels = axes[1].get_legend_handles_labels()
    fig.legend(handles, labels, loc="lower center", ncol=3, fontsize=8.3,
               framealpha=0.95, bbox_to_anchor=(0.5, -0.02))

    fig.tight_layout(rect=[0, 0.08, 1, 1])
    fig.savefig(os.path.join(args.fig_dir, "fig2_detection_rate_sweeps.png"), dpi=300)
    plt.close(fig)

    # === Figure 3: ROC Curves & Partial Overlap Along Heading ===
    fig, axes = plt.subplots(1, 2, figsize=(13.2, 5.0))
    for cname in main_cfgs:
        fpr_c, tpr_c, auc = roc_curves[cname]
        ls, _mk = CONFIG_STYLES[cname]
        axes[0].plot(fpr_c, tpr_c, linestyle=ls, lw=2.1, color=CONFIG_COLORS[cname],
                     label=f"{CONFIG_LABELS[cname]} (AUC={auc:.3f})")
    axes[0].plot([0, 1], [0, 1], color="#bbbbbb", ls="--", lw=1.0)
    axes[0].set_xlabel("False Positive Rate (FPR)")
    axes[0].set_ylabel("True Positive Rate (TPR)")
    axes[0].set_title("ROC Curves Across All Phase 1 Scenarios")
    axes[0].legend(loc="lower right", fontsize=7.6, framealpha=0.92)

    w = 0.16
    x_par = np.arange(len(par_levels))
    offsets = np.linspace(-0.32, 0.32, len(main_cfgs))
    for idx, cname in enumerate(main_cfgs):
        ys = [summary["configs"][cname]["partial_overlap_detection_rate"][lbl] * 100.0 for lbl in par_levels]
        axes[1].bar(x_par + offsets[idx], ys, width=w, color=CONFIG_COLORS[cname],
                    label=CONFIG_LABELS[cname])
    axes[1].set_xticks(x_par)
    axes[1].set_xticklabels(["0.15 m", "0.20 m", "0.30 m", "0.50 m"])
    axes[1].set_xlabel("Shift parallel to robot heading [m]")
    axes[1].set_ylabel("Detection Rate / TPR [%]")
    axes[1].set_ylim(0, 108)
    axes[1].set_title("Partial Overlap Along Heading (Hard Case)")
    axes[1].legend(loc="lower right", fontsize=7.4, framealpha=0.92)

    fig.tight_layout()
    fig.savefig(os.path.join(args.fig_dir, "fig3_roc_and_partial_overlap.png"), dpi=300)
    plt.close(fig)

    # === Figure 4: Ablation & C++ Runtime Latency ===
    abl_cfgs = [
        "ablation_sigma_005",
        "mrf_paper2019_als",
        "ablation_sigma_010",
        "ablation_voxel_005",
    ]
    abl_cfgs = [c for c in abl_cfgs if c in summary["configs"]]

    fig, axes = plt.subplots(1, 2, figsize=(13.2, 5.0))
    metrics_x = np.arange(3)
    w = 0.19
    offsets = np.linspace(-0.285, 0.285, len(abl_cfgs))
    for idx, cname in enumerate(abl_cfgs):
        c = summary["configs"][cname]
        vals = [
            c["overall"]["recall"] * 100.0,
            c["overall"]["fpr"] * 100.0,
            c["overall"]["f1"] * 100.0,
        ]
        short = cname.replace("mrf_paper2019_als", "σ=0.075, v=0.10 (default)") \
                     .replace("ablation_sigma_005", "σ=0.050, v=0.10") \
                     .replace("ablation_sigma_010", "σ=0.100, v=0.10") \
                     .replace("ablation_voxel_005", "σ=0.075, v=0.05")
        axes[0].bar(metrics_x + offsets[idx], vals, width=w, color=CONFIG_COLORS[cname], label=short)
    axes[0].set_xticks(metrics_x)
    axes[0].set_xticklabels(["Recall (TPR) [%]", "Overall FPR [%]", "F1 Score [%]"])
    axes[0].set_ylabel("Percentage [%]")
    axes[0].set_ylim(0, 108)
    axes[0].set_title("Parameter Ablation: σ_aligned & Voxel Size")
    axes[0].legend(loc="upper center", fontsize=8.0, ncol=2, framealpha=0.92)

    lat_ref = np.array([r["time_ms"] for r in rows_by_cfg["mrf_paper2019_als"]])
    lat_vox = np.array([r["time_ms"] for r in rows_by_cfg["ablation_voxel_005"]])
    lo = float(max(0.0, np.percentile(np.concatenate([lat_ref, lat_vox]), 0.1) - 0.1))
    hi = float(np.percentile(np.concatenate([lat_ref, lat_vox]), 99.5))
    axes[1].hist(lat_ref, bins=40, range=(lo, hi), alpha=0.68, color=CONFIG_COLORS["mrf_paper2019_als"],
                 label=f"voxel=0.10 m (mean={lat_ref.mean():.2f} ms, p95={np.percentile(lat_ref, 95):.2f} ms)")
    axes[1].hist(lat_vox, bins=40, range=(lo, hi), alpha=0.58, color=CONFIG_COLORS["ablation_voxel_005"],
                 label=f"voxel=0.05 m (mean={lat_vox.mean():.2f} ms, p95={np.percentile(lat_vox, 95):.2f} ms)")
    axes[1].set_xlim(lo, hi)
    axes[1].set_xlabel("C++ inference time per scan [ms] (Release -O3)")
    axes[1].set_ylabel("Number of evaluations")
    axes[1].set_title("C++ Runtime Distribution (~100× faster than 125 ms / 8 Hz budget)")
    axes[1].legend(loc="upper right", fontsize=8.0, framealpha=0.92)

    fig.tight_layout()
    fig.savefig(os.path.join(args.fig_dir, "fig4_ablation_and_runtime.png"), dpi=300)
    plt.close(fig)

    print(f"Saved 4 figures to {args.fig_dir}")


if __name__ == "__main__":
    main()
