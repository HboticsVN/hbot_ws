#!/usr/bin/env python3
"""Analyze Phase 3 online Gazebo + nav2_amcl + MRF-FCLV benchmark results and generate fig9-10."""

import argparse
import csv
import json
import os
from typing import Dict, List

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_csv(path: str) -> Dict[str, np.ndarray]:
    cols = {}
    with open(path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        rows = list(reader)
    for k in reader.fieldnames:
        cols[k] = np.array([float(r[k]) if r[k] not in ("", "nan") else np.nan for r in rows], dtype=float)
    return cols


def load_events(path: str) -> Dict[str, dict]:
    with open(path, "r", encoding="utf-8") as f:
        evs = json.load(f)
    return {e["event"]: e for e in evs}


def window_mask(ts: np.ndarray, t0: float, t1: float) -> np.ndarray:
    return (ts >= t0) & (ts <= t1)


def first_hit_latency(ts: np.ndarray, vals: np.ndarray, t_start: float, t_end: float, target: int):
    m = (ts >= t_start) & (ts <= t_end)
    tm, vm = ts[m], vals[m]
    hits = np.where(vm == target)[0]
    if len(hits) == 0:
        return None, None
    idx = int(hits[0])
    return float(tm[idx] - t_start), idx + 1


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--in-dir", default="eval/mrf_fclv_phase3")
    parser.add_argument("--fig-dir", required=True)
    args = parser.parse_args()

    os.makedirs(args.fig_dir, exist_ok=True)

    p3a = load_csv(os.path.join(args.in_dir, "p3a_static_kidnap.csv"))
    p3b = load_csv(os.path.join(args.in_dir, "p3b_clutter_drift.csv"))
    p3c = load_csv(os.path.join(args.in_dir, "p3c_slam_map.csv"))
    ea = load_events(os.path.join(args.in_dir, "p3a_events.json"))
    eb = load_events(os.path.join(args.in_dir, "p3b_events.json"))
    ec = load_events(os.path.join(args.in_dir, "p3c_events.json"))

    summary = {"p3a": {}, "p3b": {}, "p3c": {}}

    # P3-A metrics
    ta = p3a["sim_time_s"]
    nm = window_mask(ta, ea["normal_start"]["sim_time_s"], ea["normal_end"]["sim_time_s"])
    k1_t, r1_t = ea["kidnap_1_start"]["sim_time_s"], ea["relocalize_1"]["sim_time_s"]
    k2_t, r2_t = ea["kidnap_2_start"]["sim_time_s"], ea["relocalize_2"]["sim_time_s"]
    s_det1, s_det1_f = first_hit_latency(ta, p3a["single_is_failed"], k1_t, r1_t, 1)
    t_det1, t_det1_f = first_hit_latency(ta, p3a["temporal_is_failed"], k1_t, r1_t, 1)
    t_rec1, t_rec1_f = first_hit_latency(ta, p3a["temporal_is_failed"], r1_t, k2_t, 0)
    s_det2, s_det2_f = first_hit_latency(ta, p3a["single_is_failed"], k2_t, r2_t, 1)
    t_det2, t_det2_f = first_hit_latency(ta, p3a["temporal_is_failed"], k2_t, r2_t, 1)
    t_rec2, t_rec2_f = first_hit_latency(ta, p3a["temporal_is_failed"], r2_t, float(ta[-1]), 0)

    summary["p3a"] = {
        "normal_frames": int(nm.sum()),
        "normal_amcl_err_mean_m": float(np.nanmean(p3a["pos_err_m"][nm])),
        "normal_amcl_err_p95_m": float(np.nanpercentile(p3a["pos_err_m"][nm], 95)),
        "normal_single_fpr_pct": float(np.nanmean(p3a["single_is_failed"][nm]) * 100.0),
        "normal_temporal_fpr_pct": float(np.nanmean(p3a["temporal_is_failed"][nm]) * 100.0),
        "kidnap1_single_det_s": s_det1, "kidnap1_single_det_frames": s_det1_f,
        "kidnap1_temporal_det_s": t_det1, "kidnap1_temporal_det_frames": t_det1_f,
        "kidnap1_temporal_rec_s": t_rec1, "kidnap1_temporal_rec_frames": t_rec1_f,
        "kidnap2_single_det_s": s_det2, "kidnap2_single_det_frames": s_det2_f,
        "kidnap2_temporal_det_s": t_det2, "kidnap2_temporal_det_frames": t_det2_f,
        "kidnap2_temporal_rec_s": t_rec2, "kidnap2_temporal_rec_frames": t_rec2_f,
    }

    # P3-B metrics
    tb = p3b["sim_time_s"]
    nmb = window_mask(tb, eb["normal_start"]["sim_time_s"], eb["normal_end"]["sim_time_s"])
    sl0, sl1, rlb = eb["slip_start"]["sim_time_s"], eb["slip_end"]["sim_time_s"], eb["relocalize"]["sim_time_s"]
    sl_mask = (tb >= sl0) & (tb <= rlb)
    sl_s_hits = np.where(sl_mask & (p3b["single_is_failed"] == 1))[0]
    sl_t_hits = np.where(sl_mask & (p3b["temporal_is_failed"] == 1))[0]
    err_cross = np.where(sl_mask & (p3b["pos_err_m"] >= 0.20))[0]
    t_cross = float(tb[err_cross[0]]) if len(err_cross) > 0 else None
    t_rec_b, t_rec_b_f = first_hit_latency(tb, p3b["temporal_is_failed"], rlb, float(tb[-1]), 0)

    summary["p3b"] = {
        "normal_frames": int(nmb.sum()),
        "normal_amcl_err_mean_m": float(np.nanmean(p3b["pos_err_m"][nmb])),
        "normal_amcl_err_p95_m": float(np.nanpercentile(p3b["pos_err_m"][nmb], 95)),
        "normal_single_fpr_pct": float(np.nanmean(p3b["single_is_failed"][nmb]) * 100.0),
        "normal_temporal_fpr_pct": float(np.nanmean(p3b["temporal_is_failed"][nmb]) * 100.0),
        "slip_first_single_err_m": float(p3b["pos_err_m"][sl_s_hits[0]]) if len(sl_s_hits) > 0 else None,
        "slip_first_temporal_err_m": float(p3b["pos_err_m"][sl_t_hits[0]]) if len(sl_t_hits) > 0 else None,
        "slip_lag_after_020m_s": (float(tb[sl_t_hits[0]] - t_cross) if (len(sl_t_hits) > 0 and t_cross is not None) else None),
        "slip_peak_err_m": float(np.nanmax(p3b["pos_err_m"][sl_mask])),
        "slip_temporal_rec_s": t_rec_b, "slip_temporal_rec_frames": t_rec_b_f,
    }

    # P3-C metrics (real Cartographer/SLAM map hbot_house_sim.yaml)
    tc = p3c["sim_time_s"]
    nmc = window_mask(tc, ec["normal_start"]["sim_time_s"], ec["normal_end"]["sim_time_s"])
    bc_t, rlc_t = ec["bad_init_pose"]["sim_time_s"], ec["relocalize"]["sim_time_s"]
    c_det, c_det_f = first_hit_latency(tc, p3c["temporal_is_failed"], bc_t, rlc_t, 1)
    c_rec, c_rec_f = first_hit_latency(tc, p3c["temporal_is_failed"], rlc_t, float(tc[-1]), 0)
    summary["p3c"] = {
        "normal_frames": int(nmc.sum()),
        "normal_mean_residual_m": float(np.nanmean(p3c["mean_residual"][nmc])),
        "normal_reliability_mean": float(np.nanmean(p3c["reliability"][nmc])),
        "normal_single_fpr_pct": float(np.nanmean(p3c["single_is_failed"][nmc]) * 100.0),
        "normal_temporal_fpr_pct": float(np.nanmean(p3c["temporal_is_failed"][nmc]) * 100.0),
        "bad_pose_temporal_det_s": c_det, "bad_pose_temporal_det_frames": c_det_f,
        "bad_pose_temporal_rec_s": c_rec, "bad_pose_temporal_rec_frames": c_rec_f,
    }

    with open(os.path.join(args.in_dir, "phase3_summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    print(json.dumps(summary, indent=2))

    plt.rcParams.update({
        "font.size": 9.5,
        "axes.grid": True,
        "grid.alpha": 0.25,
        "axes.spines.top": False,
        "axes.spines.right": False,
    })

    # === Figure 9: Online AMCL Kidnapped Robot (P3-A) & Cluttered Wheel-Slip (P3-B) ===
    fig, axes = plt.subplots(2, 2, figsize=(13.6, 7.6), sharex="col")

    # P3-A top: position error
    t0a = ta[0]
    axes[0, 0].plot(ta - t0a, p3a["pos_err_m"], color="#dc2626", lw=1.8, label="AMCL vs GT pos error [m]")
    axes[0, 0].axhline(0.20, color="#666666", ls=":", lw=1.0, label="0.20 m ref")
    for lbl, evk, col in [("K1", "kidnap_1_start", "#ea580c"), ("R1", "relocalize_1", "#16a34a"),
                          ("K2", "kidnap_2_start", "#ea580c"), ("R2", "relocalize_2", "#16a34a")]:
        tx = ea[evk]["sim_time_s"] - t0a
        axes[0, 0].axvline(tx, color=col, ls="--", lw=1.1, alpha=0.8)
        axes[0, 0].text(tx + 0.4, axes[0, 0].get_ylim()[1] * 0.85 if axes[0, 0].get_ylim()[1] > 0.5 else 2.2,
                        lbl, color=col, fontsize=8.0, fontweight="bold")
    axes[0, 0].set_ylabel("Position error [m]")
    axes[0, 0].set_title("P3-A (Static GT map + nav2_amcl): 2 Kidnaps & Recoveries")
    axes[0, 0].legend(loc="upper left", fontsize=8.0, framealpha=0.92)

    # P3-A bottom: p_fail, r_t, temporal latch
    axes[1, 0].plot(ta - t0a, p3a["single_p_fail"], color="#dc2626", lw=0.8, alpha=0.5, label="Single-frame p_fail")
    axes[1, 0].plot(ta - t0a, p3a["reliability"], color="#1f77b4", lw=2.0, label="Reliability r_t")
    axes[1, 0].step(ta - t0a, p3a["temporal_is_failed"] * 0.96, where="post", color="#16a34a", ls="--", lw=1.3, label="Temporal alarm")
    for evk, col in [("kidnap_1_start", "#ea580c"), ("relocalize_1", "#16a34a"),
                     ("kidnap_2_start", "#ea580c"), ("relocalize_2", "#16a34a")]:
        axes[1, 0].axvline(ea[evk]["sim_time_s"] - t0a, color=col, ls="--", lw=1.1, alpha=0.8)
    axes[1, 0].set_xlabel("Time [s]")
    axes[1, 0].set_ylabel("Prob / r_t")
    axes[1, 0].set_ylim(-0.04, 1.06)
    axes[1, 0].legend(loc="center left", fontsize=8.0, framealpha=0.92)

    # P3-B top: position error under clutter + gradual slip
    t0b = tb[0]
    axes[0, 1].plot(tb - t0b, p3b["pos_err_m"], color="#dc2626", lw=1.8, label="AMCL vs GT pos error [m]")
    axes[0, 1].axhline(0.20, color="#666666", ls=":", lw=1.0, label="0.20 m ref")
    axes[0, 1].axvspan(sl0 - t0b, sl1 - t0b, color="#fbbf24", alpha=0.25, label="Wheel-slip injection")
    axes[0, 1].axvline(rlb - t0b, color="#16a34a", ls="--", lw=1.1, label="Relocalize")
    axes[0, 1].set_ylabel("Position error [m]")
    axes[0, 1].set_title("P3-B (Moderate Clutter 18.2% + nav2_amcl): Gradual Slip")
    axes[0, 1].legend(loc="upper left", fontsize=8.0, framealpha=0.92)

    # P3-B bottom: p_fail, r_t, temporal latch
    axes[1, 1].plot(tb - t0b, p3b["single_p_fail"], color="#dc2626", lw=0.8, alpha=0.5, label="Single-frame p_fail")
    axes[1, 1].plot(tb - t0b, p3b["reliability"], color="#1f77b4", lw=2.0, label="Reliability r_t")
    axes[1, 1].step(tb - t0b, p3b["temporal_is_failed"] * 0.96, where="post", color="#16a34a", ls="--", lw=1.3, label="Temporal alarm")
    axes[1, 1].axvspan(sl0 - t0b, sl1 - t0b, color="#fbbf24", alpha=0.25)
    axes[1, 1].axvline(rlb - t0b, color="#16a34a", ls="--", lw=1.1)
    axes[1, 1].set_xlabel("Time [s]")
    axes[1, 1].set_ylabel("Prob / r_t")
    axes[1, 1].set_ylim(-0.04, 1.06)
    axes[1, 1].legend(loc="center left", fontsize=8.0, framealpha=0.92)

    fig.tight_layout()
    fig.savefig(os.path.join(args.fig_dir, "fig9_phase3_online_amcl_kidnap_and_drift.png"), dpi=300)
    plt.close(fig)

    # === Figure 10: Real SLAM Map (P3-C) & Summary Latency/FPR ===
    fig, axes = plt.subplots(1, 2, figsize=(13.4, 4.9))
    t0c = tc[0]
    axes[0].plot(tc - t0c, p3c["reliability"], color="#1f77b4", lw=2.0, label="Reliability r_t")
    axes[0].plot(tc - t0c, p3c["single_p_fail"], color="#dc2626", lw=0.85, alpha=0.55, label="Single-frame p_fail")
    axes[0].step(tc - t0c, p3c["temporal_is_failed"] * 0.96, where="post", color="#16a34a", ls="--", lw=1.3, label="Temporal alarm")
    axes[0].axvline(bc_t - t0c, color="#ea580c", ls="--", lw=1.2, label="Bad /initialpose (+0.45m,+0.25m,20°)")
    axes[0].axvline(rlc_t - t0c, color="#16a34a", ls="--", lw=1.2, label="True /initialpose recovery")
    axes[0].set_xlabel("Time [s]")
    axes[0].set_ylabel("Prob / r_t")
    axes[0].set_ylim(-0.04, 1.06)
    axes[0].set_title("P3-C: Real SLAM Map (hbot_house_sim.yaml) + nav2_amcl")
    axes[0].legend(loc="lower left", fontsize=7.6, framealpha=0.92)

    labels = ["P3-A\nKidnap #1", "P3-A\nKidnap #2", "P3-C\nBad InitPose"]
    det_s = [
        summary["p3a"]["kidnap1_temporal_det_s"] or 0.0,
        summary["p3a"]["kidnap2_temporal_det_s"] or 0.0,
        summary["p3c"]["bad_pose_temporal_det_s"] or 0.0,
    ]
    rec_s = [
        summary["p3a"]["kidnap1_temporal_rec_s"] or 0.0,
        summary["p3a"]["kidnap2_temporal_rec_s"] or 0.0,
        summary["p3c"]["bad_pose_temporal_rec_s"] or 0.0,
    ]
    x = np.arange(len(labels))
    w = 0.34
    b1 = axes[1].bar(x - w / 2, det_s, width=w, color="#dc2626", label="Detection latency [s]")
    b2 = axes[1].bar(x + w / 2, rec_s, width=w, color="#16a34a", label="Recovery latency [s]")
    for b in list(b1) + list(b2):
        h = b.get_height()
        axes[1].text(b.get_x() + b.get_width() / 2, h + 0.03, f"{h:.2f}s", ha="center", va="bottom", fontsize=8.0)
    axes[1].set_xticks(x)
    axes[1].set_xticklabels(labels)
    axes[1].set_ylabel("Online Latency [s] (temporal alarm)")
    axes[1].set_ylim(0, 1.92)
    axes[1].set_title("Online Detection & Recovery Latency (8 Hz, tuned_safe)")
    axes[1].legend(loc="upper left", ncol=2, fontsize=8.2, framealpha=0.92)

    fig.tight_layout()
    fig.savefig(os.path.join(args.fig_dir, "fig10_phase3_slam_map_and_summary.png"), dpi=300)
    plt.close(fig)

    print(f"Saved fig9 & fig10 to {args.fig_dir}")


if __name__ == "__main__":
    main()
