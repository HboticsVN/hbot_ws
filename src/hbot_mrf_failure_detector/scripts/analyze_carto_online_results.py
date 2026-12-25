#!/usr/bin/env python3
"""Analyze online Cartographer Pure Localization + MRF-FCLV benchmark results and generate plots."""

import argparse
import csv
import json
import math
import os
from typing import Dict, Optional, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def load_csv(path: str) -> Dict[str, np.ndarray]:
    with open(path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        rows = list(reader)
    cols = {}
    for k in reader.fieldnames:
        cols[k] = np.array(
            [float(r[k]) if r[k] not in ("", "nan", "NaN") else np.nan for r in rows],
            dtype=float,
        )
    return cols


def load_events(path: str) -> Dict[str, dict]:
    with open(path, "r", encoding="utf-8") as f:
        evs = json.load(f)
    return {e["event"]: e for e in evs}


def wrap_rad(a: np.ndarray) -> np.ndarray:
    return np.arctan2(np.sin(a), np.cos(a))


def calibrate_gt_to_map(data: Dict[str, np.ndarray], ev: Dict[str, dict]) -> Tuple[Dict[str, np.ndarray], dict]:
    """Auto-calibrate exact 2D rigid T_map<-gt from stationary frames before normal_start."""
    ts = data["sim_time_s"]
    t_start = ev["calib_start"]["sim_time_s"] if "calib_start" in ev else float(ts[0])
    t_end = ev["normal_start"]["sim_time_s"]
    mask = (ts >= t_start) & (ts < t_end)
    valid = (
        mask
        & np.isfinite(data["amcl_x"]) & np.isfinite(data["amcl_y"]) & np.isfinite(data["amcl_yaw"])
        & np.isfinite(data["gt_x"]) & np.isfinite(data["gt_y"]) & np.isfinite(data["gt_yaw"])
    )
    if valid.sum() < 5:
        return data, {"n_calib": int(valid.sum()), "dx": 0.0, "dy": 0.0, "dyaw_deg": 0.0}

    # Drop first 25% of stationary frames to ensure Cartographer settled
    idx = np.where(valid)[0]
    idx = idx[len(idx) // 4 :]

    ax, ay, ayaw = data["amcl_x"][idx], data["amcl_y"][idx], data["amcl_yaw"][idx]
    gx, gy, gyaw = data["gt_x"][idx], data["gt_y"][idx], data["gt_yaw"][idx]

    dyaw_arr = wrap_rad(ayaw - gyaw)
    dyaw = float(np.arctan2(np.mean(np.sin(dyaw_arr)), np.mean(np.cos(dyaw_arr))))
    c, s = math.cos(dyaw), math.sin(dyaw)
    rgx = c * gx - s * gy
    rgy = s * gx + c * gy
    dx = float(np.mean(ax - rgx))
    dy = float(np.mean(ay - rgy))

    # Apply calibrated rigid transform to all rows
    out = dict(data)
    all_gx, all_gy, all_gyaw = data["gt_x"], data["gt_y"], data["gt_yaw"]
    cal_gx = dx + c * all_gx - s * all_gy
    cal_gy = dy + s * all_gx + c * all_gy
    cal_gyaw = wrap_rad(all_gyaw + dyaw)
    out["gt_x_cal"] = cal_gx
    out["gt_y_cal"] = cal_gy
    out["gt_yaw_cal"] = cal_gyaw
    out["pos_err_m"] = np.hypot(out["amcl_x"] - cal_gx, out["amcl_y"] - cal_gy)
    out["yaw_err_deg"] = np.abs(np.degrees(wrap_rad(out["amcl_yaw"] - cal_gyaw)))

    calib_info = {
        "n_calib": int(len(idx)),
        "dx_m": round(dx, 4),
        "dy_m": round(dy, 4),
        "dyaw_deg": round(math.degrees(dyaw), 3),
        "calib_pos_err_mean_m": round(float(np.nanmean(out["pos_err_m"][idx])), 4),
    }
    return out, calib_info


def first_hit_latency(ts: np.ndarray, vals: np.ndarray, t_start: float, t_end: float, target: int):
    m = (ts >= t_start) & (ts < t_end)
    tm, vm = ts[m], vals[m]
    hits = np.where(vm == target)[0]
    if len(hits) == 0:
        return None, None
    i = int(hits[0])
    return round(float(tm[i] - t_start), 3), i + 1


def detect_auto_reloc(
    ts: np.ndarray,
    pos_err: np.ndarray,
    yaw_err: np.ndarray,
    temporal_fail: np.ndarray,
    t_start: float,
    t_end: float,
    err_th: float = 0.15,
    yaw_th: float = 5.0,
    consec: int = 3,
    min_wait_s: float = 1.0,
) -> dict:
    """Check if Cartographer pulled pos_err < err_th (and yaw_err < yaw_th) for >= consec frames."""
    m = (ts >= t_start + min_wait_s) & (ts < t_end)
    tm, em, ym, fm = ts[m], pos_err[m], yaw_err[m], temporal_fail[m]
    if len(tm) == 0:
        return {
            "auto_relocalized": False, "auto_reloc_s": None, "mrf_clear_after_reloc_s": None,
            "auto_reloc_full": False, "auto_reloc_full_s": None, "mrf_clear_after_full_s": None,
        }

    def _find_run(cond_arr):
        ok_run = 0
        for i, ok in enumerate(cond_arr):
            if ok:
                ok_run += 1
                if ok_run >= consec:
                    return i - consec + 1
            else:
                ok_run = 0
        return None

    pos_idx = _find_run(np.isfinite(em) & (em < err_th))
    full_idx = _find_run(np.isfinite(em) & (em < err_th) & np.isfinite(ym) & (ym < yaw_th))

    res = {
        "auto_relocalized": pos_idx is not None,
        "auto_reloc_s": None,
        "mrf_clear_after_reloc_s": None,
        "auto_reloc_full": full_idx is not None,
        "auto_reloc_full_s": None,
        "mrf_clear_after_full_s": None,
    }
    if pos_idx is not None:
        t_reloc = float(tm[pos_idx])
        res["auto_reloc_s"] = round(t_reloc - t_start, 3)
        ch = np.where((tm >= t_reloc) & (fm == 0))[0]
        res["mrf_clear_after_reloc_s"] = round(float(tm[ch[0]] - t_reloc), 3) if len(ch) > 0 else None
    if full_idx is not None:
        t_full = float(tm[full_idx])
        res["auto_reloc_full_s"] = round(t_full - t_start, 3)
        ch = np.where((tm >= t_full) & (fm == 0))[0]
        res["mrf_clear_after_full_s"] = round(float(tm[ch[0]] - t_full), 3) if len(ch) > 0 else None
    return res


def summarize_kidnap(data: Dict[str, np.ndarray], t_start: float, t_end: float) -> dict:
    ts = data["sim_time_s"]
    m = (ts >= t_start) & (ts < t_end)
    m_after = (ts >= t_start + 0.5) & (ts < t_end)
    pe = data["pos_err_m"][m]
    ye = data["yaw_err_deg"][m]
    s_det, s_f = first_hit_latency(ts, data["single_is_failed"], t_start, t_end, 1)
    t_det, t_f = first_hit_latency(ts, data["temporal_is_failed"], t_start, t_end, 1)
    rel = detect_auto_reloc(ts, data["pos_err_m"], data["yaw_err_deg"], data["temporal_is_failed"], t_start, t_end)
    return {
        "frames": int(m.sum()),
        "duration_s": round(float(t_end - t_start), 2),
        "single_det_s": s_det,
        "single_det_frames": s_f,
        "temporal_det_s": t_det,
        "temporal_det_frames": t_f,
        "peak_pos_err_m": round(float(np.nanmax(pe)), 3) if len(pe) else None,
        "end_pos_err_m": round(float(pe[-1]), 3) if len(pe) else None,
        "min_pos_err_after_05s_m": round(float(np.nanmin(data["pos_err_m"][m_after])), 3) if m_after.any() else None,
        "peak_yaw_err_deg": round(float(np.nanmax(ye)), 2) if len(ye) else None,
        "end_yaw_err_deg": round(float(ye[-1]), 2) if len(ye) else None,
        **rel,
    }


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--in-dir", default="eval/mrf_fclv_carto")
    parser.add_argument("--fig-dir", required=True)
    args = parser.parse_args()

    os.makedirs(args.fig_dir, exist_ok=True)

    c1_raw = load_csv(os.path.join(args.in_dir, "c1_static_kidnap.csv"))
    c2_raw = load_csv(os.path.join(args.in_dir, "c2_clutter_drift.csv"))
    e1 = load_events(os.path.join(args.in_dir, "c1_events.json"))
    e2 = load_events(os.path.join(args.in_dir, "c2_events.json"))

    c1, cal1 = calibrate_gt_to_map(c1_raw, e1)
    c2, cal2 = calibrate_gt_to_map(c2_raw, e2)

    # C1 metrics
    t1 = c1["sim_time_s"]
    nm1 = (t1 >= e1["normal_start"]["sim_time_s"]) & (t1 <= e1["normal_end"]["sim_time_s"])
    k1_t = e1["kidnap_1_start"]["sim_time_s"]
    k2_t = e1["kidnap_2_start"]["sim_time_s"]
    end1_t = float(t1[-1])

    s_fp1 = int(np.nansum(c1["single_is_failed"][nm1] == 1))
    t_fp1 = int(np.nansum(c1["temporal_is_failed"][nm1] == 1))
    n1 = int(nm1.sum())

    c1_sum = {
        "calib": cal1,
        "total_rows": int(len(t1)),
        "normal_frames": n1,
        "normal_pos_err_mean_m": round(float(np.nanmean(c1["pos_err_m"][nm1])), 4),
        "normal_pos_err_p95_m": round(float(np.nanpercentile(c1["pos_err_m"][nm1], 95)), 4),
        "normal_yaw_err_mean_deg": round(float(np.nanmean(c1["yaw_err_deg"][nm1])), 2),
        "normal_yaw_err_max_deg": round(float(np.nanmax(c1["yaw_err_deg"][nm1])), 2),
        "normal_mean_residual_m": round(float(np.nanmean(c1["mean_residual"][nm1])), 4),
        "normal_reliability_mean": round(float(np.nanmean(c1["reliability"][nm1])), 4),
        "normal_single_fp": s_fp1,
        "normal_single_fpr_pct": round(100.0 * s_fp1 / max(n1, 1), 2),
        "normal_temporal_fp": t_fp1,
        "normal_temporal_fpr_pct": round(100.0 * t_fp1 / max(n1, 1), 2),
        "kidnap1": summarize_kidnap(c1, k1_t, k2_t),
        "kidnap2": summarize_kidnap(c1, k2_t, end1_t),
    }

    # C2 metrics
    t2 = c2["sim_time_s"]
    nm2 = (t2 >= e2["normal_start"]["sim_time_s"]) & (t2 <= e2["normal_end"]["sim_time_s"])
    sl0 = e2["slip_start"]["sim_time_s"]
    sl1 = e2["slip_end"]["sim_time_s"]
    end2_t = float(t2[-1])
    slm = (t2 >= sl0) & (t2 <= end2_t)

    s_fp2 = int(np.nansum(c2["single_is_failed"][nm2] == 1))
    t_fp2 = int(np.nansum(c2["temporal_is_failed"][nm2] == 1))
    n2 = int(nm2.sum())

    sl_s_hits = np.where(slm & (c2["single_is_failed"] == 1))[0]
    sl_t_hits = np.where(slm & (c2["temporal_is_failed"] == 1))[0]
    err_cross = np.where(slm & (c2["pos_err_m"] >= 0.20))[0]
    t_cross = float(t2[err_cross[0]]) if len(err_cross) > 0 else None
    rel2 = detect_auto_reloc(
        t2, c2["pos_err_m"], c2["yaw_err_deg"], c2["temporal_is_failed"], sl1, end2_t, min_wait_s=0.0
    )

    c2_sum = {
        "calib": cal2,
        "total_rows": int(len(t2)),
        "normal_frames": n2,
        "normal_pos_err_mean_m": round(float(np.nanmean(c2["pos_err_m"][nm2])), 4),
        "normal_pos_err_p95_m": round(float(np.nanpercentile(c2["pos_err_m"][nm2], 95)), 4),
        "normal_yaw_err_mean_deg": round(float(np.nanmean(c2["yaw_err_deg"][nm2])), 2),
        "normal_yaw_err_max_deg": round(float(np.nanmax(c2["yaw_err_deg"][nm2])), 2),
        "normal_mean_residual_m": round(float(np.nanmean(c2["mean_residual"][nm2])), 4),
        "normal_reliability_mean": round(float(np.nanmean(c2["reliability"][nm2])), 4),
        "normal_single_fp": s_fp2,
        "normal_single_fpr_pct": round(100.0 * s_fp2 / max(n2, 1), 2),
        "normal_temporal_fp": t_fp2,
        "normal_temporal_fpr_pct": round(100.0 * t_fp2 / max(n2, 1), 2),
        "slip_total_frames": int(slm.sum()),
        "slip_single_alarm_frames": int(len(sl_s_hits)),
        "slip_temporal_alarm_frames": int(len(sl_t_hits)),
        "slip_peak_pos_err_m": round(float(np.nanmax(c2["pos_err_m"][slm])), 3),
        "slip_peak_yaw_err_deg": round(float(np.nanmax(c2["yaw_err_deg"][slm])), 2),
        "slip_end_pos_err_m": round(float(c2["pos_err_m"][slm][-1]), 3),
        "slip_first_single_s": round(float(t2[sl_s_hits[0]] - sl0), 3) if len(sl_s_hits) > 0 else None,
        "slip_first_single_err_m": round(float(c2["pos_err_m"][sl_s_hits[0]]), 3) if len(sl_s_hits) > 0 else None,
        "slip_first_temporal_s": round(float(t2[sl_t_hits[0]] - sl0), 3) if len(sl_t_hits) > 0 else None,
        "slip_first_temporal_err_m": round(float(c2["pos_err_m"][sl_t_hits[0]]), 3) if len(sl_t_hits) > 0 else None,
        "slip_cross_020m_s": round(t_cross - sl0, 3) if t_cross is not None else None,
        "slip_lag_after_020m_s": (
            round(float(t2[sl_t_hits[0]] - t_cross), 3)
            if (len(sl_t_hits) > 0 and t_cross is not None) else None
        ),
        "slip_peak_p_fail": round(float(np.nanmax(c2["single_p_fail"][slm])), 4),
        "slip_min_reliability": round(float(np.nanmin(c2["reliability"][slm])), 4),
        "slip_missed": bool(len(sl_t_hits) == 0),
        **rel2,
    }

    summary = {"c1_static_kidnap": c1_sum, "c2_clutter_drift": c2_sum}
    out_json = os.path.join(args.in_dir, "carto_summary.json")
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    print(json.dumps(summary, indent=2))

    # Plot style
    plt.rcParams.update({
        "font.size": 9.5,
        "axes.grid": True,
        "grid.alpha": 0.25,
        "axes.spines.top": False,
        "axes.spines.right": False,
    })

    # === Figure m4_carto_static_kidnap.png ===
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11.2, 6.4), sharex=True)
    t0 = t1[0]
    ns1 = e1["normal_start"]["sim_time_s"] - t0
    ne1 = e1["normal_end"]["sim_time_s"] - t0
    kx1 = k1_t - t0
    kx2 = k2_t - t0

    ax1.axvspan(ns1, ne1, color="#dcfce7", alpha=0.55, label="Chạy bình thường (có cua gắt 90°)")
    ax1.plot(t1 - t0, c1["pos_err_m"], color="#dc2626", lw=1.8, label="Sai số vị trí Cartographer vs GT [m]")
    ax1.axhline(0.20, color="#64748b", ls=":", lw=1.0, label="Ngưỡng tham chiếu 0.20 m")
    ax1.axvline(kx1, color="#ea580c", ls="--", lw=1.3)
    ax1.axvline(kx2, color="#7c3aed", ls="--", lw=1.3)
    ymax1 = max(1.0, float(np.nanmax(c1["pos_err_m"])) * 1.15)
    ax1.set_ylim(0, ymax1)
    ax1.text(kx1 + 0.5, ymax1 * 0.87, "Kidnap #1\n(-0.65m, +0.10m, +28°)", color="#c2410c", fontsize=8.3, fontweight="bold")
    ax1.text(kx2 + 0.5, ymax1 * 0.87, "Kidnap #2\n(nhảy sang phòng Tây)", color="#6d28d9", fontsize=8.3, fontweight="bold")
    ax1.set_ylabel("Sai số vị trí [m]")
    ax1.set_title(
        f"Cartographer Pure Localization — Phòng tĩnh (C1): FP = {t_fp1}/{n1} ({c1_sum['normal_temporal_fpr_pct']:.1f}%) | "
        f"K1 det = {c1_sum['kidnap1']['temporal_det_s']}s | K2 det = {c1_sum['kidnap2']['temporal_det_s']}s",
        fontsize=10.5, fontweight="bold",
    )
    ax1.legend(loc="upper left", fontsize=8.2, framealpha=0.92)

    ax2.axvspan(ns1, ne1, color="#dcfce7", alpha=0.55)
    ax2.plot(t1 - t0, c1["single_p_fail"], color="#dc2626", lw=0.9, alpha=0.55, label="p_fail từng khung (single)")
    ax2.plot(t1 - t0, c1["reliability"], color="#1d4ed8", lw=2.0, label="Độ tin cậy r_t (temporal)")
    ax2.step(t1 - t0, c1["temporal_is_failed"] * 0.96, where="post", color="#16a34a", ls="--", lw=1.4, label="Cảnh báo temporal (0/1)")
    ax2.axhline(0.30, color="#1d4ed8", ls=":", lw=0.9, alpha=0.7)
    ax2.axvline(kx1, color="#ea580c", ls="--", lw=1.3)
    ax2.axvline(kx2, color="#7c3aed", ls="--", lw=1.3)

    # Annotate auto-reloc status
    k1r = c1_sum["kidnap1"]
    k2r = c1_sum["kidnap2"]
    if k1r["auto_reloc_full"]:
        k1_txt = (
            f"K1 tự kéo lại:\n"
            f"vị trí {k1r['auto_reloc_s']:.2f}s | góc {k1r['auto_reloc_full_s']:.2f}s\n"
            f"MRF tắt sau {k1r['mrf_clear_after_full_s']:.2f}s"
        )
    elif k1r["auto_relocalized"]:
        k1_txt = f"K1 kéo vị trí sau {k1r['auto_reloc_s']:.2f}s"
    else:
        k1_txt = f"K1 không tự kéo lại\n(sai số cuối {k1r['end_pos_err_m']}m)"

    if k2r["auto_reloc_full"]:
        k2_txt = f"K2 tự kéo lại sau {k2r['auto_reloc_full_s']:.2f}s"
    else:
        k2_txt = f"K2 không tự kéo lại\n(sai số cuối {k2r['end_pos_err_m']}m, {k2r['end_yaw_err_deg']:.0f}°)"
    ax2.text(kx1 + 0.6, 0.44, k1_txt, fontsize=7.9, color="#9a3412",
             bbox=dict(boxstyle="round,pad=0.25", fc="#fff7ed", ec="#fdba74", alpha=0.92))
    ax2.text(kx2 + 0.6, 0.44, k2_txt, fontsize=7.9, color="#5b21b6",
             bbox=dict(boxstyle="round,pad=0.25", fc="#f5f3ff", ec="#c4b5fd", alpha=0.92))

    ax2.set_xlabel("Thời gian mô phỏng [s]")
    ax2.set_ylabel("Xác suất / r_t")
    ax2.set_ylim(-0.05, 1.08)
    ax2.legend(loc="lower left", fontsize=8.2, framealpha=0.92)

    fig.tight_layout()
    p1 = os.path.join(args.fig_dir, "m4_carto_static_kidnap.png")
    fig.savefig(p1, dpi=220)
    plt.close(fig)

    # === Figure m4_carto_clutter_slip.png ===
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11.2, 6.4), sharex=True)
    t0b = t2[0]
    ns2 = e2["normal_start"]["sim_time_s"] - t0b
    ne2 = e2["normal_end"]["sim_time_s"] - t0b
    s0x = sl0 - t0b
    s1x = sl1 - t0b

    ax1.axvspan(ns2, ne2, color="#dcfce7", alpha=0.55, label="Chạy bình thường (18.2% vật cản lạ)")
    ax1.axvspan(s0x, s1x, color="#fef08a", alpha=0.55, label="Bơm trượt bánh dần (12 bước nhỏ)")
    ax1.plot(t2 - t0b, c2["pos_err_m"], color="#dc2626", lw=1.8, label="Sai số vị trí Cartographer vs GT [m]")
    ax1.axhline(0.20, color="#64748b", ls=":", lw=1.0, label="Ngưỡng tham chiếu 0.20 m")
    ymax2 = max(0.55, float(np.nanmax(c2["pos_err_m"])) * 1.25)
    ax1.set_ylim(0, ymax2)
    ax1.set_ylabel("Sai số vị trí [m]")
    det_lbl = (
        f"bắt ở {c2_sum['slip_first_temporal_err_m']:.3f}m ({c2_sum['slip_first_temporal_s']:.2f}s)"
        if not c2_sum["slip_missed"]
        else f"không báo (đỉnh sai số {c2_sum['slip_peak_pos_err_m']:.3f}m)"
    )
    ax1.set_title(
        f"Cartographer Pure Localization — Vật cản vừa 18.2% + Trượt dần (C2): "
        f"FP = {t_fp2}/{n2} ({c2_sum['normal_temporal_fpr_pct']:.1f}%) | Slip: {det_lbl}",
        fontsize=10.2, fontweight="bold",
    )
    ax1.legend(loc="upper left", fontsize=8.2, framealpha=0.92)

    ax2.axvspan(ns2, ne2, color="#dcfce7", alpha=0.55)
    ax2.axvspan(s0x, s1x, color="#fef08a", alpha=0.55)
    ax2.plot(t2 - t0b, c2["single_p_fail"], color="#dc2626", lw=0.9, alpha=0.55, label="p_fail từng khung (single)")
    ax2.plot(t2 - t0b, c2["reliability"], color="#1d4ed8", lw=2.0, label="Độ tin cậy r_t (temporal)")
    ax2.step(t2 - t0b, c2["temporal_is_failed"] * 0.96, where="post", color="#16a34a", ls="--", lw=1.4, label="Cảnh báo temporal (0/1)")
    ax2.axhline(0.30, color="#1d4ed8", ls=":", lw=0.9, alpha=0.7)
    ax2.set_xlabel("Thời gian mô phỏng [s]")
    ax2.set_ylabel("Xác suất / r_t")
    ax2.set_ylim(-0.05, 1.08)
    ax2.legend(loc="lower left", fontsize=8.2, framealpha=0.92)

    fig.tight_layout()
    p2 = os.path.join(args.fig_dir, "m4_carto_clutter_slip.png")
    fig.savefig(p2, dpi=220)
    plt.close(fig)

    print(f"Saved summary to {out_json}")
    print(f"Saved plots: {p1}, {p2}")


if __name__ == "__main__":
    main()
