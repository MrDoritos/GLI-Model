"""Modular benchmark comparing all steering solvers/trackers & two-pass fusion.

Runs on existing local dashcam trios (anonymized labels in output):
  - EllipticalBadgeSolver + OctagonDotSolver (3D column normal per clip)
  - StaticDashAnchor (camera-mount bump vs steering-column drift)
  - EmblemCorrTracker (shift-immune baseline)
  - PolarFFTTracker (self-centered 3D-plane 1D FFT)
  - OctagonDotTracker (8 bezel dots, mod 45 deg precision phase)
  - WheelLKFlowTracker (radial-filtered median angular optical flow)
  - TwoPassSteeringFusion (vision-only AND vision + kinematic bicycle prior)
"""
from __future__ import annotations

import csv
import glob
import json
import math
import os
import sys
import time
from pathlib import Path
from typing import Dict, List, Tuple

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

TOOLS_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(TOOLS_DIR))

from camera_calibration import build_rectilinear_map, load_interior_camera
from steering_trackers import PlaneModel, TrackerObs
from steering_trackers.emblem_tracker import EmblemCorrTracker
from steering_trackers.fusion_solver import TwoPassSteeringFusion
from steering_trackers.lk_flow_tracker import WheelLKFlowTracker
from steering_trackers.octagon_tracker import OctagonDotTracker
from steering_trackers.plane_solvers import EllipticalBadgeSolver, OctagonDotSolver, StaticDashAnchor, detect_bezel_dots
from steering_trackers.polar_fft_tracker import PolarFFTTracker

CLIPS = [
    ("clip_highway_curves", "dashcam_session_e", 42.0),
    ("clip_left_turn_a",    "dashcam_session_c", 58.0),
    ("clip_left_turn_b",    "dashcam_session_d", 1.0),
    ("clip_city_turns",     "dashcam_session_b", 25.0),
]

OUT_DIR = Path("tmp/steer_bench")
OUT_DIR.mkdir(parents=True, exist_ok=True)


def make_pinhole_K(w: int, h: int, hfov_deg: float) -> np.ndarray:
    f = (w * 0.5) / math.tan(math.radians(hfov_deg * 0.5))
    return np.array([[f, 0.0, w * 0.5], [0.0, f, h * 0.5], [0.0, 0.0, 1.0]], dtype=np.float64)


def corr_safe(a: np.ndarray, b: np.ndarray) -> float:
    m = np.isfinite(a) & np.isfinite(b)
    if int(m.sum()) < 15:
        return float("nan")
    aa, bb = a[m], b[m]
    if np.std(aa) < 1e-6 or np.std(bb) < 1e-6:
        return float("nan")
    return float(np.corrcoef(aa, bb)[0, 1])


def metrics(arr: np.ndarray, yaw: np.ndarray, spd: np.ndarray) -> Dict[str, object]:
    v = np.isfinite(arr)
    cov = 100.0 * float(v.mean()) if len(arr) else 0.0
    curv = np.where(spd > 3.0, yaw / np.maximum(spd, 3.0), np.nan)
    cy = corr_safe(arr, yaw)
    cc = corr_safe(arr, curv)
    sm = v & (np.abs(yaw) < 1.5) & (spd > 3.0)
    jit = float(np.std(np.diff(arr[sm]))) if int(sm.sum()) > 15 else float("nan")
    return {
        "cov": round(cov, 1),
        "r_yaw": round(cy, 3) if np.isfinite(cy) else None,
        "r_curv": round(cc, 3) if np.isfinite(cc) else None,
        "jit": round(jit, 2) if np.isfinite(jit) else None,
        "rng": [round(float(np.nanmin(arr)), 1), round(float(np.nanmax(arr)), 1)] if v.any() else None,
    }


def main() -> None:
    cam = load_interior_camera()
    assert cam is not None
    HFOV, PITCH_CAM = 92.0, -14.0
    LW, LH = 960, 540
    HW, HH = 1920, 1080
    mx_lo, my_lo = build_rectilinear_map(cam, (2560, 1440), (LW, LH), hfov_deg=HFOV, yaw_deg=0.0, pitch_deg=PITCH_CAM)
    mx_hi, my_hi = build_rectilinear_map(cam, (2560, 1440), (HW, HH), hfov_deg=HFOV, yaw_deg=0.0, pitch_deg=PITCH_CAM)
    K_lo = make_pinhole_K(LW, LH, HFOV)
    K_hi = make_pinhole_K(HW, HH, HFOV)

    # Tiny ROI slice LUT for 2K bezel dots (blazing fast: ~0.2 ms/frame instead of full 2K remap!)
    HX0, HY0, HX1, HY1 = 820, 620, 1300, 880
    mx_hub = mx_hi[HY0:HY1, HX0:HX1].copy()
    my_hub = my_hi[HY0:HY1, HX0:HX1].copy()

    badge_solver = EllipticalBadgeSolver(approx_norm=(0.54, 0.69))
    oct_solver_hi = OctagonDotSolver(K_hi)
    fuser = TwoPassSteeringFusion()

    summary: Dict[str, object] = {}
    plot_items = []
    timings_ms = {k: [] for k in ["remap_lo", "remap_hub2k", "dash_anchor", "badge_hub", "emblem_rect", "polar_fft", "octagon_dots", "lk_flow", "pass2_fuse"]}

    print("=== MODULAR STEERING TRACKER BENCHMARK (5 Hz, 4 clips) ===")
    for lbl, folder, ref_t in CLIPS:
        ip = glob.glob(f"simulation/tmp/dashcam/{folder}/*I.MP4")[0]
        rows = list(csv.DictReader(open(f"simulation/tmp/dashcam/{folder}/processed/telemetry_cv.csv")))
        ts = np.array([float(r["t_s"]) for r in rows])
        yaw = np.array([float(r["yaw_rate_vis_dps"]) if r["yaw_rate_vis_dps"] else np.nan for r in rows])
        spd = np.array([float(r["speed_ms"]) if r["speed_ms"] else 0.0 for r in rows])
        base_steer = np.array([float(r["steer_angle_deg"]) if r["steer_angle_deg"] else np.nan for r in rows])

        cap = cv2.VideoCapture(ip)
        fps = cap.get(cv2.CAP_PROP_FPS)
        total = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))

        # Load 5 Hz grayscale frames (both 960x540 + 2K hub ROI!)
        lo_frames, hub2k_frames = [], []
        fi = 0
        for r in rows:
            tgt = max(0, min(total - 1, int(round(float(r["t_s"]) * fps))))
            while fi < tgt:
                cap.grab()
                fi += 1
            ok, fr = cap.read()
            fi += 1
            if not ok:
                break
            g = cv2.cvtColor(fr, cv2.COLOR_BGR2GRAY)
            t0 = time.perf_counter()
            lo_frames.append(cv2.remap(g, mx_lo, my_lo, cv2.INTER_LINEAR))
            timings_ms["remap_lo"].append((time.perf_counter() - t0) * 1000.0)
            t0 = time.perf_counter()
            hub2k_frames.append(cv2.remap(g, mx_hub, my_hub, cv2.INTER_LINEAR))
            timings_ms["remap_hub2k"].append((time.perf_counter() - t0) * 1000.0)
        cap.release()

        n = len(lo_frames)
        ts, yaw, spd, base_steer = ts[:n], yaw[:n], spd[:n], base_steer[:n]
        ref_i = int(np.argmin(np.abs(ts - ref_t)))

        # Locate reference hub ellipse on 960x540 AND solve exact 3D plane from 8 bezel dots (3 sample frames!)
        ref_badge = badge_solver.locate(lo_frames[ref_i])
        if ref_badge is None:
            ref_cx, ref_cy, ref_mw, ref_mh = 528.0, 371.0, 58.0, 24.0
        else:
            ref_cx, ref_cy, ref_mw, ref_mh = ref_badge

        # Gather dots from 5 evenly-spaced frames around the clip to solve rock-solid 3D plane normal
        sample_idxs = [ref_i, n // 6, n // 2, (5 * n) // 6]
        dot_sets = []
        for si in sample_idxs:
            b = badge_solver.locate(lo_frames[si], prev_xy=(ref_cx, ref_cy))
            hc = (b[0] * 2.0 - HX0, b[1] * 2.0 - HY0) if b else (ref_cx * 2.0 - HX0, ref_cy * 2.0 - HY0)
            ds = detect_bezel_dots(hub2k_frames[si], hc, rx=ref_mw, ry=ref_mh)
            if len(ds) >= 5:
                # Convert to full 2K coordinates
                dot_sets.append(ds + np.array([HX0, HY0], dtype=np.float64))

        plane_hi = oct_solver_hi.solve(dot_sets, (ref_cx * 2.0, ref_cy * 2.0))
        if plane_hi is not None and plane_hi.ang_rms_deg <= 3.5 and plane_hi.r_std_pct <= 4.0:
            plane_lo = PlaneModel(
                pitch_deg=plane_hi.pitch_deg, yaw_deg=plane_hi.yaw_deg,
                cx=ref_cx, cy=ref_cy, K_cam=K_lo,
                ang_rms_deg=plane_hi.ang_rms_deg, r_std_pct=plane_hi.r_std_pct,
                source="octagon_dots",
            )
        else:
            est_p = -math.degrees(math.acos(max(0.15, min(0.99, ref_mh / max(ref_mw, 1.0)))))
            plane_lo = PlaneModel(pitch_deg=est_p, yaw_deg=0.0, cx=ref_cx, cy=ref_cy, K_cam=K_lo, source="badge_ellipse")
            plane_hi = PlaneModel(pitch_deg=est_p, yaw_deg=0.0, cx=ref_cx * 2.0, cy=ref_cy * 2.0, K_cam=K_hi, source="badge_ellipse")

        # Initialize modular trackers
        dash_anchor = StaticDashAnchor(lo_frames[ref_i])
        trk_emb = EmblemCorrTracker(lo_frames[ref_i], int(round(ref_cx)), int(round(ref_cy)), radius=28, coarse_step=6, continuity_penalty=0.10)
        trk_pol = PolarFFTTracker(lo_frames[ref_i], plane_lo, out_sz=280, scale_px=900.0, r_in_frac=0.05, r_out_frac=0.42, continuity_penalty=0.08)
        trk_oct = OctagonDotTracker(plane_hi, scale_px=1550.0, out_sz=420)
        trk_lk = WheelLKFlowTracker(trk_pol.ref_warp, r_in_frac=0.06, r_out_frac=0.40)

        emb_obs: List[TrackerObs] = []
        pol_obs: List[TrackerObs] = []
        oct_obs: List[TrackerObs] = []
        lk_obs: List[TrackerObs] = []
        dash_shifts = np.zeros((n, 2), dtype=np.float64)
        hub_shifts = np.zeros((n, 2), dtype=np.float64)

        last_hub = (ref_cx, ref_cy)
        for i in range(n):
            g_lo = lo_frames[i]
            g_h = hub2k_frames[i]

            t0 = time.perf_counter()
            dx_d, dy_d, _ = dash_anchor.measure_shift(g_lo)
            timings_ms["dash_anchor"].append((time.perf_counter() - t0) * 1000.0)
            dash_shifts[i] = (dx_d, dy_d)

            # Measure live VW badge hub strictly for drift diagnostics (keep warp hub locked to ref+dash_shift so Canny jitter never shakes the 3D plane!)
            t0 = time.perf_counter()
            b = badge_solver.locate(g_lo, prev_xy=(ref_cx + dx_d, ref_cy + dy_d))
            timings_ms["badge_hub"].append((time.perf_counter() - t0) * 1000.0)
            meas_hub = (b[0], b[1]) if b is not None else (ref_cx + dx_d, ref_cy + dy_d)
            hub_shifts[i] = (meas_hub[0] - ref_cx, meas_hub[1] - ref_cy)
            # Only re-center if camera mount actually shifted > 3 px!
            if math.hypot(dx_d, dy_d) > 3.0:
                last_hub = (ref_cx + dx_d, ref_cy + dy_d)
            else:
                last_hub = (ref_cx, ref_cy)

            t0 = time.perf_counter()
            emb_obs.append(trk_emb.track(g_lo))
            timings_ms["emblem_rect"].append((time.perf_counter() - t0) * 1000.0)

            t0 = time.perf_counter()
            po, warp_img = trk_pol.track(g_lo, hub_xy=last_hub)
            timings_ms["polar_fft"].append((time.perf_counter() - t0) * 1000.0)
            pol_obs.append(po)

            t0 = time.perf_counter()
            lo_lk = trk_lk.track(warp_img)
            timings_ms["lk_flow"].append((time.perf_counter() - t0) * 1000.0)
            lk_obs.append(lo_lk)

            # Offset hub coordinates into full 2K frame for octagon plane solver!
            t0 = time.perf_counter()
            hub_roi_xy = (last_hub[0] * 2.0 - HX0, last_hub[1] * 2.0 - HY0)
            ds = detect_bezel_dots(g_h, hub_roi_xy, rx=ref_mw, ry=ref_mh)
            if len(ds) >= 4:
                ds_full = ds + np.array([HX0, HY0], dtype=np.float64)
                out_p = trk_oct._phase_from_dots(ds_full, (last_hub[0] * 2.0, last_hub[1] * 2.0))
                if out_p is not None:
                    ph, coh, arms, rstd = out_p
                    if trk_oct.ref_phase is None:
                        trk_oct.ref_phase = ph
                    rel = ((ph - trk_oct.ref_phase + 22.5) % 45.0) - 22.5
                    cf = float(np.clip(coh * (len(ds) / 7.0) * math.exp(-0.10 * arms), 0.0, 1.0))
                    if trk_oct.last_unwrapped is not None and cf >= 0.35:
                        u_ang = trk_oct.last_unwrapped + (((rel - trk_oct.last_unwrapped + 22.5) % 45.0) - 22.5)
                        trk_oct.last_unwrapped = u_ang
                    else:
                        u_ang = None
                    oct_obs.append(TrackerObs(u_ang, cf, hub_xy=(last_hub[0] * 2.0, last_hub[1] * 2.0),
                                              aux={"n_dots": float(len(ds)), "phase_mod45": rel, "ang_rms_deg": arms, "r_std_pct": rstd}))
                else:
                    oct_obs.append(TrackerObs(None, 0.0, aux={"n_dots": float(len(ds))}))
            else:
                oct_obs.append(TrackerObs(None, 0.0, aux={"n_dots": float(len(ds))}))
            timings_ms["octagon_dots"].append((time.perf_counter() - t0) * 1000.0)

        # Pass 2: Both vision-only AND vision + kinematic prior!
        t0 = time.perf_counter()
        fus_vis = fuser.fuse(emb_obs, pol_obs, oct_obs, lk_obs, dash_shifts, hub_shifts, yaw, spd, use_kinematic_prior=False)
        fus_kin = fuser.fuse(emb_obs, pol_obs, oct_obs, lk_obs, dash_shifts, hub_shifts, yaw, spd, use_kinematic_prior=True)
        timings_ms["pass2_fuse"].append((time.perf_counter() - t0) * 1000.0 / max(n, 1))

        # Auto-zero individual series for apples-to-apples stats
        straight = np.isfinite(yaw) & (np.abs(yaw) < 1.5) & (spd > 3.0)
        def to_z(obs_list):
            a = np.array([np.nan if o.angle_deg is None else o.angle_deg for o in obs_list], dtype=np.float64)
            m = np.isfinite(a) & straight
            if int(m.sum()) >= 10: a -= float(np.median(a[m]))
            return a

        z_base = base_steer.copy()
        if int((np.isfinite(z_base) & straight).sum()) >= 10:
            z_base -= float(np.median(z_base[np.isfinite(z_base) & straight]))
        z_emb = to_z(emb_obs)
        z_pol = to_z(pol_obs)
        z_lk = to_z(lk_obs)
        z_oct = fus_vis.octagon_unwrapped

        oct_n_avg = float(np.mean([o.aux.get("n_dots", 0.0) for o in oct_obs]))
        oct_rms_vals = [o.aux["ang_rms_deg"] for o in oct_obs if "ang_rms_deg" in o.aux]
        oct_rms_med = float(np.median(oct_rms_vals)) if oct_rms_vals else float("nan")
        print(f"\n[{lbl}] plane={plane_lo.source} (pitch={plane_lo.pitch_deg:+.1f}°, yaw={plane_lo.yaw_deg:+.1f}°, ang_RMS={plane_lo.ang_rms_deg:.2f}°, r_std={plane_lo.r_std_pct:.2f}%) | dots/f={oct_n_avg:.1f} med_rms={oct_rms_med:.2f}° | drift dash={fus_vis.dash_shift_max_px:.1f}px rel={fus_vis.wheel_rel_shift_max_px:.1f}px")

        clip_stats = {}
        for nm, arr in [
            ("baseline_csv", z_base),
            ("emblem_rect", z_emb),
            ("polar_fft", z_pol),
            ("octagon_unw", z_oct),
            ("lk_flow", z_lk),
            ("fusion_vision", fus_vis.angles_deg),
            ("fusion_vis+kin", fus_kin.angles_deg),
        ]:
            st = metrics(arr, yaw, spd)
            clip_stats[nm] = st
            print(f"  {nm:15s}: cov={st['cov']:5.1f}% | r_yaw={str(st['r_yaw']):>6s} | r_curv={str(st['r_curv']):>6s} | jit={str(st['jit']):>5s}° | rng={st['rng']}")

        summary[lbl] = {
            "plane": {
                "source": plane_lo.source,
                "pitch_deg": round(plane_lo.pitch_deg, 2),
                "yaw_deg": round(plane_lo.yaw_deg, 2),
                "ang_rms_deg": round(plane_lo.ang_rms_deg, 2),
                "r_std_pct": round(plane_lo.r_std_pct, 2),
            },
            "drift": {
                "dash_p95_px": fus_vis.dash_shift_max_px,
                "wheel_rel_p95_px": fus_vis.wheel_rel_shift_max_px,
                "camera_bump": fus_vis.camera_bump_flag,
                "column_shift": fus_vis.column_shift_flag,
            },
            "metrics": clip_stats,
        }
        plot_items.append((lbl, ts, yaw, z_base, z_pol, z_oct, fus_vis.angles_deg, fus_kin.angles_deg))

    # Print average timing breakdown
    print("\n=== TIMING BREAKDOWN (mean ms / frame) ===")
    t_summary = {}
    for k, vs in timings_ms.items():
        if not vs: continue
        mv = float(np.mean(vs))
        t_summary[k] = round(mv, 3)
        print(f"  {k:14s}: {mv:6.2f} ms")
    summary["timing_ms"] = t_summary

    with open(OUT_DIR / "modular_benchmark.json", "w") as f:
        json.dump(summary, f, indent=2)

    # Save crisp 4-clip comparison chart
    fig, axes = plt.subplots(4, 1, figsize=(13.5, 11.0), facecolor="#0d1117")
    for ax, (lbl, ts, yaw, zb, zp, zo, fv, fk) in zip(axes, plot_items):
        ax.set_facecolor("#161b22")
        ax2 = ax.twinx()
        ax2.fill_between(ts, 0, yaw, color="#6e7681", alpha=0.20, label="Visual Yaw (dps)")
        ax2.set_ylabel("Yaw dps", color="#8b949e", fontsize=8)
        ax2.tick_params(colors="#8b949e", labelsize=7)
        ax.plot(ts, zb, color="#8b949e", lw=1.0, ls="--", label="baseline_csv")
        ax.plot(ts, zp, color="#39c5cf", lw=1.2, alpha=0.85, label="polar_fft (self-centered)")
        ax.plot(ts, zo, ".", color="#f0883e", ms=3.0, alpha=0.75, label="octagon_unw (8 dots)")
        ax.plot(ts, fv, color="#3fb950", lw=1.9, label="fusion_vision")
        ax.plot(ts, fk, color="#58a6ff", lw=1.6, ls="-.", label="fusion_vis+kin")
        ax.set_title(lbl, color="#e6edf3", fontsize=10, loc="left")
        ax.set_ylabel("Steer deg", color="#e6edf3", fontsize=8)
        ax.tick_params(colors="#8b949e", labelsize=8)
        for sp in ax.spines.values(): sp.set_color("#30363d")
        if ax is axes[0]:
            ax.legend(loc="upper right", ncol=5, fontsize=7.5, facecolor="#0d1117", edgecolor="#30363d", labelcolor="#e6edf3")
    axes[-1].set_xlabel("Time (s)", color="#8b949e", fontsize=9)
    fig.suptitle("Modular Steering Trackers + 8-Dot Octagon Solver + Two-Pass RTS Fusion",
                 color="#ffffff", fontsize=12.5, fontweight="bold")
    plt.tight_layout()
    out_png = OUT_DIR / "modular_benchmark.png"
    fig.savefig(out_png, dpi=140, facecolor="#0d1117", bbox_inches="tight")
    print("\nSaved JSON & PNG ->", out_png)


if __name__ == "__main__":
    main()
