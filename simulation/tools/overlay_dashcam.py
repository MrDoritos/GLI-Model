"""Render a synchronized multi-camera HUD telemetry overlay MP4 from a processed
Viofo A329S dashcam trio (manifest.json + telemetry.csv).

Supports partial renders (--start / --duration), optional PiP cameras, audio track
selection, live mini GPS track map, voltage & audio level bars, event badges, and
automatically displays future optional columns if present (steer_angle_deg,
horizon_pitch_deg, horizon_roll_deg, obd_rpm, obd_boost_psi).

Usage:
    python3 tools/overlay_dashcam.py --trio-dir tmp/dashcam/dashcam_session_a \
        --start 100 --duration 20 --out tmp/dashcam/dashcam_session_a/processed/overlay_preview.mp4
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import subprocess
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import numpy as np


def _to_float(val: Any) -> Optional[float]:
    if val is None or val == "":
        return None
    try:
        v = float(val)
        return v if math.isfinite(v) else None
    except ValueError:
        return None


def load_telemetry(csv_path: Path) -> Tuple[List[float], List[Dict[str, Any]]]:
    rows: List[Dict[str, Any]] = []
    ts: List[float] = []
    with open(csv_path, "r", encoding="utf-8") as f:
        for raw in csv.DictReader(f):
            t = _to_float(raw.get("t_s"))
            if t is None:
                continue
            parsed: Dict[str, Any] = dict(raw)
            parsed["_t"] = t
            for k, v in raw.items():
                if k in ("utc_iso",):
                    continue
                parsed[k] = _to_float(v)
            rows.append(parsed)
            ts.append(t)
    return ts, rows


def interp_sample(ts: List[float], rows: List[Dict[str, Any]], t: float) -> Dict[str, Any]:
    if not rows:
        return {}
    if t <= ts[0]:
        return rows[0]
    if t >= ts[-1]:
        return rows[-1]
    # Binary search
    lo, hi = 0, len(ts) - 1
    while lo + 1 < hi:
        mid = (lo + hi) // 2
        if ts[mid] <= t:
            lo = mid
        else:
            hi = mid
    a, b = rows[lo], rows[hi]
    dt = ts[hi] - ts[lo]
    alpha = (t - ts[lo]) / dt if dt > 0 else 0.0
    out: Dict[str, Any] = {
        "utc_iso": a.get("utc_iso", ""),
        "gps_stale": a.get("gps_stale", 0),
        "front_flags": a.get("front_flags", ""),
        "interior_flags": a.get("interior_flags", ""),
        "rear_flags": a.get("rear_flags", ""),
    }
    for k in a.keys():
        if k in ("_t", "utc_iso", "gps_stale", "gps_active", "front_flags", "interior_flags", "rear_flags"):
            continue
        va, vb = a.get(k), b.get(k)
        if isinstance(va, float) and isinstance(vb, float):
            out[k] = va + (vb - va) * alpha
        else:
            out[k] = va if va is not None else vb
    return out


def discover_trio(trio_dir: Path) -> Tuple[Optional[Path], Optional[Path], Optional[Path]]:
    front = interior = rear = None
    for p in sorted(trio_dir.iterdir()):
        if not p.is_file() or p.suffix.lower() != ".mp4":
            continue
        stem = p.stem.upper()
        if stem.endswith("F"):
            front = p
        elif stem.endswith("I"):
            interior = p
        elif stem.endswith("R"):
            rear = p
    return front, interior, rear


def build_track_map_base(
    rows: List[Dict[str, Any]], map_w: int, map_h: int
) -> Tuple[Optional[np.ndarray], Optional[Tuple[float, float, float, float]]]:
    pts = [
        (r["east_m"], r["north_m"])
        for r in rows
        if isinstance(r.get("east_m"), float) and isinstance(r.get("north_m"), float)
    ]
    if len(pts) < 2:
        return None, None
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)
    pad = max(12.0, 0.12 * max(max_x - min_x, max_y - min_y))
    min_x -= pad
    max_x += pad
    min_y -= pad
    max_y += pad
    span = max(max_x - min_x, max_y - min_y, 1.0)
    cx = 0.5 * (min_x + max_x)
    cy = 0.5 * (min_y + max_y)
    scale = (min(map_w, map_h) - 20) / span

    def proj(e: float, n: float) -> Tuple[int, int]:
        px = int(round(map_w * 0.5 + (e - cx) * scale))
        py = int(round(map_h * 0.5 - (n - cy) * scale))
        return px, py

    base = np.full((map_h, map_w, 3), 20, dtype=np.uint8)
    poly = np.array([proj(e, n) for e, n in pts], dtype=np.int32)
    cv2.polylines(base, [poly], False, (95, 115, 140), 2, cv2.LINE_AA)
    cv2.circle(base, proj(pts[0][0], pts[0][1]), 4, (80, 220, 120), -1, cv2.LINE_AA)
    return base, (cx, cy, scale, 0.0)


def draw_panel(img: np.ndarray, x0: int, y0: int, x1: int, y1: int, alpha: float = 0.62) -> None:
    roi = img[y0:y1, x0:x1]
    overlay = np.full_like(roi, (14, 18, 24))
    cv2.addWeighted(overlay, alpha, roi, 1.0 - alpha, 0, dst=roi)
    cv2.rectangle(img, (x0, y0), (x1, y1), (75, 92, 115), 1, cv2.LINE_AA)


def draw_bar(
    img: np.ndarray,
    x: int,
    y: int,
    w: int,
    h: int,
    frac: float,
    color: Tuple[int, int, int],
    label: str,
    val_txt: str,
) -> None:
    frac = max(0.0, min(1.0, frac))
    cv2.rectangle(img, (x, y), (x + w, y + h), (42, 50, 62), -1)
    fill_w = int(round(w * frac))
    if fill_w > 0:
        cv2.rectangle(img, (x, y), (x + fill_w, y + h), color, -1)
    cv2.rectangle(img, (x, y), (x + w, y + h), (105, 120, 140), 1)
    cv2.putText(img, label, (x, y - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (190, 204, 220), 1, cv2.LINE_AA)
    cv2.putText(img, val_txt, (x + w - 58, y - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.40, (240, 245, 250), 1, cv2.LINE_AA)


def draw_steering_dial(
    img: np.ndarray, cx: int, cy: int, r: int, angle_deg: Optional[float], conf: Optional[float]
) -> None:
    """Draw a compact rotating steering wheel dial (left = +CCW on screen, right = -CW)."""
    ok = isinstance(angle_deg, float)
    ring_col = (100, 225, 255) if ok else (90, 95, 110)
    cv2.circle(img, (cx, cy), r, ring_col, 2, cv2.LINE_AA)
    cv2.circle(img, (cx, cy), 4, (220, 230, 240), -1, cv2.LINE_AA)
    # Neutral top tick
    cv2.line(img, (cx, cy - r - 4), (cx, cy - r + 4), (160, 175, 195), 1, cv2.LINE_AA)
    if ok:
        assert angle_deg is not None
        # Convert driver POV (+left = CCW) to screen vector from 12 o'clock
        rad = math.radians(angle_deg)
        for base_deg, col, thick in ((0.0, (80, 225, 255), 3), (90.0, (190, 205, 220), 2), (270.0, (190, 205, 220), 2)):
            a = math.radians(base_deg) + rad
            ex = int(round(cx - math.sin(a) * (r - 2)))
            ey = int(round(cy - math.cos(a) * (r - 2)))
            cv2.line(img, (cx, cy), (ex, ey), col, thick, cv2.LINE_AA)
        lbl = f"{angle_deg:+.0f}d"
        cv2.putText(img, lbl, (cx - 18, cy + r + 15), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (235, 245, 255), 1, cv2.LINE_AA)
    else:
        cv2.putText(img, "N/A", (cx - 14, cy + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (120, 130, 150), 1, cv2.LINE_AA)
    if isinstance(conf, float):
        cv2.putText(img, f"c{conf:.2f}", (cx - 18, cy + r + 28), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (150, 170, 195), 1, cv2.LINE_AA)


def draw_horizon_gauge(
    img: np.ndarray, cx: int, cy: int, r: int, pitch_deg: Optional[float], roll_deg: Optional[float]
) -> None:
    """Draw a miniature artificial horizon showing pitch (+squat/-dive) and roll (+lean right)."""
    ok = isinstance(pitch_deg, float) and isinstance(roll_deg, float)
    cv2.circle(img, (cx, cy), r, (110, 130, 155), 1, cv2.LINE_AA)
    if ok:
        assert pitch_deg is not None and roll_deg is not None
        # Clamp visual excursion
        dy = max(-r + 6, min(r - 6, int(round(pitch_deg * 2.5))))
        rad = math.radians(-roll_deg)
        dx_line = int(round(math.cos(rad) * (r - 4)))
        dy_line = int(round(math.sin(rad) * (r - 4)))
        cv2.line(img, (cx - dx_line, cy + dy - dy_line), (cx + dx_line, cy + dy + dy_line), (110, 225, 150), 2, cv2.LINE_AA)
        cv2.putText(img, f"P{pitch_deg:+.1f} R{roll_deg:+.1f}", (cx - 38, cy + r + 15), cv2.FONT_HERSHEY_SIMPLEX, 0.37, (220, 235, 245), 1, cv2.LINE_AA)
    else:
        cv2.putText(img, "N/A", (cx - 14, cy + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (120, 130, 150), 1, cv2.LINE_AA)
    # Fixed aircraft/car reference reticle
    cv2.line(img, (cx - 8, cy), (cx - 3, cy), (80, 180, 255), 1, cv2.LINE_AA)
    cv2.line(img, (cx + 3, cy), (cx + 8, cy), (80, 180, 255), 1, cv2.LINE_AA)
    cv2.circle(img, (cx, cy), 1, (80, 180, 255), -1)


def quality_badge_color(q: Optional[float]) -> Tuple[int, int, int]:
    if not isinstance(q, float):
        return (160, 175, 195)
    if q >= 0.70:
        return (90, 225, 130)
    if q >= 0.35:
        return (70, 200, 255)
    return (80, 90, 245)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Overlay processed dashcam telemetry onto synchronized video")
    p.add_argument("--trio-dir", type=Path, required=True, help="Directory holding *F/*I/*R.MP4 files")
    p.add_argument("--data", type=Path, default=None, help="Processed sidecar dir (default: <trio-dir>/processed)")
    p.add_argument("--out", type=Path, default=None, help="Output MP4 path")
    p.add_argument("--start", type=float, default=0.0, help="Start time in seconds")
    p.add_argument("--duration", type=float, default=20.0, help="Duration in seconds (0 = full clip)")
    p.add_argument("--width", type=int, default=1280, help="Output width (16:9)")
    p.add_argument("--fps", type=float, default=30.0, help="Output FPS")
    p.add_argument("--audio", choices=["interior", "front", "rear", "none"], default="interior")
    return p.parse_args()


def main() -> None:
    args = parse_args()
    trio_dir = args.trio_dir.resolve()
    data_dir = (args.data or (trio_dir / "processed")).resolve()
    front, interior, rear = discover_trio(trio_dir)
    main_cam = front or interior or rear
    if main_cam is None:
        raise FileNotFoundError(f"No MP4 clips found in {trio_dir}")

    cv_csv = data_dir / "telemetry_cv.csv"
    base_csv = data_dir / "telemetry.csv"
    src_csv = cv_csv if cv_csv.exists() else base_csv
    print(f"Using telemetry source: {src_csv.name}")
    ts, rows = load_telemetry(src_csv)
    events: Dict[str, Any] = {}
    ev_path = data_dir / "events.json"
    if ev_path.exists():
        events = json.loads(ev_path.read_text(encoding="utf-8"))

    out_w = args.width
    out_h = int(round(out_w * 9 / 16))
    out_path = (args.out or (data_dir / "overlay.mp4")).resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)

    cap_f = cv2.VideoCapture(str(main_cam))
    total_dur = cap_f.get(cv2.CAP_PROP_FRAME_COUNT) / max(cap_f.get(cv2.CAP_PROP_FPS), 1.0)
    start_s = max(0.0, min(args.start, total_dur - 0.1))
    dur_s = (total_dur - start_s) if args.duration <= 0 else min(args.duration, total_dur - start_s)
    n_frames = max(1, int(round(dur_s * args.fps)))

    cap_f.set(cv2.CAP_PROP_POS_MSEC, start_s * 1000.0)
    cap_i = cv2.VideoCapture(str(interior)) if interior and interior != main_cam else None
    cap_r = cv2.VideoCapture(str(rear)) if rear and rear != main_cam else None
    if cap_i:
        cap_i.set(cv2.CAP_PROP_POS_MSEC, start_s * 1000.0)
    if cap_r:
        cap_r.set(cv2.CAP_PROP_POS_MSEC, start_s * 1000.0)

    map_w, map_h = int(out_w * 0.155), int(out_w * 0.155)
    map_base, map_proj = build_track_map_base(rows, map_w, map_h)

    pip_w = int(out_w * 0.25)
    pip_h = int(round(pip_w * 9 / 16))
    pad = 14

    audio_src = {"front": front, "interior": interior, "rear": rear, "none": None}[args.audio]
    cmd = [
        "ffmpeg",
        "-v",
        "error",
        "-y",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "bgr24",
        "-s",
        f"{out_w}x{out_h}",
        "-r",
        f"{args.fps}",
        "-i",
        "-",
    ]
    if audio_src is not None:
        cmd += ["-ss", f"{start_s:.3f}", "-t", f"{dur_s:.3f}", "-i", str(audio_src), "-map", "0:v:0", "-map", "1:a:0", "-c:a", "aac", "-b:a", "128k"]
    cmd += ["-c:v", "libx264", "-preset", "veryfast", "-crf", "22", "-pix_fmt", "yuv420p", "-shortest", str(out_path)]

    proc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    assert proc.stdin is not None

    src_fps = cap_f.get(cv2.CAP_PROP_FPS) or 30.0
    step_ratio = src_fps / args.fps

    for fi in range(n_frames):
        t = start_s + fi / args.fps
        ok, frm = cap_f.read()
        if not ok:
            break
        canvas = cv2.resize(frm, (out_w, out_h), interpolation=cv2.INTER_AREA)

        # Skip extra source frames if downsampling FPS
        if step_ratio > 1.05:
            next_src_idx = int(round((fi + 1) * step_ratio))
            cur_src_idx = int(round(fi * step_ratio))
            for _ in range(max(0, next_src_idx - cur_src_idx - 1)):
                cap_f.grab()

        # Interior PiP (top-right)
        s = interp_sample(ts, rows, t)
        if cap_i:
            oki, fi_img = cap_i.read()
            if oki:
                pip = cv2.resize(fi_img, (pip_w, pip_h), interpolation=cv2.INTER_AREA)
                x0, y0 = out_w - pip_w - pad, pad
                canvas[y0 : y0 + pip_h, x0 : x0 + pip_w] = pip
                iq = s.get("interior_quality")
                iflags = str(s.get("interior_flags") or "")
                ibad = iflags and iflags != "ok"
                cv2.rectangle(canvas, (x0, y0), (x0 + pip_w, y0 + pip_h), quality_badge_color(iq), 2 if ibad else 1, cv2.LINE_AA)
                lbl = f"INT {iflags.upper()}" if ibad else "INTERIOR"
                draw_panel(canvas, x0 + 4, y0 + 4, x0 + 12 + len(lbl) * 8, y0 + 24, alpha=0.72)
                cv2.putText(canvas, lbl, (x0 + 10, y0 + 19), cv2.FONT_HERSHEY_SIMPLEX, 0.43, quality_badge_color(iq), 1, cv2.LINE_AA)

        # Rear PiP (below Interior)
        if cap_r:
            okr, fr_img = cap_r.read()
            if okr:
                pip = cv2.resize(fr_img, (pip_w, pip_h), interpolation=cv2.INTER_AREA)
                x0, y0 = out_w - pip_w - pad, pad + pip_h + 10
                canvas[y0 : y0 + pip_h, x0 : x0 + pip_w] = pip
                rq = s.get("rear_quality")
                rflags = str(s.get("rear_flags") or "")
                rbad = rflags and rflags != "ok"
                cv2.rectangle(canvas, (x0, y0), (x0 + pip_w, y0 + pip_h), quality_badge_color(rq), 2 if rbad else 1, cv2.LINE_AA)
                lbl = f"REAR {rflags.upper()}" if rbad else "REAR"
                draw_panel(canvas, x0 + 4, y0 + 4, x0 + 12 + len(lbl) * 8, y0 + 24, alpha=0.72)
                cv2.putText(canvas, lbl, (x0 + 10, y0 + 19), cv2.FONT_HERSHEY_SIMPLEX, 0.43, quality_badge_color(rq), 1, cv2.LINE_AA)

        # Top-left HUD telemetry card
        card_w, card_h = 310, 178
        draw_panel(canvas, pad, pad, pad + card_w, pad + card_h)
        spd = s.get("speed_mph")
        spd_txt = f"{spd:4.1f}" if isinstance(spd, float) else " -- "
        cv2.putText(canvas, spd_txt, (pad + 14, pad + 50), cv2.FONT_HERSHEY_SIMPLEX, 1.45, (245, 250, 255), 3, cv2.LINE_AA)
        cv2.putText(canvas, "MPH", (pad + 122, pad + 48), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (160, 185, 215), 1, cv2.LINE_AA)

        stale = bool(s.get("gps_stale"))
        gps_col = (60, 175, 255) if stale else (90, 225, 130)
        gps_lbl = "GPS STALE" if stale else "GPS LOCK"
        cv2.putText(canvas, gps_lbl, (pad + 195, pad + 26), cv2.FONT_HERSHEY_SIMPLEX, 0.46, gps_col, 1, cv2.LINE_AA)

        acc = s.get("gps_accel_ms2")
        g_txt = f"{(acc / 9.81):+.2f}G" if isinstance(acc, float) else "--"
        brg = s.get("bearing_deg")
        brg_txt = f"{brg:05.1f} deg" if isinstance(brg, float) else "--"
        cv2.putText(
            canvas,
            f"t={t:6.2f}s   {g_txt}   HDG {brg_txt}",
            (pad + 14, pad + 76),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.44,
            (205, 218, 232),
            1,
            cv2.LINE_AA,
        )
        cv2.putText(
            canvas,
            f"{s.get('utc_iso', '')}",
            (pad + 14, pad + 96),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.42,
            (155, 175, 200),
            1,
            cv2.LINE_AA,
        )

        # Voltage bar (11.5 .. 15.0 V)
        volt = s.get("voltage_v")
        v_frac = (volt - 11.5) / 3.5 if isinstance(volt, float) else 0.0
        v_col = (80, 215, 120) if isinstance(volt, float) and volt >= 13.2 else (60, 175, 255)
        draw_bar(
            canvas,
            pad + 14,
            pad + 116,
            card_w - 28,
            12,
            v_frac,
            v_col,
            "VOLT",
            f"{volt:.2f}V" if isinstance(volt, float) else "  -- V",
        )

        # Audio RMS bar (-55 .. -5 dBFS)
        adb = s.get("audio_interior_rms_db")
        if not isinstance(adb, float):
            adb = s.get("audio_front_rms_db")
        a_frac = (adb + 55.0) / 50.0 if isinstance(adb, float) else 0.0
        draw_bar(
            canvas,
            pad + 14,
            pad + 150,
            card_w - 28,
            12,
            a_frac,
            (255, 195, 70),
            "AUDIO",
            f"{adb:.1f}dB" if isinstance(adb, float) else "  --dB",
        )

        # Phase 2 CV Gauges Card (Steering dial + Pitch/Roll horizon + yaw/OBD lines)
        has_cv = any(
            k in s for k in ("steer_angle_deg", "steer_est_deg", "horizon_pitch_deg", "horizon_roll_deg", "yaw_rate_vis_dps")
        )
        # Prefer kinematic steer_est_deg (+0.91 corr) when moving > 4 mph; fall back to emblem match when stopped/slow
        spd_now = s.get("speed_mph") if isinstance(s.get("speed_mph"), float) else 0.0
        if isinstance(s.get("steer_est_deg"), float) and spd_now >= 4.0:
            disp_steer = s.get("steer_est_deg")
            steer_tag = "STEER*"
        else:
            disp_steer = s.get("steer_angle_deg")
            steer_tag = "STEER"
        extras: List[str] = []
        if isinstance(s.get("yaw_rate_vis_dps"), float):
            fr_c = s.get("fr_consistency")
            fr_txt = f"  F/R {fr_c:.2f}" if isinstance(fr_c, float) else ""
            extras.append(f"YAW {s['yaw_rate_vis_dps']:+5.1f} d/s{fr_txt}")
        fq = s.get("front_quality")
        fflags = str(s.get("front_flags") or "")
        if isinstance(fq, float):
            extras.append(f"LENS F:{fq:.2f}" + (f" ({fflags})" if fflags and fflags != "ok" else ""))
        if isinstance(s.get("obd_rpm"), float):
            extras.append(f"RPM {s['obd_rpm']:.0f}")
        if isinstance(s.get("obd_boost_psi"), float):
            extras.append(f"BST {s['obd_boost_psi']:+.1f} PSI")
        if has_cv or extras:
            ey0 = pad + card_h + 8
            eh = (134 if has_cv else 14) + len(extras) * 18
            draw_panel(canvas, pad, ey0, pad + card_w, ey0 + eh)
            if has_cv:
                cv2.putText(canvas, steer_tag, (pad + 54, ey0 + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (175, 192, 210), 1, cv2.LINE_AA)
                cv2.putText(canvas, "HORIZON", (pad + 198, ey0 + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (175, 192, 210), 1, cv2.LINE_AA)
                draw_steering_dial(canvas, pad + 78, ey0 + 54, 30, disp_steer, s.get("ego_conf") if steer_tag == "STEER*" else s.get("steer_conf"))
                draw_horizon_gauge(canvas, pad + 225, ey0 + 54, 30, s.get("horizon_pitch_deg"), s.get("horizon_roll_deg"))
            txt_y = ey0 + (130 if has_cv else 22)
            for idx, line in enumerate(extras):
                cv2.putText(canvas, line, (pad + 14, txt_y + idx * 18), cv2.FONT_HERSHEY_SIMPLEX, 0.43, (165, 225, 250), 1, cv2.LINE_AA)

        # Event badge (shows for 3s around detected event)
        badge = None
        for key, label, col in (
            ("gps_lock", "GPS LOCK", (90, 225, 130)),
            ("first_movement", "MOVING", (110, 220, 255)),
            ("peak_speed", "PEAK SPEED", (80, 185, 255)),
            ("parked_audio_peak", "AUDIO PEAK", (80, 210, 255)),
        ):
            ev = events.get(key)
            if ev and abs(t - float(ev["t_s"])) <= 2.0:
                badge = (label, col)
                break
        if badge:
            bx, by = pad, out_h - pad - 68
            draw_panel(canvas, bx, by, bx + 150, by + 28, alpha=0.75)
            cv2.putText(canvas, badge[0], (bx + 12, by + 19), cv2.FONT_HERSHEY_SIMPLEX, 0.52, badge[1], 2, cv2.LINE_AA)

        # Mini GPS map (bottom-right above Viofo stamp)
        if map_base is not None and map_proj is not None:
            mx0 = out_w - map_w - pad
            my0 = out_h - map_h - 46
            m_tile = map_base.copy()
            cx, cy, scale, _ = map_proj
            em, nm = s.get("east_m"), s.get("north_m")
            if isinstance(em, float) and isinstance(nm, float):
                px = int(round(map_w * 0.5 + (em - cx) * scale))
                py = int(round(map_h * 0.5 - (nm - cy) * scale))
                cv2.circle(m_tile, (px, py), 5, (70, 110, 255), -1, cv2.LINE_AA)
                cv2.circle(m_tile, (px, py), 7, (255, 255, 255), 1, cv2.LINE_AA)
            cv2.rectangle(m_tile, (0, 0), (map_w - 1, map_h - 1), (90, 110, 135), 1)
            canvas[my0 : my0 + map_h, mx0 : mx0 + map_w] = m_tile

        proc.stdin.write(canvas.tobytes())

    proc.stdin.close()
    rc = proc.wait()
    cap_f.release()
    if cap_i:
        cap_i.release()
    if cap_r:
        cap_r.release()
    if rc != 0:
        raise RuntimeError(f"ffmpeg exited with code {rc}")
    print(f"Wrote overlay video: {out_path} ({n_frames} frames, {start_s:.1f}s..{start_s+dur_s:.1f}s)")


if __name__ == "__main__":
    main()
