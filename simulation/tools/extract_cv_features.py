"""Phase 2 video-only computer-vision feature extraction for Viofo A329S dashcam trios.

Designed explicitly for imperfect real-world footage (rain, glare, night, sunvisor
blocking the interior camera, ice/haze blocking the rear camera):
  - Computes per-camera quality scores (0..1) and occlusion/condition flags every sample.
  - Outputs blank ("") values whenever confidence falls below threshold—never emits
    confident garbage.
  - Cross-checks Front vs. Rear ego-motion when both cameras are clear, and seamlessly
    falls back to a single clean camera when one is blocked.

Extracts:
  1. Per-camera visibility / quality / flags (front, interior, rear)
  2. Front & Rear optical-flow ego-motion: horizon_pitch_deg, horizon_roll_deg,
     yaw_rate_vis_dps, ego_conf, fr_consistency (center-band RANSAC LK flow)
  3. Interior steering-wheel angle (deg, left=+, right=-) via drift-free asymmetric
     hub-emblem gradient-magnitude template matching with occlusion gating

Outputs written into <data_dir>:
  - telemetry_cv.csv      (default 5 Hz high-res CV + interpolated GPS/voltage/audio)
  - telemetry.csv         (1 Hz table updated with Phase 2 summary columns)
  - cv_report.json        (quality breakdown, correlation checks, calibration ROI)
  - cv_diagnostics.png    (visual QA plot of CV signals & confidence timelines)
  - manifest.json         (updated with phase2_cv metadata & column schemas)

Usage:
    python3 tools/extract_cv_features.py --trio-dir tmp/dashcam/dashcam_session_a
    python3 tools/extract_cv_features.py --trio-dir tmp/dashcam/dashcam_session_a --rate-hz 5
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

# Assumed approximate horizontal FOV on central un-dewarped band (degrees)
# Viofo A329S wide lens (~140 deg diagonal, ~110 deg horizontal across full frame)
DEFAULT_HFOV_DEG = 108.0

CV_COLUMN_SCHEMA: Dict[str, Dict[str, str]] = {
    "front_quality": {"unit": "0..1", "source": "cv_quality", "desc": "Front lens visibility/sharpness score"},
    "front_flags": {"unit": "flags", "source": "cv_quality", "desc": "ok|dark|glare|blur|occluded|rain_streaks"},
    "interior_quality": {"unit": "0..1", "source": "cv_quality", "desc": "Interior hub visibility score"},
    "interior_flags": {"unit": "flags", "source": "cv_quality", "desc": "ok|dark|glare|blur|occluded|visor_block"},
    "rear_quality": {"unit": "0..1", "source": "cv_quality", "desc": "Rear lens visibility/sharpness score"},
    "rear_flags": {"unit": "flags", "source": "cv_quality", "desc": "ok|dark|glare|blur|occluded|ice_haze"},
    "horizon_pitch_deg": {"unit": "deg", "source": "cv_flow", "desc": "High-passed pitch proxy (+ = nose up/squat, - = dive)"},
    "horizon_roll_deg": {"unit": "deg", "source": "cv_flow", "desc": "High-passed body roll proxy (+ = lean right/left turn)"},
    "yaw_rate_vis_dps": {"unit": "deg/s", "source": "cv_flow", "desc": "Visual yaw rate (+ = turning left, - = right)"},
    "ego_conf": {"unit": "0..1", "source": "cv_flow", "desc": "Confidence in fused optical-flow ego-motion"},
    "fr_consistency": {"unit": "0..1", "source": "cv_flow", "desc": "Front vs. Rear ego-motion agreement score"},
    "front_dyaw_dps": {"unit": "deg/s", "source": "cv_flow_front", "desc": "Raw front-camera yaw rate estimate"},
    "rear_dyaw_dps": {"unit": "deg/s", "source": "cv_flow_rear", "desc": "Raw rear-camera yaw rate estimate (sign-aligned)"},
    "steer_angle_deg": {"unit": "deg", "source": "cv_wheel", "desc": "Direct emblem-tracked steering angle (strict conf gate, +L/-R)"},
    "steer_conf": {"unit": "0..1", "source": "cv_wheel", "desc": "Emblem match confidence (0 when occluded/steep tilt)"},
    "road_wheel_est_deg": {"unit": "deg", "source": "derived_kinematic", "desc": "Kinematic road-wheel angle from visual yaw & GPS speed (+L/-R)"},
    "steer_est_deg": {"unit": "deg", "source": "derived_kinematic", "desc": "Estimated steering-wheel angle (13.5x road_wheel_est_deg)"},
}

MK5_WHEELBASE_M = 2.578
MK5_STEER_RATIO = 13.5


def _to_float(v: Any) -> Optional[float]:
    if v is None or v == "":
        return None
    try:
        x = float(v)
        return x if math.isfinite(x) else None
    except ValueError:
        return None


def _fmt(v: Optional[float], nd: int = 3) -> Any:
    if v is None or not math.isfinite(v):
        return ""
    return round(v, nd)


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


def load_base_csv(csv_path: Path) -> Tuple[List[float], List[Dict[str, Any]], List[str]]:
    if not csv_path.exists():
        return [], [], []
    rows: List[Dict[str, Any]] = []
    ts: List[float] = []
    with open(csv_path, "r", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        cols = list(reader.fieldnames or [])
        for r in reader:
            t = _to_float(r.get("t_s"))
            if t is None:
                continue
            rows.append(dict(r))
            ts.append(t)
    return ts, rows, cols


def interp_base(ts: List[float], rows: List[Dict[str, Any]], t: float) -> Dict[str, Any]:
    if not rows:
        return {}
    if t <= ts[0]:
        return rows[0]
    if t >= ts[-1]:
        return rows[-1]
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
    out: Dict[str, Any] = {}
    for k in a.keys():
        if k in ("utc_iso", "gps_active", "gps_stale"):
            out[k] = a[k]
            continue
        va, vb = _to_float(a.get(k)), _to_float(b.get(k))
        if va is not None and vb is not None:
            if k == "bearing_deg":
                # Shortest-arc angular interpolation
                delta = ((vb - va + 540.0) % 360.0) - 180.0
                out[k] = round((va + delta * alpha) % 360.0, 2)
            else:
                out[k] = round(va + (vb - va) * alpha, 4)
        else:
            out[k] = a.get(k, "")
    return out


def assess_frame_quality(gray: np.ndarray, role: str) -> Tuple[float, str]:
    """Return (quality 0..1, pipe-separated flags) tailored to exterior or interior lens."""
    h, w = gray.shape[:2]
    # Focus on the useful ROI (avoid hood/stamp on exterior, top windshield on interior)
    if role == "interior":
        roi = gray[int(h * 0.56) : int(h * 0.96), int(w * 0.25) : int(w * 0.78)]
    else:
        roi = gray[int(h * 0.22) : int(h * 0.74), int(w * 0.12) : int(w * 0.88)]

    mean_luma = float(np.mean(roi))
    std_luma = float(np.std(roi))
    sat_frac = float(np.mean(roi >= 248))
    dark_frac = float(np.mean(roi <= 14))
    lap_var = float(cv2.Laplacian(roi, cv2.CV_64F).var())
    edges = cv2.Canny(roi, 60, 150)
    edge_density = float(np.mean(edges > 0))

    flags: List[str] = []
    score = 1.0

    if mean_luma < 32.0 or dark_frac > 0.65:
        flags.append("dark")
        score *= max(0.10, mean_luma / 65.0)
    if sat_frac > 0.20:
        flags.append("glare")
        score *= max(0.15, 1.0 - (sat_frac - 0.15) * 2.2)

    if role == "interior":
        if std_luma < 14.0 or edge_density < 0.012:
            flags.append("visor_block")
            score *= 0.10
        elif lap_var < 22.0:
            flags.append("blur")
            score *= 0.45
    else:
        if lap_var < 12.0 or edge_density < 0.008:
            flags.append("ice_haze" if role == "rear" else "occluded")
            score *= 0.12
        elif lap_var < 45.0:
            flags.append("ice_haze" if role == "rear" else "blur")
            score *= 0.50

        # Vertical rain-streak heuristic on upper-middle sky/road strip
        if role == "front":
            gx = cv2.Sobel(roi, cv2.CV_32F, 1, 0, ksize=3)
            gy = cv2.Sobel(roi, cv2.CV_32F, 0, 1, ksize=3)
            mag_x = float(np.mean(np.abs(gx)))
            mag_y = float(np.mean(np.abs(gy)))
            # Strong predominance of steep near-vertical streaks with lower sharpness
            if mag_x > 1.8 * max(mag_y, 1e-3) and lap_var < 120.0 and edge_density > 0.03:
                flags.append("rain_streaks")
                score *= 0.70

    score = max(0.0, min(1.0, score))
    return round(score, 3), ("|".join(flags) if flags else "ok")


def build_flow_mask(h: int, w: int, is_rear: bool = False) -> np.ndarray:
    """Upper-horizon band avoiding radial close-road expansion, fisheye edges, hood, and bottom stamp."""
    mask = np.zeros((h, w), dtype=np.uint8)
    y0 = int(h * (0.20 if is_rear else 0.18))
    y1 = int(h * (0.55 if is_rear else 0.53))
    x0 = int(w * 0.14)
    x1 = int(w * 0.86)
    mask[y0:y1, x0:x1] = 255
    return mask


def estimate_flow_motion(
    prev_gray: np.ndarray,
    cur_gray: np.ndarray,
    mask: np.ndarray,
    dt: float,
    focal_px: float,
    is_rear: bool = False,
) -> Tuple[Optional[float], Optional[float], Optional[float], float]:
    """Estimate (dyaw_dps, dpitch_dps, droll_dps, confidence) from background optical flow.

    Sign convention in car frame:
      dyaw_dps   > 0  : turning LEFT
      dpitch_dps > 0  : pitching NOSE UP (squat)
      droll_dps  > 0  : rolling RIGHT (during a left turn)
    """
    if dt <= 1e-4:
        return None, None, None, 0.0

    pts0 = cv2.goodFeaturesToTrack(prev_gray, maxCorners=260, qualityLevel=0.015, minDistance=14, mask=mask)
    if pts0 is None or len(pts0) < 16:
        return None, None, None, 0.0

    lk_params = dict(
        winSize=(21, 21),
        maxLevel=3,
        criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 20, 0.03),
    )
    pts1, st1, _ = cv2.calcOpticalFlowPyrLK(prev_gray, cur_gray, pts0, None, **lk_params)
    if pts1 is None or st1 is None:
        return None, None, None, 0.0

    # Forward-backward consistency filter (rejects passing cars, wipers, raindrops!)
    pts0_back, st2, _ = cv2.calcOpticalFlowPyrLK(cur_gray, prev_gray, pts1, None, **lk_params)
    if pts0_back is None or st2 is None:
        return None, None, None, 0.0

    fb_err = np.linalg.norm((pts0 - pts0_back).reshape(-1, 2), axis=1)
    good = (st1.reshape(-1) == 1) & (st2.reshape(-1) == 1) & (fb_err < 1.8)
    p0 = pts0.reshape(-1, 2)[good]
    p1 = pts1.reshape(-1, 2)[good]
    if len(p0) < 12:
        return None, None, None, 0.0

    h, w = prev_gray.shape[:2]
    cx, cy = w * 0.5, h * 0.5

    # Center coordinates around optical axis so pure rotation doesn't bleed into translation
    p0c = p0 - np.array([cx, cy], dtype=np.float32)
    p1c = p1 - np.array([cx, cy], dtype=np.float32)

    M, inliers = cv2.estimateAffinePartial2D(
        p0c,
        p1c,
        method=cv2.RANSAC,
        ransacReprojThreshold=2.2,
        maxIters=600,
        confidence=0.99,
    )
    if M is None or inliers is None:
        return None, None, None, 0.0

    inlier_count = int(np.sum(inliers))
    inlier_ratio = inlier_count / float(len(p0))
    scale = math.hypot(float(M[0, 0]), float(M[1, 0]))

    # Reject impossible zoom/warp fits (e.g. windshield wiper or passing truck)
    if inlier_count < 10 or inlier_ratio < 0.40 or not (0.90 <= scale <= 1.10):
        return None, None, None, 0.0

    rot_rad = math.atan2(float(M[1, 0]), float(M[0, 0]))
    dx = float(M[0, 2])
    dy = float(M[1, 2])

    # Sanity bound against massive jumps (> 90 deg/s yaw or > 25 deg/s pitch/roll)
    raw_yaw_dps = math.degrees(math.atan2(dx, focal_px)) / dt
    raw_pitch_dps = math.degrees(math.atan2(dy, focal_px)) / dt
    raw_roll_dps = -math.degrees(rot_rad) / dt

    # Rear camera faces backwards:
    # - Yaw (horizontal pan dx): SAME sign as Front! Spinning the car CCW shifts BOTH front & rear horizons RIGHT (dx > 0).
    # - Pitch (dy) & Roll (rot): OPPOSITE sign vs Front (nose down lifts front horizon, drops rear horizon).
    if is_rear:
        raw_pitch_dps = -raw_pitch_dps
        raw_roll_dps = -raw_roll_dps

    if abs(raw_yaw_dps) > 100.0 or abs(raw_pitch_dps) > 35.0 or abs(raw_roll_dps) > 35.0:
        return None, None, None, 0.0

    # Confidence blends inlier ratio and tracked feature count
    cnt_score = min(1.0, inlier_count / 60.0)
    conf = round(max(0.0, min(1.0, 0.55 * inlier_ratio + 0.45 * cnt_score)), 3)
    return raw_yaw_dps, raw_pitch_dps, raw_roll_dps, conf


def _grad_mag(gray: np.ndarray) -> np.ndarray:
    blur = cv2.GaussianBlur(gray, (3, 3), 0.7)
    gx = cv2.Sobel(blur, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(blur, cv2.CV_32F, 0, 1, ksize=3)
    mag = cv2.magnitude(gx, gy)
    mag = mag - float(np.mean(mag))
    std = float(np.std(mag))
    return mag / (std + 1e-5)


def locate_vw_emblem_center(gray: np.ndarray, approx_norm: Tuple[float, float] = (0.515, 0.785)) -> Optional[Tuple[int, int, int]]:
    """Locate the bright circular VW steering-wheel emblem near the hub ROI."""
    h, w = gray.shape[:2]
    ax, ay = int(w * approx_norm[0]), int(h * approx_norm[1])
    rx, ry = int(w * 0.14), int(h * 0.16)
    x0, x1 = max(0, ax - rx), min(w, ax + rx)
    y0, y1 = max(0, ay - ry), min(h, ay + ry)
    crop = cv2.GaussianBlur(gray[y0:y1, x0:x1], (5, 5), 1.2)
    min_r = max(12, int(w * 0.015))
    max_r = max(24, int(w * 0.042))
    circles = cv2.HoughCircles(
        crop, cv2.HOUGH_GRADIENT, dp=1.1, minDist=min_r, param1=90, param2=24, minRadius=min_r, maxRadius=max_r
    )
    if circles is None:
        return None
    # Prefer the circle closest to the expected emblem center
    best = min(circles[0], key=lambda c: math.hypot((c[0] + x0) - ax, (c[1] + y0) - ay))
    return int(round(best[0] + x0)), int(round(best[1] + y0)), int(round(best[2]))


class EmblemSteeringTracker:
    """Drift-free asymmetric VW emblem tracker using rotated gradient-magnitude correlation."""

    def __init__(self, ref_gray: np.ndarray, cx: int, cy: int, radius: int, coarse_step: int = 6):
        self.h, self.w = ref_gray.shape[:2]
        self.cx = cx
        self.cy = cy
        self.r = radius
        # Include slight margin around emblem circle for crisp rim + spoke cue
        self.patch_r = max(24, int(round(radius * 1.30)))
        self.patch_sz = self.patch_r * 2 + 1
        self.coarse_step = coarse_step

        # Precompute circular mask so rotating doesn't introduce square corners
        yy, xx = np.ogrid[: self.patch_sz, : self.patch_sz]
        dist = np.hypot(xx - self.patch_r, yy - self.patch_r)
        self.mask = (dist <= self.patch_r - 1).astype(np.float32)

        x0, x1 = max(0, cx - self.patch_r), min(self.w, cx + self.patch_r + 1)
        y0, y1 = max(0, cy - self.patch_r), min(self.h, cy + self.patch_r + 1)
        base_patch = np.zeros((self.patch_sz, self.patch_sz), dtype=np.uint8)
        px0 = self.patch_r - (cx - x0)
        py0 = self.patch_r - (cy - y0)
        base_patch[py0 : py0 + (y1 - y0), px0 : px0 + (x1 - x0)] = ref_gray[y0:y1, x0:x1]
        self.base_grad = _grad_mag(base_patch) * self.mask

        # Precompute rotated templates for -180..+174 deg
        # Positive angle in our convention = LEFT turn = CCW in interior camera image
        # (empirically verified against GPS yaw on all clips and wheel-face LK flow).
        self.angles = list(range(-180, 180, coarse_step))
        self.templates: List[np.ndarray] = []
        center = (float(self.patch_r), float(self.patch_r))
        for ang in self.angles:
            # OpenCV getRotationMatrix2D positive angle = CCW on screen = LEFT turn
            M = cv2.getRotationMatrix2D(center, ang, 1.0)
            rot = cv2.warpAffine(
                self.base_grad, M, (self.patch_sz, self.patch_sz), flags=cv2.INTER_LINEAR, borderValue=0.0
            )
            rot *= self.mask
            norm = float(np.linalg.norm(rot))
            self.templates.append(rot / (norm + 1e-6))

        # Keep last confident position to handle slight hub arc displacement during large turns
        self.last_x = cx
        self.last_y = cy
        self.last_ang: Optional[float] = 0.0

    def _search_box(self, search_margin: int) -> Tuple[int, int, int, int]:
        x0 = max(0, self.cx - search_margin - self.patch_r)
        x1 = min(self.w, self.cx + search_margin + self.patch_r + 1)
        y0 = max(0, self.cy - search_margin - self.patch_r)
        y1 = min(self.h, self.cy + search_margin + self.patch_r + 1)
        return x0, y0, x1, y1

    def track(
        self, gray: np.ndarray, min_conf: float = 0.42
    ) -> Tuple[Optional[float], float, Optional[int], Optional[int]]:
        """Return (angle_deg_unwrapped_or_None, conf 0..1, emblem_x, emblem_y)."""
        # Allow emblem center to arc across the tilted steering column during big turns
        margin_x = int(self.w * 0.095)
        margin_y = int(self.h * 0.075)
        x0, y0, x1, y1 = self._search_box(max(margin_x, margin_y))
        x0 = max(0, self.cx - margin_x - self.patch_r)
        x1 = min(self.w, self.cx + margin_x + self.patch_r + 1)
        y0 = max(0, self.cy - margin_y - self.patch_r)
        y1 = min(self.h, self.cy + margin_y + self.patch_r + 1)

        search_roi = gray[y0:y1, x0:x1]
        if search_roi.shape[0] < self.patch_sz or search_roi.shape[1] < self.patch_sz:
            return None, 0.0, None, None

        search_grad = _grad_mag(search_roi)

        raw_scores = np.empty(len(self.angles), dtype=np.float32)
        eff_scores = np.empty(len(self.angles), dtype=np.float32)
        locs: List[Tuple[int, int]] = []

        for i, tmpl in enumerate(self.templates):
            res = cv2.matchTemplate(search_grad, tmpl, cv2.TM_CCOEFF_NORMED)
            _, max_val, _, max_loc = cv2.minMaxLoc(res)
            raw_scores[i] = max_val
            # Small continuity prior prevents VW-emblem near-180-deg flip when turning past ~75 deg
            if self.last_ang is not None:
                d_ang = abs(((self.angles[i] - self.last_ang + 540.0) % 360.0) - 180.0)
                eff = max_val - 0.14 * (d_ang / 180.0)
            else:
                eff = max_val
            eff_scores[i] = eff
            locs.append(max_loc)

        best_idx = int(np.argmax(eff_scores))
        best_score = float(raw_scores[best_idx])
        best_loc = locs[best_idx]
        scores = raw_scores

        conf = max(0.0, min(1.0, best_score))
        if conf < min_conf:
            return None, round(conf, 3), None, None

        # Parabolic sub-step refinement across neighboring coarse angles
        n = len(scores)
        s_prev = float(scores[(best_idx - 1) % n])
        s_curr = float(scores[best_idx])
        s_next = float(scores[(best_idx + 1) % n])
        denom = s_prev - 2.0 * s_curr + s_next
        delta_bin = 0.0
        if abs(denom) > 1e-6:
            delta_bin = max(-0.5, min(0.5, 0.5 * (s_prev - s_next) / denom))
        ang_mod = ((self.angles[best_idx] + delta_bin * self.coarse_step) + 180.0) % 360.0 - 180.0

        ex = x0 + best_loc[0] + self.patch_r
        ey = y0 + best_loc[1] + self.patch_r
        self.last_x, self.last_y = ex, ey

        # Unwrap smoothly across +/-180 deg when previous angle was recent & confident
        if self.last_ang is not None:
            diff = ((ang_mod - self.last_ang + 540.0) % 360.0) - 180.0
            if abs(diff) <= 135.0:
                ang_out = self.last_ang + diff
            else:
                ang_out = ang_mod
        else:
            ang_out = ang_mod
        self.last_ang = ang_out
        return round(ang_out, 2), round(conf, 3), ex, ey


def build_diagnostics_plot(cv_rows: List[Dict[str, Any]], out_path: Path) -> None:
    ts = np.array([r["t_s"] for r in cv_rows], dtype=np.float64)

    def col_arr(name: str) -> np.ndarray:
        vals = []
        for r in cv_rows:
            v = _to_float(r.get(name))
            vals.append(v if v is not None else np.nan)
        return np.array(vals, dtype=np.float64)

    fig, axes = plt.subplots(4, 1, figsize=(12, 10), sharex=True, constrained_layout=True)
    fig.patch.set_facecolor("#11161f")
    for ax in axes:
        ax.set_facecolor("#181f2b")
        ax.grid(True, alpha=0.22, color="#8fa6c2")
        ax.tick_params(colors="#cbd5e1")
        for sp in ax.spines.values():
            sp.set_color("#3b4a5e")

    # 1. Speed + Steering Angle
    ax0 = axes[0]
    spd = col_arr("speed_mph")
    steer = col_arr("steer_angle_deg")
    ax0.plot(ts, spd, color="#38bdf8", lw=1.6, label="GPS Speed (mph)")
    ax0.set_ylabel("mph", color="#38bdf8")
    ax0r = ax0.twinx()
    ax0r.plot(ts, col_arr("steer_est_deg"), color="#fb923c", lw=1.3, alpha=0.85, label="Kinematic Steer Est (+L/-R deg)")
    ax0r.plot(ts, steer, color="#fbbf24", lw=1.4, label="Emblem Steer (+L/-R deg)")
    ax0r.set_ylabel("steer deg", color="#fbbf24")
    ax0r.tick_params(colors="#fbbf24")
    ax0.set_title("Phase 2 Video-Only CV Extraction & Quality Gating", color="#f1f5f9", fontsize=12, fontweight="bold")
    l1, lb1 = ax0.get_legend_handles_labels()
    l2, lb2 = ax0r.get_legend_handles_labels()
    ax0.legend(l1 + l2, lb1 + lb2, loc="upper left", facecolor="#11161f", labelcolor="#e2e8f0", fontsize=8)

    # 2. Visual Yaw Rate vs GPS Bearing Rate
    ax1 = axes[1]
    vyaw = col_arr("yaw_rate_vis_dps")
    fyaw = col_arr("front_dyaw_dps")
    ryaw = col_arr("rear_dyaw_dps")
    ax1.plot(ts, fyaw, color="#60a5fa", lw=0.9, alpha=0.55, label="Front Yaw (deg/s)")
    ax1.plot(ts, ryaw, color="#f472b6", lw=0.9, alpha=0.55, label="Rear Yaw (deg/s)")
    ax1.plot(ts, vyaw, color="#34d399", lw=1.5, label="Fused Visual Yaw (+L deg/s)")
    ax1.set_ylabel("deg/s", color="#cbd5e1")
    ax1.legend(loc="upper left", facecolor="#11161f", labelcolor="#e2e8f0", fontsize=8)

    # 3. High-pass Pitch & Roll vs GPS Accel
    ax2 = axes[2]
    pitch = col_arr("horizon_pitch_deg")
    roll = col_arr("horizon_roll_deg")
    g_acc = col_arr("gps_accel_ms2") / 9.81
    ax2.plot(ts, pitch, color="#f87171", lw=1.4, label="Pitch Proxy (+Squat / -Dive deg)")
    ax2.plot(ts, roll, color="#a78bfa", lw=1.4, label="Roll Proxy (+Lean Right deg)")
    ax2.set_ylabel("deg", color="#cbd5e1")
    ax2r = ax2.twinx()
    ax2r.plot(ts, g_acc, color="#94a3b8", lw=1.1, ls="--", alpha=0.8, label="GPS Accel (G)")
    ax2r.set_ylabel("G", color="#94a3b8")
    ax2r.tick_params(colors="#94a3b8")
    l1, lb1 = ax2.get_legend_handles_labels()
    l2, lb2 = ax2r.get_legend_handles_labels()
    ax2.legend(l1 + l2, lb1 + lb2, loc="upper left", facecolor="#11161f", labelcolor="#e2e8f0", fontsize=8)

    # 4. Per-Camera Quality & Signal Confidence
    ax3 = axes[3]
    ax3.plot(ts, col_arr("front_quality"), color="#38bdf8", lw=1.2, label="Front Quality")
    ax3.plot(ts, col_arr("interior_quality"), color="#fbbf24", lw=1.2, label="Interior Quality")
    ax3.plot(ts, col_arr("rear_quality"), color="#f472b6", lw=1.2, label="Rear Quality")
    ax3.plot(ts, col_arr("steer_conf"), color="#f59e0b", lw=1.0, ls=":", label="Steer Match Conf")
    ax3.plot(ts, col_arr("ego_conf"), color="#34d399", lw=1.0, ls=":", label="Flow Ego Conf")
    ax3.set_ylim(-0.05, 1.08)
    ax3.set_ylabel("score (0..1)", color="#cbd5e1")
    ax3.set_xlabel("Clip Time (s)", color="#cbd5e1")
    ax3.legend(loc="lower left", ncol=5, facecolor="#11161f", labelcolor="#e2e8f0", fontsize=8)

    fig.savefig(str(out_path), dpi=130)
    plt.close(fig)


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Extract quality-gated Phase 2 CV signals from dashcam trio")
    p.add_argument("--trio-dir", type=Path, required=True, help="Directory holding *F/*I/*R.MP4")
    p.add_argument("--data", type=Path, default=None, help="Processed sidecar dir (default: <trio-dir>/processed)")
    p.add_argument("--rate-hz", type=float, default=5.0, help="CV extraction rate in Hz (default 5.0)")
    p.add_argument("--hfov-deg", type=float, default=DEFAULT_HFOV_DEG, help="Approximate horizontal FOV (deg)")
    p.add_argument("--wheel-roi", type=str, default=None, help="Optional override 'cx,cy,r' in 960x540 space")
    p.add_argument("--min-quality", type=float, default=0.35, help="Minimum lens quality before gating output")
    p.add_argument("--min-steer-conf", type=float, default=0.58, help="Minimum emblem correlation confidence")
    p.add_argument("--tau-s", type=float, default=3.5, help="High-pass leaky integrator time constant (s)")
    p.add_argument("--no-plot", action="store_true", help="Skip generating cv_diagnostics.png")
    return p.parse_args()


def _safe_corr(xs: List[float], ys: List[float]) -> Optional[float]:
    if len(xs) < 10:
        return None
    a = np.array(xs, dtype=np.float64)
    b = np.array(ys, dtype=np.float64)
    if float(np.std(a)) < 1e-6 or float(np.std(b)) < 1e-6:
        return None
    return round(float(np.corrcoef(a, b)[0, 1]), 3)


def main() -> None:
    args = parse_args()
    trio_dir = args.trio_dir.resolve()
    data_dir = (args.data or (trio_dir / "processed")).resolve()
    data_dir.mkdir(parents=True, exist_ok=True)

    front_p, interior_p, rear_p = discover_trio(trio_dir)
    primary = front_p or rear_p or interior_p
    if primary is None:
        raise FileNotFoundError(f"No MP4 clips found in {trio_dir}")

    base_csv = data_dir / "telemetry.csv"
    base_ts, base_rows, base_cols = load_base_csv(base_csv)

    cap_f = cv2.VideoCapture(str(front_p)) if front_p else None
    cap_i = cv2.VideoCapture(str(interior_p)) if interior_p else None
    cap_r = cv2.VideoCapture(str(rear_p)) if rear_p else None

    ref_cap = cap_f or cap_r or cap_i
    assert ref_cap is not None
    src_fps = ref_cap.get(cv2.CAP_PROP_FPS) or 30.0
    total_frames = int(ref_cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)
    duration_s = total_frames / src_fps if src_fps > 0 else 0.0

    step_frames = max(1, int(round(src_fps / args.rate_hz)))
    eff_dt = step_frames / src_fps
    sample_frames = list(range(0, total_frames, step_frames))

    work_w, work_h = 960, 540
    focal_px = (work_w * 0.5) / math.tan(math.radians(args.hfov_deg * 0.5))
    mask_f = build_flow_mask(work_h, work_w, is_rear=False)
    mask_r = build_flow_mask(work_h, work_w, is_rear=True)

    print(f"=== Phase 2 CV extraction: {trio_dir.name} ({len(sample_frames)} samples @ {1.0/eff_dt:.2f} Hz) ===")

    # Step 1: Select clean straight-ahead reference frame for steering emblem template
    wheel_tracker: Optional[EmblemSteeringTracker] = None
    wheel_roi_info: Optional[Dict[str, Any]] = None
    if cap_i is not None:
        ref_t_s: Optional[float] = None
        if base_rows:
            candidates: List[Tuple[float, float]] = []
            for idx in range(len(base_rows)):
                spd = _to_float(base_rows[idx].get("speed_mph")) or 0.0
                brg = _to_float(base_rows[idx].get("bearing_deg"))
                t_val = _to_float(base_rows[idx].get("t_s")) or 0.0
                if spd < 12.0 or brg is None:
                    continue
                if 0 < idx < len(base_rows) - 1:
                    b0 = _to_float(base_rows[idx - 1].get("bearing_deg"))
                    b1 = _to_float(base_rows[idx + 1].get("bearing_deg"))
                    if b0 is not None and b1 is not None:
                        db = abs(((b1 - b0 + 540.0) % 360.0) - 180.0) * 0.5
                        if db < 2.0:
                            candidates.append((spd, t_val))
            if candidates:
                # Pick highest-speed straight cruising moment (most likely dead-center 0 deg!)
                ref_t_s = max(candidates, key=lambda x: x[0])[1]

        if ref_t_s is None:
            ref_t_s = duration_s * 0.5

        cap_i.set(cv2.CAP_PROP_POS_MSEC, ref_t_s * 1000.0)
        ok, ref_frm = cap_i.read()
        if ok:
            ref_gray = cv2.cvtColor(cv2.resize(ref_frm, (work_w, work_h), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
            rq, rflags = assess_frame_quality(ref_gray, "interior")
            if args.wheel_roi:
                cx, cy, cr = [int(x) for x in args.wheel_roi.split(",")]
                emblem = (cx, cy, cr)
            else:
                emblem = locate_vw_emblem_center(ref_gray, approx_norm=(0.515, 0.785))
                if emblem is None and rq >= args.min_quality:
                    emblem = (int(work_w * 0.515), int(work_h * 0.785), int(work_w * 0.025))
            if emblem is not None and rq >= args.min_quality:
                wheel_tracker = EmblemSteeringTracker(ref_gray, emblem[0], emblem[1], emblem[2], coarse_step=4)
                wheel_roi_info = {
                    "ref_t_s": round(ref_t_s, 2),
                    "cx": emblem[0],
                    "cy": emblem[1],
                    "radius": emblem[2],
                    "work_size": [work_w, work_h],
                    "ref_quality": rq,
                    "ref_flags": rflags,
                }
                print(f"  wheel emblem ref locked @ t={ref_t_s:.1f}s -> ({emblem[0]}, {emblem[1]}, r={emblem[2]}) q={rq:.2f}")
            else:
                print(f"  WARN: interior reference unavailable or occluded (q={rq:.2f}, flags={rflags})")
        cap_i.set(cv2.CAP_PROP_POS_FRAMES, 0)

    # Step 2: Single sequential pass across all cameras at target rate
    prev_f: Optional[np.ndarray] = None
    prev_r: Optional[np.ndarray] = None
    decay = math.exp(-eff_dt / max(args.tau_s, 0.25))

    def read_gray_at(cap: Optional[cv2.VideoCapture], frame_idx: int) -> Optional[np.ndarray]:
        if cap is None:
            return None
        ok, frm = cap.read()
        if not ok:
            return None
        small = cv2.resize(frm, (work_w, work_h), interpolation=cv2.INTER_AREA)
        return cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)

    def advance_grab(cap: Optional[cv2.VideoCapture], skip: int) -> None:
        if cap is None:
            return
        for _ in range(skip):
            cap.grab()

    raw_samples: List[Dict[str, Any]] = []
    for si, f_idx in enumerate(sample_frames):
        t_s = round(f_idx / src_fps, 3)
        gf = read_gray_at(cap_f, f_idx)
        gi = read_gray_at(cap_i, f_idx)
        gr = read_gray_at(cap_r, f_idx)
        if si + 1 < len(sample_frames):
            skip = max(0, sample_frames[si + 1] - f_idx - 1)
            advance_grab(cap_f, skip)
            advance_grab(cap_i, skip)
            advance_grab(cap_r, skip)

        # Quality assessment
        fq, fflags = assess_frame_quality(gf, "front") if gf is not None else (0.0, "missing")
        iq, iflags = assess_frame_quality(gi, "interior") if gi is not None else (0.0, "missing")
        rq, rflags = assess_frame_quality(gr, "rear") if gr is not None else (0.0, "missing")

        # Flow ego-motion (Front & Rear)
        f_yaw = f_pit = f_rol = None
        f_conf = 0.0
        if gf is not None and prev_f is not None and fq >= args.min_quality:
            f_yaw, f_pit, f_rol, f_conf = estimate_flow_motion(prev_f, gf, mask_f, eff_dt, focal_px, is_rear=False)
        r_yaw = r_pit = r_rol = None
        r_conf = 0.0
        if gr is not None and prev_r is not None and rq >= args.min_quality:
            r_yaw, r_pit, r_rol, r_conf = estimate_flow_motion(prev_r, gr, mask_r, eff_dt, focal_px, is_rear=True)

        prev_f = gf if fq >= args.min_quality else None
        prev_r = gr if rq >= args.min_quality else None

        # Steering wheel emblem tracking (gated by interior quality & correlation confidence)
        steer_ang: Optional[float] = None
        steer_conf = 0.0
        if gi is not None and wheel_tracker is not None and iq >= args.min_quality:
            steer_ang, steer_conf, _, _ = wheel_tracker.track(gi, min_conf=args.min_steer_conf)
            if steer_ang is None:
                wheel_tracker.last_ang = None  # Avoid stale unwrap after occlusion gap

        raw_samples.append(
            {
                "t_s": t_s,
                "fq": fq, "fflags": fflags,
                "iq": iq, "iflags": iflags,
                "rq": rq, "rflags": rflags,
                "f_yaw": f_yaw, "f_pit": f_pit, "f_rol": f_rol, "f_conf": f_conf,
                "r_yaw": r_yaw, "r_pit": r_pit, "r_rol": r_rol, "r_conf": r_conf,
                "steer_ang": steer_ang, "steer_conf": steer_conf,
            }
        )

    for c in (cap_f, cap_i, cap_r):
        if c is not None:
            c.release()

    # Step 2b: Estimate & decouple per-camera pitch-tilt yaw->roll leak
    # A camera pitched by theta leaks sin(theta) * yaw_rate into raw affine roll.
    def fit_yaw_roll_leak(yaw_key: str, rol_key: str, conf_key: str) -> Dict[str, Any]:
        pairs = [
            (s[yaw_key], s[rol_key])
            for s in raw_samples
            if s[yaw_key] is not None and s[rol_key] is not None and s[conf_key] >= 0.35
        ]
        n = len(pairs)
        if n < 20:
            return {"samples": n, "applied": False, "slope": 0.0, "intercept_dps": 0.0, "corr": None, "implied_tilt_deg": 0.0}
        ys = np.array([p[0] for p in pairs], dtype=np.float64)
        rs = np.array([p[1] for p in pairs], dtype=np.float64)
        if float(np.std(ys)) < 2.0 or float(np.std(rs)) < 1e-6:
            return {"samples": n, "applied": False, "slope": 0.0, "intercept_dps": 0.0, "corr": None, "implied_tilt_deg": 0.0}
        slope, intercept = np.polyfit(ys, rs, 1)
        corr = float(np.corrcoef(ys, rs)[0, 1])
        applied = bool(abs(corr) >= 0.25 and abs(slope) >= 0.04)
        eff_slope = float(max(-0.40, min(0.40, slope))) if applied else 0.0
        tilt_deg = math.degrees(math.asin(max(-1.0, min(1.0, float(slope)))))
        return {
            "samples": n,
            "applied": applied,
            "slope": round(eff_slope, 4),
            "raw_slope": round(float(slope), 4),
            "intercept_dps": round(float(intercept), 3),
            "corr": round(corr, 3),
            "implied_tilt_deg": round(tilt_deg, 2),
        }

    decouple_f = fit_yaw_roll_leak("f_yaw", "f_rol", "f_conf")
    decouple_r = fit_yaw_roll_leak("r_yaw", "r_rol", "r_conf")
    pitch_tilt_decoupling = {"front": decouple_f, "rear": decouple_r}
    for cam_name, dinfo in pitch_tilt_decoupling.items():
        if dinfo["applied"]:
            print(
                f"  pitch-tilt decoupled ({cam_name}): slope={dinfo['slope']:+.4f} "
                f"(tilt≈{dinfo['implied_tilt_deg']:+.2f} deg, r={dinfo['corr']:+.3f}, n={dinfo['samples']})"
            )

    # Step 2c: Fuse decoupled Front & Rear signals and run high-pass integrator
    pitch_state = 0.0
    roll_state = 0.0
    cv_rows: List[Dict[str, Any]] = []
    for s in raw_samples:
        t_s = s["t_s"]
        fq, fflags = s["fq"], s["fflags"]
        iq, iflags = s["iq"], s["iflags"]
        rq, rflags = s["rq"], s["rflags"]
        f_yaw, f_pit, f_rol, f_conf = s["f_yaw"], s["f_pit"], s["f_rol"], s["f_conf"]
        r_yaw, r_pit, r_rol, r_conf = s["r_yaw"], s["r_pit"], s["r_rol"], s["r_conf"]
        steer_ang, steer_conf = s["steer_ang"], s["steer_conf"]

        if decouple_f["applied"] and f_yaw is not None and f_rol is not None:
            f_rol = f_rol - decouple_f["slope"] * f_yaw
        if decouple_r["applied"] and r_yaw is not None and r_rol is not None:
            r_rol = r_rol - decouple_r["slope"] * r_yaw

        fused_yaw: Optional[float] = None
        fused_pit: Optional[float] = None
        fused_rol: Optional[float] = None
        ego_conf = 0.0
        fr_cons: Optional[float] = None

        has_f = f_yaw is not None and f_conf >= 0.30
        has_r = r_yaw is not None and r_conf >= 0.30
        if has_f and has_r:
            assert f_yaw is not None and r_yaw is not None and f_pit is not None and r_pit is not None and f_rol is not None and r_rol is not None
            dy_diff = abs(f_yaw - r_yaw)
            dp_diff = abs(f_pit - r_pit)
            dr_diff = abs(f_rol - r_rol)
            fr_cons = round(math.exp(-0.08 * dy_diff - 0.15 * dp_diff - 0.15 * dr_diff), 3)
            wf = f_conf
            wr = r_conf
            fused_yaw = (wf * f_yaw + wr * r_yaw) / (wf + wr)
            fused_pit = (wf * f_pit + wr * r_pit) / (wf + wr)
            fused_rol = (wf * f_rol + wr * r_rol) / (wf + wr)
            ego_conf = round(min(1.0, 0.5 * (f_conf + r_conf) * (0.65 + 0.35 * fr_cons)), 3)
        elif has_f:
            fused_yaw, fused_pit, fused_rol = f_yaw, f_pit, f_rol
            ego_conf = round(f_conf * 0.85, 3)
        elif has_r:
            fused_yaw, fused_pit, fused_rol = r_yaw, r_pit, r_rol
            ego_conf = round(r_conf * 0.80, 3)

        # High-passed leaky integrator for transient pitch (dive/squat) & roll
        if fused_pit is not None and fused_rol is not None and ego_conf >= 0.25:
            pitch_state = decay * pitch_state + fused_pit * eff_dt
            roll_state = decay * roll_state + fused_rol * eff_dt
            pitch_state = max(-12.0, min(12.0, pitch_state))
            roll_state = max(-15.0, min(15.0, roll_state))
            out_pit: Optional[float] = pitch_state
            out_rol: Optional[float] = roll_state
        else:
            pitch_state *= decay
            roll_state *= decay
            out_pit = None
            out_rol = None

        row: Dict[str, Any] = interp_base(base_ts, base_rows, t_s) if base_rows else {}
        row["t_s"] = t_s

        # Kinematic bicycle-model steering proxy (works through full 360+ deg turns & visor occlusion!)
        spd_ms = _to_float(row.get("speed_ms")) or 0.0
        rw_est: Optional[float] = None
        st_est: Optional[float] = None
        if fused_yaw is not None and ego_conf >= 0.35 and spd_ms >= 1.8:
            yaw_rad_s = math.radians(fused_yaw)
            rw_rad = math.atan((MK5_WHEELBASE_M * yaw_rad_s) / spd_ms)
            rw_est = max(-36.0, min(36.0, math.degrees(rw_rad)))
            st_est = rw_est * MK5_STEER_RATIO

        row.update(
            {
                "front_quality": fq,
                "front_flags": fflags,
                "interior_quality": iq,
                "interior_flags": iflags,
                "rear_quality": rq,
                "rear_flags": rflags,
                "horizon_pitch_deg": _fmt(out_pit, 3),
                "horizon_roll_deg": _fmt(out_rol, 3),
                "yaw_rate_vis_dps": _fmt(fused_yaw, 2),
                "ego_conf": _fmt(ego_conf, 3),
                "fr_consistency": _fmt(fr_cons, 3),
                "front_dyaw_dps": _fmt(f_yaw, 2),
                "rear_dyaw_dps": _fmt(r_yaw, 2),
                "steer_angle_deg": _fmt(steer_ang, 2),
                "steer_conf": _fmt(steer_conf, 3),
                "road_wheel_est_deg": _fmt(rw_est, 2),
                "steer_est_deg": _fmt(st_est, 1),
            }
        )
        cv_rows.append(row)

    # Step 3: Write high-res telemetry_cv.csv
    cv_cols = list(base_cols) if base_cols else ["t_s"]
    for k in CV_COLUMN_SCHEMA.keys():
        if k not in cv_cols:
            cv_cols.append(k)
    cv_csv_path = data_dir / "telemetry_cv.csv"
    with open(cv_csv_path, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=cv_cols, lineterminator="\n")
        writer.writeheader()
        for r in cv_rows:
            writer.writerow({k: r.get(k, "") for k in cv_cols})

    # Step 4: Merge 1 Hz snapshot into telemetry.csv (preserving Phase 1 columns)
    if base_rows:
        out_1hz_cols = list(base_cols)
        for k in CV_COLUMN_SCHEMA.keys():
            if k not in out_1hz_cols:
                out_1hz_cols.append(k)
        # Group cv_rows by nearest integer second
        by_sec: Dict[int, List[Dict[str, Any]]] = {}
        for r in cv_rows:
            sec = int(round(r["t_s"]))
            by_sec.setdefault(sec, []).append(r)
        for br in base_rows:
            sec = int(round(_to_float(br.get("t_s")) or 0.0))
            grp = by_sec.get(sec, [])
            if not grp:
                continue
            for k in CV_COLUMN_SCHEMA.keys():
                if k.endswith("_flags"):
                    # Keep non-'ok' flag if any sample inside that second saw an issue
                    uniq = []
                    for g in grp:
                        fv = str(g.get(k, "ok"))
                        if fv != "ok" and fv not in uniq:
                            uniq.append(fv)
                    br[k] = "|".join(uniq) if uniq else "ok"
                else:
                    nums = [_to_float(g.get(k)) for g in grp]
                    nums = [x for x in nums if x is not None]
                    br[k] = round(float(np.median(nums)), 3) if nums else ""
        with open(base_csv, "w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=out_1hz_cols, lineterminator="\n")
            writer.writeheader()
            for br in base_rows:
                writer.writerow({k: br.get(k, "") for k in out_1hz_cols})

    # Step 5: Compute independent sanity-check correlations vs GPS bearing rate (when moving > 5 mph)
    gps_yaw_pts: List[float] = []
    vis_yaw_pts: List[float] = []
    steer_pts: List[float] = []
    steer_gps_pts: List[float] = []
    steer_est_pts: List[float] = []
    steer_est_gps_pts: List[float] = []
    for i in range(1, len(cv_rows) - 1):
        spd = _to_float(cv_rows[i].get("speed_mph")) or 0.0
        b0 = _to_float(cv_rows[i - 1].get("bearing_deg"))
        b1 = _to_float(cv_rows[i + 1].get("bearing_deg"))
        vy = _to_float(cv_rows[i].get("yaw_rate_vis_dps"))
        sa = _to_float(cv_rows[i].get("steer_angle_deg"))
        se = _to_float(cv_rows[i].get("steer_est_deg"))
        if spd < 6.0 or b0 is None or b1 is None:
            continue
        # Compass bearing decreases on LEFT turn -> negate so LEFT = +
        gps_yaw = -(((b1 - b0 + 540.0) % 360.0) - 180.0) / (2.0 * eff_dt)
        if abs(gps_yaw) > 75.0:
            continue
        if vy is not None:
            gps_yaw_pts.append(gps_yaw)
            vis_yaw_pts.append(vy)
        if sa is not None:
            steer_pts.append(sa)
            steer_gps_pts.append(gps_yaw)
        if se is not None:
            steer_est_pts.append(se)
            steer_est_gps_pts.append(gps_yaw)

    def pct_valid(col: str) -> float:
        ok = sum(1 for r in cv_rows if _to_float(r.get(col)) is not None)
        return round(100.0 * ok / max(1, len(cv_rows)), 1)

    def flag_counts(col: str) -> Dict[str, int]:
        counts: Dict[str, int] = {}
        for r in cv_rows:
            for tok in str(r.get(col, "")).split("|"):
                if tok:
                    counts[tok] = counts.get(tok, 0) + 1
        return counts

    fr_vals = [_to_float(r.get("fr_consistency")) for r in cv_rows]
    fr_vals = [x for x in fr_vals if x is not None]

    report = {
        "trio_id": trio_dir.name,
        "sample_count": len(cv_rows),
        "sample_rate_hz": round(1.0 / eff_dt, 2),
        "valid_coverage_pct": {
            "horizon_pitch_deg": pct_valid("horizon_pitch_deg"),
            "horizon_roll_deg": pct_valid("horizon_roll_deg"),
            "yaw_rate_vis_dps": pct_valid("yaw_rate_vis_dps"),
            "steer_est_deg": pct_valid("steer_est_deg"),
            "steer_angle_deg": pct_valid("steer_angle_deg"),
        },
        "quality_flags": {
            "front": flag_counts("front_flags"),
            "interior": flag_counts("interior_flags"),
            "rear": flag_counts("rear_flags"),
        },
        "mean_fr_consistency": round(float(np.mean(fr_vals)), 3) if fr_vals else None,
        "corr_visual_yaw_vs_gps_yaw": _safe_corr(vis_yaw_pts, gps_yaw_pts),
        "corr_steer_est_vs_gps_yaw": _safe_corr(steer_est_pts, steer_est_gps_pts),
        "corr_steer_angle_vs_gps_yaw": _safe_corr(steer_pts, steer_gps_pts),
        "pitch_tilt_decoupling": pitch_tilt_decoupling,
        "wheel_roi": wheel_roi_info,
        "parameters": {
            "hfov_deg": args.hfov_deg,
            "tau_s": args.tau_s,
            "min_quality": args.min_quality,
            "min_steer_conf": args.min_steer_conf,
        },
    }
    report_path = data_dir / "cv_report.json"
    report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    plot_path = data_dir / "cv_diagnostics.png"
    if not args.no_plot:
        build_diagnostics_plot(cv_rows, plot_path)

    # Update manifest.json cleanly
    manifest_path = data_dir / "manifest.json"
    if manifest_path.exists():
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        manifest["files"]["telemetry_cv_csv"] = cv_csv_path.name
        manifest["files"]["cv_report_json"] = report_path.name
        manifest["files"]["cv_diagnostics_png"] = plot_path.name if plot_path.exists() else None
        manifest["columns"].update(CV_COLUMN_SCHEMA)
        manifest["phase2_cv"] = report
        manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")

    print(f"  wrote {cv_csv_path.name}: {len(cv_rows)} rows")
    print(f"  coverage: {report['valid_coverage_pct']}")
    print(f"  F/R consistency: {report['mean_fr_consistency']}")
    print(f"  corr(vis_yaw, gps_yaw): {report['corr_visual_yaw_vs_gps_yaw']}")
    print(f"  corr(steer,   gps_yaw): {report['corr_steer_angle_vs_gps_yaw']}")
    print(f"  flags: {report['quality_flags']}")
    if plot_path.exists():
        print(f"  wrote {plot_path.name}")


if __name__ == "__main__":
    main()
