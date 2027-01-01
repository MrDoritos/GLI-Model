"""Steering-wheel 3D plane solvers and camera/column drift detectors."""
from __future__ import annotations

import math
from typing import List, Optional, Tuple

import cv2
import numpy as np
from scipy.optimize import minimize

from . import PlaneModel


def detect_bezel_dots(
    gray_hi: np.ndarray,
    center_xy: Tuple[float, float],
    rx: float = 68.0,
    ry: float = 28.0,
    tophat_thr: int = 28,
    min_area: int = 3,
    max_area: int = 60,
    merge_deg: float = 18.0,
) -> np.ndarray:
    """Detect the 8 rivet dots around the Mk5 GLI VW bezel with angular NMS.

    Merges duplicate/split specks within `merge_deg` keeping the highest
    top-hat peak so frames never emit 9+ false dots.
    Returns (M, 2) float64 pixel coordinates in `gray_hi`.
    """
    h, w = gray_hi.shape[:2]
    cx, cy = center_xy
    x0 = max(0, int(round(cx - rx * 1.45)))
    x1 = min(w, int(round(cx + rx * 1.45)))
    y0 = max(0, int(round(cy - ry * 1.75)))
    y1 = min(h, int(round(cy + ry * 1.75)))
    crop = gray_hi[y0:y1, x0:x1]
    if crop.size < 200:
        return np.zeros((0, 2), dtype=np.float64)

    kern = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))
    th = cv2.morphologyEx(crop, cv2.MORPH_TOPHAT, kern)
    _, labels, stats, cents = cv2.connectedComponentsWithStats((th > tophat_thr).astype(np.uint8))

    raw_pts = []
    for i in range(1, len(stats)):
        area = int(stats[i, cv2.CC_STAT_AREA])
        if not (min_area <= area <= max_area):
            continue
        px = float(cents[i, 0]) + x0
        py = float(cents[i, 1]) + y0
        d = math.hypot((px - cx) / max(rx, 1.0), (py - cy) / max(ry, 1.0))
        if not (0.76 <= d <= 1.24):
            continue
        peak = float(th[labels == i].max())
        ang = math.degrees(math.atan2((py - cy) / max(ry, 1.0), (px - cx) / max(rx, 1.0))) % 360.0
        raw_pts.append((peak, px, py, ang))

    # Angular NMS (keep strongest response within ±merge_deg around the ring)
    raw_pts.sort(key=lambda t: -t[0])
    kept: List[Tuple[float, float, float, float]] = []
    for item in raw_pts:
        ang = item[3]
        if all(abs(((ang - k[3] + 540.0) % 360.0) - 180.0) >= merge_deg for k in kept):
            kept.append(item)
        if len(kept) >= 8:
            break

    if not kept:
        return np.zeros((0, 2), dtype=np.float64)
    return np.array([[k[1], k[2]] for k in kept], dtype=np.float64)


class EllipticalBadgeSolver:
    """Fast hub locator via VW chrome ring ellipse fitting (no outer rim needed)."""

    def __init__(self, approx_norm: Tuple[float, float] = (0.54, 0.69)):
        self.approx_norm = approx_norm

    def locate(self, gray: np.ndarray, prev_xy: Optional[Tuple[float, float]] = None) -> Optional[Tuple[float, float, float, float]]:
        """Return (cx, cy, major_px, minor_px) of the VW outer bezel ellipse."""
        h, w = gray.shape[:2]
        if prev_xy is not None:
            ax, ay = prev_xy
            rw, rh = w * 0.08, h * 0.09
        else:
            ax, ay = w * self.approx_norm[0], h * self.approx_norm[1]
            rw, rh = w * 0.14, h * 0.14

        x0, x1 = max(0, int(ax - rw)), min(w, int(ax + rw))
        y0, y1 = max(0, int(ay - rh)), min(h, int(ay + rh))
        roi = gray[y0:y1, x0:x1]
        if roi.size < 400:
            return None

        scale_w = w / 960.0
        edges = cv2.Canny(cv2.GaussianBlur(roi, (3, 3), 0.8), 55, 150)
        cnts, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_NONE)

        best, best_score = None, -1.0
        for c in cnts:
            if len(c) < max(22, int(24 * scale_w)):
                continue
            (ex, ey), (ma, MA), _ = cv2.fitEllipse(c)
            ew, eh = (MA, ma) if MA >= ma else (ma, MA)
            if not (38 * scale_w <= ew <= 84 * scale_w and 15 * scale_w <= eh <= 42 * scale_w):
                continue
            ar = ew / max(eh, 1e-3)
            if not (1.6 <= ar <= 3.1):
                continue
            pts = c.reshape(-1, 2).astype(np.float64)
            d = np.hypot((pts[:, 0] - ex) / (ew * 0.5), (pts[:, 1] - ey) / (eh * 0.5))
            inl = float(np.mean(np.abs(d - 1.0) < 0.12))
            if inl < 0.72:
                continue
            # Slight preference for staying close to expected hub center
            dist_pen = 1.0 / (1.0 + 0.015 * math.hypot((ex + x0) - ax, (ey + y0) - ay) / scale_w)
            score = inl * len(c) * dist_pen
            if score > best_score:
                best_score = score
                best = (float(ex + x0), float(ey + y0), float(ew), float(eh))
        return best


class OctagonDotSolver:
    """Solves exact 3D steering-column plane normal (pitch, yaw) from 8 bezel dots.

    Uses the regular 8-gon constraint (equal radius + 45.00° spacing) across one
    or more frames, breaking the single-ellipse (pitch, yaw) ambiguity cleanly.
    """

    def __init__(self, K_cam: np.ndarray):
        self.K_cam = K_cam.astype(np.float64)
        self.K_inv = np.linalg.inv(self.K_cam)

    def _project_dots(self, pts: np.ndarray, pd: float, yd: float, cx_ref: float, cy_ref: float) -> Optional[np.ndarray]:
        ap, ay = math.radians(pd), math.radians(yd)
        n = np.array([math.sin(ay) * math.cos(ap), math.sin(ap), -math.cos(ay) * math.cos(ap)], dtype=np.float64)
        n /= np.linalg.norm(n)
        u = np.cross(np.array([0.0, 1.0, 0.0]), -n)
        nu = float(np.linalg.norm(u))
        if nu < 1e-6:
            return None
        u /= nu
        v = np.cross(-n, u)
        v /= np.linalg.norm(v)
        ray0 = self.K_inv @ np.array([cx_ref, cy_ref, 1.0])
        d0 = float(np.dot(ray0, n))
        if abs(d0) < 0.08:
            return None
        P0 = ray0 * (-1.0 / d0)
        H_c2p = np.linalg.inv(self.K_cam @ np.column_stack([u, v, P0]))
        ph = np.hstack([pts, np.ones((len(pts), 1))])
        q = (H_c2p @ ph.T).T
        if np.any(q[:, 2] <= 0.05):
            return None
        return q[:, :2] / q[:, 2:3]

    def solve(self, dot_sets: List[np.ndarray], ref_center: Tuple[float, float]) -> Optional[PlaneModel]:
        valid_sets = [d for d in dot_sets if d is not None and len(d) >= 5]
        if not valid_sets:
            return None
        cx_ref, cy_ref = ref_center

        def cost(params: Tuple[float, float]) -> float:
            pd, yd = params
            err = 0.0
            radii = []
            for pts in valid_sets:
                xy = self._project_dots(pts, pd, yd, cx_ref, cy_ref)
                if xy is None:
                    return 1e6
                A = np.column_stack([2.0 * xy[:, 0], 2.0 * xy[:, 1], np.ones(len(xy))])
                b = xy[:, 0] ** 2 + xy[:, 1] ** 2
                sol, *_ = np.linalg.lstsq(A, b, rcond=None)
                cx, cy = sol[0], sol[1]
                r = np.hypot(xy[:, 0] - cx, xy[:, 1] - cy)
                rm = float(np.mean(r))
                if rm < 1e-4 or rm > 10.0:
                    return 1e6
                radii.append(rm)
                err += 15.0 * float(np.mean(((r - rm) / rm) ** 2))
                ang = np.degrees(np.arctan2(xy[:, 1] - cy, xy[:, 0] - cx))
                a8 = np.radians(8.0 * ang)
                coh = math.hypot(float(np.mean(np.cos(a8))), float(np.mean(np.sin(a8))))
                err += (1.0 - coh) * 4.0
            if len(radii) >= 2:
                err += 5.0 * float(np.var(radii) / (np.mean(radii) ** 2 + 1e-9))
            return err

        best_c, best_p = 1e9, (-70.0, 0.0)
        for pd in np.linspace(-83.0, -35.0, 49):
            for yd in np.linspace(-30.0, 30.0, 31):
                c = cost((float(pd), float(yd)))
                if c < best_c:
                    best_c, best_p = c, (float(pd), float(yd))

        opt = minimize(cost, best_p, method="Nelder-Mead", options={"xatol": 1e-3, "fatol": 1e-9})
        opt_p, opt_y = float(opt.x[0]), float(opt.x[1])

        ang_rms_list, r_std_list = [], []
        for pts in valid_sets:
            xy = self._project_dots(pts, opt_p, opt_y, cx_ref, cy_ref)
            if xy is None:
                continue
            A = np.column_stack([2.0 * xy[:, 0], 2.0 * xy[:, 1], np.ones(len(xy))])
            b = xy[:, 0] ** 2 + xy[:, 1] ** 2
            sol, *_ = np.linalg.lstsq(A, b, rcond=None)
            cx, cy = sol[0], sol[1]
            r = np.hypot(xy[:, 0] - cx, xy[:, 1] - cy)
            rm = float(np.mean(r))
            r_std_list.append(100.0 * float(np.std(r)) / max(rm, 1e-6))
            ang = np.degrees(np.arctan2(xy[:, 1] - cy, xy[:, 0] - cx)) % 360.0
            a8 = np.radians(8.0 * ang)
            ph = (math.degrees(math.atan2(float(np.mean(np.sin(a8))), float(np.mean(np.cos(a8))))) / 8.0) % 45.0
            res = ((ang - ph + 22.5) % 45.0) - 22.5
            ang_rms_list.append(float(np.sqrt(np.mean(res ** 2))))

        return PlaneModel(
            pitch_deg=opt_p,
            yaw_deg=opt_y,
            cx=cx_ref,
            cy=cy_ref,
            K_cam=self.K_cam.copy(),
            ang_rms_deg=float(np.median(ang_rms_list)) if ang_rms_list else 99.0,
            r_std_pct=float(np.median(r_std_list)) if r_std_list else 99.0,
            source="octagon_dots",
        )


class StaticDashAnchor:
    """Tracks a fixed center-console/radio patch to detect camera-mount bumps."""

    def __init__(self, ref_gray: np.ndarray, roi_norm: Tuple[float, float, float, float] = (0.04, 0.72, 0.24, 0.96), search_px: int = 36):
        h, w = ref_gray.shape[:2]
        self.x0 = int(w * roi_norm[0])
        self.y0 = int(h * roi_norm[1])
        self.x1 = int(w * roi_norm[2])
        self.y1 = int(h * roi_norm[3])
        self.search_px = search_px
        self.tmpl = ref_gray[self.y0:self.y1, self.x0:self.x1].copy()

    def measure_shift(self, gray: np.ndarray) -> Tuple[float, float, float]:
        """Return (dx_px, dy_px, conf) of the static dashboard relative to reference."""
        h, w = gray.shape[:2]
        sx0 = max(0, self.x0 - self.search_px)
        sy0 = max(0, self.y0 - self.search_px)
        sx1 = min(w, self.x1 + self.search_px)
        sy1 = min(h, self.y1 + self.search_px)
        sr = gray[sy0:sy1, sx0:sx1]
        if sr.shape[0] < self.tmpl.shape[0] or sr.shape[1] < self.tmpl.shape[1]:
            return 0.0, 0.0, 0.0
        res = cv2.matchTemplate(sr, self.tmpl, cv2.TM_CCOEFF_NORMED)
        _, max_v, _, max_loc = cv2.minMaxLoc(res)
        dx = float(sx0 + max_loc[0] - self.x0)
        dy = float(sy0 + max_loc[1] - self.y0)
        return dx, dy, float(max(0.0, min(1.0, max_v)))
