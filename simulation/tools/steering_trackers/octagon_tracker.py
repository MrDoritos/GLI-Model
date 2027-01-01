"""8-dot regular octagon bezel tracker (mod 45 deg precision phase + self-diagnostics)."""
from __future__ import annotations

import math
from typing import Optional, Tuple

import numpy as np

from . import PlaneModel, TrackerObs
from .plane_solvers import detect_bezel_dots


class OctagonDotTracker:
    """Tracks the 8 bezel dots around the VW emblem on the calibrated 3D plane.

    Returns phase angle in [0, 45) deg (mod 45 deg because the octagon is 8-fold
    symmetric) along with circularity/angular RMS self-diagnostics. Disambiguate
    to full -540..+540 deg via frame-to-frame unwrap or TwoPassSteeringFusion.
    """

    def __init__(self, plane_hi: PlaneModel, scale_px: float = 1550.0, out_sz: int = 420):
        self.plane = plane_hi
        self.scale_px = scale_px
        self.out_sz = out_sz
        self.ref_phase: Optional[float] = None
        self.last_phase: Optional[float] = None
        self.last_unwrapped: Optional[float] = 0.0

    def _phase_from_dots(self, dots_hi: np.ndarray, hub_hi: Tuple[float, float]) -> Optional[Tuple[float, float, float, float]]:
        H = self.plane.homography_to_plane(cx=hub_hi[0], cy=hub_hi[1], out_sz=self.out_sz, scale_px=self.scale_px)
        if H is None or len(dots_hi) < 4:
            return None
        ph = np.hstack([dots_hi, np.ones((len(dots_hi), 1))])
        q = (H @ ph.T).T
        xy = q[:, :2] / q[:, 2:3]
        # Fit circle center on the projected plane
        A = np.column_stack([2.0 * xy[:, 0], 2.0 * xy[:, 1], np.ones(len(xy))])
        b = xy[:, 0] ** 2 + xy[:, 1] ** 2
        sol, *_ = np.linalg.lstsq(A, b, rcond=None)
        cx, cy = sol[0], sol[1]
        r = np.hypot(xy[:, 0] - cx, xy[:, 1] - cy)
        rm = float(np.mean(r))
        if rm < 20.0:
            return None
        r_std_pct = 100.0 * float(np.std(r)) / rm
        # Negate atan2 screen CW angle so CCW/LEFT = +
        ang = (-np.degrees(np.arctan2(xy[:, 1] - cy, xy[:, 0] - cx))) % 360.0
        a8 = np.radians(8.0 * ang)
        coh = math.hypot(float(np.mean(np.cos(a8))), float(np.mean(np.sin(a8))))
        phase = (math.degrees(math.atan2(float(np.mean(np.sin(a8))), float(np.mean(np.cos(a8))))) / 8.0) % 45.0
        res = ((ang - phase + 22.5) % 45.0) - 22.5
        ang_rms = float(np.sqrt(np.mean(res ** 2)))
        return phase, coh, ang_rms, r_std_pct

    def track(self, gray_hi: np.ndarray, hub_hi: Tuple[float, float], rx_hi: float = 68.0, ry_hi: float = 28.0) -> TrackerObs:
        dots = detect_bezel_dots(gray_hi, hub_hi, rx=rx_hi, ry=ry_hi)
        if len(dots) < 4:
            return TrackerObs(None, 0.0, hub_xy=hub_hi, aux={"n_dots": float(len(dots))})
        out = self._phase_from_dots(dots, hub_hi)
        if out is None:
            return TrackerObs(None, 0.0, hub_xy=hub_hi, aux={"n_dots": float(len(dots))})

        phase, coh, ang_rms, r_std_pct = out
        if self.ref_phase is None:
            self.ref_phase = phase

        # Relative phase mod 45 deg
        rel_mod45 = ((phase - self.ref_phase + 22.5) % 45.0) - 22.5
        conf = float(np.clip(coh * (len(dots) / 7.0) * math.exp(-0.10 * ang_rms), 0.0, 1.0))

        # Local frame-to-frame unwrap (valid when |dtheta| < 22.5 deg per sample)
        if self.last_unwrapped is not None and conf >= 0.35:
            diff45 = ((rel_mod45 - self.last_unwrapped + 22.5) % 45.0) - 22.5
            ang_out = self.last_unwrapped + diff45
            self.last_unwrapped = ang_out
        else:
            ang_out = None

        self.last_phase = rel_mod45
        return TrackerObs(
            ang_out,
            conf,
            hub_xy=hub_hi,
            aux={
                "n_dots": float(len(dots)),
                "phase_mod45": rel_mod45,
                "ang_rms_deg": ang_rms,
                "r_std_pct": r_std_pct,
                "coh": coh,
            },
        )
