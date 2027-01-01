"""Robust radial-filtered Lucas-Kanade angular flow tracker on the wheel face."""
from __future__ import annotations

from typing import Optional

import cv2
import numpy as np

from . import TrackerObs


class WheelLKFlowTracker:
    """Estimates incremental frame-to-frame steering angle delta (CCW/LEFT = +)."""

    def __init__(self, ref_warp: np.ndarray, r_in_frac: float = 0.08, r_out_frac: float = 0.42):
        self.prev_warp = ref_warp.copy()
        sz = ref_warp.shape[0]
        self.c = sz * 0.5
        yy, xx = np.ogrid[:sz, :sz]
        rr = np.hypot(xx - self.c, yy - self.c)
        self.mask = ((rr >= sz * r_in_frac) & (rr <= sz * r_out_frac)).astype(np.uint8) * 255
        self.est_ang = 0.0

    def track(self, cur_warp: np.ndarray) -> TrackerObs:
        p0 = cv2.goodFeaturesToTrack(
            self.prev_warp, maxCorners=90, qualityLevel=0.035, minDistance=7, mask=self.mask
        )
        if p0 is None or len(p0) < 8:
            self.prev_warp = cur_warp
            return TrackerObs(None, 0.0, delta_deg=None, aux={"n_inl": 0.0})

        p1, st, _ = cv2.calcOpticalFlowPyrLK(self.prev_warp, cur_warp, p0, None, winSize=(15, 15), maxLevel=2)
        self.prev_warp = cur_warp
        ok = st.ravel() == 1
        if int(ok.sum()) < 6:
            return TrackerObs(None, 0.0, delta_deg=None, aux={"n_inl": 0.0})

        q0 = p0[ok].reshape(-1, 2) - self.c
        q1 = p1[ok].reshape(-1, 2) - self.c
        r0 = np.hypot(q0[:, 0], q0[:, 1])
        r1 = np.hypot(q1[:, 0], q1[:, 1])
        # Reject points whose radius changes sharply (moving hands/occlusion)
        keep = np.abs(r1 - r0) < 6.0
        if int(keep.sum()) < 6:
            return TrackerObs(None, 0.0, delta_deg=None, aux={"n_inl": 0.0})

        a0 = np.arctan2(q0[keep, 1], q0[keep, 0])
        a1 = np.arctan2(q1[keep, 1], q1[keep, 0])
        # Negate screen CW angle so CCW/LEFT = +
        da = -np.degrees(((a1 - a0 + np.pi) % (2.0 * np.pi)) - np.pi)
        med_da = float(np.median(da))
        mad = float(np.median(np.abs(da - med_da)))
        inliers = np.abs(da - med_da) <= max(2.0, 2.5 * mad)
        n_inl = int(inliers.sum())
        if n_inl < 5:
            return TrackerObs(None, 0.0, delta_deg=None, aux={"n_inl": float(n_inl)})

        step = float(np.median(da[inliers]))
        if abs(step) > 55.0:
            return TrackerObs(None, 0.0, delta_deg=None, aux={"n_inl": float(n_inl)})

        self.est_ang += step
        conf = float(np.clip(n_inl / 28.0, 0.15, 0.95))
        return TrackerObs(self.est_ang, conf, delta_deg=step, aux={"n_inl": float(n_inl), "mad": mad})
