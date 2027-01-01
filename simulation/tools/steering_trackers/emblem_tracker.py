"""Rotated gradient-magnitude matchTemplate steering tracker (shift-immune)."""
from __future__ import annotations

from typing import List, Optional, Tuple

import cv2
import numpy as np

from . import TrackerObs, grad_mag_norm, wrap_180, wrap_diff_180


class EmblemCorrTracker:
    """Shift-immune template tracker with configurable zero-angle prior."""

    def __init__(
        self,
        ref_gray: np.ndarray,
        cx: int,
        cy: int,
        radius: int,
        coarse_step: int = 6,
        continuity_penalty: float = 0.04,
    ):
        self.h, self.w = ref_gray.shape[:2]
        self.cx = int(cx)
        self.cy = int(cy)
        self.r = int(radius)
        self.patch_r = max(24, int(round(radius * 1.30)))
        self.patch_sz = self.patch_r * 2 + 1
        self.coarse_step = coarse_step
        self.continuity_penalty = continuity_penalty

        yy, xx = np.ogrid[: self.patch_sz, : self.patch_sz]
        dist = np.hypot(xx - self.patch_r, yy - self.patch_r)
        self.mask = (dist <= self.patch_r - 1).astype(np.float32)

        x0, x1 = max(0, self.cx - self.patch_r), min(self.w, self.cx + self.patch_r + 1)
        y0, y1 = max(0, self.cy - self.patch_r), min(self.h, self.cy + self.patch_r + 1)
        base_patch = np.zeros((self.patch_sz, self.patch_sz), dtype=np.uint8)
        px0 = self.patch_r - (self.cx - x0)
        py0 = self.patch_r - (self.cy - y0)
        base_patch[py0 : py0 + (y1 - y0), px0 : px0 + (x1 - x0)] = ref_gray[y0:y1, x0:x1]
        self.base_grad = grad_mag_norm(base_patch) * self.mask

        self.angles = list(range(-180, 180, coarse_step))
        self.templates: List[np.ndarray] = []
        center = (float(self.patch_r), float(self.patch_r))
        for ang in self.angles:
            M = cv2.getRotationMatrix2D(center, ang, 1.0)
            rot = cv2.warpAffine(self.base_grad, M, (self.patch_sz, self.patch_sz), flags=cv2.INTER_LINEAR, borderValue=0.0)
            rot *= self.mask
            self.templates.append(rot / (float(np.linalg.norm(rot)) + 1e-6))

        self.last_ang: Optional[float] = 0.0

    def track(self, gray: np.ndarray, min_conf: float = 0.35) -> TrackerObs:
        mx = int(self.w * 0.095)
        my = int(self.h * 0.075)
        x0 = max(0, self.cx - mx - self.patch_r)
        x1 = min(self.w, self.cx + mx + self.patch_r + 1)
        y0 = max(0, self.cy - my - self.patch_r)
        y1 = min(self.h, self.cy + my + self.patch_r + 1)

        roi = gray[y0:y1, x0:x1]
        if roi.shape[0] < self.patch_sz or roi.shape[1] < self.patch_sz:
            return TrackerObs(None, 0.0)

        sg = grad_mag_norm(roi)
        raw_scores = np.empty(len(self.angles), dtype=np.float32)
        eff_scores = np.empty(len(self.angles), dtype=np.float32)
        locs: List[Tuple[int, int]] = []

        for i, tmpl in enumerate(self.templates):
            res = cv2.matchTemplate(sg, tmpl, cv2.TM_CCOEFF_NORMED)
            _, mv, _, ml = cv2.minMaxLoc(res)
            raw_scores[i] = mv
            if self.last_ang is not None and self.continuity_penalty > 0.0:
                d_ang = abs(wrap_diff_180(self.angles[i], self.last_ang))
                eff_scores[i] = mv - self.continuity_penalty * (d_ang / 180.0)
            else:
                eff_scores[i] = mv
            locs.append(ml)

        bi = int(np.argmax(eff_scores))
        conf = max(0.0, min(1.0, float(raw_scores[bi])))
        if conf < min_conf:
            self.last_ang = None
            return TrackerObs(None, conf)

        n = len(raw_scores)
        sp, sc, sn = float(raw_scores[(bi - 1) % n]), float(raw_scores[bi]), float(raw_scores[(bi + 1) % n])
        den = sp - 2.0 * sc + sn
        db = max(-0.5, min(0.5, 0.5 * (sp - sn) / den)) if abs(den) > 1e-6 else 0.0
        ang_mod = wrap_180(self.angles[bi] + db * self.coarse_step)

        ex = float(x0 + locs[bi][0] + self.patch_r)
        ey = float(y0 + locs[bi][1] + self.patch_r)
        if self.last_ang is not None:
            diff = wrap_diff_180(ang_mod, self.last_ang)
            ang_out = self.last_ang + diff if abs(diff) <= 135.0 else ang_mod
        else:
            ang_out = ang_mod
        self.last_ang = ang_out
        return TrackerObs(ang_out, conf, hub_xy=(ex, ey))
