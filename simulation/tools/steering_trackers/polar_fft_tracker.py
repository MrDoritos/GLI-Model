"""Self-centering 3D-plane Polar FFT circular cross-correlation tracker."""
from __future__ import annotations

from typing import Optional, Tuple

import cv2
import numpy as np

from . import PlaneModel, TrackerObs, grad_mag_norm, wrap_180, wrap_diff_180


class PolarFFTTracker:
    """Fast (~1.3 ms/frame) 1D FFT tracker on the 3D-rectified steering wheel plane.

    When passed a per-frame `hub_xy` (from VW badge ellipse or dash anchor), it
    dynamically re-centers the homography so mount/tilt shifts never break lock.
    """

    def __init__(
        self,
        ref_gray: np.ndarray,
        plane: PlaneModel,
        out_sz: int = 280,
        scale_px: float = 420.0,
        r_in_frac: float = 0.06,
        r_out_frac: float = 0.44,
        n_r: int = 44,
        n_theta: int = 720,
        continuity_penalty: float = 0.03,
    ):
        self.plane = plane
        self.out_sz = out_sz
        self.scale_px = scale_px
        self.r_in_frac = r_in_frac
        self.r_out_frac = r_out_frac
        self.n_r = n_r
        self.n_theta = n_theta
        self.continuity_penalty = continuity_penalty
        self.center = (out_sz * 0.5, out_sz * 0.5)
        self.r_out = out_sz * r_out_frac

        self.H_ref = plane.homography_to_plane(out_sz=out_sz, scale_px=scale_px)
        self.ref_warp = cv2.warpPerspective(ref_gray, self.H_ref, (out_sz, out_sz), flags=cv2.INTER_LINEAR)
        self.ref_polar = self._polar_grad(self.ref_warp)
        self.ref_fft = np.fft.rfft(self.ref_polar, axis=1)
        self.ref_energy = float(np.sum(self.ref_polar ** 2))
        self.last_ang: Optional[float] = 0.0

    def _polar_grad(self, warp_gray: np.ndarray) -> np.ndarray:
        gm = grad_mag_norm(warp_gray)
        pol = cv2.warpPolar(
            gm,
            (self.n_r, self.n_theta),
            self.center,
            self.r_out,
            flags=cv2.INTER_LINEAR | cv2.WARP_POLAR_LINEAR,
        ).T
        r_start = max(0, int(self.n_r * (self.r_in_frac / self.r_out_frac)))
        pol = pol[r_start:, :]
        w = np.linspace(1.25, 0.80, pol.shape[0], dtype=np.float32)[:, None]
        pol = pol * w
        pol -= pol.mean(axis=1, keepdims=True)
        return pol

    def warp(self, gray: np.ndarray, hub_xy: Optional[Tuple[float, float]] = None) -> np.ndarray:
        if hub_xy is not None:
            H = self.plane.homography_to_plane(cx=hub_xy[0], cy=hub_xy[1], out_sz=self.out_sz, scale_px=self.scale_px)
            if H is None:
                H = self.H_ref
        else:
            H = self.H_ref
        return cv2.warpPerspective(gray, H, (self.out_sz, self.out_sz), flags=cv2.INTER_LINEAR)

    def track(
        self,
        gray: np.ndarray,
        hub_xy: Optional[Tuple[float, float]] = None,
        min_conf: float = 0.16,
    ) -> Tuple[TrackerObs, np.ndarray]:
        warp_img = self.warp(gray, hub_xy)
        pol = self._polar_grad(warp_img)
        cur_fft = np.fft.rfft(pol, axis=1)
        cc = np.fft.irfft(np.sum(cur_fft * np.conj(self.ref_fft), axis=0), n=self.n_theta)
        denom = float(np.sqrt(float(np.sum(pol ** 2)) * self.ref_energy) + 1e-6)
        cc = cc / denom

        # OpenCV warpPolar theta increases CW on screen -> negate so LEFT/CCW = +
        cand_angs = -(((np.arange(self.n_theta) / self.n_theta) * 360.0 + 180.0) % 360.0 - 180.0)
        if self.last_ang is not None and self.continuity_penalty > 0.0:
            d_ang = np.abs(((cand_angs - self.last_ang + 540.0) % 360.0) - 180.0)
            eff = cc - self.continuity_penalty * (d_ang / 180.0)
        else:
            eff = cc

        idx = int(np.argmax(eff))
        peak = float(cc[idx])
        d_idx = np.abs(((np.arange(self.n_theta) - idx + self.n_theta // 2) % self.n_theta) - self.n_theta // 2)
        side = cc[d_idx > int(self.n_theta * 25.0 / 360.0)]
        second = float(np.max(side)) if side.size else 0.0
        snr = (peak - second) / (float(np.std(side)) + 1e-5)
        conf = max(0.0, min(1.0, peak * 1.45))

        p_prev, p_curr, p_next = float(cc[(idx - 1) % self.n_theta]), float(cc[idx]), float(cc[(idx + 1) % self.n_theta])
        den = p_prev - 2.0 * p_curr + p_next
        db = max(-0.5, min(0.5, 0.5 * (p_prev - p_next) / den)) if abs(den) > 1e-6 else 0.0
        ang_mod = wrap_180(-(((idx + db) / self.n_theta) * 360.0))

        if conf < min_conf:
            return TrackerObs(None, conf, hub_xy=hub_xy, aux={"snr": snr, "peak": peak}), warp_img

        if self.last_ang is not None:
            diff = wrap_diff_180(ang_mod, self.last_ang)
            ang_out = self.last_ang + diff if abs(diff) <= 135.0 else ang_mod
        else:
            ang_out = ang_mod
        self.last_ang = ang_out
        return TrackerObs(ang_out, conf, hub_xy=hub_xy, aux={"snr": snr, "peak": peak}), warp_img
