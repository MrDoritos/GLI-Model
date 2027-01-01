"""Modular steering wheel plane solvers and multi-tracker suite."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np


@dataclass(frozen=True)
class PlaneModel:
    """Calibrated 3D steering-column plane relative to a rectified virtual camera."""

    pitch_deg: float          # normal elevation relative to camera -Z axis
    yaw_deg: float            # normal azimuth relative to camera -Z axis
    cx: float                 # reference hub center X (in rectified coords)
    cy: float                 # reference hub center Y (in rectified coords)
    K_cam: np.ndarray         # 3x3 virtual pinhole camera intrinsics
    ang_rms_deg: float = 0.0  # fit residual vs regular 8-gon (if solved by dots)
    r_std_pct: float = 0.0    # radial std % across detected bezel dots
    source: str = "ellipse"   # "octagon_dots" | "badge_ellipse" | "manual"

    def homography_to_plane(self, cx: Optional[float] = None, cy: Optional[float] = None,
                            out_sz: int = 320, scale_px: float = 900.0) -> Optional[np.ndarray]:
        """Return 3x3 homography H mapping rectified camera pixels -> front-on wheel plane."""
        hx = self.cx if cx is None else cx
        hy = self.cy if cy is None else cy
        ap = np.radians(self.pitch_deg)
        ay = np.radians(self.yaw_deg)
        n = np.array([
            np.sin(ay) * np.cos(ap),
            np.sin(ap),
            -np.cos(ay) * np.cos(ap),
        ], dtype=np.float64)
        n /= np.linalg.norm(n)
        u = np.cross(np.array([0.0, 1.0, 0.0]), -n)
        nu = float(np.linalg.norm(u))
        if nu < 1e-6:
            return None
        u /= nu
        v = np.cross(-n, u)
        v /= np.linalg.norm(v)
        ray0 = np.linalg.inv(self.K_cam) @ np.array([hx, hy, 1.0], dtype=np.float64)
        d0 = float(np.dot(ray0, n))
        if abs(d0) < 0.06:
            return None
        P0 = ray0 * (-1.0 / d0)
        H_p2c = self.K_cam @ np.column_stack([u, v, P0])
        H_c2p = np.linalg.inv(H_p2c)
        T = np.array([
            [scale_px, 0.0, out_sz * 0.5],
            [0.0, scale_px, out_sz * 0.5],
            [0.0, 0.0, 1.0],
        ], dtype=np.float64)
        return T @ H_c2p


@dataclass
class TrackerObs:
    """Uniform per-frame output returned by every steering tracker."""

    angle_deg: Optional[float]          # absolute or unwrapped (CCW/left = +)
    conf: float = 0.0                   # 0..1 quality / SNR confidence
    delta_deg: Optional[float] = None   # incremental frame-to-frame delta (LK flow)
    hub_xy: Optional[Tuple[float, float]] = None
    aux: Dict[str, float] = field(default_factory=dict)


def grad_mag_norm(gray: np.ndarray) -> np.ndarray:
    """Zero-mean unit-std Sobel gradient magnitude (lighting invariant)."""
    import cv2

    blur = cv2.GaussianBlur(gray, (3, 3), 0.7)
    gx = cv2.Sobel(blur, cv2.CV_32F, 1, 0, ksize=3)
    gy = cv2.Sobel(blur, cv2.CV_32F, 0, 1, ksize=3)
    mag = cv2.magnitude(gx, gy)
    mag = mag - float(np.mean(mag))
    return mag / (float(np.std(mag)) + 1e-5)


def highpass_gray(gray: np.ndarray, sigma: float = 7.0) -> np.ndarray:
    import cv2

    f = gray.astype(np.float32)
    return f - cv2.GaussianBlur(f, (0, 0), sigma)


def wrap_180(deg: float) -> float:
    return ((deg + 180.0) % 360.0) - 180.0


def wrap_diff_180(a_deg: float, b_deg: float) -> float:
    return ((a_deg - b_deg + 540.0) % 360.0) - 180.0
