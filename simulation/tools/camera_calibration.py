"""Reusable lens undistortion & virtual rectilinear camera helpers.

Supports ultra-wide / hyper-hemispheric (>180 deg) interior fisheye cameras
via multi-view virtual pinhole projection (e.g. Left Window | Center Cabin |
Right Window) so zero usable road/window information is cropped away while
keeping every view mathematically rectilinear for OpenCV trackers.
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Optional, Tuple

import cv2
import numpy as np


@dataclass(frozen=True)
class FisheyeCamera:
    name: str
    image_size: Tuple[int, int]  # (width, height)
    K: np.ndarray                # 3x3 float64
    D: np.ndarray                # (4,) float64 Kannala-Brandt [k1..k4]
    max_mono_theta_rad: float    # polynomial monotonicity limit

    @classmethod
    def from_json(cls, path: Path) -> "FisheyeCamera":
        data = json.loads(Path(path).read_text())
        fe = data["fisheye_4_free"]
        w, h = int(data["image_size"][0]), int(data["image_size"][1])
        K = np.array(fe["K"], dtype=np.float64)
        D = np.array(fe["D"], dtype=np.float64).ravel()[:4]

        # Compute exact monotonic upper bound of r_d(theta) so rays never fold back
        ts = np.linspace(0.0, 2.0, 2001)
        t2 = ts * ts
        rds = ts * (1.0 + D[0] * t2 + D[1] * t2**2 + D[2] * t2**3 + D[3] * t2**4)
        non_inc = np.where(np.diff(rds) <= 0.0)[0]
        theta_max = float(ts[non_inc[0]]) if len(non_inc) else float(ts[-1])

        return cls(
            name=str(data.get("camera", "fisheye")),
            image_size=(w, h),
            K=K,
            D=D,
            max_mono_theta_rad=theta_max,
        )

    def scaled_K(self, src_size: Tuple[int, int]) -> np.ndarray:
        sw, sh = src_size
        cw, ch = self.image_size
        K = self.K.copy()
        if (sw, sh) != (cw, ch):
            sx, sy = sw / cw, sh / ch
            K[0, 0] *= sx
            K[0, 2] *= sx
            K[1, 1] *= sy
            K[1, 2] *= sy
        return K


def _rot_y(deg: float) -> np.ndarray:
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def _rot_x(deg: float) -> np.ndarray:
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)


def _rot_z(deg: float) -> np.ndarray:
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def build_rectilinear_map(
    cam: FisheyeCamera,
    src_size: Tuple[int, int],
    out_size: Tuple[int, int],
    hfov_deg: float,
    yaw_deg: float = 0.0,
    pitch_deg: float = 0.0,
    roll_deg: float = 0.0,
) -> Tuple[np.ndarray, np.ndarray]:
    """Build float32 (map_x, map_y) projecting fisheye rays onto a virtual pinhole camera.

    yaw_deg > 0 turns right (toward +X / driver side in VIOFO interior view),
    pitch_deg < 0 tilts down (toward +Y / steering wheel), > 0 tilts up.
    Pixels outside the calibrated monotonic lens polynomial are mapped to -1.
    """
    ow, oh = out_size
    K = cam.scaled_K(src_size)
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    k1, k2, k3, k4 = cam.D

    f_virt = (ow * 0.5) / np.tan(np.radians(hfov_deg * 0.5))
    us = (np.arange(ow, dtype=np.float64) + 0.5) - ow * 0.5
    vs = (np.arange(oh, dtype=np.float64) + 0.5) - oh * 0.5
    ug, vg = np.meshgrid(us / f_virt, vs / f_virt)
    rays = np.stack([ug, vg, np.ones_like(ug)], axis=-1)

    R = _rot_y(yaw_deg) @ _rot_x(pitch_deg) @ _rot_z(roll_deg)
    d = rays @ R.T

    rx, ry, rz = d[..., 0], d[..., 1], d[..., 2]
    r_xy = np.hypot(rx, ry)
    theta = np.arctan2(r_xy, rz)

    valid = theta <= cam.max_mono_theta_rad
    t2 = theta * theta
    theta_d = theta * (1.0 + k1 * t2 + k2 * t2**2 + k3 * t2**3 + k4 * t2**4)
    scale = np.where(r_xy > 1e-9, theta_d / np.maximum(r_xy, 1e-9), 1.0)

    map_x = np.where(valid, fx * rx * scale + cx, -1.0).astype(np.float32)
    map_y = np.where(valid, fy * ry * scale + cy, -1.0).astype(np.float32)
    return map_x, map_y


def build_interior_triptych_maps(
    cam: FisheyeCamera,
    src_size: Tuple[int, int],
    side_size: Tuple[int, int] = (720, 720),
    center_size: Tuple[int, int] = (1120, 720),
) -> Dict[str, Tuple[np.ndarray, np.ndarray]]:
    """Build cached remap LUTs for the 3 workflow-useful interior rectilinear views:
    - left_window  : passenger-side window & road edge (yaw -56 deg)
    - center_cabin : steering wheel / VW emblem / shifter (yaw 0 deg, pitch -10 deg)
    - right_window : driver-side window & road edge (yaw +56 deg)
    """
    return {
        "left_window": build_rectilinear_map(
            cam, src_size, side_size, hfov_deg=72.0, yaw_deg=-56.0, pitch_deg=0.0
        ),
        "center_cabin": build_rectilinear_map(
            cam, src_size, center_size, hfov_deg=92.0, yaw_deg=0.0, pitch_deg=-10.0
        ),
        "right_window": build_rectilinear_map(
            cam, src_size, side_size, hfov_deg=72.0, yaw_deg=56.0, pitch_deg=0.0
        ),
    }


def render_triptych(
    frame: np.ndarray,
    maps: Dict[str, Tuple[np.ndarray, np.ndarray]],
    border_mode: int = cv2.BORDER_CONSTANT,
) -> Dict[str, np.ndarray]:
    return {
        name: cv2.remap(frame, m[0], m[1], interpolation=cv2.INTER_LINEAR, borderMode=border_mode)
        for name, m in maps.items()
    }


def load_interior_camera(repo_root: Optional[Path] = None) -> Optional[FisheyeCamera]:
    root = repo_root or Path(__file__).resolve().parents[1]
    p = root / "calibration" / "viofo_a329s_interior.json"
    return FisheyeCamera.from_json(p) if p.exists() else None
