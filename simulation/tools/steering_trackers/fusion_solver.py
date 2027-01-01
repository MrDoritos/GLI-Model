"""Two-pass multi-tracker RTS smoother with optional kinematic bicycle prior."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional

import numpy as np

from . import TrackerObs


@dataclass
class FusionResult:
    angles_deg: np.ndarray            # (N,) fused steering angle (auto-zeroed, CCW/LEFT = +)
    conf: np.ndarray                  # (N,) 0..1 fused confidence
    octagon_unwrapped: np.ndarray     # (N,) octagon mod-45 phase unwrapped to fused branch
    zero_offsets: Dict[str, float]    # per-tracker straight-road zero offset
    dash_shift_max_px: float
    wheel_rel_shift_max_px: float
    camera_bump_flag: bool
    column_shift_flag: bool


def _auto_zero(arr: np.ndarray, straight_mask: np.ndarray) -> Tuple_ret:
    out = arr.copy()
    m = np.isfinite(out) & straight_mask
    if int(m.sum()) >= 10:
        off = float(np.median(out[m]))
        out -= off
        return out, off
    return out, 0.0


Tuple_ret = tuple  # simple type alias for compatibility


class TwoPassSteeringFusion:
    """Pass 2 global smoother combining all Pass-1 visual trackers (+ optional kinematic prior).

    1. Auto-zeros every tracker on straight moving frames (handles off-center wheel).
    2. Runs a bidirectional 1D Kalman/RTS smoother using LK flow deltas as process
       transitions and PolarFFT + Emblem + Octagon (disambiguated!) as measurements.
    3. Reports exact camera-mount vs steering-column drift flags.
    """

    def fuse(
        self,
        emblem_obs: List[TrackerObs],
        polar_obs: List[TrackerObs],
        octagon_obs: List[TrackerObs],
        lk_obs: List[TrackerObs],
        dash_shifts: np.ndarray,        # (N, 2)
        hub_shifts: np.ndarray,         # (N, 2) relative to ref hub
        yaw_vis_dps: np.ndarray,        # (N,)
        speed_ms: np.ndarray,           # (N,)
        wheelbase_m: float = 2.578,
        steer_ratio: float = 15.6,
        use_kinematic_prior: bool = True,
        drift_thr_px: float = 6.0,
    ) -> FusionResult:
        n = len(polar_obs)
        straight = np.isfinite(yaw_vis_dps) & (np.abs(yaw_vis_dps) < 1.5) & (speed_ms > 3.0)

        # Build raw arrays
        a_emb = np.array([np.nan if o.angle_deg is None else o.angle_deg for o in emblem_obs], dtype=np.float64)
        c_emb = np.array([o.conf for o in emblem_obs], dtype=np.float64)
        a_pol = np.array([np.nan if o.angle_deg is None else o.angle_deg for o in polar_obs], dtype=np.float64)
        c_pol = np.array([o.conf for o in polar_obs], dtype=np.float64)
        d_lk = np.array([0.0 if o.delta_deg is None else o.delta_deg for o in lk_obs], dtype=np.float64)
        c_lk = np.array([o.conf if o.delta_deg is not None else 0.0 for o in lk_obs], dtype=np.float64)

        p45 = np.array([o.aux.get("phase_mod45", np.nan) for o in octagon_obs], dtype=np.float64)
        c_oct = np.array([o.conf for o in octagon_obs], dtype=np.float64)

        # Auto-zero visual series on straight moving frames
        a_emb, off_emb = _auto_zero(a_emb, straight)
        a_pol, off_pol = _auto_zero(a_pol, straight)
        p45_z = p45.copy()
        sm_o = np.isfinite(p45_z) & straight
        off_oct = 0.0
        if int(sm_o.sum()) >= 10:
            ang8 = np.radians(8.0 * p45_z[sm_o])
            off_oct = float(np.degrees(np.arctan2(np.mean(np.sin(ang8)), np.mean(np.cos(ang8)))) / 8.0)
            p45_z = ((p45_z - off_oct + 22.5) % 45.0) - 22.5

        # Kinematic bicycle-model steering angle prior (deg)
        a_kin = np.full(n, np.nan, dtype=np.float64)
        if use_kinematic_prior:
            mk = np.isfinite(yaw_vis_dps) & (speed_ms >= 2.2)
            rw = np.degrees(np.arctan((wheelbase_m * np.radians(yaw_vis_dps[mk])) / speed_ms[mk]))
            a_kin[mk] = np.clip(rw * steer_ratio, -540.0, 540.0)

        # Forward pass: fuse process step (LK flow) + drift-free measurements
        xf = np.zeros(n, dtype=np.float64)
        pf = np.ones(n, dtype=np.float64) * 25.0
        for i in range(n):
            if i > 0:
                q_var = 1.5 if c_lk[i] >= 0.4 else 18.0
                x_pred = xf[i - 1] + (d_lk[i] if c_lk[i] >= 0.25 else 0.0)
                p_pred = pf[i - 1] + q_var
            else:
                x_pred, p_pred = 0.0, 25.0

            # Sequential scalar Kalman updates with innovation outlier gate
            x_cur, p_cur = x_pred, p_pred
            for meas, conf, base_r, max_innov in (
                (a_pol[i], c_pol[i], 3.5, 45.0),
                (a_emb[i], c_emb[i], 8.0, 28.0),
            ):
                if np.isfinite(meas) and conf >= 0.22:
                    # Unwrap near prediction so turns never jump across ±180
                    diff = ((meas - x_cur + 540.0) % 360.0) - 180.0
                    # Reject obvious 180° emblem flips or sidelobe jumps when prediction is solid
                    if abs(diff) > max_innov and (c_lk[i] >= 0.30 or (use_kinematic_prior and np.isfinite(a_kin[i]))):
                        continue
                    z = x_cur + diff
                    r_var = base_r / max(conf * conf, 0.08)
                    k = p_cur / (p_cur + r_var)
                    x_cur = x_cur + k * (z - x_cur)
                    p_cur = (1.0 - k) * p_cur

            if use_kinematic_prior and np.isfinite(a_kin[i]):
                # Weak kinematic prior (especially valuable during heavy hand occlusion!)
                r_kin = 24.0
                k = p_cur / (p_cur + r_kin)
                x_cur = x_cur + k * (a_kin[i] - x_cur)
                p_cur = (1.0 - k) * p_cur

            xf[i], pf[i] = x_cur, p_cur

        # Disambiguate high-precision octagon mod-45 phase onto the fused branch, then polish!
        oct_unw = np.full(n, np.nan, dtype=np.float64)
        for i in range(n):
            if np.isfinite(p45_z[i]) and c_oct[i] >= 0.25:
                diff45 = ((p45_z[i] - xf[i] + 22.5) % 45.0) - 22.5
                oct_unw[i] = xf[i] + diff45

        # Pass 2 RTS-style backward/forward blend incorporating fine octagon locks!
        x2 = xf.copy()
        p2 = pf.copy()
        for i in range(n):
            if np.isfinite(oct_unw[i]) and c_oct[i] >= 0.35:
                r_oct = 1.2 / max(c_oct[i] * c_oct[i], 0.12)
                k = p2[i] / (p2[i] + r_oct)
                x2[i] = x2[i] + k * (oct_unw[i] - x2[i])
                p2[i] = (1.0 - k) * p2[i]

        # Lightweight zero-phase backward smoothing (RTS approximation)
        xs = x2.copy()
        for i in range(n - 2, -1, -1):
            w_back = 0.22 if c_lk[i + 1] >= 0.35 else 0.10
            target_prev = xs[i + 1] - (d_lk[i + 1] if c_lk[i + 1] >= 0.25 else 0.0)
            xs[i] = (1.0 - w_back) * x2[i] + w_back * target_prev

        # Drift diagnostics
        dash_mag = np.linalg.norm(dash_shifts, axis=1) if len(dash_shifts) else np.array([0.0])
        rel_mag = np.linalg.norm(hub_shifts - dash_shifts, axis=1) if len(hub_shifts) else np.array([0.0])
        dash_max = float(np.percentile(dash_mag, 95))
        rel_max = float(np.percentile(rel_mag, 95))

        fused_conf = np.clip(1.0 / (1.0 + 0.18 * np.sqrt(np.maximum(p2, 0.0))), 0.0, 1.0)
        return FusionResult(
            angles_deg=xs,
            conf=fused_conf,
            octagon_unwrapped=oct_unw,
            zero_offsets={"emblem": round(off_emb, 2), "polar": round(off_pol, 2), "octagon": round(off_oct, 2)},
            dash_shift_max_px=round(dash_max, 2),
            wheel_rel_shift_max_px=round(rel_max, 2),
            camera_bump_flag=bool(dash_max > drift_thr_px),
            column_shift_flag=bool(rel_max > drift_thr_px),
        )
