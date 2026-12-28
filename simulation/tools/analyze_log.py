"""Analyze real VCDS + IMU + GPS drive log for the Mk5 VW Jetta GLI (2.0T FSI BPY, tuned)
and generate calibrated simulation parameters plus a compact 10 Hz replay dataset.

Usage:
    python3 tools/analyze_log.py [--input "../combined.txt range 0 to 149248.csv"]
                                 [--manifest public/models/car_manifest.json]
                                 [--profile-out public/data/bpy_calibrated_profile.json]
                                 [--replay-out public/data/real_drive_replay.json]
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np

# Reference VW 02Q 6-speed manual ratios (dual final drive: 3.944 for 1-4, 3.087 for 5-6)
REF_02Q_TOTAL_RATIOS = [
    3.357 * 3.944,  # 1st: 13.240
    2.087 * 3.944,  # 2nd:  8.231
    1.469 * 3.944,  # 3rd:  5.794
    1.088 * 3.944,  # 4th:  4.291
    1.108 * 3.087,  # 5th:  3.420
    0.912 * 3.087,  # 6th:  2.815
]
REF_02Q_REVERSE_TOTAL = 3.18 * 3.944  # 12.542

RPM_BREAKPOINTS = [800, 1500, 2000, 2500, 3000, 3500, 4000, 4500, 5000, 5500, 6000, 6500, 6800]


def gaussian_kernel(sigma_samples: float) -> np.ndarray:
    radius = max(1, int(math.ceil(sigma_samples * 3.0)))
    x = np.arange(-radius, radius + 1, dtype=np.float64)
    k = np.exp(-0.5 * (x / sigma_samples) ** 2)
    return k / k.sum()


def smooth_1d(arr: np.ndarray, sigma_samples: float) -> np.ndarray:
    if sigma_samples <= 0.1:
        return arr.copy()
    k = gaussian_kernel(sigma_samples)
    pad = len(k) // 2
    padded = np.pad(arr, pad, mode="edge")
    return np.convolve(padded, k, mode="valid")


def parse_args() -> argparse.Namespace:
    sim_dir = Path(__file__).resolve().parent.parent
    repo_root = sim_dir.parent
    p = argparse.ArgumentParser(description="Analyze real Mk5 GLI VCDS/IMU/GPS log CSV")
    p.add_argument("--input", type=Path, default=repo_root / "combined.txt range 0 to 149248.csv")
    p.add_argument("--manifest", type=Path, default=sim_dir / "public" / "models" / "car_manifest.json")
    p.add_argument("--profile-out", type=Path, default=sim_dir / "public" / "data" / "bpy_calibrated_profile.json")
    p.add_argument("--replay-out", type=Path, default=sim_dir / "public" / "data" / "real_drive_replay.json")
    p.add_argument("--replay-hz", type=float, default=10.0)
    return p.parse_args()


def load_wheel_radius(manifest_path: Path) -> float:
    if manifest_path.exists():
        data = json.loads(manifest_path.read_text(encoding="utf-8"))
        return float(data.get("dimensionsMeters", {}).get("wheelRadius", 0.3084))
    return 0.3084


def load_csv(path: Path) -> Tuple[Dict[str, int], np.ndarray]:
    with open(path, "r", encoding="utf-8") as f:
        reader = csv.reader(f)
        header = [h.strip() for h in next(reader)]
        rows = [[float(x) for x in r] for r in reader if len(r) == len(header)]
    return {h: i for i, h in enumerate(header)}, np.array(rows, dtype=np.float64)


def detect_gear_clusters(
    rpm: np.ndarray,
    spd_aligned: np.ndarray,
    ped: np.ndarray,
    wheel_radius_m: float,
) -> Tuple[List[float], List[float]]:
    """Match empirical RPM / speed clusters against VW 02Q dual-final-drive ratios."""
    k_to_ratio = (2.0 * math.pi * wheel_radius_m) / 60.0
    ref_ks = [r / k_to_ratio for r in REF_02Q_TOTAL_RATIOS]

    valid = (spd_aligned > 2.2) & (rpm > 1100) & (ped > 6.0)
    k_all = rpm[valid] / spd_aligned[valid]

    k_clusters: List[float] = []
    ratios: List[float] = []

    for gi, ref_k in enumerate(ref_ks):
        tol = 28.0 if gi == 0 else (18.0 if gi == 1 else 10.0)
        mask = np.abs(k_all - ref_k) < tol
        count = int(mask.sum())
        if count >= (120 if gi == 0 else 400):
            # Use histogram peak inside the window for robustness against clutch slip
            sub = k_all[mask]
            hist, edges = np.histogram(sub, bins=40, range=(ref_k - tol, ref_k + tol))
            peak_bin = int(np.argmax(hist))
            peak_center = 0.5 * (edges[peak_bin] + edges[peak_bin + 1])
            tight = sub[np.abs(sub - peak_center) < max(6.0, tol * 0.45)]
            med_k = float(np.median(tight)) if len(tight) > 20 else float(np.median(sub))
            # Blend slightly only if Gear 1 has sparse/noisy samples
            if gi == 0 and count < 400:
                med_k = 0.5 * med_k + 0.5 * ref_k
        else:
            med_k = ref_k

        k_clusters.append(round(med_k, 3))
        ratios.append(round(med_k * k_to_ratio, 4))

    return k_clusters, ratios


def estimate_shift_duration(
    t: np.ndarray,
    rpm: np.ndarray,
    ped: np.ndarray,
    spd_aligned: np.ndarray,
    gear_arr: np.ndarray,
) -> float:
    """Measure typical WOT upshift duration from gear transitions."""
    durations: List[float] = []
    in_transition = False
    trans_start = 0.0
    prev_gear = int(gear_arr[0])

    for i in range(1, len(t)):
        g = int(gear_arr[i])
        if g == 0 and prev_gear >= 1 and ped[max(0, i - 25)] > 55 and spd_aligned[i] > 10.0:
            if not in_transition:
                in_transition = True
                trans_start = t[i]
        elif in_transition:
            if g == prev_gear + 1 or (g >= 2 and g > 0):
                dur = t[i] - trans_start
                if 0.12 <= dur <= 0.85:
                    durations.append(dur)
                in_transition = False
            elif t[i] - trans_start > 1.0:
                in_transition = False
        if g > 0:
            prev_gear = g

    if len(durations) >= 3:
        return round(float(np.clip(np.median(durations), 0.18, 0.45)), 3)
    return 0.28


def build_engine_curves(
    rpm: np.ndarray,
    boost_psi: np.ndarray,
    maf: np.ndarray,
    ped: np.ndarray,
    thr: np.ndarray,
    spd_aligned: np.ndarray,
    a_long: np.ndarray,
    elevation_m: float,
) -> Dict:
    """Fit smooth, real-data-anchored boost, MAF, torque, and NA base torque curves."""
    wot = (ped > 82.0) & (thr > 78.0) & (spd_aligned > 5.0)
    wot_accel = wot & (a_long > 0.35)

    # Approximate air density at log elevation (Apple Valley ~860 m)
    rho = 1.225 * math.exp(-elevation_m / 8500.0)
    mass_kg = 1520.0  # Mk5 GLI curb + driver + gear
    CdA = 0.31 * 2.22
    Crr = 0.013

    raw_boost = []
    raw_maf = []
    raw_tq_accel = []
    raw_tq_maf = []

    for r in RPM_BREAKPOINTS:
        if r == 800:
            raw_boost.append(0.0)
            raw_maf.append(3.2)
            raw_tq_accel.append(95.0)
            raw_tq_maf.append(95.0)
            continue

        half_w = 260.0 if r < 6500 else 320.0
        m = wot & (rpm >= r - half_w) & (rpm <= r + half_w)
        if m.sum() >= 20:
            b_val = float(np.percentile(boost_psi[m], 78))
            maf_val = float(np.percentile(maf[m], 78))
        else:
            b_val = float("nan")
            maf_val = float("nan")

        raw_boost.append(b_val)
        raw_maf.append(maf_val)

        # Empirical flywheel torque from wheel acceleration + drag
        ma = wot_accel & (rpm >= r - half_w) & (rpm <= r + half_w)
        if ma.sum() >= 20:
            F_w = mass_kg * a_long[ma] + 0.5 * rho * CdA * (spd_aligned[ma] ** 2) + Crr * mass_kg * 9.81
            P_w = F_w * spd_aligned[ma]
            omega = rpm[ma] * (2.0 * math.pi / 60.0)
            T_fly = (P_w / 0.88) / omega
            raw_tq_accel.append(float(np.percentile(T_fly, 75)))
        else:
            raw_tq_accel.append(float("nan"))

        # MAF-anchored flywheel torque (tuned 2.0T FSI: ~1.22 hp per g/s -> ~0.82 g/s per hp)
        # Prevents pre-shift lift-off from artificially collapsing 6000-6800 RPM torque
        if not math.isnan(maf_val) and maf_val > 25.0:
            p_hp_maf = maf_val / 0.80
            omega_r = r * (2.0 * math.pi / 60.0)
            t_maf = (p_hp_maf * 745.7) / omega_r
            raw_tq_maf.append(float(t_maf))
        else:
            raw_tq_maf.append(float("nan"))

    # Fill missing edges smoothly with physically realistic FSI BPY K03 defaults
    def interp_nans(vals: List[float], fallback_ends: Tuple[float, float]) -> np.ndarray:
        arr = np.array(vals, dtype=np.float64)
        idx = np.arange(len(arr))
        valid = np.isfinite(arr)
        if math.isnan(arr[1]):
            arr[1] = fallback_ends[0]
            valid[1] = True
        if math.isnan(arr[-1]):
            arr[-1] = fallback_ends[1]
            valid[-1] = True
        return np.interp(idx, idx[valid], arr[valid])

    boost_curve = interp_nans(raw_boost, (4.2, 8.8))
    maf_curve = interp_nans(raw_maf, (34.0, 194.0))

    # Blend empirical accel torque (strong anchor in 2000-5000) with MAF torque (clean anchor at 5000+)
    tq_accel = interp_nans(raw_tq_accel, (170.0, 225.0))
    tq_maf = interp_nans(raw_tq_maf, (165.0, 232.0))

    blended_tq = np.zeros(len(RPM_BREAKPOINTS), dtype=np.float64)
    for i, r in enumerate(RPM_BREAKPOINTS):
        if r <= 1500:
            blended_tq[i] = tq_maf[i]
        elif r <= 4800:
            blended_tq[i] = 0.65 * tq_accel[i] + 0.35 * tq_maf[i]
        elif r <= 5500:
            blended_tq[i] = 0.40 * tq_accel[i] + 0.60 * tq_maf[i]
        else:
            blended_tq[i] = tq_maf[i]

    # Gentle 3-tap smoothing on interior points to eliminate bin noise
    wot_tq = blended_tq.copy()
    for i in range(1, len(wot_tq) - 1):
        wot_tq[i] = 0.2 * blended_tq[i - 1] + 0.6 * blended_tq[i] + 0.2 * blended_tq[i + 1]

    # Compute NA base torque curve consistent with Powertrain.ts boost formula:
    # grossTq = naBase * (1 + max(0, boostPsi) / 14.7 * 0.85)
    boost_pos = np.maximum(0.0, boost_curve)
    na_base = wot_tq / (1.0 + (boost_pos / 14.7) * 0.85)

    # Peak HP & Torque summary
    omegas = np.array(RPM_BREAKPOINTS) * (2.0 * math.pi / 60.0)
    hp_curve = (wot_tq * omegas) / 745.7
    peak_tq_idx = int(np.argmax(wot_tq))
    peak_hp_idx = int(np.argmax(hp_curve))

    return {
        "rpmBreakpoints": RPM_BREAKPOINTS,
        "wotBoostCurvePsi": [round(float(x), 2) for x in boost_curve],
        "wotMafCurveGs": [round(float(x), 1) for x in maf_curve],
        "wotTorqueCurveNm": [round(float(x), 1) for x in wot_tq],
        "naBaseTorqueCurveNm": [round(float(x), 1) for x in na_base],
        "estimatedPeakTorqueNm": round(float(wot_tq[peak_tq_idx]), 1),
        "estimatedPeakTorqueRpm": int(RPM_BREAKPOINTS[peak_tq_idx]),
        "estimatedPeakHp": round(float(hp_curve[peak_hp_idx]), 1),
        "estimatedPeakHpRpm": int(RPM_BREAKPOINTS[peak_hp_idx]),
        "peakBoostPsi": round(float(np.max(boost_psi)), 2),
        "peakMafGs": round(float(np.max(maf)), 1),
    }


def estimate_boost_rates(t: np.ndarray, boost_psi: np.ndarray, ped: np.ndarray) -> Tuple[float, float]:
    """Estimate turbo spool-up & blow-off bleed rates (fraction per second) from real WOT steps."""
    # Smooth boost slightly to remove sensor quantization
    b_s = smooth_1d(boost_psi, 6.0)
    dbdt = np.gradient(b_s, t)
    # Spool-up: rising through positive boost while on throttle
    up_mask = (ped > 70) & (b_s > 1.0) & (b_s < 14.0) & (dbdt > 3.0) & (dbdt < 45.0)
    # Bleed-off: falling rapidly after throttle lift
    dn_mask = (ped < 15) & (b_s > 2.0) & (dbdt < -4.0) & (dbdt > -65.0)

    # Convert PSI/s over ~15 PSI span into normalized first-order rate constant (clamp cleanly)
    spool_psi_s = float(np.percentile(dbdt[up_mask], 75)) if up_mask.sum() > 20 else 18.0
    bleed_psi_s = float(abs(np.percentile(dbdt[dn_mask], 25))) if dn_mask.sum() > 20 else 28.0

    spool_rate = float(np.clip(spool_psi_s / 6.0, 2.2, 5.5))
    bleed_rate = float(np.clip(bleed_psi_s / 4.5, 4.5, 10.5))
    return round(spool_rate, 2), round(bleed_rate, 2)


def detect_bookmarks(
    t: np.ndarray,
    spd_mph: np.ndarray,
    rpm: np.ndarray,
    boost_psi: np.ndarray,
    long_g: np.ndarray,
    lat_g: np.ndarray,
) -> List[Dict]:
    """Find interesting highlight windows across the real drive (excluding phone handling edges)."""
    valid = (t >= 30.0) & (t <= t[-1] - 30.0)
    candidates: List[Tuple[str, float, float]] = [
        ("Drive Start", 150.0, 240.0),
    ]

    def peak_window(metric: np.ndarray, label: str, pre: float = 12.0, post: float = 18.0) -> None:
        masked = np.where(valid, metric, -1e9)
        idx = int(np.argmax(masked))
        t0 = max(30.0, float(t[idx]) - pre)
        t1 = min(float(t[-1] - 30.0), float(t[idx]) + post)
        candidates.append((label, t0, t1))

    peak_window(boost_psi, "Peak Boost Pull", pre=10.0, post=18.0)
    peak_window(spd_mph, "Top Speed Highway Run", pre=14.0, post=18.0)
    peak_window(rpm, "Redline Pull", pre=10.0, post=16.0)
    peak_window(np.abs(lat_g), "Hardest Corner", pre=10.0, post=16.0)
    peak_window(-long_g, "Hardest Braking Zone", pre=10.0, post=16.0)

    # Deduplicate overlapping windows while keeping order
    bookmarks: List[Dict] = []
    for label, t0, t1 in candidates:
        m = (t >= t0) & (t <= t1)
        if not m.any():
            continue
        summary = (
            f"{spd_mph[m].max():.0f} mph · "
            f"{rpm[m].max():.0f} RPM · "
            f"{boost_psi[m].max():+.1f} PSI"
        )
        bookmarks.append(
            {
                "label": label,
                "startSec": round(t0, 1),
                "endSec": round(t1, 1),
                "summary": summary,
            }
        )
    return bookmarks


def build_replay_road_path(x: np.ndarray, y: np.ndarray, z: np.ndarray, min_spacing_m: float = 5.0) -> List[List[float]]:
    """Subsample smooth 3D route polyline every ~5m for crisp ribbon mesh construction."""
    pts: List[List[float]] = [[round(float(x[0]), 2), round(float(y[0]), 2), round(float(z[0]), 2)]]
    last_x, last_y, last_z = x[0], y[0], z[0]
    for i in range(1, len(x)):
        d = math.sqrt((x[i] - last_x) ** 2 + (z[i] - last_z) ** 2)
        if d >= min_spacing_m:
            pts.append([round(float(x[i]), 2), round(float(y[i]), 2), round(float(z[i]), 2)])
            last_x, last_y, last_z = x[i], y[i], z[i]
    # Ensure final point included
    if math.hypot(x[-1] - last_x, z[-1] - last_z) > 0.5:
        pts.append([round(float(x[-1]), 2), round(float(y[-1]), 2), round(float(z[-1]), 2)])
    return pts


def main() -> None:
    args = parse_args()
    args.input = args.input.resolve()
    args.manifest = args.manifest.resolve()
    args.profile_out = args.profile_out.resolve()
    args.replay_out = args.replay_out.resolve()
    args.profile_out.parent.mkdir(parents=True, exist_ok=True)
    args.replay_out.parent.mkdir(parents=True, exist_ok=True)

    wheel_radius_m = load_wheel_radius(args.manifest)
    print(f"Loading {args.input.name} (wheelRadius={wheel_radius_m:.4f} m)...")
    col, data = load_csv(args.input)

    t = data[:, col["Seconds"]]
    rpm = data[:, col["Engine Speed - (G28)"]]
    maf = np.maximum(0.0, data[:, col["Mass Air Flow - Sensor (G70)"]])
    # Clamp spline interpolation overshoot present in raw CSV
    thr = np.clip(data[:, col["Throttle Valve Angle"]], 0.0, 100.0)
    ped = np.clip(data[:, col["Accel. Pedal Pos. - Sensor 1 (G79)"]], 0.0, 100.0)
    boost_mbar = data[:, col["Boost Pressure - (actual)"]]

    acc = np.column_stack(
        [data[:, col["Accelerometer - X"]], data[:, col["Accelerometer - Y"]], data[:, col["Accelerometer - Z"]]]
    )
    gyro = np.column_stack(
        [data[:, col["Gyroscope - X"]], data[:, col["Gyroscope - Y"]], data[:, col["Gyroscope - Z"]]]
    )
    lat = data[:, col["GPS - latitude"]]
    lon = data[:, col["GPS - longitude"]]
    alt = data[:, col["GPS - altitude"]]
    spd = np.maximum(0.0, data[:, col["GPS - speed"]])

    dt_med = float(np.median(np.diff(t)))
    sample_hz = 1.0 / dt_med
    duration_s = float(t[-1] - t[0])

    # 1. Idle baseline & ambient pressure
    idle_mask = (spd < 0.2) & (ped < 5.0) & (rpm > 500.0) & (rpm < 1200.0) & (t > 25.0) & (t < duration_s - 25.0)
    if idle_mask.sum() < 200:
        idle_mask = (spd < 0.2) & (ped < 5.0) & (rpm > 500.0) & (rpm < 1200.0)

    ambient_mbar = float(np.median(boost_mbar[idle_mask]))
    idle_rpm = float(np.median(rpm[idle_mask]))
    boost_psi = (boost_mbar - ambient_mbar) * 0.0145038
    elevation_m = float(np.median(alt[idle_mask])) if idle_mask.any() else float(np.median(alt))

    # 2. Orthonormal IMU mount calibration (gravity -> u_up)
    g_vec = np.median(acc[idle_mask], axis=0)
    g_mag = float(np.linalg.norm(g_vec))
    u_up = g_vec / g_mag
    acc_dyn = acc - g_vec

    # 3. GPS lag alignment against smoothed longitudinal accel (AccY ≈ forward)
    spd_s = smooth_1d(spd, 0.25 * sample_hz)
    a_gps = np.gradient(spd_s, t)
    acc_s = np.column_stack([smooth_1d(acc_dyn[:, i], 0.25 * sample_hz) for i in range(3)])

    interior = (np.arange(len(t)) > 150) & (np.arange(len(t)) < len(t) - 150)
    best_lag_idx, best_corr = 0, -1.0
    for lag_idx in range(-120, 41, 2):
        a_sh = np.roll(a_gps, lag_idx)
        m = interior & (spd_s > 4.0)
        c = float(np.corrcoef(acc_s[m, 1], a_sh[m])[0, 1])
        if c > best_corr:
            best_corr, best_lag_idx = c, lag_idx

    gps_lag_s = -best_lag_idx * dt_med  # positive = GPS lags behind IMU/ECU by this many seconds

    # Shift GPS arrays earlier by |best_lag_idx| so they align with IMU/ECU timestamps
    def align_gps(arr: np.ndarray) -> np.ndarray:
        shifted = np.roll(arr, best_lag_idx)
        if best_lag_idx < 0:
            shifted[best_lag_idx:] = arr[-1]
        elif best_lag_idx > 0:
            shifted[:best_lag_idx] = arr[0]
        return shifted

    spd_al = align_gps(spd)
    lat_al = align_gps(lat)
    lon_al = align_gps(lon)
    alt_al = align_gps(alt)

    # Solve horizontal u_fwd orthogonal to u_up via least squares
    a_sh = align_gps(a_gps)
    m_fit = interior & (spd_al > 4.0) & (np.abs(a_sh) > 0.45)
    acc_horiz = acc_s - np.outer(acc_s @ u_up, u_up)
    w_fwd, _, _, _ = np.linalg.lstsq(acc_horiz[m_fit], a_sh[m_fit], rcond=None)
    u_fwd = w_fwd - np.dot(w_fwd, u_up) * u_up
    u_fwd /= np.linalg.norm(u_fwd)
    # Right-handed car frame: u_fwd x u_left = u_up  =>  u_left = u_up x u_fwd
    u_left = np.cross(u_up, u_fwd)
    u_left /= np.linalg.norm(u_left)

    # Project full IMU & gyro into car frame
    a_long = smooth_1d(acc_dyn @ u_fwd, 0.08 * sample_hz)
    a_lat = smooth_1d(acc_dyn @ u_left, 0.08 * sample_hz)
    a_vert_raw = acc_dyn @ u_up
    yaw_rate = smooth_1d(gyro @ u_up, 0.08 * sample_hz)

    # Local ENU meters -> Three.js right-handed world (+Y up, +Z North, +X West)
    # Using x = -east, z = +north, y = alt - alt0 guarantees:
    #   +Z forward at yaw = 0, +X left, left turn increases yaw (+CCW around +Y).
    lat0, lon0, alt0 = float(lat_al[0]), float(lon_al[0]), float(alt_al[0])
    R_earth = 6378137.0
    east = np.deg2rad(lon_al - lon0) * R_earth * math.cos(math.radians(lat0))
    north = np.deg2rad(lat_al - lat0) * R_earth

    world_x = smooth_1d(-east, 0.55 * sample_hz)
    world_z = smooth_1d(north, 0.55 * sample_hz)
    world_y = smooth_1d(alt_al - alt0, 1.5 * sample_hz)

    # Validate lateral & yaw correlations with aligned GPS trajectory
    vx = np.gradient(world_x, t)
    vz = np.gradient(world_z, t)
    ax_w = np.gradient(vx, t)
    az_w = np.gradient(vz, t)
    v_mag = np.hypot(vx, vz)
    # In (+X left, +Z forward) world frame, leftward unit normal to (vx, vz) is (vz, -vx) / v_mag
    a_lat_gps = (vz * ax_w - vx * az_w) / np.maximum(v_mag, 1.0)
    yr_gps = a_lat_gps / np.maximum(v_mag, 1.0)
    m_lat = interior & (v_mag > 6.0) & (np.abs(a_lat_gps) < 12.0)
    corr_lat = float(np.corrcoef(a_lat[m_lat], a_lat_gps[m_lat])[0, 1])
    corr_yaw = float(np.corrcoef(yaw_rate[m_lat], yr_gps[m_lat])[0, 1])

    # Compute smooth heading yaw = atan2(vx, vz) and hold heading when stationary
    yaw = np.zeros_like(t)
    last_yaw = math.atan2(float(vx[np.argmax(v_mag > 2.0)]), float(vz[np.argmax(v_mag > 2.0)]))
    for i in range(len(t)):
        if v_mag[i] > 1.2:
            last_yaw = math.atan2(vx[i], vz[i])
        yaw[i] = last_yaw

    # 4. Gear cluster detection & gear assignment
    k_clusters, total_ratios = detect_gear_clusters(rpm, spd_al, ped, wheel_radius_m)

    gear_arr = np.zeros(len(t), dtype=np.int32)
    valid_g = (spd_al > 1.5) & (rpm > 950)
    k_cur = np.zeros_like(t)
    k_cur[valid_g] = rpm[valid_g] / spd_al[valid_g]
    for i in range(len(t)):
        if not valid_g[i]:
            gear_arr[i] = 0
            continue
        best_g = 0
        best_err = 999.0
        for gi, kc in enumerate(k_clusters):
            rel_err = abs(k_cur[i] - kc) / kc
            if rel_err < best_err:
                best_err = rel_err
                best_g = gi + 1
        gear_arr[i] = best_g if best_err < 0.085 else 0

    shift_duration_s = estimate_shift_duration(t, rpm, ped, spd_al, gear_arr)

    # 5. Calibrated FSI BPY engine curves & boost dynamics
    engine = build_engine_curves(rpm, boost_psi, maf, ped, thr, spd_al, a_long, elevation_m)
    spool_rate, bleed_rate = estimate_boost_rates(t, boost_psi, ped)
    engine["boostSpoolRate"] = spool_rate
    engine["boostBleedRate"] = bleed_rate

    # 6. Driving envelope (strictly exclude phone handling windows)
    drv = (t >= 30.0) & (t <= duration_s - 30.0) & (spd_al > 1.0)
    long_g = a_long / 9.81
    lat_g = a_lat / 9.81
    vert_g = a_vert_raw / 9.81
    spd_mph = spd_al * 2.236936
    dist_km = float(np.sum(spd[:-1] * np.diff(t)) / 1000.0)

    dynamics_envelope = {
        "maxAccelG": round(float(np.max(long_g[drv])), 3),
        "p99AccelG": round(float(np.percentile(long_g[drv], 99)), 3),
        "maxBrakeG": round(float(abs(np.min(long_g[drv]))), 3),
        "p99BrakeG": round(float(abs(np.percentile(long_g[drv], 1))), 3),
        "maxLatG": round(float(np.max(np.abs(lat_g[drv]))), 3),
        "p99LatG": round(float(np.percentile(np.abs(lat_g[drv]), 99)), 3),
        "maxSpeedMph": round(float(np.max(spd_mph[drv])), 1),
        "roadVertRmsMs2": round(float(np.std(a_vert_raw[drv & (spd_al > 10.0)])), 3),
    }

    bookmarks = detect_bookmarks(t, spd_mph, rpm, boost_psi, long_g, lat_g)

    profile = {
        "vehicle": "Mk5 VW Jetta GLI 2.0T FSI (BPY Tuned)",
        "transmission": "VW 02Q 6-Speed Manual (dual final drive)",
        "sourceCsv": args.input.name,
        "sampleCount": int(len(t)),
        "durationSeconds": round(duration_s, 2),
        "distanceKm": round(dist_km, 2),
        "sampleRateHz": round(sample_hz, 2),
        "gpsLagSeconds": round(gps_lag_s, 3),
        "ambientPressureMbar": round(ambient_mbar, 1),
        "elevationM": round(elevation_m, 1),
        "imuCalibration": {
            "uUp": [round(float(v), 5) for v in u_up],
            "uFwd": [round(float(v), 5) for v in u_fwd],
            "uLeft": [round(float(v), 5) for v in u_left],
            "idleGravityMs2": round(g_mag, 4),
            "corrLongGps": round(best_corr, 4),
            "corrLatGps": round(corr_lat, 4),
            "corrYawGps": round(corr_yaw, 4),
        },
        "gearbox": {
            "kRpmPerMs": k_clusters,
            "totalGearRatios": total_ratios,
            "reverseTotalRatio": round(REF_02Q_REVERSE_TOTAL, 4),
            "estimatedShiftDurationS": shift_duration_s,
            "idleRpm": round(idle_rpm, 0),
            "maxObservedRpm": round(float(np.max(rpm)), 0),
            "redlineRpm": 6800,
        },
        "engine": engine,
        "dynamicsEnvelope": dynamics_envelope,
        "bookmarks": bookmarks,
    }

    args.profile_out.write_text(json.dumps(profile, indent=2) + "\n", encoding="utf-8")

    # 7. Resample compact columnar 10 Hz replay dataset
    t_grid = np.arange(0.0, duration_s, 1.0 / args.replay_hz)
    def resamp(arr: np.ndarray, decimals: int = 2) -> List[float]:
        vals = np.interp(t_grid, t, arr)
        return [round(float(v), decimals) for v in vals]

    # Shortest-angle unwrap before resampling yaw
    yaw_unwrap = np.unwrap(yaw)
    yaw_grid = np.interp(t_grid, t, yaw_unwrap)
    yaw_grid = (yaw_grid + math.pi) % (2.0 * math.pi) - math.pi

    # Nearest-neighbor gear resampling
    g_idx = np.clip(np.searchsorted(t, t_grid), 0, len(t) - 1)
    gear_grid = [int(gear_arr[i]) for i in g_idx]

    # Vertical bump high-pass (remove slow road slope so heave shows bumps only)
    vert_hp = a_vert_raw - smooth_1d(a_vert_raw, 1.2 * sample_hz)

    road_path = build_replay_road_path(world_x, world_y, world_z, min_spacing_m=5.0)

    replay = {
        "vehicle": profile["vehicle"],
        "sourceCsv": profile["sourceCsv"],
        "hz": args.replay_hz,
        "durationSeconds": round(float(t_grid[-1]), 2),
        "distanceKm": profile["distanceKm"],
        "frameCount": int(len(t_grid)),
        "coordinateSystem": {"forward": "+Z (North)", "up": "+Y (Up)", "left": "+X (West)"},
        "bookmarks": bookmarks,
        "roadPath": road_path,
        "frames": {
            "t": [round(float(v), 2) for v in t_grid],
            "x": resamp(world_x, 2),
            "y": resamp(world_y, 2),
            "z": resamp(world_z, 2),
            "yaw": [round(float(v), 3) for v in yaw_grid],
            "speed": resamp(spd_al, 2),
            "rpm": [int(round(float(v))) for v in np.interp(t_grid, t, rpm)],
            "boostPsi": resamp(boost_psi, 2),
            "maf": resamp(maf, 1),
            "throttle": resamp(thr, 1),
            "pedal": resamp(ped, 1),
            "longG": resamp(long_g, 3),
            "latG": resamp(lat_g, 3),
            "vertG": resamp(vert_hp / 9.81, 3),
            "yawRate": resamp(yaw_rate, 3),
            "gear": gear_grid,
        },
    }

    args.replay_out.write_text(json.dumps(replay, separators=(",", ":")), encoding="utf-8")

    # Summary output
    replay_mb = args.replay_out.stat().st_size / (1024 * 1024)
    print("\n=== Calibrated Mk5 GLI FSI BPY Profile ===")
    print(f"  Duration / Dist : {duration_s:.1f} s / {dist_km:.2f} km ({len(t):,} rows @ {sample_hz:.1f} Hz)")
    print(f"  GPS lag         : {gps_lag_s:.3f} s  (corrLong={best_corr:.3f}, corrLat={corr_lat:.3f}, corrYaw={corr_yaw:.3f})")
    print(f"  Ambient / Elev  : {ambient_mbar:.1f} mbar / {elevation_m:.1f} m")
    print(f"  Idle / Max RPM  : {idle_rpm:.0f} / {np.max(rpm):.0f} RPM")
    print(f"  02Q k (RPM/m/s) : {k_clusters}")
    print(f"  02Q total ratios: {total_ratios}")
    print(f"  Shift duration  : {shift_duration_s:.2f} s")
    print(f"  Peak Boost / MAF: {engine['peakBoostPsi']} PSI / {engine['peakMafGs']} g/s")
    print(f"  Est Peak Tq / HP: {engine['estimatedPeakTorqueNm']} Nm @ {engine['estimatedPeakTorqueRpm']} RPM  |  "
          f"{engine['estimatedPeakHp']} hp @ {engine['estimatedPeakHpRpm']} RPM")
    print(f"  Boost Spool/BOV : {spool_rate} / {bleed_rate}")
    print(f"  Envelope        : +{dynamics_envelope['maxAccelG']}G / -{dynamics_envelope['maxBrakeG']}G / "
          f"{dynamics_envelope['maxLatG']}G lat / {dynamics_envelope['maxSpeedMph']} mph")
    print(f"  Wrote profile   : {args.profile_out}")
    print(f"  Wrote replay    : {args.replay_out} ({replay_mb:.2f} MB, {len(t_grid):,} frames, {len(road_path):,} road pts)")
    print("  Bookmarks:")
    for bm in bookmarks:
        print(f"    - {bm['label']} ({bm['startSec']:.0f}-{bm['endSec']:.0f}s): {bm['summary']}")


if __name__ == "__main__":
    main()
