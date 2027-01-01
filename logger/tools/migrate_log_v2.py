#!/usr/bin/env python3
"""
Migrate pre-fix `gli_logger_v2` SD card CSV logs into clean, calibrated tables.

What it fixes (all idempotent & flagged in header comments + JSON report):
  1. Verifies exact 24-column row integrity and sequence continuity (drops/gaps).
  2. Fixes the `0x1B` Ignition Timing 10x bug in KWP Group 003 cell 3
     (`0.1 * A * (B - 128)` -> `0.01 * A * (B - 128)`, exact 0.75 deg/LSB).
     Auto-detected via |max| > 60 or gcd ~ 7.50 so already-fixed logs stay untouched.
  3. Fits a linear clock-drift model to GPS `PPS` rows (removes ESP32 crystal ppm drift).
  4. Estimates stationary IMU accel bias, mount tilt (pitch/roll), |a| scale, and gyro bias.
  5. Writes:
       - <stem>_clean.csv        (exact 24-col event schema, fixed G003 timing, optional PPS clock)
       - <stem>_merged_10hz.csv  (analysis-ready 10 Hz table with G004 V/CLT/IAT, G003 TIM,
                                  G032 trims, G106 fuel, G113 baro, G020 knock, IMU & GPS)
       - <stem>_report.json      (zero-PII integrity & migration summary; no raw lat/lon)
  6. Flags unresolved pre-fix KWP formulas (`0x53` G106 c0 rail pressure & `0x19` MAF wrap)
     without inventing unverified numbers.
"""

from __future__ import annotations

import argparse
import json
import math
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np


HEADER_24 = (
    "t_us,seq,rec,ax_g,ay_g,az_g,rpm,speed_kph,map_kpa,maf_gs,"
    "thr_pct,pedal_pct,iat_c,timing_deg,coolant_c,ecu_v,mark,"
    "lat_deg,lon_deg,gps_ms,gx_dps,gy_dps,gz_dps,imu_temp_c"
)


def _detect_g003_timing_10x(g003_c3: list[float]) -> bool:
    if not g003_c3:
        return False
    arr = np.array([v for v in g003_c3 if math.isfinite(v)], dtype=float)
    if arr.size == 0:
        return False
    if float(np.max(np.abs(arr))) > 60.0:
        return True
    ints = [int(round(abs(v) * 100)) for v in arr if abs(v) > 1e-6]
    if ints:
        g = math.gcd(*ints)
        if 740 <= g <= 760:
            return True
    return False


def _fit_pps_clock(pps_t_us: list[int], pps_dt_us: list[int]) -> dict:
    """Fit t_gps_us = slope * (t_us - t0) + t0 using in-spec 1 PPS pulses."""
    if len(pps_t_us) < 3:
        return {"applied": False, "reason": "fewer than 3 PPS rows", "drift_ppm": 0.0, "slope": 1.0}
    in_spec = [d for d in pps_dt_us if 900_000 < d < 1_100_000]
    if len(in_spec) < 2:
        return {"applied": False, "reason": "fewer than 2 in-spec PPS intervals", "drift_ppm": 0.0, "slope": 1.0}
    mean_dt = float(np.mean(in_spec))
    med_dt = float(np.median(in_spec))
    # slope converts ESP32 elapsed us -> true GPS elapsed us
    slope = 1_000_000.0 / mean_dt
    drift_ppm = (mean_dt - 1_000_000.0)
    return {
        "applied": True,
        "count": len(pps_t_us),
        "in_spec": len(in_spec),
        "min_us": int(min(in_spec)),
        "med_us": int(round(med_dt)),
        "mean_us": round(mean_dt, 2),
        "max_us": int(max(in_spec)),
        "drift_ppm": round(drift_ppm, 3),
        "slope": slope,
    }


def _safe_interp(t_dst: np.ndarray, t_src: list[float], v_src: list[float], mode: str = "linear") -> np.ndarray:
    if len(t_src) == 0:
        return np.full(t_dst.shape, np.nan)
    ts = np.asarray(t_src, dtype=float)
    vs = np.asarray(v_src, dtype=float)
    if mode == "zoh":
        idx = np.searchsorted(ts, t_dst, side="right") - 1
        out = np.full(t_dst.shape, np.nan)
        ok = idx >= 0
        out[ok] = vs[idx[ok]]
        return out
    return np.interp(t_dst, ts, vs, left=np.nan, right=np.nan)


def migrate_log(
    src_path: Path,
    out_dir: Path,
    ambient_kpa: float = 91.0,
    no_pps_correction: bool = False,
) -> dict:
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = src_path.stem

    comments: list[str] = []
    raw_lines: list[tuple[list[str], int]] = []
    bad_rows = 0
    header_cols = 0

    g003_c3_vals: list[float] = []
    pps_t_us: list[int] = []
    pps_dt_us: list[int] = []
    rec_counts: Counter[str] = Counter()
    seq_prev: int | None = None
    seq_gaps = 0
    seq_missing = 0

    with src_path.open("r", encoding="utf-8", errors="replace") as f:
        for line in f:
            s = line.rstrip("\r\n")
            if not s:
                continue
            if s.startswith("#"):
                comments.append(s)
                continue
            if header_cols == 0:
                header_cols = len(s.split(","))
                if header_cols != 24:
                    raise ValueError(f"Expected 24 columns in {src_path}, got {header_cols}")
                continue
            cols = s.split(",")
            if len(cols) != 24:
                bad_rows += 1
                continue
            try:
                t_us = int(cols[0])
                seq = int(cols[1])
            except ValueError:
                bad_rows += 1
                continue
            if seq_prev is not None:
                d = seq - seq_prev
                if d != 1:
                    seq_gaps += 1
                    if d > 1:
                        seq_missing += d - 1
            seq_prev = seq
            rec = cols[2]
            rec_counts[rec] += 1
            if rec == "KWP" and cols[3] == "003" and cols[7]:
                g003_c3_vals.append(float(cols[7]))
            elif rec == "PPS":
                pps_t_us.append(t_us)
                if cols[19]:
                    pps_dt_us.append(int(cols[19]))
            raw_lines.append((cols, t_us))

    if not raw_lines:
        raise ValueError(f"No valid rows in {src_path}")

    t0_us = raw_lines[0][1]
    fix_g003_10x = _detect_g003_timing_10x(g003_c3_vals)
    pps_info = _fit_pps_clock(pps_t_us, pps_dt_us)
    apply_pps = bool(pps_info["applied"] and not no_pps_correction)
    slope = float(pps_info["slope"]) if apply_pps else 1.0

    def corr_t_us(t_raw: int) -> int:
        if not apply_pps:
            return t_raw
        return t0_us + int(round((t_raw - t0_us) * slope))

    # Buffers for 10 Hz merged table + diagnostics
    imu_t: list[float] = []
    ax_l: list[float] = []
    ay_l: list[float] = []
    az_l: list[float] = []
    gx_l: list[float] = []
    gy_l: list[float] = []
    gz_l: list[float] = []
    itmp_l: list[float] = []

    gps_t: list[float] = []
    gps_spd: list[float] = []
    gps_lat: list[float] = []
    gps_lon: list[float] = []
    gps_itow: list[int] = []

    can_series: dict[str, tuple[list[float], list[float]]] = defaultdict(lambda: ([], []))
    kwp_series: dict[str, dict[int, tuple[list[float], list[float]]]] = defaultdict(
        lambda: defaultdict(lambda: ([], []))
    )
    marks_s: list[float] = []

    clean_path = out_dir / f"{stem}_clean.csv"
    with clean_path.open("w", encoding="utf-8") as out_f:
        for c in comments:
            out_f.write(c + "\n")
        out_f.write(
            f"# migrated_by=migrate_log_v2.py,fix_g003_timing_10x={int(fix_g003_10x)},"
            f"pps_clock_corr={int(apply_pps)},pps_drift_ppm={pps_info['drift_ppm']:+.3f}\n"
        )
        out_f.write(
            "# caveats: G106_c0(0x53_rail_bar)_and_G002/G003_MAF(0x19)_unverified_pre_fix;"
            "G004_V/CLT/IAT_and_G003_TIM_promoted_in_merged_10hz_csv\n"
        )
        out_f.write(HEADER_24 + "\n")

        for cols, t_raw in raw_lines:
            tc_us = corr_t_us(t_raw)
            ts = (tc_us - t0_us) * 1e-6
            rec = cols[2]

            if rec == "KWP" and cols[3] == "003" and fix_g003_10x and cols[7]:
                cols = list(cols)
                cols[7] = f"{float(cols[7]) * 0.1:.3f}"

            if apply_pps:
                cols = list(cols)
                cols[0] = str(tc_us)

            out_f.write(",".join(cols) + "\n")

            if rec == "IMU":
                imu_t.append(ts)
                ax_l.append(float(cols[3]))
                ay_l.append(float(cols[4]))
                az_l.append(float(cols[5]))
                gx_l.append(float(cols[20]))
                gy_l.append(float(cols[21]))
                gz_l.append(float(cols[22]))
                itmp_l.append(float(cols[23]))
            elif rec == "GPS":
                lat = float(cols[17]) if cols[17] else 0.0
                lon = float(cols[18]) if cols[18] else 0.0
                gps_t.append(ts)
                gps_spd.append(float(cols[7]) if cols[7] else 0.0)
                gps_lat.append(lat)
                gps_lon.append(lon)
                gps_itow.append(int(cols[19]) if cols[19] else 0)
            elif rec == "MARK":
                marks_s.append(ts)
            elif rec == "CAN":
                for name, idx in [
                    ("rpm", 6), ("map_kpa", 8), ("maf_gs", 9),
                    ("thr_pct", 10), ("pedal_pct", 11), ("iat_c", 12),
                ]:
                    if cols[idx]:
                        tl, vl = can_series[name]
                        tl.append(ts)
                        vl.append(float(cols[idx]))
            elif rec == "KWP":
                g = cols[3]
                for ci in range(4):
                    if cols[4 + ci]:
                        tl, vl = kwp_series[g][ci]
                        tl.append(ts)
                        vl.append(float(cols[4 + ci]))

    dur_s = (corr_t_us(raw_lines[-1][1]) - t0_us) * 1e-6

    # Build 10 Hz merged table on GPS timestamps (or uniform 10 Hz grid if no GPS)
    if gps_t:
        grid_t = np.asarray(gps_t, dtype=float)
        spd_kph = np.asarray(gps_spd, dtype=float)
        lat_arr = np.asarray(gps_lat, dtype=float)
        lon_arr = np.asarray(gps_lon, dtype=float)
        itow_arr = np.asarray(gps_itow, dtype=int)
    else:
        grid_t = np.arange(0.0, dur_s, 0.1)
        spd_kph = np.full(grid_t.shape, np.nan)
        lat_arr = np.full(grid_t.shape, np.nan)
        lon_arr = np.full(grid_t.shape, np.nan)
        itow_arr = np.zeros(grid_t.shape, dtype=int)

    # Interpolate IMU with light box-filter average (~100 ms) matching 10 Hz grid
    imu_t_np = np.asarray(imu_t, dtype=float)
    def smooth_imu_to_grid(vals: list[float]) -> np.ndarray:
        if len(vals) == 0:
            return np.full(grid_t.shape, np.nan)
        arr = np.asarray(vals, dtype=float)
        if len(arr) >= 45:
            win = 45  # ~100 ms @ 441 Hz
            sm = np.convolve(arr, np.ones(win) / win, mode="same")
        else:
            sm = arr
        return np.interp(grid_t, imu_t_np, sm, left=np.nan, right=np.nan)

    ax_g = smooth_imu_to_grid(ax_l)
    ay_g = smooth_imu_to_grid(ay_l)
    az_g = smooth_imu_to_grid(az_l)
    gx_g = smooth_imu_to_grid(gx_l)
    gy_g = smooth_imu_to_grid(gy_l)
    gz_g = smooth_imu_to_grid(gz_l)
    itmp_g = smooth_imu_to_grid(itmp_l)

    stat_mask = np.isfinite(spd_kph) & (spd_kph < 1.1) & np.isfinite(ax_g)
    if stat_mask.sum() >= 20:
        ax_b = float(np.mean(ax_g[stat_mask]))
        ay_b = float(np.mean(ay_g[stat_mask]))
        az_b = float(np.mean(az_g[stat_mask]))
        a_norm = float(math.sqrt(ax_b**2 + ay_b**2 + az_b**2))
        gx_b = float(np.mean(gx_g[stat_mask]))
        gy_b = float(np.mean(gy_g[stat_mask]))
        gz_b = float(np.mean(gz_g[stat_mask]))
        tilt_pitch_deg = math.degrees(math.atan2(ax_b, az_b))
        tilt_roll_deg = math.degrees(math.atan2(ay_b, az_b))
    else:
        ax_b = ay_b = az_b = gx_b = gy_b = gz_b = 0.0
        a_norm = 1.0
        tilt_pitch_deg = tilt_roll_deg = 0.0

    # Bias-corrected gyro & accel (normalized magnitude)
    scale_a = (1.0 / a_norm) if a_norm > 0.5 else 1.0
    gx_c = gx_g - gx_b
    gy_c = gy_g - gy_b
    gz_c = gz_g - gz_b

    # Relative E/N meters (zero PII)
    valid_ll = np.isfinite(lat_arr) & (np.abs(lat_arr) > 0.1)
    if valid_ll.any():
        lat0 = float(lat_arr[valid_ll][0])
        lon0 = float(lon_arr[valid_ll][0])
        east_m = (lon_arr - lon0) * 111320.0 * math.cos(math.radians(lat0))
        north_m = (lat_arr - lat0) * 110574.0
        east_m[~valid_ll] = np.nan
        north_m[~valid_ll] = np.nan
        dxy = np.hypot(np.diff(east_m[valid_ll]), np.diff(north_m[valid_ll]))
        dist_km = float(np.sum(dxy[dxy < 100.0]) / 1000.0)
    else:
        east_m = np.full(grid_t.shape, np.nan)
        north_m = np.full(grid_t.shape, np.nan)
        dist_km = 0.0

    rpm_g = _safe_interp(grid_t, *can_series["rpm"])
    map_g = _safe_interp(grid_t, *can_series["map_kpa"])
    boost_psi_g = (map_g - ambient_kpa) * 0.1450377
    maf_g = _safe_interp(grid_t, *can_series["maf_gs"])
    thr_g = _safe_interp(grid_t, *can_series["thr_pct"])
    ped_g = _safe_interp(grid_t, *can_series["pedal_pct"])
    iat_can_g = _safe_interp(grid_t, *can_series["iat_c"])

    # Promoted KWP carousel channels (ZOH keeps exact last measured ECU value)
    ecu_v_g = _safe_interp(grid_t, *kwp_series["004"][1], mode="zoh")
    clt_g = _safe_interp(grid_t, *kwp_series["004"][2], mode="zoh")
    iat_004_g = _safe_interp(grid_t, *kwp_series["004"][3], mode="zoh")
    iat_g = np.where(np.isfinite(iat_can_g), iat_can_g, iat_004_g)
    tim_g = _safe_interp(grid_t, *kwp_series["003"][3], mode="zoh")
    ltft_idle_g = _safe_interp(grid_t, *kwp_series["032"][0], mode="zoh")
    ltft_part_g = _safe_interp(grid_t, *kwp_series["032"][1], mode="zoh")
    lpfp_duty_g = _safe_interp(grid_t, *kwp_series["106"][1], mode="zoh")
    g106_c0_raw = _safe_interp(grid_t, *kwp_series["106"][0], mode="zoh")
    baro_mbar_g = _safe_interp(grid_t, *kwp_series["113"][3], mode="zoh")

    merged_path = out_dir / f"{stem}_merged_10hz.csv"
    with merged_path.open("w", encoding="utf-8") as mf:
        mf.write(
            "# migrated_merged_10hz=1,no_raw_latlon=1,"
            f"fix_g003_timing_10x={int(fix_g003_10x)},pps_clock_corr={int(apply_pps)},"
            f"imu_scale_a={scale_a:.5f},tilt_pitch_deg={tilt_pitch_deg:+.2f},tilt_roll_deg={tilt_roll_deg:+.2f}\n"
        )
        mf.write(
            "t_s,gps_itow_ms,east_m,north_m,speed_kph,ax_g_raw,ay_g_raw,az_g_raw,"
            "gx_dps,gy_dps,gz_dps,imu_temp_c,rpm,map_kpa,boost_psi,maf_gs_unverified,"
            "thr_pct,pedal_pct,iat_c,timing_deg_fixed,coolant_c,ecu_v,"
            "ltft_idle_pct,ltft_part_pct,lpfp_duty_pct,g106_c0_unverified,baro_mbar\n"
        )
        def fmt(v: float, nd: int = 3) -> str:
            return f"{v:.{nd}f}" if math.isfinite(v) else ""
        for i in range(len(grid_t)):
            mf.write(
                f"{grid_t[i]:.3f},{int(itow_arr[i])},{fmt(east_m[i],2)},{fmt(north_m[i],2)},{fmt(spd_kph[i],2)},"
                f"{fmt(ax_g[i],4)},{fmt(ay_g[i],4)},{fmt(az_g[i],4)},"
                f"{fmt(gx_c[i],3)},{fmt(gy_c[i],3)},{fmt(gz_c[i],3)},{fmt(itmp_g[i],2)},"
                f"{fmt(rpm_g[i],1)},{fmt(map_g[i],2)},{fmt(boost_psi_g[i],2)},{fmt(maf_g[i],2)},"
                f"{fmt(thr_g[i],2)},{fmt(ped_g[i],2)},{fmt(iat_g[i],1)},{fmt(tim_g[i],2)},"
                f"{fmt(clt_g[i],1)},{fmt(ecu_v_g[i],2)},{fmt(ltft_idle_g[i],2)},{fmt(ltft_part_g[i],2)},"
                f"{fmt(lpfp_duty_g[i],2)},{fmt(g106_c0_raw[i],2)},{fmt(baro_mbar_g[i],1)}\n"
            )

    # Zero-PII JSON report
    def kwp_uniq(g: str, ci: int) -> list[float]:
        vs = kwp_series[g][ci][1]
        return [round(float(x), 3) for x in np.unique(vs)[:8]] if vs else []

    report = {
        "source": src_path.name,
        "outputs": {
            "clean_csv": clean_path.name,
            "merged_10hz_csv": merged_path.name,
        },
        "duration_s": round(dur_s, 3),
        "records": dict(rec_counts),
        "bad_rows": bad_rows,
        "seq_gaps": seq_gaps,
        "seq_missing": seq_missing,
        "marks_s": [round(m, 3) for m in marks_s],
        "has_cluster_header": any(c.startswith("# cluster:") for c in comments),
        "migrations": {
            "g003_timing_div10": fix_g003_10x,
            "pps_clock": pps_info,
            "promoted_g004_g003_into_merged": True,
        },
        "caveats_unverified": [
            "G002/G003 MAF (type 0x19) needs raw (A,B) triplet from updated firmware to check wrap/scaling",
            "G106 c0 rail pressure (type 0x53) needs raw (A,B) triplet from updated firmware",
            "G032 fuel trim (type 0x14) should be cross-checked with VCDS / raw (A,B) triplet",
        ],
        "imu_static": {
            "frames": int(stat_mask.sum()),
            "accel_mean_g": [round(ax_b, 4), round(ay_b, 4), round(az_b, 4)],
            "accel_mag_g": round(a_norm, 4),
            "tilt_pitch_deg": round(tilt_pitch_deg, 2),
            "tilt_roll_deg": round(tilt_roll_deg, 2),
            "gyro_bias_dps": [round(gx_b, 3), round(gy_b, 3), round(gz_b, 3)],
        },
        "gps_summary": {
            "distance_km": round(dist_km, 3),
            "distance_mi": round(dist_km * 0.621371, 3),
            "max_speed_kph": round(float(np.nanmax(spd_kph)), 1) if np.isfinite(spd_kph).any() else 0.0,
        },
        "fuel_trims_g032": {
            "idle_c0_pct": kwp_uniq("032", 0),
            "part_load_c1_pct": kwp_uniq("032", 1),
        },
        "baro_g113_mbar": kwp_uniq("113", 3),
        "knock_g020_max": max(
            (max(abs(v) for v in kwp_series["020"][i][1]) for i in range(4) if kwp_series["020"][i][1]),
            default=0.0,
        ),
    }
    report_path = out_dir / f"{stem}_report.json"
    report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def main() -> None:
    ap = argparse.ArgumentParser(description="Migrate pre-fix gli_logger_v2 CSV logs.")
    ap.add_argument("input", type=Path, help="Input LOG_XXXX.CSV file")
    ap.add_argument("-o", "--out-dir", type=Path, default=None, help="Output directory (default: alongside input)")
    ap.add_argument("--ambient-kpa", type=float, default=91.0, help="Baseline ambient pressure kPa")
    ap.add_argument("--no-pps", action="store_true", help="Disable PPS clock-drift correction")
    args = ap.parse_args()

    out_dir = args.out_dir or args.input.parent / f"{args.input.stem}_migrated"
    report = migrate_log(args.input, out_dir, ambient_kpa=args.ambient_kpa, no_pps_correction=args.no_pps)
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
