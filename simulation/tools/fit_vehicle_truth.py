"""Bounded robust MAP ground-truth estimator for the Mk5 VW Jetta GLI simulation.

Implements the 3-layer calibration architecture documented in SIMULATION/TRUTH_PIPELINE.md:
  1. Immutable append-only Observation Store: simulation/data/observations.jsonl
  2. Normalized bounded robust WLS estimator (scipy soft_l1, f_scale=1.5)
     with IRLS-weighted Jacobian posterior covariance & outlier detection
  3. Canonical truth output: simulation/public/data/vehicle_truth.json

Usage:
    cd simulation
    python3 tools/fit_vehicle_truth.py --seed-defaults
    python3 tools/fit_vehicle_truth.py
    python3 tools/fit_vehicle_truth.py --dry-run --diff
    python3 tools/fit_vehicle_truth.py --ingest-dashcam tmp/dashcam/dashcam_session_a/processed
    python3 tools/fit_vehicle_truth.py --ingest-file data/sessions/cat_scale.json
    python3 tools/fit_vehicle_truth.py --self-test
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional, Tuple

import numpy as np
from scipy.optimize import least_squares

# Exact hardware & physical constants
G = 9.80665
TANK_CAPACITY_L = 55.0
FUEL_DENSITY_KG_L = 0.745
TIRE_SPEC = "225/45R17"
TIRE_MODEL = "Continental SportContact"
DEFAULT_TIRE_PROFILE = "continental_sportcontact_225_45r17"
RIM_SPEC = "VW Classix 1K0601025AN8Z8KT (17x7J ET54)"
TIRE_UNLOADED_RADIUS_M = (225.0 * 0.45 + 0.5 * 17.0 * 25.4) / 1000.0  # 0.31715 m
VW_02Q_REF_TOTAL_RATIOS = [
    3.357 * 3.944,  # 1st: 13.2400
    2.087 * 3.944,  # 2nd:  8.2311
    1.469 * 3.944,  # 3rd:  5.7937
    1.088 * 3.944,  # 4th:  4.2911
    1.108 * 3.087,  # 5th:  3.4204
    0.912 * 3.087,  # 6th:  2.8153
]

DEFAULT_REFERENCE_STATE: Dict[str, Any] = {
    "description": "Curb + driver + half tank on dry asphalt",
    "driver_kg": 75.0,
    "passenger_kg": 0.0,
    "cargo_kg": 0.0,
    "fuel_frac": 0.5,
    "surface": "dry_asphalt",
    "rim_spec": RIM_SPEC,
}

# Parameter scopes matching vehicle_truth.json schema
SCOPE_MAP: Dict[str, str] = {
    "wheelbaseM": "geometry",
    "frontTrackM": "geometry",
    "rearTrackM": "geometry",
    "massKg": "chassis",
    "frontWeightBias": "chassis",
    "cgHeightM": "chassis",
    "frontSpringRate": "chassis",
    "rearSpringRate": "chassis",
    "frontAntiRollStiffness": "chassis",
    "rearAntiRollStiffness": "chassis",
    "bumpDampingScale": "chassis",
    "reboundDampingScale": "chassis",
    "dragCoeff": "chassis",
    "frontalAreaM2": "chassis",
    "frontBrakeBias": "chassis",
    "maxBrakeTorquePerWheel": "chassis",
    "peakBoostPsi": "powertrain",
    "peakMafGs": "powertrain",
    "peakTorqueNm": "powertrain",
    "drivetrainEfficiency": "powertrain",
    "shiftDurationS": "powertrain",
    "boostSpoolRate": "powertrain",
    "boostBleedRate": "powertrain",
    "airDensity": "environment",
    "ambientPressureMbar": "environment",
    "wheelRadiusM": "tire_profile",
    "tireMuPeak": "tire_profile",
    "rollingResistanceCoeff": "tire_profile",
}

TIRE_PARAM_NAMES = ("wheelRadiusM", "tireMuPeak", "rollingResistanceCoeff")
DRY_SURFACE_KINDS = {"stop_60_to_0_m", "skidpad_lat_g"}


@dataclass(frozen=True)
class ParamSpec:
    name: str
    unit: str
    scope: str
    tier: str  # default tier before evidence shrinkage ("frozen" | "calibrated" | "prior_estimate")
    prior_mean: float
    prior_sigma: float
    lo: float
    hi: float
    notes: str


# Principled pre-data priors grounded in Mk5 VW Jetta GLI hardware specs
PARAM_SPECS: List[ParamSpec] = [
    # Geometry
    ParamSpec("wheelbaseM", "m", "geometry", "frozen", 2.578, 0.002, 2.570, 2.586,
              "Mk5 Jetta GLI factory wheelbase locked during export."),
    ParamSpec("frontTrackM", "m", "geometry", "prior_estimate", 1.514, 0.015, 1.44, 1.58,
              "Front track center-to-center; Classix ET54 + GLI Model7.blend tightens."),
    ParamSpec("rearTrackM", "m", "geometry", "prior_estimate", 1.514, 0.015, 1.44, 1.58,
              "Rear track center-to-center; Classix ET54 + GLI Model7.blend tightens."),
    # Chassis
    ParamSpec("massKg", "kg", "chassis", "prior_estimate", 1540.0, 55.0, 1200.0, 2000.0,
              "Curb ~1465 kg + driver + half tank; CAT scale shrinks to ±5 kg."),
    ParamSpec("frontWeightBias", "frac", "chassis", "prior_estimate", 0.60, 0.020, 0.50, 0.68,
              "Typical Mk5 GLI 6MT FWD distribution; CAT axle weights shrink to ±0.005."),
    ParamSpec("cgHeightM", "m", "chassis", "prior_estimate", 0.50, 0.045, 0.36, 0.66,
              "Largest unmeasured driver of roll & pitch gradient; tighten via IMU + spring rates."),
    ParamSpec("frontSpringRate", "N/m", "chassis", "prior_estimate", 36000.0, 6500.0, 18000.0, 75000.0,
              "Effective front corner wheel rate; ballast fender-to-hub test shrinks to ±1800 N/m."),
    ParamSpec("rearSpringRate", "N/m", "chassis", "prior_estimate", 30000.0, 5500.0, 16000.0, 68000.0,
              "Effective rear corner wheel rate; ballast trunk test shrinks to ±1500 N/m."),
    ParamSpec("frontAntiRollStiffness", "N/m", "chassis", "prior_estimate", 16000.0, 4500.0, 0.0, 45000.0,
              "Equivalent differential front wheel stiffness; tighten via steady-state skidpad roll."),
    ParamSpec("rearAntiRollStiffness", "N/m", "chassis", "prior_estimate", 11000.0, 3500.0, 0.0, 45000.0,
              "Equivalent differential rear wheel stiffness; tighten via skidpad understeer balance."),
    ParamSpec("bumpDampingScale", "mult", "chassis", "prior_estimate", 1.0, 0.25, 0.35, 2.2,
              "Needs single speed-bump impulse test with 200 Hz ESP32-S3 IMU."),
    ParamSpec("reboundDampingScale", "mult", "chassis", "prior_estimate", 1.0, 0.25, 0.35, 2.2,
              "Needs single speed-bump ringdown test with 200 Hz ESP32-S3 IMU."),
    ParamSpec("dragCoeff", "Cd", "chassis", "prior_estimate", 0.31, 0.032, 0.22, 0.45,
              "Aero drag coefficient; separate from Crr via bi-directional neutral coastdown."),
    ParamSpec("frontalAreaM2", "m^2", "chassis", "prior_estimate", 2.22, 0.15, 1.90, 2.60,
              "Frontal area cross-checked against exported 2.006 m x 1.418 m envelope."),
    ParamSpec("frontBrakeBias", "frac", "chassis", "prior_estimate", 0.68, 0.045, 0.50, 0.85,
              "Needs MK60 G201 brake pressure + 4x wheel speeds on closed pad."),
    ParamSpec("maxBrakeTorquePerWheel", "Nm", "chassis", "prior_estimate", 2650.0, 380.0, 1500.0, 4200.0,
              "Pad friction & rotor temp dependent; calibrate with G201 + IMU decel."),
    # Powertrain
    ParamSpec("peakBoostPsi", "PSI", "powertrain", "prior_estimate", 10.5, 4.0, 4.0, 28.0,
              "Pre-throttle G31 MAP sensor reading (ambient barometric subtracted)."),
    ParamSpec("peakMafGs", "g/s", "powertrain", "prior_estimate", 155.0, 25.0, 80.0, 320.0,
              "G70 mass airflow sensor peak."),
    ParamSpec("peakTorqueNm", "Nm", "powertrain", "prior_estimate", 280.0, 50.0, 180.0, 520.0,
              "Peak flywheel torque blended from accel + MAF anchor."),
    ParamSpec("drivetrainEfficiency", "frac", "powertrain", "prior_estimate", 0.88, 0.030, 0.78, 0.95,
              "Typical FWD manual transaxle efficiency (0.85-0.91)."),
    ParamSpec("shiftDurationS", "s", "powertrain", "prior_estimate", 0.30, 0.12, 0.08, 0.75,
              "Manual 02Q upshift gap duration."),
    ParamSpec("boostSpoolRate", "1/s", "powertrain", "prior_estimate", 3.60, 1.00, 1.0, 8.0,
              "First-order boost spool rate constant."),
    ParamSpec("boostBleedRate", "1/s", "powertrain", "prior_estimate", 7.50, 2.20, 1.5, 12.0,
              "Diverter-valve bleed decay constant."),
    # Environment
    ParamSpec("airDensity", "kg/m^3", "environment", "prior_estimate", 1.225, 0.08, 0.85, 1.40,
              "Ambient air density (elevation & temperature dependent)."),
    ParamSpec("ambientPressureMbar", "mbar", "environment", "prior_estimate", 1013.25, 65.0, 750.0, 1060.0,
              "Local ambient barometric pressure (altitude reference)."),
    # Tire profile (keyed per tire set)
    ParamSpec("wheelRadiusM", "m", "tire_profile", "prior_estimate", TIRE_UNLOADED_RADIUS_M, 0.008, 0.290, 0.335,
              f"Loaded rolling radius ({TIRE_SPEC} {TIRE_MODEL}) cross-checked across 02Q gears 2-6."),
    ParamSpec("tireMuPeak", "mu", "tire_profile", "prior_estimate", 1.18, 0.14, 0.55, 1.60,
              f"Dry peak mu for {TIRE_MODEL} {TIRE_SPEC} (road temp & wear dependent)."),
    ParamSpec("rollingResistanceCoeff", "Crr", "tire_profile", "prior_estimate", 0.013, 0.0028, 0.006, 0.025,
              "Separated from aero drag via bi-directional neutral coastdown."),
]

SPEC_BY_NAME: Dict[str, ParamSpec] = {s.name: s for s in PARAM_SPECS}


def effective_mass_kg(base_mass_kg: float, ctx: Dict[str, Any], ref: Dict[str, Any]) -> float:
    """Adjust canonical vehicle mass to match an observation's recorded load state."""
    d_driver = float(ctx.get("driver_kg", ref["driver_kg"]) or 0.0) - float(ref["driver_kg"])
    d_pass = float(ctx.get("passenger_kg", ref["passenger_kg"]) or 0.0) - float(ref["passenger_kg"])
    d_cargo = float(ctx.get("cargo_kg", ref["cargo_kg"]) or 0.0) - float(ref["cargo_kg"])
    d_ballast = float(ctx.get("extra_ballast_kg") or 0.0)
    fuel_val = ctx.get("fuel_frac")
    d_fuel = (
        (float(fuel_val) - float(ref["fuel_frac"])) * TANK_CAPACITY_L * FUEL_DENSITY_KG_L
        if fuel_val is not None
        else 0.0
    )
    return base_mass_kg + d_driver + d_pass + d_cargo + d_ballast + d_fuel


def predict_observation(
    p: Dict[str, float],
    obs: Dict[str, Any],
    ref_state: Dict[str, Any],
) -> float:
    """Analytical forward physics models mapping canonical params -> predicted observable."""
    kind = obs["kind"]
    ctx = obs.get("context") or {}
    m_eff = effective_mass_kg(p["massKg"], ctx, ref_state)

    if kind == "direct_param":
        target = ctx.get("param") or obs.get("param")
        if target not in p:
            raise ValueError(f"Observation {obs.get('id')} references unknown param '{target}'")
        return p[target]

    if kind == "front_weight_bias":
        return p["frontWeightBias"]

    if kind == "axle_mass_kg":
        axle = ctx.get("axle")
        if axle == "front":
            return m_eff * p["frontWeightBias"]
        if axle == "rear":
            return m_eff * (1.0 - p["frontWeightBias"])
        raise ValueError(f"axle_mass_kg obs {obs.get('id')} requires context.axle in ('front','rear')")

    if kind == "wheel_radius_m":
        return p["wheelRadiusM"]

    if kind == "k_rpm_per_ms":
        gear = int(ctx.get("gear") or 0)
        if not (1 <= gear <= 6):
            raise ValueError(f"k_rpm_per_ms obs {obs.get('id')} requires context.gear in 1..6")
        ratio = VW_02Q_REF_TOTAL_RATIOS[gear - 1]
        return (60.0 * ratio) / (2.0 * math.pi * p["wheelRadiusM"])

    if kind == "wheel_rate_n_per_m":
        axle = ctx.get("axle")
        if axle == "front":
            return p["frontSpringRate"]
        if axle == "rear":
            return p["rearSpringRate"]
        raise ValueError(f"wheel_rate_n_per_m obs {obs.get('id')} requires context.axle in ('front','rear')")

    if kind == "bounce_freq_hz":
        axle = ctx.get("axle")
        if axle == "front":
            m_corner = 0.5 * m_eff * p["frontWeightBias"]
            return (1.0 / (2.0 * math.pi)) * math.sqrt(p["frontSpringRate"] / max(m_corner, 1.0))
        if axle == "rear":
            m_corner = 0.5 * m_eff * (1.0 - p["frontWeightBias"])
            return (1.0 / (2.0 * math.pi)) * math.sqrt(p["rearSpringRate"] / max(m_corner, 1.0))
        raise ValueError(f"bounce_freq_hz obs {obs.get('id')} requires context.axle in ('front','rear')")

    if kind == "roll_gradient_deg_per_g":
        tw = 0.5 * (p["frontTrackM"] + p["rearTrackM"])
        k_roll = 0.5 * (tw ** 2) * (
            p["frontSpringRate"]
            + p["rearSpringRate"]
            + 2.0 * (p["frontAntiRollStiffness"] + p["rearAntiRollStiffness"])
        )
        return math.degrees((m_eff * G * p["cgHeightM"]) / max(k_roll, 1.0))

    if kind == "pitch_gradient_deg_per_g":
        L = p["wheelbaseM"]
        k_pitch = 0.5 * (L ** 2) * (p["frontSpringRate"] + p["rearSpringRate"])
        return math.degrees((m_eff * G * p["cgHeightM"]) / max(k_pitch, 1.0))

    if kind == "coastdown_decel_ms2":
        v = float(ctx["speed_ms"])
        f_drag = 0.5 * p["airDensity"] * p["dragCoeff"] * p["frontalAreaM2"] * (v ** 2)
        f_rr = p["rollingResistanceCoeff"] * m_eff * G
        return (f_drag + f_rr) / max(m_eff, 1.0)

    if kind == "stop_60_to_0_m":
        v60 = 60.0 * 0.44704
        a_tire = p["tireMuPeak"] * G * 0.95
        a_cap = (4.0 * p["maxBrakeTorquePerWheel"] / max(p["wheelRadiusM"], 0.1)) / max(m_eff, 1.0)
        a_stop = min(a_tire, a_cap) * (1.0 - 0.18 * abs(p["frontBrakeBias"] - 0.72))
        return (v60 ** 2) / max(2.0 * a_stop, 0.1)

    if kind == "peak_accel_g":
        gear = int(ctx.get("gear") or 2)
        v = float(ctx.get("speed_ms") or 17.5)
        ratio = VW_02Q_REF_TOTAL_RATIOS[gear - 1]
        f_whl = (p["peakTorqueNm"] * ratio * p["drivetrainEfficiency"]) / max(p["wheelRadiusM"], 0.1)
        f_res = 0.5 * p["airDensity"] * p["dragCoeff"] * p["frontalAreaM2"] * (v ** 2) + p["rollingResistanceCoeff"] * m_eff * G
        return (f_whl - f_res) / (max(m_eff, 1.0) * G)

    if kind == "skidpad_lat_g":
        return p["tireMuPeak"]

    raise ValueError(f"Unsupported observation kind: {kind}")


OBSERVATION_KINDS = {
    "direct_param",
    "front_weight_bias",
    "axle_mass_kg",
    "wheel_radius_m",
    "k_rpm_per_ms",
    "wheel_rate_n_per_m",
    "bounce_freq_hz",
    "roll_gradient_deg_per_g",
    "pitch_gradient_deg_per_g",
    "coastdown_decel_ms2",
    "stop_60_to_0_m",
    "peak_accel_g",
    "skidpad_lat_g",
}


def load_observations(path: Path) -> List[Dict[str, Any]]:
    if not path.exists():
        return []
    out: List[Dict[str, Any]] = []
    for lineno, line in enumerate(path.read_text(encoding="utf-8").splitlines(), start=1):
        s = line.strip()
        if not s or s.startswith("#"):
            continue
        rec = json.loads(s)
        if rec.get("kind") not in OBSERVATION_KINDS:
            raise ValueError(f"{path}:{lineno}: unknown kind '{rec.get('kind')}'")
        if not rec.get("id") or rec.get("value") is None or rec.get("sigma") is None:
            raise ValueError(f"{path}:{lineno}: missing required fields (id, value, sigma)")
        if float(rec["sigma"]) <= 0:
            raise ValueError(f"{path}:{lineno}: sigma must be > 0")
        out.append(rec)
    return out


def append_observations_dedup(path: Path, new_records: List[Dict[str, Any]]) -> int:
    path.parent.mkdir(parents=True, exist_ok=True)
    existing = load_observations(path)
    seen_ids = {r["id"] for r in existing}
    to_add = [r for r in new_records if r["id"] not in seen_ids]
    if not to_add:
        return 0
    with path.open("a", encoding="utf-8") as f:
        for rec in to_add:
            f.write(json.dumps(rec, sort_keys=False) + "\n")
    return len(to_add)


def fit_vehicle_truth(
    observations: List[Dict[str, Any]],
    *,
    specs: Optional[List[ParamSpec]] = None,
    ref_state: Optional[Dict[str, Any]] = None,
    active_tire_profile: str = DEFAULT_TIRE_PROFILE,
    f_scale: float = 1.5,
    outlier_z_threshold: float = 2.5,
) -> Dict[str, Any]:
    """Run bounded robust MAP WLS estimation over Gaussian priors + active observations."""
    param_specs = specs or PARAM_SPECS
    ref = dict(ref_state or DEFAULT_REFERENCE_STATE)
    n_p = len(param_specs)
    names = [s.name for s in param_specs]
    prior_mu = np.array([s.prior_mean for s in param_specs], dtype=np.float64)
    prior_sig = np.array([s.prior_sigma for s in param_specs], dtype=np.float64)
    lo = np.array([s.lo for s in param_specs], dtype=np.float64)
    hi = np.array([s.hi for s in param_specs], dtype=np.float64)

    u_lo = (lo - prior_mu) / prior_sig
    u_hi = (hi - prior_mu) / prior_sig

    # Partition active vs excluded/skipped observations
    active_obs: List[Dict[str, Any]] = []
    skipped_obs: List[Dict[str, Any]] = []
    for obs in observations:
        q = obs.get("quality") or {}
        ctx = obs.get("context") or {}
        if q.get("excluded"):
            skipped_obs.append({"id": obs["id"], "reason": q.get("exclude_reason") or "excluded"})
            continue
        obs_tire = ctx.get("tire_profile")
        if obs_tire and obs_tire != active_tire_profile and obs.get("scope") == "tire_profile":
            skipped_obs.append({"id": obs["id"], "reason": f"other_tire_profile:{obs_tire}"})
            continue
        surf = ctx.get("surface") or "dry_asphalt"
        if obs["kind"] in DRY_SURFACE_KINDS and surf != "dry_asphalt":
            skipped_obs.append({"id": obs["id"], "reason": f"non_dry_surface:{surf}"})
            continue
        active_obs.append(obs)

    def unpack(u: np.ndarray) -> Dict[str, float]:
        vals = prior_mu + u * prior_sig
        return {name: float(val) for name, val in zip(names, vals)}

    def residuals(u: np.ndarray) -> np.ndarray:
        p = unpack(u)
        r = np.empty(n_p + len(active_obs), dtype=np.float64)
        # Prior residuals (unit variance in normalized space)
        r[:n_p] = u
        # Observation residuals
        for j, obs in enumerate(active_obs):
            pred = predict_observation(p, obs, ref)
            r[n_p + j] = (pred - float(obs["value"])) / float(obs["sigma"])
        return r

    u0 = np.zeros(n_p, dtype=np.float64)
    res = least_squares(
        residuals,
        u0,
        bounds=(u_lo, u_hi),
        loss="soft_l1",
        f_scale=f_scale,
        ftol=1e-11,
        xtol=1e-11,
        gtol=1e-11,
        max_nfev=2000,
    )

    u_opt = res.x
    p_opt = unpack(u_opt)
    r_opt = res.fun
    obs_res = r_opt[n_p:]

    # IRLS weights for soft_l1: rho(s) = 2*(sqrt(1 + s) - 1), rho'(s) = 1/sqrt(1 + s)
    # Applying sqrt(w_j) avoids letting rejected outliers artificially shrink posterior sigma.
    w_irls = np.ones_like(r_opt)
    if len(active_obs) > 0:
        s_scaled = (obs_res / f_scale) ** 2
        w_irls[n_p:] = 1.0 / np.sqrt(1.0 + s_scaled)

    # Jacobian is wrt normalized u; J_w^T J_w gives normalized precision matrix.
    J_w = res.jac * np.sqrt(w_irls)[:, None]
    H_u = J_w.T @ J_w
    # Ensure strict symmetry + tiny ridge guard
    H_u = 0.5 * (H_u + H_u.T) + 1e-12 * np.eye(n_p)
    cov_u = np.linalg.inv(H_u)
    std_u = np.sqrt(np.maximum(np.diag(cov_u), 1e-16))
    post_sig = std_u * prior_sig

    # Normalized correlation matrix
    denom = np.outer(std_u, std_u)
    corr = np.divide(cov_u, denom, out=np.zeros_like(cov_u), where=denom > 0)
    top_corrs: List[Dict[str, Any]] = []
    for i in range(n_p):
        for j in range(i + 1, n_p):
            c_val = float(corr[i, j])
            if abs(c_val) >= 0.25:
                top_corrs.append({"a": names[i], "b": names[j], "corr": round(c_val, 3)})
    top_corrs.sort(key=lambda x: -abs(x["corr"]))

    # Attribute source labels to each parameter using Jacobian sensitivity
    J_obs = res.jac[n_p:, :] if active_obs else np.zeros((0, n_p))
    param_sources: Dict[str, List[str]] = {n: [] for n in names}
    for j, obs in enumerate(active_obs):
        src = str(obs.get("source") or obs["id"])
        for i, n in enumerate(names):
            if abs(J_obs[j, i]) > 1e-4:
                if src not in param_sources[n]:
                    param_sources[n].append(src)

    # Outlier reporting
    outliers: List[Dict[str, Any]] = []
    obs_diagnostics: List[Dict[str, Any]] = []
    chi2_obs = 0.0
    for j, obs in enumerate(active_obs):
        pred = predict_observation(p_opt, obs, ref)
        z = float(obs_res[j])
        w = float(w_irls[n_p + j])
        chi2_obs += z * z
        is_outlier = abs(z) > outlier_z_threshold
        entry = {
            "id": obs["id"],
            "kind": obs["kind"],
            "observed": round(float(obs["value"]), 5),
            "predicted": round(pred, 5),
            "sigma": round(float(obs["sigma"]), 5),
            "z": round(z, 3),
            "robust_weight": round(w, 3),
            "outlier": is_outlier,
        }
        obs_diagnostics.append(entry)
        if is_outlier:
            outliers.append(entry)

    # Effective DOF (prior residuals balance param count; active obs add constraints)
    dof = max(1, len(active_obs))
    chi2_red = chi2_obs / dof

    # Build canonical scoped output
    scopes: Dict[str, Dict[str, Any]] = {
        "geometry": {},
        "chassis": {},
        "powertrain": {},
        "environment": {},
    }
    tire_params: Dict[str, Any] = {}

    for i, s in enumerate(param_specs):
        val = float(p_opt[s.name])
        sig = float(post_sig[i])
        shrink = 100.0 * (1.0 - sig / s.prior_sigma) if s.prior_sigma > 0 else 0.0
        srcs = param_sources[s.name] or ["prior_est"]
        if s.tier == "frozen":
            tier = "frozen"
            sig = s.prior_sigma
            shrink = 0.0
        elif param_sources[s.name] and (shrink >= 10.0 or any(abs(J_obs[j, i]) > 0.5 for j in range(len(active_obs)))):
            tier = "calibrated"
        else:
            tier = s.tier

        # Round sensibly by magnitude
        digits = 5 if s.prior_sigma < 0.05 else 4 if s.prior_sigma < 1.0 else 2
        node = {
            "value": round(val, digits),
            "sigma": round(sig, digits),
            "unit": s.unit,
            "scope": s.scope,
            "tier": tier,
            "prior_mean": round(s.prior_mean, digits),
            "prior_sigma": round(s.prior_sigma, digits),
            "ci95": [round(val - 1.96 * sig, digits), round(val + 1.96 * sig, digits)],
            "shrinkage_pct": round(max(0.0, shrink), 1),
            "sources": srcs,
            "notes": s.notes,
        }
        if s.scope == "tire_profile":
            tire_params[s.name] = node
        else:
            scopes[s.scope][s.name] = node

    # Read mesh wheel radius if car_manifest.json exists for reference metadata
    mesh_radius_m = 0.3089
    manifest_path = Path(__file__).resolve().parent.parent / "public" / "models" / "car_manifest.json"
    if manifest_path.exists():
        try:
            mesh_radius_m = float(json.loads(manifest_path.read_text(encoding="utf-8"))["dimensionsMeters"]["wheelRadius"])
        except (KeyError, ValueError, json.JSONDecodeError):
            pass

    return {
        "schema_version": "1.0",
        "generated_utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "generator": "simulation/tools/fit_vehicle_truth.py",
        "vehicle": "Mk5 VW Jetta GLI 2.0T FSI (BPY Tuned)",
        "active_tire_profile": active_tire_profile,
        "reference_state": ref,
        "scopes": scopes,
        "tire_profiles": {
            active_tire_profile: {
                "label": f"{TIRE_MODEL} {TIRE_SPEC}",
                "tire_spec": TIRE_SPEC,
                "tire_model": TIRE_MODEL,
                "unloaded_radius_m": round(TIRE_UNLOADED_RADIUS_M, 5),
                "mesh_radius_m": round(mesh_radius_m, 5),
                "params": tire_params,
            }
        },
        "diagnostics": {
            "observation_count_total": len(observations),
            "observation_count_active": len(active_obs),
            "observation_count_excluded": len(skipped_obs),
            "solver_status": "converged" if res.success else f"status_{res.status}",
            "solver_message": res.message,
            "nfev": int(res.nfev),
            "loss": "soft_l1",
            "f_scale": f_scale,
            "outlier_z_threshold": outlier_z_threshold,
            "chi2_obs": round(chi2_obs, 3),
            "dof": dof,
            "chi2_reduced": round(chi2_red, 3),
            "outliers": outliers,
            "skipped": skipped_obs,
            "top_correlations": top_corrs[:10],
            "observations": obs_diagnostics,
        },
    }


def extract_dashcam_observations(dashcam_processed_dir: Path) -> List[Dict[str, Any]]:
    """Extract turn roll-gradient observations from a processed Viofo A329S directory."""
    cv_csv = dashcam_processed_dir / "telemetry_cv.csv"
    rep_json = dashcam_processed_dir / "cv_report.json"
    if not cv_csv.exists():
        raise FileNotFoundError(f"Missing telemetry_cv.csv in {dashcam_processed_dir}")
    rows = list(csv.DictReader(cv_csv.open(encoding="utf-8")))
    report = json.loads(rep_json.read_text(encoding="utf-8")) if rep_json.exists() else {}
    trio_id = str(report.get("trio_id") or dashcam_processed_dir.parent.name)
    # Parse date from trio id like dashcam_session_a
    obs_date = "2026-11-27"
    parts = trio_id.split("_")
    if len(parts) >= 2 and len(parts[0]) == 4 and len(parts[1]) == 4:
        obs_date = f"{parts[0]}-{parts[1][:2]}-{parts[1][2:]}"

    def fv(r: Dict[str, str], k: str) -> Optional[float]:
        v = r.get(k, "")
        try:
            x = float(v)
            return x if math.isfinite(x) else None
        except ValueError:
            return None

    # Turn windows for dashcam_session_a (generalizable to events.json later)
    windows = [
        ("turn1", 84, 90, 81, "Left turn 1 (t=84..90s vs t=81s baseline)"),
        ("turn2", 130, 135, 125, "Left turn 2 (t=130..135s vs t=125s baseline)"),
        ("turn3", 170, 175, 166, "Left turn 3 (t=170..175s vs t=166s baseline)"),
    ]
    out: List[Dict[str, Any]] = []
    for tag, t0, t1, t_base, note in windows:
        base = [r for r in rows if t_base <= (fv(r, "t_s") or -1) <= t_base + 1.5]
        seg = [r for r in rows if t0 <= (fv(r, "t_s") or -1) <= t1]
        rb_vals = [fv(r, "horizon_roll_deg") for r in base if fv(r, "horizon_roll_deg") is not None]
        rt_vals = [fv(r, "horizon_roll_deg") for r in seg if fv(r, "horizon_roll_deg") is not None]
        lg_vals = [
            (fv(r, "speed_ms") or 0.0) * math.radians(fv(r, "yaw_rate_vis_dps") or 0.0) / G
            for r in seg
            if fv(r, "speed_ms") is not None and fv(r, "yaw_rate_vis_dps") is not None
        ]
        if not (rb_vals and rt_vals and lg_vals):
            continue
        rb = float(np.mean(rb_vals))
        pk_lg = max(lg_vals, key=abs)
        if abs(pk_lg) < 0.08:
            continue
        pk_dr = max([x - rb for x in rt_vals], key=abs)
        est = abs(pk_dr) / max(abs(pk_lg), 0.05)
        sig_est = math.sqrt((1.6 / max(abs(pk_lg), 0.1)) ** 2 + 0.6 ** 2)
        out.append({
            "id": f"dashcam_{trio_id}_{tag}_roll",
            "kind": "roll_gradient_deg_per_g",
            "value": round(est, 3),
            "sigma": round(sig_est, 3),
            "unit": "deg/G",
            "scope": "chassis",
            "source": f"viofo_a329s_{trio_id}",
            "observed_date": obs_date,
            "context": {
                "tire_profile": DEFAULT_TIRE_PROFILE,
                "surface": "dry_asphalt",
                "fuel_frac": 0.5,
                "driver_kg": 75.0,
                "passenger_kg": 0.0,
                "cargo_kg": 0.0,
                "peak_lat_g": round(pk_lg, 3),
                "delta_roll_deg": round(pk_dr, 2),
            },
            "quality": {
                "status": "ok",
                "camera_calibrated": False,
                "excluded": False,
                "exclude_reason": None,
                "flags": ["un_dewarped_wide_lens"],
            },
            "notes": note,
        })
    return out


def build_seed_observations(sim_dir: Path) -> List[Dict[str, Any]]:
    """Build deterministic initial observation records from existing repo artifacts."""
    manifest = json.loads((sim_dir / "public" / "models" / "car_manifest.json").read_text(encoding="utf-8"))
    profile = json.loads((sim_dir / "public" / "data" / "bpy_calibrated_profile.json").read_text(encoding="utf-8"))
    obs: List[Dict[str, Any]] = []

    def mk_direct(
        oid: str,
        param: str,
        val: float,
        sig: float,
        unit: str,
        scope: str,
        source: str,
        notes: str,
        *,
        date: str = "2026-12-24",
        tire: Optional[str] = None,
        flags: Optional[List[str]] = None,
        excluded: bool = False,
        exclude_reason: Optional[str] = None,
    ) -> Dict[str, Any]:
        ctx: Dict[str, Any] = {"param": param}
        if tire:
            ctx["tire_profile"] = tire
        return {
            "id": oid,
            "kind": "direct_param",
            "value": round(float(val), 6),
            "sigma": round(float(sig), 6),
            "unit": unit,
            "scope": scope,
            "source": source,
            "observed_date": date,
            "context": ctx,
            "quality": {
                "status": "ok",
                "excluded": excluded,
                "exclude_reason": exclude_reason,
                "flags": flags or [],
            },
            "notes": notes,
        }

    # Geometry (OEM + GLI Model7.blend + VW Classix ET54)
    obs.append(mk_direct(
        "oem_a5_wheelbase", "wheelbaseM", 2.578, 0.002, "m", "geometry", "OEM_A5_1K",
        "Factory Mk5 Jetta GLI wheelbase locked during Blender export.", date="2007-01-01",
    ))
    obs.append(mk_direct(
        "blend_model7_front_track", "frontTrackM", float(manifest["dimensionsMeters"]["frontTrack"]),
        0.009, "m", "geometry", "GLI_Model7.blend",
        "Balanced wheel hub spacing with OEM VW Classix 17x7J ET54 rims.",
    ))
    obs.append(mk_direct(
        "blend_model7_rear_track", "rearTrackM", float(manifest["dimensionsMeters"]["rearTrack"]),
        0.009, "m", "geometry", "GLI_Model7.blend",
        "Balanced rear wheel hub spacing with OEM VW Classix 17x7J ET54 rims.",
    ))
    obs.append(mk_direct(
        "blend_model7_frontal_area", "frontalAreaM2", 2.22, 0.07, "m^2", "chassis", "GLI_Model7.blend",
        "Cross-checked against exported 2.006 m x 1.418 m bounding envelope.",
    ))

    # Tire geometry cross-check (GLI Model7 mesh radius carries slight unloaded/mesh offset sigma)
    mesh_r = float(manifest["dimensionsMeters"]["wheelRadius"])
    obs.append({
        "id": "blend_model7_mesh_wheel_radius",
        "kind": "wheel_radius_m",
        "value": round(mesh_r, 5),
        "sigma": 0.007,
        "unit": "m",
        "scope": "tire_profile",
        "source": "GLI_Model7.blend",
        "observed_date": "2026-12-24",
        "context": {"tire_profile": DEFAULT_TIRE_PROFILE, "surface": "dry_asphalt"},
        "quality": {"status": "ok", "excluded": False, "exclude_reason": None, "flags": ["mesh_geometry_check"]},
        "notes": f"3D mesh radius cross-check for {TIRE_SPEC} {TIRE_MODEL} on VW Classix 17x7J.",
    })

    # Per-gear VCDS 02Q kRpmPerMs observations (gears 1-6; gear 1 flagged as clutch-slip skewed)
    for idx, k_val in enumerate(profile["gearbox"]["kRpmPerMs"]):
        gear = idx + 1
        is_g1 = gear == 1
        obs.append({
            "id": f"vcds_02q_g{gear}_krpm_per_ms",
            "kind": "k_rpm_per_ms",
            "value": round(float(k_val), 3),
            "sigma": 22.0 if is_g1 else 5.0,
            "unit": "RPM/(m/s)",
            "scope": "tire_profile",
            "source": "VCDS_02Q_log",
            "observed_date": "2026-01-23",
            "context": {
                "tire_profile": DEFAULT_TIRE_PROFILE,
                "surface": "dry_asphalt",
                "gear": gear,
                "fuel_frac": 0.5,
                "driver_kg": 75.0,
            },
            "quality": {
                "status": "degraded" if is_g1 else "ok",
                "excluded": is_g1,
                "exclude_reason": "clutch_slip_launch_skew" if is_g1 else None,
                "flags": ["clutch_slip_possible"] if is_g1 else [],
            },
            "notes": f"Empirical RPM/(m/s) slope from combined.txt for VW 02Q gear {gear}.",
        })

    # Environment & Powertrain from VCDS combined.txt profile
    elev = float(profile["elevationM"])
    rho_est = 1.225 * math.exp(-elev / 8500.0)
    obs.append(mk_direct(
        "vcds_ambient_pressure", "ambientPressureMbar", float(profile["ambientPressureMbar"]),
        12.0, "mbar", "environment", "VCDS_910mbar_860m",
        "Logged ambient barometric reading at ~860 m elevation.", date="2026-01-23",
    ))
    obs.append(mk_direct(
        "vcds_air_density", "airDensity", rho_est, 0.026, "kg/m^3", "environment", "VCDS_910mbar_860m",
        "Estimated air density from ~860 m elevation & 910 mbar ambient pressure (temp-dependent).", date="2026-01-23",
    ))
    obs.append(mk_direct(
        "vcds_g31_peak_boost", "peakBoostPsi", float(profile["engine"]["peakBoostPsi"]),
        0.45, "PSI", "powertrain", "VCDS_G31_log",
        "Direct pre-throttle G31 MAP sensor peak (ambient 910 mbar subtracted).", date="2026-01-23",
    ))
    obs.append(mk_direct(
        "vcds_g70_peak_maf", "peakMafGs", float(profile["engine"]["peakMafGs"]),
        5.0, "g/s", "powertrain", "VCDS_G70_log",
        "Direct G70 mass airflow sensor peak (~2.5% sensor/temp drift tolerance).", date="2026-01-23",
    ))
    obs.append(mk_direct(
        "vcds_peak_torque_blend", "peakTorqueNm", float(profile["engine"]["estimatedPeakTorqueNm"]),
        27.0, "Nm", "powertrain", "VCDS_MAF+accel_blend",
        "Blended from logged acceleration + MAF anchor (grade/mass uncertainty ~24-27 Nm).", date="2026-01-23",
    ))
    obs.append(mk_direct(
        "vcds_02q_shift_duration", "shiftDurationS", float(profile["gearbox"]["estimatedShiftDurationS"]),
        0.085, "s", "powertrain", "VCDS_WOT_gaps",
        "Median manual shift gap measured from WOT upshift transitions in combined.txt.", date="2026-01-23",
    ))
    obs.append(mk_direct(
        "vcds_boost_spool_rate", "boostSpoolRate", float(profile["engine"]["boostSpoolRate"]),
        0.50, "1/s", "powertrain", "VCDS_G31_transients",
        "First-order boost rise rate from G31 step transients in combined.txt.", date="2026-01-23",
    ))
    obs.append(mk_direct(
        "vcds_boost_bleed_rate", "boostBleedRate", float(profile["engine"]["boostBleedRate"]),
        2.5, "1/s", "powertrain", "VCDS_lift_est",
        "Rough DV bleed estimate; refine with clean snap-lift transient.", date="2026-01-23",
    ))

    # Optional: seed dashcam turn roll observations if staged locally
    dashcam_dir = sim_dir / "tmp" / "dashcam" / "dashcam_session_a" / "processed"
    if (dashcam_dir / "telemetry_cv.csv").exists():
        obs.extend(extract_dashcam_observations(dashcam_dir))

    return obs


def format_diff(old_truth: Dict[str, Any], new_truth: Dict[str, Any]) -> str:
    def flatten(t: Dict[str, Any]) -> Dict[str, Tuple[float, float, str]]:
        out: Dict[str, Tuple[float, float, str]] = {}
        for scope_dict in (t.get("scopes") or {}).values():
            for k, v in scope_dict.items():
                out[k] = (float(v["value"]), float(v["sigma"]), str(v["tier"]))
        active_tp = t.get("active_tire_profile", DEFAULT_TIRE_PROFILE)
        tp = ((t.get("tire_profiles") or {}).get(active_tp) or {}).get("params") or {}
        for k, v in tp.items():
            out[f"{active_tp}.{k}"] = (float(v["value"]), float(v["sigma"]), str(v["tier"]))
        return out

    a, b = flatten(old_truth), flatten(new_truth)
    lines: List[str] = []
    for k in sorted(set(a) | set(b)):
        if k not in a:
            lines.append(f"  + {k}: {b[k][0]} ± {b[k][1]} [{b[k][2]}]")
        elif k not in b:
            lines.append(f"  - {k}: {a[k][0]} ± {a[k][1]} [{a[k][2]}]")
        else:
            dv = b[k][0] - a[k][0]
            ds = b[k][1] - a[k][1]
            if abs(dv) > 1e-9 or abs(ds) > 1e-9 or a[k][2] != b[k][2]:
                lines.append(
                    f"  ~ {k}: {a[k][0]}±{a[k][1]} [{a[k][2]}] -> {b[k][0]}±{b[k][1]} [{b[k][2]}] (Δval={dv:+.5g}, Δσ={ds:+.5g})"
                )
    return "\n".join(lines) if lines else "  (no parameter changes)"


def run_self_test() -> None:
    """Synthetic planted-truth recovery test validating math, invariance & outlier rejection."""
    rng = np.random.default_rng(12345)
    planted = {s.name: s.prior_mean for s in PARAM_SPECS}
    planted["massKg"] = 1495.0
    planted["frontWeightBias"] = 0.612
    planted["frontSpringRate"] = 41500.0
    planted["rearSpringRate"] = 33500.0
    planted["cgHeightM"] = 0.482
    planted["dragCoeff"] = 0.295
    planted["rollingResistanceCoeff"] = 0.0115
    planted["tireMuPeak"] = 1.24
    planted["wheelRadiusM"] = 0.3098

    ref = dict(DEFAULT_REFERENCE_STATE)

    def make_obs(oid: str, kind: str, sigma: float, ctx: Dict[str, Any], *, noise_val: Optional[float] = None, bias: float = 0.0) -> Dict[str, Any]:
        true_y = predict_observation(planted, {"id": oid, "kind": kind, "context": ctx}, ref)
        y = true_y + bias + (float(rng.normal(0.0, sigma)) if noise_val is None else noise_val)
        return {
            "id": oid,
            "kind": kind,
            "value": y,
            "sigma": sigma,
            "unit": "test",
            "scope": "chassis" if kind not in ("k_rpm_per_ms", "stop_60_to_0_m", "skidpad_lat_g") else "tire_profile",
            "source": "synthetic_test",
            "context": ctx,
            "quality": {"status": "ok", "excluded": False},
        }

    # Test 1: base dataset with passenger/fuel mass delta (verifies mass-delta invariance)
    obs_base = [
        make_obs("t_m_front", "axle_mass_kg", 4.0, {"axle": "front", "passenger_kg": 80.0, "fuel_frac": 1.0}, noise_val=0.0),
        make_obs("t_m_rear", "axle_mass_kg", 4.0, {"axle": "rear", "passenger_kg": 80.0, "fuel_frac": 1.0}, noise_val=0.0),
        make_obs("t_kf", "wheel_rate_n_per_m", 1200.0, {"axle": "front"}, noise_val=0.0),
        make_obs("t_kr", "wheel_rate_n_per_m", 1100.0, {"axle": "rear"}, noise_val=0.0),
        make_obs("t_roll", "roll_gradient_deg_per_g", 0.08, {"passenger_kg": 0.0, "fuel_frac": 0.5}, noise_val=0.0),
        make_obs("t_pitch", "pitch_gradient_deg_per_g", 0.06, {}, noise_val=0.0),
        make_obs("t_cd_hi", "coastdown_decel_ms2", 0.008, {"speed_ms": 31.0}, noise_val=0.0),
        make_obs("t_cd_lo", "coastdown_decel_ms2", 0.006, {"speed_ms": 10.0}, noise_val=0.0),
        make_obs("t_skid", "skidpad_lat_g", 0.03, {"surface": "dry_asphalt", "tire_profile": DEFAULT_TIRE_PROFILE}, noise_val=0.0),
        make_obs("t_k4", "k_rpm_per_ms", 0.6, {"gear": 4, "tire_profile": DEFAULT_TIRE_PROFILE}, noise_val=0.0),
    ]
    res_clean = fit_vehicle_truth(obs_base)

    # Check recovery within 1.5 sigma of planted truth
    checked = [
        ("chassis", "massKg"),
        ("chassis", "frontWeightBias"),
        ("chassis", "frontSpringRate"),
        ("chassis", "rearSpringRate"),
        ("chassis", "cgHeightM"),
        ("chassis", "dragCoeff"),
    ]
    for scope, key in checked:
        node = res_clean["scopes"][scope][key]
        z_err = abs(node["value"] - planted[key]) / max(node["sigma"], 1e-9)
        assert z_err <= 1.5, f"Recovery failed for {key}: est={node['value']}±{node['sigma']} vs true={planted[key]} (z={z_err:.2f})"

    # Check mass uncertainty shrunk dramatically vs 55 kg prior
    assert res_clean["scopes"]["chassis"]["massKg"]["sigma"] < 10.0, "Expected tight mass posterior"
    # Check dry skidpad wet clip isolation
    obs_wet = list(obs_base) + [
        {
            "id": "t_wet_skid",
            "kind": "skidpad_lat_g",
            "value": 0.52,
            "sigma": 0.03,
            "unit": "G",
            "scope": "tire_profile",
            "source": "wet_test",
            "context": {"surface": "wet_asphalt", "tire_profile": DEFAULT_TIRE_PROFILE},
            "quality": {"status": "ok", "excluded": False},
        }
    ]
    res_wet = fit_vehicle_truth(obs_wet)
    mu_clean = res_clean["tire_profiles"][DEFAULT_TIRE_PROFILE]["params"]["tireMuPeak"]["value"]
    mu_wet = res_wet["tire_profiles"][DEFAULT_TIRE_PROFILE]["params"]["tireMuPeak"]["value"]
    assert abs(mu_wet - mu_clean) < 1e-6, f"Wet surface leaked into dry tireMuPeak: {mu_clean} vs {mu_wet}"

    # Check 6-sigma outlier injection is detected and rejected by soft_l1
    obs_out = list(obs_base) + [
        make_obs("t_roll_outlier", "roll_gradient_deg_per_g", 0.35, {}, noise_val=2.5),
    ]
    res_out = fit_vehicle_truth(obs_out)
    out_ids = {o["id"] for o in res_out["diagnostics"]["outliers"]}
    assert "t_roll_outlier" in out_ids, "Expected injected outlier to be flagged"
    cg_clean = res_clean["scopes"]["chassis"]["cgHeightM"]["value"]
    cg_out = res_out["scopes"]["chassis"]["cgHeightM"]["value"]
    assert abs(cg_out - cg_clean) < 0.02, f"Outlier corrupted cgHeightM too much: {cg_clean} -> {cg_out}"

    # Check monotonic shrinkage when adding extra spring measurement
    res_more = fit_vehicle_truth(obs_base + [make_obs("t_kf2", "wheel_rate_n_per_m", 1000.0, {"axle": "front"}, noise_val=0.0)])
    assert res_more["scopes"]["chassis"]["frontSpringRate"]["sigma"] < res_clean["scopes"]["chassis"]["frontSpringRate"]["sigma"], \
        "Expected monotonic sigma shrinkage with extra observation"

    print(
        f"SELF-TEST PASSED: mass={res_clean['scopes']['chassis']['massKg']['value']:.1f}±{res_clean['scopes']['chassis']['massKg']['sigma']:.1f} kg (true 1495.0), "
        f"cg={cg_clean:.3f} m vs outlier={cg_out:.3f} m (true 0.482), "
        f"mu_dry={mu_clean:.3f} (wet isolated), outlier flagged={sorted(out_ids)}"
    )


def main() -> None:
    parser = argparse.ArgumentParser(description="Fit canonical vehicle_truth.json from observations.jsonl")
    sim_dir = Path(__file__).resolve().parent.parent
    parser.add_argument("--observations", type=Path, default=sim_dir / "data" / "observations.jsonl")
    parser.add_argument("--output", type=Path, default=sim_dir / "public" / "data" / "vehicle_truth.json")
    parser.add_argument("--seed-defaults", action="store_true", help="Idempotently seed default observations from repo artifacts")
    parser.add_argument("--ingest-dashcam", type=Path, help="Ingest turn roll observations from processed dashcam dir")
    parser.add_argument("--ingest-file", type=Path, help="Ingest JSON or JSONL measurement session file")
    parser.add_argument("--dry-run", action="store_true", help="Compute fit without writing vehicle_truth.json")
    parser.add_argument("--diff", action="store_true", help="Print parameter diff vs existing vehicle_truth.json")
    parser.add_argument("--self-test", action="store_true", help="Run synthetic planted-truth recovery test and exit")
    args = parser.parse_args()

    if args.self_test:
        run_self_test()
        return

    if args.seed_defaults:
        seeds = build_seed_observations(sim_dir)
        added = append_observations_dedup(args.observations, seeds)
        print(f"Seeded {added} new observation(s) into {args.observations} ({len(seeds)} candidates)")

    if args.ingest_dashcam:
        extracted = extract_dashcam_observations(args.ingest_dashcam)
        added = append_observations_dedup(args.observations, extracted)
        print(f"Ingested {added} new dashcam observation(s) from {args.ingest_dashcam} ({len(extracted)} extracted)")

    if args.ingest_file:
        txt = args.ingest_file.read_text(encoding="utf-8").strip()
        if args.ingest_file.suffix.lower() == ".jsonl":
            recs = [json.loads(line) for line in txt.splitlines() if line.strip() and not line.strip().startswith("#")]
        else:
            parsed = json.loads(txt)
            recs = parsed if isinstance(parsed, list) else parsed.get("observations", [parsed])
        added = append_observations_dedup(args.observations, recs)
        print(f"Ingested {added} new observation(s) from {args.ingest_file} ({len(recs)} total in file)")

    obs = load_observations(args.observations)
    truth = fit_vehicle_truth(obs)

    if args.diff and args.output.exists():
        old = json.loads(args.output.read_text(encoding="utf-8"))
        print("Diff vs existing vehicle_truth.json:")
        print(format_diff(old, truth))

    diag = truth["diagnostics"]
    print(
        f"Fit complete ({diag['solver_status']}): "
        f"{diag['observation_count_active']} active / {diag['observation_count_excluded']} skipped, "
        f"chi2_red={diag['chi2_reduced']:.3f}, outliers={len(diag['outliers'])}"
    )
    for o in diag["outliers"]:
        print(f"  OUTLIER [{o['id']}]: obs={o['observed']} vs pred={o['predicted']} (z={o['z']:+.2f}, w={o['robust_weight']:.2f})")

    if not args.dry_run:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(truth, indent=2) + "\n", encoding="utf-8")
        print(f"Wrote {args.output}")


if __name__ == "__main__":
    main()
