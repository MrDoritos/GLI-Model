# Ground-Truth Calibration Pipeline Design (`TRUTH_PIPELINE.md`)

> Status: **Draft for review** (no pipeline code modified yet).  
> Scope: Mk5 VW Jetta GLI (`2006–2008`, 2.0T FSI BPY Tuned, VW 02Q 6MT / optional DQ250 DSG) under `simulation/`.

This document specifies the **3-layer ground-truth calibration architecture** that replaces ad-hoc manual parameter tweaks with a single, reproducible, uncertainty-aware pipeline feeding both the browser simulation and [`UNCERTAINTY_REPORT.md`](UNCERTAINTY_REPORT.md).

---

## 1. Architecture Overview

```mermaid
flowchart LR
    subgraph L1["Layer 1: Immutable Observation Store"]
        O["simulation/data/observations.jsonl<br/>(append-only, git-tracked)"]
        S1["VCDS / bpy_calibrated_profile.json"]
        S2["GLI Model7.blend geometry & specs"]
        S3["Viofo A329S dashcam reports"]
        S4["Future: CAT scale, ballast,<br/>coastdown, skidpad, ESP32-S3"]
        S1 --> O
        S2 --> O
        S3 --> O
        S4 --> O
    end

    subgraph L2["Layer 2: Bounded Robust MAP Estimator"]
        F["simulation/tools/fit_vehicle_truth.py<br/>scipy least_squares (soft_l1, f_scale=1.5)<br/>+ Jacobian posterior covariance"]
        O --> F
        P["Structured Priors<br/>(frozen / calibrated / prior_estimate)"] --> F
    end

    subgraph L3["Layer 3: Canonical Truth & Consumers"]
        T["simulation/public/data/vehicle_truth.json<br/>(chassis, geometry, powertrain, env,<br/>keyed tire_profiles, diagnostics)"]
        U["tools/uncertainty_report.py<br/>-> uncertainty_posterior.json<br/>-> UNCERTAINTY_REPORT.md"]
        Sim["Browser Sim (VehicleConfig.ts)<br/>Fallback -> Truth -> localStorage"]
        F --> T
        T --> U
        T --> Sim
    end
```

### Design Principles Agreed
1. **Single source of truth**: One estimator (`fit_vehicle_truth.py`) writes `public/data/vehicle_truth.json`; `uncertainty_report.py` reads its posterior for Monte Carlo propagation & ROI ranking; the browser sim loads `vehicle_truth.json` as baseline defaults.
2. **Append-only provenance**: Raw/summarized observations live in one git-tracked JSONL file (`simulation/data/observations.jsonl`). Corrections append a new record or mark `excluded: true` with a reason—historical evidence is never silently overwritten.
3. **Scope isolation**: Permanent chassis/geometry truth is separated from replaceable `tire_profiles` (`continental_sportcontact_225_45r17` default), ambient environment (`airDensity`, `ambientPressureMbar`), and test-day load states (`driverMassKg`, `passengerMassKg`, `fuelFrac`, `surface`).
4. **Honest uncertainty**: Every parameter carries `tier` (`frozen` | `calibrated` | `prior_estimate`), `post_mean`, `post_sigma`, `95% CI`, `shrinkage_pct`, and supporting observation IDs.
5. **Non-destructive user tuning**: In the browser sim, `vehicle_truth.json` provides the baseline; `localStorage` (`gli_sim_config_v1`) layers user overrides on top. **Reset to Truth** clears user overrides back to the calibrated baseline.

---

## 2. Layer 1 — Observation Store (`simulation/data/observations.jsonl`)

One JSON object per line, UTF-8, human-readable, git-diff friendly. No large binary blobs or raw MP4 files belong here.

### Schema (per line)
```json
{
  "id": "dashcam_20261127_turn2_roll",
  "kind": "roll_gradient_deg_per_g",
  "value": 2.68,
  "sigma": 2.15,
  "unit": "deg/G",
  "scope": "chassis",
  "source": "viofo_a329s_2026_1127_113506",
  "observed_date": "2026-11-27",
  "context": {
    "tire_profile": "continental_sportcontact_225_45r17",
    "surface": "dry_asphalt",
    "fuel_frac": 0.5,
    "driver_kg": 75.0,
    "passenger_kg": 0.0,
    "cargo_kg": 0.0,
    "gear": null,
    "speed_ms": null,
    "extra_ballast_kg": null,
    "axle": null,
    "ambient_temp_c": null,
    "pressure_mbar": null
  },
  "quality": {
    "status": "ok",
    "camera_calibrated": false,
    "excluded": false,
    "exclude_reason": null,
    "flags": ["un_dewarped_wide_lens"]
  },
  "notes": "Local delta roll vs t=125s baseline on left turn (t=130..135s)."
}
```

### Key Rules
- **Immutability**: To supersede a bad entry, add a new line and/or set `quality.excluded: true` with `exclude_reason`.
- **Context deltas**: Test-day mass deviations (`fuel_frac`, `driver_kg`, `passenger_kg`, `cargo_kg`, `extra_ballast_kg`) are evaluated against the canonical `reference_state` inside the forward model so a full-tank passenger test day does not bias `massKg` or `frontWeightBias`.
- **Tire keying**: Observations that depend on tire compound/wear (`loaded_wheel_radius_m`, `k_rpm_per_ms`, `peak_decel_g`, `stop_60_to_0_m`, `coastdown_decel_ms2`, `skidpad_lat_g`) carry `context.tire_profile` and update only that profile's tire parameters (plus shared chassis parameters via the physics equations).
- **Surface gating**: Wet/icy/snow observations (`surface != "dry_asphalt"`) are kept in the store for validation but skipped when fitting dry `tireMuPeak` unless explicitly modeled.
- **Seeded initial observations (v1)**:
  - `OEM_A5_1K` wheelbase (`2.578 m`, `frozen`)
  - `GLI_Model7.blend` + VW Classix ET54 track (`1.4916 m`) and mesh wheel radius (`0.3089 m` — cross-check / weak prior alongside loaded deflection)
  - `225/45R17` theoretical unloaded radius (`0.31715 m`) with realistic loaded deflection note (`~2.0%`)
  - `bpy_calibrated_profile.json` per-gear `kRpmPerMs` (gears 1–6; gear 1 flagged `clutch_slip_possible` and widened `sigma` or excluded)
  - `bpy_calibrated_profile.json` ambient pressure (`910 mbar`), elevation (`860 m`), `peakBoostPsi`, `peakMafGs`, `peakTorqueNm`, `shiftDurationS`, `boostSpoolRate`, `roadVertRmsMs2`
  - `2026_1127_113506` dashcam turn roll gradients (Turns 1, 2, 3 — Turn 1 left active or soft-flagged to demonstrate automatic `soft_l1` outlier detection & `|z| > 2.5` reporting)

---

## 3. Layer 2 — Forward Physics Model Registry & Robust MAP Solver

### 3.1 Analytical Forward Models (`OBSERVATION_MODELS`)
A clean dictionary mapping `obs.kind` → `predict(theta, obs) -> float`, matching the physics equations in [`VehicleDynamics.ts`](src/vehicle/VehicleDynamics.ts) and [`uncertainty_report.py`](tools/uncertainty_report.py):

| `obs.kind` | Forward Equation $f(\theta, \text{obs})$ | Parameters Updated |
| --- | --- | --- |
| `direct_param` | $\theta_k$ (exact identity for frozen/direct measurements like CAT total mass, wheelbase, track, direct boost/MAF) | Any named param |
| `front_weight_bias` | `front_axle_kg / total_kg` (adjusted for known ballast location if provided) | `frontWeightBias` |
| `axle_mass_kg` | $m_{\text{eff}} \cdot \text{bias}$ (front) or $m_{\text{eff}} \cdot (1 - \text{bias})$ (rear) | `massKg`, `frontWeightBias` |
| `k_rpm_per_ms` | $\frac{60 \cdot R_{\text{02Q},g}}{2\pi \cdot r_{w,\text{tire}}}$ | `wheelRadiusM` (per `tire_profile`) |
| `wheel_radius_m` | $r_{w,\text{tire}}$ | `wheelRadiusM` (per `tire_profile`) |
| `wheel_rate_n_per_m` | $k_f$ or $k_r$ (ballast force / fender-to-hub displacement) | `frontSpringRate`, `rearSpringRate` |
| `bounce_freq_hz` | $\frac{1}{2\pi}\sqrt{k / m_{\text{corner,eff}}}$ | `frontSpringRate`, `rearSpringRate`, `massKg`, `frontWeightBias` |
| `roll_gradient_deg_per_g` | $\deg\!\left(\frac{m_{\text{eff}} g h_{\text{eff}}}{0.5 t_w^2 (k_f + k_r + 2(a_f + a_r))}\right)$ | `massKg`, `cgHeightM`, `frontTrackM`, `frontSpringRate`, `rearSpringRate`, `frontAntiRollStiffness`, `rearAntiRollStiffness` |
| `pitch_gradient_deg_per_g` | $\deg\!\left(\frac{m_{\text{eff}} g h_{\text{eff}}}{0.5 L^2 (k_f + k_r)}\right)$ | `massKg`, `cgHeightM`, `wheelbaseM`, `frontSpringRate`, `rearSpringRate` |
| `coastdown_decel_ms2` | $\frac{0.5 \rho C_d A v^2 + C_{rr} m_{\text{eff}} g}{m_{\text{eff}}}$ (at `context.speed_ms`) | `dragCoeff`, `frontalAreaM2`, `rollingResistanceCoeff`, `airDensity`, `massKg` |
| `stop_60_to_0_m` | $\frac{v_{60}^2}{2 a_{\text{stop}}}$, where $a_{\text{stop}} = \min\!\left(0.95\mu g, \frac{4 T_{bk}}{m_{\text{eff}} r_w}\right)\cdot(1 - 0.18|b_f - 0.72|)$ | `tireMuPeak`, `maxBrakeTorquePerWheel`, `frontBrakeBias`, `massKg`, `wheelRadiusM` |
| `peak_accel_g` | $\frac{\frac{T_{\text{pk}} R_{\text{02Q},g} \eta}{r_w} - (0.5\rho C_d A v^2 + C_{rr} m_{\text{eff}} g)}{m_{\text{eff}} g}$ | `peakTorqueNm`, `drivetrainEfficiency`, `massKg`, `wheelRadiusM`, `dragCoeff`, `rollingResistanceCoeff` |
| `skidpad_lat_g` | $\mu_{\text{eff}}$ (dry steady-state lateral limit for active `tire_profile`) | `tireMuPeak` |

*Note*: The registry is intentionally structured so transient ODE residual models (e.g., speed-bump damper ring-down fitting `bumpDampingScale` / `reboundDampingScale` from 200 Hz ESP32-S3 IMU logs) can register later without altering the solver or JSON schema.

### 3.2 Effective Test Mass Adjustment
For mass-dependent equations, `m_eff` adjusts canonical `massKg` to the observation's recorded load state:
```text
ref_fuel_kg = ref_fuel_frac * 55.0 * 0.745   # VW Mk5 55 L tank * ~0.745 kg/L gasoline
obs_mass_delta = (driver - ref_driver) + (passenger - ref_passenger)
               + (cargo - ref_cargo) + extra_ballast
               + (fuel_frac - ref_fuel_frac) * 55.0 * 0.745
m_eff = massKg + obs_mass_delta
```

### 3.3 Solver & Posterior Uncertainty
- **Decision vector**: Normalized parameter offsets $u_i = (\theta_i - \mu_{\text{prior},i}) / \sigma_{\text{prior},i}$ so every parameter has unit scale for well-conditioned Jacobians.
- **Residuals**:
  - Prior residuals: $r_{\text{prior},i} = u_i$ (frozen params keep `prior_sigma` tiny / fixed bounds so they stay locked).
  - Observation residuals: $r_{\text{obs},j} = \frac{f_j(\theta, \text{obs}_j) - y_j}{\sigma_j}$ (skipped if `quality.excluded` or incompatible `surface`/`tire_profile`).
- **Optimizer**: `scipy.optimize.least_squares(residuals, u0, bounds=(u_lo, u_hi), loss='soft_l1', f_scale=1.5)`.
- **Posterior covariance**: Compute Jacobian $J$ at optimum via `res.jac` (scaled back from normalized space):
  - $\Sigma_{\text{post}} = (J^T J + \epsilon I)^{-1}$ (robust diagonal/SVD guard for ill-conditioned blocks, using Gauss-Newton approximation on prior + active observation weights).
  - Report `post_sigma` = $\sqrt{\text{diag}(\Sigma_{\text{post}})}$, `ci95`, `shrinkage_pct`, and top pairwise correlations $|r_{ij}| > 0.35$ (e.g., `cgHeightM` vs `antiRoll` or `dragCoeff` vs `rollingResistanceCoeff`).
- **Outlier diagnostics**: Flag any non-excluded observation with standardized residual $|z_j| > 2.5$ in `diagnostics.outliers` (and print it clearly in CLI output). Also print `chi2_red` and effective active observation count.

---

## 4. Layer 3 — Canonical Output (`simulation/public/data/vehicle_truth.json`)

```json
{
  "schema_version": "1.0",
  "generated_utc": "2026-12-27T00:00:00Z",
  "generator": "simulation/tools/fit_vehicle_truth.py",
  "vehicle": "Mk5 VW Jetta GLI 2.0T FSI (BPY Tuned)",
  "active_tire_profile": "continental_sportcontact_225_45r17",
  "reference_state": {
    "description": "Curb + driver + half tank on dry asphalt",
    "driver_kg": 75.0,
    "passenger_kg": 0.0,
    "cargo_kg": 0.0,
    "fuel_frac": 0.5,
    "surface": "dry_asphalt",
    "rim_spec": "VW Classix 1K0601025AN8Z8KT (17x7J ET54)"
  },
  "scopes": {
    "geometry": { "wheelbaseM": {}, "frontTrackM": {}, "rearTrackM": {} },
    "chassis": {
      "massKg": {}, "frontWeightBias": {}, "cgHeightM": {},
      "frontSpringRate": {}, "rearSpringRate": {},
      "frontAntiRollStiffness": {}, "rearAntiRollStiffness": {},
      "bumpDampingScale": {}, "reboundDampingScale": {},
      "dragCoeff": {}, "frontalAreaM2": {},
      "frontBrakeBias": {}, "maxBrakeTorquePerWheel": {}
    },
    "powertrain": {
      "peakBoostPsi": {}, "peakMafGs": {}, "peakTorqueNm": {},
      "drivetrainEfficiency": {}, "shiftDurationS": {},
      "boostSpoolRate": {}, "boostBleedRate": {}
    },
    "environment": { "airDensity": {}, "ambientPressureMbar": {} }
  },
  "tire_profiles": {
    "continental_sportcontact_225_45r17": {
      "label": "Continental SportContact 225/45R17",
      "tire_spec": "225/45R17",
      "tire_model": "Continental SportContact",
      "unloaded_radius_m": 0.31715,
      "mesh_radius_m": 0.3089,
      "params": {
        "wheelRadiusM": {},
        "tireMuPeak": {},
        "rollingResistanceCoeff": {}
      }
    }
  },
  "diagnostics": {
    "observation_count_total": 0,
    "observation_count_active": 0,
    "observation_count_excluded": 0,
    "chi2": 0.0,
    "dof": 0,
    "chi2_reduced": 0.0,
    "outliers": [],
    "top_correlations": [],
    "solver_status": "converged"
  }
}
```

Each parameter entry inside `scopes.*` and `tire_profiles.*.params` shares a uniform object:
```json
{
  "value": 0.31068,
  "sigma": 0.0027,
  "unit": "m",
  "scope": "tire_profile",
  "tier": "calibrated",
  "prior_mean": 0.31715,
  "prior_sigma": 0.008,
  "ci95": [0.30539, 0.31597],
  "shrinkage_pct": 66.2,
  "sources": ["225/45R17_spec", "VCDS_02Q_log"]
}
```

---

## 5. CLI & Ingestion Workflow (`simulation/tools/fit_vehicle_truth.py`)

```bash
cd simulation

# 1. Fit from observations.jsonl and write public/data/vehicle_truth.json
python3 tools/fit_vehicle_truth.py

# 2. Preview diff against existing vehicle_truth.json without overwriting
python3 tools/fit_vehicle_truth.py --dry-run --diff

# 3. Bootstrap / re-seed initial observations from repo artifacts (idempotent by id)
python3 tools/fit_vehicle_truth.py --seed-defaults

# 4. Ingest a processed Viofo A329S dashcam directory (turns / residual stats)
python3 tools/fit_vehicle_truth.py --ingest-dashcam tmp/dashcam/2026_1127_113506/processed

# 5. Ingest a future measurement JSON or CSV session file (CAT scale, ballast, coastdown, skidpad)
python3 tools/fit_vehicle_truth.py --ingest-file data/sessions/cat_scale_2027_01.json

# 6. Run synthetic ground-truth recovery test (planted truth + noise + injected outlier)
python3 tools/fit_vehicle_truth.py --self-test
```

- All `--ingest-*` commands append deduplicated (by `id`) validated records to `simulation/data/observations.jsonl` before optionally running a fit.
- `--self-test` verifies mathematically that the solver recovers known planted chassis/tire parameters within `±1.5σ`, shrinks uncertainty monotonically when observations are added, and rejects an injected `6σ` outlier cleanly via `soft_l1` without corrupting the fit.

---

## 6. Integration With `uncertainty_report.py`

- `tools/uncertainty_report.py` checks for `public/data/vehicle_truth.json` first and initializes its `ParamEntry` priors/posteriors and active `tire_profile` directly from it (falling back gracefully if absent).
- Removes duplicated manual Bayesian turn math from `uncertainty_report.py` — `uncertainty_report.py` focuses on:
  - `N = 20,000` Monte Carlo output propagation & variance shares
  - Measurement ROI ranking
  - Dashcam empirical residual summary & `225/45R17` per-gear rolling-radius table
  - Emitting `uncertainty_posterior.json` & `UNCERTAINTY_REPORT.md`

---

## 7. Browser Simulation Integration

### Layering Order (in `main.ts` / `VehicleConfig.ts`)
1. `DEFAULT_VEHICLE_CONFIG` (compile-time fallback, guarantees headless Node tests work offline)
2. `applyVehicleTruth(cfg, truth)` from `public/data/vehicle_truth.json`:
   - Applies `chassis`, `powertrain` (for `shiftDurationS`, `boostSpoolRate`, `boostBleedRate`, `drivetrainEfficiency`), `environment`, and active `tire_profile` (`tireMuPeak`, `rollingResistanceCoeff`, and physics rolling radius `wheels[id].radius` while keeping visual `CarManifest` hub positions untouched so the 3D mesh never floats or clips).
3. `applyManifestToConfig` (visual hub positions/anchors from `car_manifest.json`) — **note**: preserves truth physics `wheelRadiusM` instead of overwriting it with mesh radius `0.3089 m` if truth is loaded.
4. `applyCalibratedProfile` (loads RPM-indexed curves, gear ratios, bookmarks from `bpy_calibrated_profile.json` without clobbering truth-calibrated scalar fields).
5. `applySavedParams` from `localStorage` (`gli_sim_config_v1`) so user tuning overrides persist on top of updated truth baselines.

### UI & UX Updates (Minimal, Focused)
- **Reset button**: Restores the loaded `vehicle_truth.json` baseline (and clears saved overrides).
- **Advanced header**: Compact status line showing active truth timestamp/status & active tire profile (e.g., `Truth: continental_sportcontact_225_45r17 · 10 calibrated / 16 prior`).
- **Parameter Help modal (`ParameterHelp.ts`)**: For each mapped parameter, display:
  - Tier badge (`frozen` / `calibrated` / `prior_estimate`)
  - Posterior `value ± 1σ` and `95% CI`
  - Supporting `sources` list (e.g., `225/45R17_spec`, `VCDS_02Q_log`)
- No clutter on the individual sliders inside the tuning panel.

---

## 8. Planned File Changes & Verification Criteria

### New Files
- `simulation/data/observations.jsonl` — seeded immutable observation store
- `simulation/tools/fit_vehicle_truth.py` — forward models, robust MAP solver, CLI ingestors, `--dry-run`/`--diff`, `--self-test`
- `simulation/public/data/vehicle_truth.json` — generated canonical truth artifact

### Modified Files
- `simulation/tools/uncertainty_report.py` — read posteriors from `public/data/vehicle_truth.json`
- `simulation/src/vehicle/VehicleConfig.ts` — `VehicleTruth` types, `loadVehicleTruth()`, `applyVehicleTruth()`, physics-radius preservation
- `simulation/src/main.ts` — load `vehicle_truth.json` before `localStorage` overrides; pass truth to HUD / Help modal
- `simulation/src/ui/Hud.ts` — Reset to Truth + compact Advanced header status line
- `simulation/src/ui/ParameterHelp.ts` — render tier badge, `±σ`, `95% CI`, and `sources`
- `simulation/src/vehicle/__verify_sim.ts` — add assertions verifying `vehicle_truth.json` loading, fallback, physics-radius separation, and `localStorage` override precedence
- `simulation/DESIGN.md` — link `TRUTH_PIPELINE.md`

### Verification Checklist
- [ ] `python3 tools/fit_vehicle_truth.py --self-test` passes (planted-truth recovery + `soft_l1` outlier rejection)
- [ ] `python3 tools/fit_vehicle_truth.py` runs deterministically and produces valid `vehicle_truth.json` with Turn 1 flagged as an outlier
- [ ] `python3 tools/fit_vehicle_truth.py --dry-run --diff` reports zero diff on immediate re-run
- [ ] `python3 tools/uncertainty_report.py` consumes `vehicle_truth.json` cleanly and updates `uncertainty_posterior.json` & `UNCERTAINTY_REPORT.md`
- [ ] `npm run build` (`0` errors) and `npm run test:sim` (all existing + new truth assertions pass)
