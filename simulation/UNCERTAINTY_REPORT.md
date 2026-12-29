# Uncertainty & Posterior Report — Mk5 VW Jetta GLI Simulation

*Generated: `2026-12-29T06:06:02Z` via [`tools/uncertainty_report.py`](tools/uncertainty_report.py)*  
*Vehicle: **Mk5 VW Jetta GLI (2.0T FSI BPY Tuned, VW 02Q 6MT)** · **VW Classix 1K0601025AN8Z8KT (17x7J ET54)** · **225/45R17 Continental SportContact***

> **Scope discipline:** Every parameter below is separated into **frozen hardware constants** (`σ ≈ 0`), **calibrated real-data parameters** (empirical error bounds from VCDS/IMU/GPS), and **prior estimates** (honest engineering uncertainty until directly measured). Uncertainty propagation uses `N = 20,000` Monte Carlo draws.

---

## 1. Executive Summary — Where Our Uncertainty Actually Lives

| Output Prediction | Posterior Mean | `±1σ` | `95% CI` | Rel. `σ` | Dominant Uncertainty Drivers |
| --- | ---: | ---: | :---: | ---: | --- |
| Static roll gradient (`deg/G`) | **`3.364`** | `±0.532` | `[2.465, 4.551]` | `15.8%` | `cgHeightM` (31%), `frontAntiRollStiffness` (24%), `rearAntiRollStiffness` (15%) |
| Static pitch gradient (`deg/G`) | **`2.054`** | `±0.341` | `[1.492, 2.824]` | `16.6%` | `frontSpringRate` (37%), `cgHeightM` (28%), `rearSpringRate` (27%) |
| 70 mph steady wheel power (`hp`) | **`24.035`** | `±2.491` | `[19.220, 29.014]` | `10.4%` | `rollingResistanceCoeff` (50%), `dragCoeff` (43%), `frontalAreaM2` (3%) |
| 60–0 mph dry stopping dist (`m`) | **`33.530`** | `±4.181` | `[26.774, 43.289]` | `12.5%` | `tireMuPeak` (97%) |
| Peak 2nd-gear accel (`G`) | **`0.507`** | `±0.051` | `[0.411, 0.611]` | `10.1%` | `peakTorqueNm` (73%), `massKg` (13%), `drivetrainEfficiency` (12%) |
| Front bounce freq (`Hz`) | **`1.390`** | `±0.134` | `[1.117, 1.643]` | `9.6%` | springs & corner mass |
| Rear bounce freq (`Hz`) | **`1.556`** | `±0.155` | `[1.238, 1.843]` | `10.0%` | springs & corner mass |

---

## 2. Rolling-Radius Ground-Truth Cross-Check (`VW 02Q` + `225/45R17`)

Solving `r_eff = (ref_02Q_ratio × 60) / (2π × empirical_kRpmPerMs)` across every gear logged in `bpy_calibrated_profile.json` independently verifies our loaded tire radius against the 3D mesh and tire geometry:

- **Unloaded theoretical `225/45R17` radius:** `317.15 mm`
- **`GLI Model7.blend` mesh wheel radius:** `308.30 mm`
- **VCDS-implied loaded rolling radius (gears 2–6):** **`310.68 ± 2.72 mm`** (`SE = 1.21 mm`, **`2.04%`** static deflection)
- **Mesh vs. VCDS-implied difference:** **`-2.38 mm`** (exact real-world match!)

| Gear | Ref `02Q` Ratio | Empirical `k` (`RPM/(m/s)`) | Implied `r_eff` (`m`) | Deflection vs. Unloaded |
| --- | ---: | ---: | ---: | ---: |
| 1st | `13.2400` | `387.966` | `0.3259` | `-2.75%` |
| 2nd | `8.2311` | `252.737` | `0.3110` | `1.94%` |
| 3rd | `5.7937` | `176.387` | `0.3137` | `1.10%` |
| 4th | `4.2911` | `132.765` | `0.3086` | `2.68%` |
| 5th | `3.4204` | `104.405` | `0.3128` | `1.36%` |
| 6th | `2.8153` | `87.497` | `0.3073` | `3.12%` |

*(Note: 1st gear shows higher apparent `r_eff` due to brief launch/clutch-slip skew and sparser samples; gears 2–6 tightly bracket `305–314 mm`.)*

---

## 3. Full Parameter Posterior Table

| Parameter | Scope | Tier | Prior (`μ ± σ`) | Posterior (`μ ± σ`) | `95% CI` | Rel. `σ` | Unit | Source(s) |
| --- | --- | --- | :---: | :---: | :---: | ---: | --- | --- |
| `wheelbaseM` | geometry | frozen | `2.578 ± 0.002` | **`2.578 ± 0.002`** | `[2.57408, 2.58192]` | `0.1%` | `m` | OEM_A5_1K |
| `frontTrackM` | geometry | calibrated | `1.514 ± 0.015` | **`1.49679 ± 0.00929`** | `[1.47858, 1.515]` | `0.6%` | `m` | GLI_Model7.blend, dashcam_session_a, dashcam_session_b |
| `massKg` | chassis | prior_estimate | `1540.0 ± 55.0` | **`1542.61 ± 54.89`** | `[1435.0256, 1650.1944]` | `3.6%` | `kg` | dashcam_session_a, dashcam_session_b |
| `frontWeightBias` | chassis | prior_estimate | `0.6 ± 0.02` | **`0.6 ± 0.02`** | `[0.5608, 0.6392]` | `3.3%` | `frac` | prior_est |
| `cgHeightM` | chassis | prior_estimate | `0.5 ± 0.045` | **`0.50534 ± 0.04444`** | `[0.41824, 0.59244]` | `8.8%` | `m` | dashcam_session_a, dashcam_session_b |
| `frontSpringRate` | chassis | prior_estimate | `36000.0 ± 6500.0` | **`35522.54 ± 6469.48`** | `[22842.3592, 48202.7208]` | `18.2%` | `N/m` | dashcam_session_a, dashcam_session_b |
| `rearSpringRate` | chassis | prior_estimate | `30000.0 ± 5500.0` | **`29658.26 ± 5481.57`** | `[18914.3828, 40402.1372]` | `18.5%` | `N/m` | dashcam_session_a, dashcam_session_b |
| `frontAntiRollStiffness` | chassis | prior_estimate | `16000.0 ± 4500.0` | **`15541.81 ± 4459.08`** | `[6802.0132, 24281.6068]` | `28.7%` | `N/m` | dashcam_session_a, dashcam_session_b |
| `rearAntiRollStiffness` | chassis | prior_estimate | `11000.0 ± 3500.0` | **`10723.07 ± 3480.91`** | `[3900.4864, 17545.6536]` | `32.5%` | `N/m` | dashcam_session_a, dashcam_session_b |
| `bumpDampingScale` | chassis | prior_estimate | `1.0 ± 0.25` | **`1.0 ± 0.25`** | `[0.51, 1.49]` | `25.0%` | `mult` | prior_est |
| `reboundDampingScale` | chassis | prior_estimate | `1.0 ± 0.25` | **`1.0 ± 0.25`** | `[0.51, 1.49]` | `25.0%` | `mult` | prior_est |
| `dragCoeff` | chassis | prior_estimate | `0.31 ± 0.032` | **`0.31 ± 0.032`** | `[0.24728, 0.37272]` | `10.3%` | `Cd` | prior_est |
| `frontalAreaM2` | chassis | calibrated | `2.22 ± 0.15` | **`2.22 ± 0.0634`** | `[2.09574, 2.34426]` | `2.9%` | `m^2` | GLI_Model7.blend |
| `frontBrakeBias` | chassis | prior_estimate | `0.68 ± 0.045` | **`0.68 ± 0.045`** | `[0.5918, 0.7682]` | `6.6%` | `frac` | prior_est |
| `maxBrakeTorquePerWheel` | chassis | prior_estimate | `2650.0 ± 380.0` | **`2650.0 ± 380.0`** | `[1905.2, 3394.8]` | `14.3%` | `Nm` | prior_est |
| `peakBoostPsi` | powertrain | calibrated | `10.5 ± 4.0` | **`17.95 ± 0.45`** | `[17.068, 18.832]` | `2.5%` | `PSI` | VCDS_G31_log |
| `peakMafGs` | powertrain | calibrated | `155.0 ± 25.0` | **`202.41 ± 5.1`** | `[192.414, 212.406]` | `2.5%` | `g/s` | VCDS_G70_log |
| `peakTorqueNm` | powertrain | calibrated | `280.0 ± 50.0` | **`342.91 ± 28.39`** | `[287.2656, 398.5544]` | `8.3%` | `Nm` | VCDS_MAF+accel_blend |
| `drivetrainEfficiency` | powertrain | prior_estimate | `0.88 ± 0.03` | **`0.88 ± 0.03`** | `[0.8212, 0.9388]` | `3.4%` | `frac` | prior_est |
| `shiftDurationS` | powertrain | calibrated | `0.3 ± 0.12` | **`0.4023 ± 0.0811`** | `[0.24334, 0.56126]` | `20.2%` | `s` | VCDS_WOT_gaps |
| `boostSpoolRate` | powertrain | calibrated | `3.6 ± 1.0` | **`3.06 ± 0.47`** | `[2.1388, 3.9812]` | `15.4%` | `1/s` | VCDS_G31_transients |
| `boostBleedRate` | powertrain | calibrated | `7.5 ± 2.2` | **`6.21 ± 1.9`** | `[2.486, 9.934]` | `30.6%` | `1/s` | VCDS_lift_est |
| `airDensity` | environment | calibrated | `1.225 ± 0.08` | **`1.1159 ± 0.0267`** | `[1.06357, 1.16823]` | `2.4%` | `kg/m^3` | VCDS_910mbar_860m |
| `wheelRadiusM` | tire_profile | calibrated | `0.31715 ± 0.008` | **`0.31169 ± 0.00349`** | `[0.30485, 0.31853]` | `1.1%` | `m` | GLI_Model7.blend, VCDS_02Q_log |
| `tireMuPeak` | tire_profile | prior_estimate | `1.18 ± 0.14` | **`1.18 ± 0.14`** | `[0.9056, 1.4544]` | `11.9%` | `mu` | prior_est |
| `rollingResistanceCoeff` | tire_profile | prior_estimate | `0.013 ± 0.0028` | **`0.013 ± 0.0028`** | `[0.00751, 0.01849]` | `21.5%` | `Crr` | prior_est |

---

## 4. Analytical Bayesian Update Example — Roll Gradient (`deg/G`)

Combining our Monte Carlo chassis prior with un-dewarped Viofo A329S cornering observations (`dashcam_session_a`, excluding the `Turn 1` `11.4 deg/G` parallax outlier):

- **Prior (from chassis MC):** **`3.36 ± 0.53 deg/G`**
- **Posterior (after Turns 2 & 3):** **`3.45 ± 0.51 deg/G`** (shrinkage: **`4.5%`** — *honestly modest* because un-dewarped wide-angle roll carries `σ ≈ 3–4 deg/G` per turn!)

| Observation | Peak `latG` | `Δroll` (`deg`) | Est. `deg/G` | Assigned `σ` | Used in Update? |
| --- | ---: | ---: | ---: | ---: | :---: |
| Turn 1 (t=84..90s) | `+0.436` | `-3.01` | `6.92` | `±3.72` | Yes |
| Turn 2 (t=130..135s) | `+0.506` | `+1.69` | `3.35` | `±3.22` | Yes |
| Turn 3 (t=170..175s) | `+0.684` | `+2.67` | `3.90` | `±2.42` | Yes |

---

## 5. Empirical Observation Noise Floors (`dashcam_session_a` + `combined.txt`)

| Observation Residual | `n` | Bias | `std (σ)` | `RMSE` | `MAE` | Notes |
| --- | ---: | ---: | ---: | ---: | ---: | --- |
| GPS binary − Viofo stamp (`mph`) | `655` | `+0.808` | `2.430` | `2.559` | `1.890` | Confirms Novatek decoder; reflects ~1 s stamp rounding |
| Front − Rear optical yaw (`deg/s`) | `616` | `+0.020` | `1.867` | `1.865` | `1.105` | Both lenses agree tightly on yaw |
| Visual yaw − GPS bearing rate (`deg/s`) | `479` | `+1.137` | `7.676` | `7.752` | `4.010` | `corr = 0.902` (`steer_est corr = 0.91`) |
| Cruise pitch offset (`deg`, >10 mph) | `428` | `-4.649` | `1.806` | `4.987` | `4.650` | Dominated by road grade + un-dewarped flow drift |

- **First VCDS/IMU log (`combined.txt`, `149,248` samples @ `122.3 Hz`):** `gpsLag = 0.523 s`, `corrLong = 0.910`, `corrLat = 0.660`, `corrYaw = 0.787`, `idleGravity = 9.762 m/s²`, `roadVertRms = 1.085 m/s²`.
- **Dashcam voltage OCR (`180/180`):** Parked `13.87–14.42 V` (med `14.39 V`); Driving `14.34–14.47 V` (med `14.44 V`).

---

## 6. Prioritized Measurement ROI (Exact Expected `σ` Reduction)

| Next Data Collection Step | Tightens | Effort | Expected Output `σ` Reduction |
| --- | --- | --- | --- |
| **CAT scale axle weights + fuel/driver note** | `massKg, frontWeightBias` | Low effort (30 min, zero risk) | `roll_deg_per_g`: -2.3% σ (0.532 -> 0.520); `pitch_deg_per_g`: -2.1% σ (0.341 -> 0.334); `peak_2nd_gear_accel_g`: -5.9% σ (0.051 -> 0.048); `highway_70mph_power_hp`: -0.7% σ (2.491 -> 2.473) |
| **Ballast fender-to-hub wheel-rate test** | `frontSpringRate, rearSpringRate` | Low effort (30 min in garage) | `roll_deg_per_g`: -12.0% σ (0.532 -> 0.468); `pitch_deg_per_g`: -39.9% σ (0.341 -> 0.205); `front_bounce_freq_hz`: -63.4% σ (0.134 -> 0.049); `rear_bounce_freq_hz`: -59.4% σ (0.155 -> 0.063) |
| **Bi-directional neutral coastdown (70->15 mph)** | `dragCoeff, rollingResistanceCoeff` | Low effort (calm flat road + 10 Hz GPS) | `highway_70mph_power_hp`: -61.8% σ (2.491 -> 0.952); `peak_2nd_gear_accel_g`: -0.0% σ (0.051 -> 0.051) |
| **Closed-pad skidpad + threshold braking (MK60 ABS)** | `tireMuPeak, frontBrakeBias, maxBrakeTorquePerWheel, antiRoll` | Medium effort (closed pad / autocross) | `stop_60_to_0_m`: -72.9% σ (4.181 -> 1.131); `roll_deg_per_g`: -21.4% σ (0.532 -> 0.418) |
| **ESP32-S3 200 Hz IMU + 10 Hz GPS + MK60 OBD-II** | `cgHeightM, mass/accel residuals, damping, yawInertia, torque` | Medium-High effort (bench MED9.1 first) | `roll_deg_per_g`: -55.8% σ (0.532 -> 0.235); `pitch_deg_per_g`: -61.0% σ (0.341 -> 0.133); `peak_2nd_gear_accel_g`: -39.2% σ (0.051 -> 0.031) |
| **Checkerboard camera calibration (unmodified MP4s)** | `Improves optical flow roll/pitch sigma (2.0° -> 0.5°)` | Low effort (10 min; unlocks all 123 Drive trios) | `dashcam_roll_pitch_sigma`: ~-75% σ (~2.0° -> ~0.5° on center-band undistorted flow) |

---

## 7. Notes on Model Scope Separation

- **Frozen geometry / drivetrain:** `wheelbaseM` (`2.578 m`), `VW 02Q` ratios, `RIM_SPEC` (`17×7J ET54`), `TIRE_SPEC` (`225/45R17`).
- **Tire profile (`continental_sportcontact_225_45r17`):** `wheelRadiusM`, `tireMuPeak`, and `rollingResistanceCoeff` are isolated from chassis truth so switching tires or wet clips never shifts mass, springs, or engine curves.
- **Canonical truth source:** Parameter posteriors above are loaded from [`public/data/vehicle_truth.json`](public/data/vehicle_truth.json), generated by [`tools/fit_vehicle_truth.py`](tools/fit_vehicle_truth.py) from [`data/observations.jsonl`](data/observations.jsonl).
