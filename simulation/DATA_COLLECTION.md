# Real-World Data Collection Guide — Mk5 VW Jetta GLI Simulation

A field-ready protocol for collecting high-quality vehicle, powertrain, suspension, tire, and audio data from your **Mk5 Volkswagen Jetta GLI (2006–2008, 2.0T FSI BPY Tuned, VW 02Q 6MT, MED9.1 ECU, MK60 ABS)** to replace the remaining estimated defaults in [`VehicleConfig.ts`](src/vehicle/VehicleConfig.ts), [`bpy_calibrated_profile.json`](public/data/bpy_calibrated_profile.json), and [`SoundEngine.ts`](src/audio/SoundEngine.ts).

---

## 1. Safety & Legal Ground Rules

- **Closed course only** (private pad, autocross lot, or track day) for threshold/ABS braking, skidpad limit testing, slalom/step-steer maneuvers, and full-lock stability runs.
- **Public roads strictly within posted limits** for steady cruising, coastdowns, and static/warm-up logs. Never look at a laptop or phone screen while driving—have a passenger monitor VCDS/recording or start logging before moving.
- **Rigidly secure all gear**: loose phones, laptops, cables, and external microphones corrupt IMU readings and become projectiles under braking.
- **Warm-up & safety check before runs**: verify tire pressures, wheel lug torque, oil/coolant temps, and clear sightlines/runoff before any dynamic test.

---

## 2. Current Baseline vs. Remaining Gaps

What is already calibrated from a local VCDS + IMU + GPS drive log, `GLI Model7.blend`, and local exhaust recordings, versus what is still estimated or defaulted:

| Parameter Group | Key Parameters | Status | Current Value / Source | Best Data to Refine It |
| --- | --- | --- | --- | --- |
| **Geometry & Wheels** | `wheelbaseM`, `frontTrackM`, `rearTrackM`, `wheels.*.radius` | Calibrated | `2.578 m`, `1.4916 m`, `0.3089 m` (`GLI Model7.blend`), VCDS-implied `0.3107 m` | **Locked:** VW Classix `1K0601025AN8Z8KT` (`17×7J ET54`) + `225/45R17` Continental SportContact (record PSI/wear) |
| **Powertrain Ratios** | `totalGearRatios` (1–6), `reverseTotalRatio`, `shiftDurationS` | Calibrated | `[12.53, 8.16, 5.70, 4.29, 3.37, 2.83]`, `0.45 s` | 2nd/3rd/4th pulls confirm clutch slip vs. gear ratio |
| **Boost & Airflow** | `wotBoostCurvePsi`, `wotMafCurveGs`, `ambientPressureMbar`, `boostSpoolRate` | Calibrated | `+18.01 PSI` peak, `203.6 g/s`, `910 mbar`, `2.93` | Bi-directional WOT pulls + step-throttle transient |
| **Mass & CG** | `massKg`, `frontWeightBias`, `cgHeightM`, `pitch/roll/yawInertia` | **Estimated** | `1540 kg`, `60/40`, `0.50 m`, `2320/720/2520 kg·m²` | Corner/axle scales + fuel/driver notes |
| **Aero & Rolling Drag** | `dragCoeff`, `frontalAreaM2`, `rollingResistanceCoeff` | **Estimated** | `0.31`, `2.22 m²`, `0.013` | Bi-directional neutral coastdown (70 → 15 mph) |
| **Engine Braking & Bleed** | `engineBrakeCoeff`, `boostBleedRate` | **Estimated** | `0.018`, `4.50` (`profile`) / `7.50` (`default`) | In-gear decel coast + sharp boost-to-lift transient |
| **Suspension Rates** | `frontSpringRate`, `rearSpringRate`, `maxSuspensionTravelM` | **Estimated** | `36 / 30 kN/m`, `±0.12 m` | Ballast fender-to-hub wheel rate + jacked droop |
| **Dampers & Sway Bars** | `front/rear Bump & Rebound Damping`, `front/rear AntiRollStiffness` | **Estimated** | `3.8/4.8`, `3.1/4.1 kN·s/m`; `16/11 kN/m` | Speed-bump impulse ringdown + skidpad body roll |
| **Steering** | `maxSteerDegLowSpeed`, `maxSteerDegHighSpeed`, `steerAckermann` | **Estimated** | `34° → 3.2°`, `0.65` | Lock-to-lock turns + turning circle + `G85` logs |
| **Tires & Balance** | `tireMuPeak`, `tireCorneringStiffnessFront/Rear`, `tireLoadSensitivity` | **Estimated** | `1.18`, `14.0 / 17.5`, `1.6e-5 / N` | Constant-radius skidpad (`G85`, `G200`, `G202`) |
| **Brakes** | `maxBrakeTorquePerWheel`, `frontBrakeBias`, `handbrakeRearTorque` | **Estimated** | `2650 N·m`, `68% front`, `3200 N·m rear` | Closed-pad braking with `G201` + 4 wheel speeds |
| **Audio** | `startup.wav`, `idle_loop.wav`, `mid_loop.wav`, `high_loop.wav` | Partial | 4 clips (`cold start.flac`, `Voice 006.m4a`) | Manual-gain steady RPM holds, decel, & DV whoosh |

---

## 3. Logging Setup & Lessons Learned from the First Log

The first log (`149,248` samples, `122.3 Hz`) already delivered strong correlation (`corrLong = 0.910`), but showed three clear bottlenecks you can eliminate cheaply:

### 3.1 Rigid IMU Mounting & Level Calibration
- In the first log, the phone/IMU had a tilted mount and handling noise in the first and last 30 seconds (`roadVertRms = 1.085 m/s²`).
- Mount the phone/IMU **rigidly and flat** on the center console / transmission tunnel near the CG (heavy-duty suction/bolt mount or clamped bracket—not a flexible vent clip or seat pocket).
- Record a **10–15 second stationary window on flat, level pavement** at the **start and end** of every logging file so gravity (`uUp`), sensor bias, and gyro drift can be removed cleanly.

### 3.2 GPS Quality & Time Sync
- Standard 1 Hz phone GPS introduced **`0.523 s` of lag** relative to IMU/VCDS data.
- Prefer a **10 Hz+ external Bluetooth/USB GPS** (e.g., RaceBox Mini, Dual XGPS160, Garmin GLO 2) mounted with a clear sky view on the dash or roof.
- Perform a **crisp sync marker** at the start of each run: while rolling straight at ~20 mph (or right before starting a pull), do **1 sharp brake tap** or **1 brief throttle blip**. This creates a single sharp spike in IMU accel, OBD throttle/brake pressure, wheel speeds, GPS speed, and audio so every stream aligns to the millisecond.

### 3.3 Mk5 VW VCDS / CAN-Bus Logging
On the Mk5 GLI, querying too many measuring blocks drops sample rate down to ~2–4 Hz. Keep each run focused on **4–6 channels max** and enable **VCDS Turbo Mode** (or use PolarFIS / OBDLink MX+ / a dedicated CAN-bus logger at 20–50 Hz).

**`01-Engine` (MED9.1 — 2.0T FSI BPY):**
- **Group `002`**: Engine Speed (`G28`), Engine Load, Injection Timing, Mass Air Flow (`G70`, g/s)
- **Group `003`**: Engine Speed, MAF, Throttle Valve Angle (`G187`), Ignition Timing Angle
- **Group `054`**: Engine Speed, Load, Accel. Pedal Pos. (`G79`), Throttle Valve Angle
- **Group `115`**: Engine Speed, Load, **Specified Boost**, **Actual Boost (`G31`, mbar abs)**
- **Group `118`**: Engine Speed, Intake Air Temp (`G42`, °C), N75 Wastegate Duty (%), Actual Boost

**`03-ABS Brakes` (MK60):**
- **Group `001`**: **4 individual wheel speeds (`FL`, `FR`, `RL`, `RR`)** — essential for exact slip ratio, wheelspin, and ABS threshold detection
- **Group `004`**: **Steering Angle (`G85`, deg)**, **Lateral Accel (`G200`)**, **Yaw Rate (`G202`)**, Longitudinal Accel (`G251` if equipped)
- **Group `005`**: **Brake Pressure (`G201`, bar)** — directly separates brake torque/bias from tire friction

> **Tip:** Split logging into separate short passes—one engine pass (`01-Engine`: `002` + `115` + `054` or `118`) and one chassis pass (`03-ABS`: `001` + `004` + `005`)—to keep sample rates high.

---

## 4. Prioritized Step-by-Step Collection Protocol

Start with **Phase 1** (highest accuracy gain per minute, zero risk), then progress through Phases 2–5 as access to safe roads, pads, and recording gear allows.

### Phase 1 — Static & Garage Measurements (Highest ROI)
1. **Axle / Corner Weights** (`massKg`, `frontWeightBias`)
   - Visit a CAT scale (truck stop) or motorsport corner-balance scales.
   - Record **Front axle**, **Rear axle**, and **Total** (plus all 4 corners if available), with **you in the driver seat** and **fuel level noted** (and ideally repeat or note tank fraction: 18.5 gal ≈ 52 kg full).
2. **Ride Height, Wheel Rate & Droop** (`frontSpringRate`, `rearSpringRate`, `maxSuspensionTravelM`)
   - Measure **fender lip vertically to wheel hub center** (not ground, to remove tire deflection) at all 4 corners on level concrete.
   - Load **known ballast** (e.g., `50–100 kg` of sandbags/dumbbells) centered over the **front radiator support/sills**, then repeat over the **rear trunk floor**, and re-measure all 4 corners. Effective wheel rate per corner ≈ `(0.5 × ballast_kg × 9.81) / Δheight_m`.
   - Measure **ground clearance** at the lowest subframe/exhaust/front-lip point.
   - Jack one front and one rear corner until the tire clears the ground and measure fender-to-hub again to capture **maximum droop travel**.
3. **Tires & Alignment**
   - Record tire **brand/model**, exact size (e.g., `225/45R17` or `225/40R18`), UTQG treadwear rating, remaining tread depth, DOT date code, and **cold PSI** front/rear.
   - Save your latest **alignment printout** (front/rear camber, caster, toe) and note any aftermarket suspension parts (coilovers, springs, sway bars, end links, dogbone/mounts).
4. **Steering Geometry** (`maxSteerDegLowSpeed`)
   - Count exact **steering wheel turns lock-to-lock** (e.g., `3.0`).
   - On an empty flat lot, slowly drive a full-lock left and right circle (chalk mark or tape on the outer tire) and measure **curb-to-curb diameter** with a tape measure.

### Phase 2 — Flat-Ground Straight-Line Physics
Run these on the **flattest, calmest straight section** available. Always do **opposite directions (`A→B` and `B→A`)** and average to cancel road grade and wind.

1. **Neutral Coastdown** (`dragCoeff × frontalAreaM2`, `rollingResistanceCoeff`)
   - Accelerate smoothly to `~70 mph`, shift to **Neutral**, clutch out (engine idling), zero brakes, hold steering straight.
   - Let the car coast down to `~15 mph` while logging **10 Hz GPS speed + IMU**.
   - Repeat in the opposite direction. Quadratic fit of `a(v)` uniquely separates aero drag (`∝ v²`) from rolling resistance (`constant`).
2. **In-Gear Decel Coastdown** (`engineBrakeCoeff`)
   - In **3rd gear** (and separately **4th gear**), lift completely off the throttle at `~5,500 RPM` and let the car decelerate naturally in gear down to `~1,800 RPM` (no brakes).
   - Repeat in opposite direction. Subtracting neutral coastdown drag directly isolates engine braking torque vs. RPM.
3. **Bi-Directional WOT Pulls** (`wotTorqueCurveNm`, `wotBoostCurvePsi`, `wotMafCurveGs`)
   - Run **3rd gear** (and 2nd gear if safe/legal) **2,000 → 6,600 RPM** at 100% pedal (`G79`), logging `01-Engine` (`002`, `115`, `118`) + IMU + GPS.
   - Repeat in opposite direction to eliminate slope/wind bias on accel torque.
4. **Step-Throttle Boost & Lift Transient** (`boostSpoolRate`, `boostBleedRate`)
   - Cruise steadily at `~3,000 RPM` in 3rd gear → **snap to 100% throttle for ~2.0 s** → **snap completely closed for ~2.0 s**.
   - Captures true K03 spool rise time and diverter-valve boost bleed decay without shift-cut interference.
5. **Threshold & ABS Braking (Closed Pad Only)** (`maxBrakeTorquePerWheel`, `frontBrakeBias`, longitudinal `μ`)
   - From `60 → 0 mph` on dry flat pavement, execute 2–3 firm straight-line stops: one progressive to threshold, one full ABS stop.
   - Log `03-ABS` (`001` wheel speeds + `005` brake pressure `G201`) + rigid IMU.

### Phase 3 — Handling, Suspension & Tire Limits (Closed Pad / Autocross / Track)
1. **Constant-Radius Skidpad** (`tireMuPeak`, `tireCorneringStiffnessFront/Rear`, `rearGripBalance`, `front/rear AntiRollStiffness`)
   - Cone out a `15–30 m` radius circle (measure exact radius).
   - Drive **left and right** directions, starting slowly and gradually building speed in smooth steps until light steady-state understeer/scrub begins.
   - Log `03-ABS` (`004`: `G85`, `G200`, `G202`) + 10 Hz GPS + IMU.
   - **Bonus:** set a phone/camera on a tripod straight ahead/behind the car at a fixed spot on the circle to measure **body roll angle (deg per G)** directly from the horizon/wheel arches.
2. **Single Speed-Bump Impulse** (`front/rear Bump & Rebound Damping`)
   - Drive straight and perpendicular over a single smooth speed bump at `10–15 mph` (steady throttle, no braking) with the rigid IMU recording at `100 Hz+`.
   - The vertical accel peak, natural bounce frequency, and decay ratio directly tune spring/damper ratios.
3. **Gentle Slalom / Step-Steer** (`yawInertia`, high-speed steering scaling)
   - At `35–45 mph`, perform a smooth lane change or steady 4–5 cone slalom logging `G85`, `G200`, `G202`, and IMU.
   - Yaw rate overshoot and settling time calibrate `yawInertia` and steering sensitivity.

### Phase 4 — Dedicated Engine, Intake & Exhaust Audio
Better clean recordings directly upgrade [`prepare_audio.py`](tools/prepare_audio.py) and [`SoundEngine.ts`](src/audio/SoundEngine.ts) (which currently synthesize DV/intake cues and lack a real decel layer):

- **Recorder settings**: **`48 kHz / 24-bit WAV` or `FLAC`**, **manual gain (disable AGC/limiter)**, peak levels around **`-6 to -12 dBFS`** so high-RPM pulls never clip.
- **Wind protection**: always use a furry **deadcat windscreen**.
- **Mic placements**:
  1. **Exhaust**: securely taped/clamped to rear bumper **30–50 cm offset to the side** of the tailpipe (never directly in the exhaust blast).
  2. **Engine bay / cowl** (optional, huge boost for realism): shielded from heat near the intake filter / diverter valve to capture K03 spool & BOV/DV whoosh cleanly.
  3. **Cabin** (optional): headrest/dash height with windows up for interior cockpit camera audio.
- **Specific takes to record**:
  1. **Cold start** (crank through settle) + **warm steady idle** (`~10 s` at `800 RPM`).
  2. **Steady-RPM holds (4–5 s each)** at `1,500`, `2,200`, `3,000`, `4,000`, `5,000`, and `6,000 RPM` (no revving/surging—makes seamless loops trivial).
  3. **On-throttle sweeps** in 2nd or 3rd gear (`2,000 → 6,500 RPM`).
  4. **Off-throttle decel** in 2nd & 3rd gear (`5,500 → 2,000 RPM`, zero throttle/brake) for authentic overrun burble/decel timbre.
  5. **3–4 boost-to-lift DV whooshes** (build `+10 to +16 PSI`, then snap throttle shut).

### Phase 5 — Visual & Material Reference (Optional)
- **Overcast daylight photos** of `LD7X` paint panels (hood, door, fender) with a **neutral gray/white card** in frame to dial in clearcoat, metallic flake, and shade.
- **Hub-height side profile** photos of front and rear wheel arches (straight-on, no wide-angle distortion) to verify rendered stance & fender gap.
- **Driver-eye cockpit photo** (from natural head height behind the steering wheel) to confirm cockpit FOV, cluster visibility, and mirror angles.

---

## 5. Folder Structure, Session Notes & CSV Schema

### 5.1 Recommended Organization
Keep raw captures outside `simulation/public/` (alongside existing raw files at the repo root, or in a dedicated dated folder):

```text
data_captures/
└── YYYY-MM-DD_session-name/
    ├── session_notes.txt
    ├── vcds_engine.csv
    ├── vcds_abs.csv
    ├── imu_gps.csv
    ├── audio/
    │   ├── exhaust_holds.wav
    │   ├── engine_bay_dv.wav
    │   └── cabin.wav
    └── photos/
```

### 5.2 `session_notes.txt` Template
```text
Date / Time:
Location / Elevation (m):
Ambient Temp (C) / Humidity / Wind (mph & direction):
Road Surface (dry/damp/asphalt/concrete, rough/smooth):
Fuel Level (e.g. 1/2 tank):
Driver + Passenger Weight (kg):
Cargo / Ballast (kg & position):
Tire Make / Size / Treadwear / Cold PSI (F/R):
Recent Mods / Tune / Alignment Notes:
Runs Recorded:
  - 01_idle_level.csv (15s level stationary start/end)
  - 02_coastdown_AtoB.csv / _BtoA.csv
  - ...
```

### 5.3 CSV Columns
[`tools/analyze_log.py`](tools/analyze_log.py) already reads these exact column names:

```text
Seconds,Engine Speed - (G28),Injection Timing,Mass Air Flow - Sensor (G70),
Throttle Valve Angle,Ignition - Timing Angle,Accel. Pedal Pos. - Sensor 1 (G79),
Boost Pressure - (actual),
Accelerometer - X,Accelerometer - Y,Accelerometer - Z,
Magnetic Field - X,Magnetic Field - Y,Magnetic Field - Z,
Gyroscope - X,Gyroscope - Y,Gyroscope - Z,
Linear Acceleration - X,Linear Acceleration - Y,Linear Acceleration - Z,
GPS - latitude,GPS - longitude,GPS - altitude,GPS - bearing,GPS - accuracy,GPS - speed
```

For new captures from `03-ABS` or MED9.1, save these **optional additional columns** (either merged into the main CSV or as a paired `vcds_abs.csv` with a shared `Seconds` clock + sync tap):

| Recommended Column | Units | VW Source | Unlocks Calibration Of |
| --- | --- | --- | --- |
| `SteerAngle_deg` | `deg` | `03-ABS Group 004 (G85)` | `tireCorneringStiffnessFront/Rear`, steering ratio |
| `BrakePressure_bar` | `bar` | `03-ABS Group 005 (G201)` | `maxBrakeTorquePerWheel`, `frontBrakeBias` |
| `WheelSpeed_FL` / `_FR` / `_RL` / `_RR` | `km/h` | `03-ABS Group 001` | Longitudinal slip ratio, wheelspin, XDS diff lock, ABS threshold |
| `BoostSpec_mbar` | `mbar` | `01-Engine Group 115` | Boost control error, taper vs. target |
| `IAT_C` | `°C` | `01-Engine Group 118 (G42)` | Air density / intercooler heat-soak correction |

### 5.4 Live Logger CSV Format (`gli_logger_v2`)
The ESP32-S3 logger writes flat event-tagged **24-column** CSV files to `/sdcard/logs/LOG_XXXX.CSV` (downloadable directly from `http://gli.log` → **Diag** → **SD Card Logs**):

- **Header comment:** `# schema=gli_logger_v2,fw=1.1-stg2,imu=ISM330DHCX_416Hz_16g_500dps,can=TWAI_VP230_500k,mount=cupholder,gps=M10_25Q_10Hz`
- **Optional cluster stamp:** `# cluster: odo_km=...,fuel_L=...,fuel_kg=...,fuel_ohm=...,raw=<type:AB;...>` (emitted once per file when `17-Instruments` G002 responds at boot)
- **Columns:** `t_us,seq,rec,ax_g,ay_g,az_g,rpm,speed_kph,map_kpa,maf_gs,thr_pct,pedal_pct,iat_c,timing_deg,coolant_c,ecu_v,mark,lat_deg,lon_deg,gps_ms,gx_dps,gy_dps,gz_dps,imu_temp_c`
- **Row types:** `IMU` (`441 Hz` 6-DoF + die temp via `GPIO6 INT1` DRDY), `CAN` (core MED9.1 named fields), `KWP` (custom/carousel raw group + 4-bit block mask), `GPS` (`10 Hz` `lat/lon/speed/iTOW`), `PPS` (`REC_PPS = 7`, `GPIO42` active-LOW `TIMEPULSE` inter-pulse `µs`), `MARK` (GPIO1/Web UI sync flash), `TP20` (raw CAN sniffer + one-shot `0x1000|grp`/`0x2000|grp` KWP triplet capture).

See [`logger/SCHEMA_AND_DISPLAY.md`](../logger/SCHEMA_AND_DISPLAY.md) for the exact row layouts and `GET /api/logs` / `/api/logs/dl` endpoints, and [`logger/tools/migrate_log_v2.py`](../logger/tools/migrate_log_v2.py) for cleaning pre-fix logs (`PPS` drift + `G003` timing `÷10` + 10 Hz merged CSV).

---

## 6. Quick Pre-Drive Field Checklist

- [ ] Cold tire PSI measured & recorded (`F / R`)
- [ ] Fuel level (auto-stamped if `17-Instruments` replies at boot), driver weight, and ballast recorded in `session_notes.txt`
- [ ] Ambient temp, barometric pressure/elevation, and wind direction noted
- [ ] Cupholder pod seated solidly; **`M10-25Q` GPS** has `3D FIX` + UTC lock on **Diag/GPS** tab
- [ ] Logger Core groups + Slow Carousel confirmed in `http://gli.log` (**Blocks** tab; `120 Ω = OFF` in car!)
- [ ] Audio recorder set to **48 kHz / 24-bit WAV**, **manual gain (`-6..-12 dBFS`, AGC off)**, deadcat on
- [ ] **10–15 s stationary level window** at the start **and** end of every log
- [ ] **1 crisp sync marker** (`GPIO1` press / Web UI **Sync Mark** magenta flash + brake tap or throttle blip) before each run
- [ ] Opposite directions (`A→B` & `B→A`) completed for every coastdown and WOT pull
- [ ] All limit braking, skidpad, and slalom runs performed strictly on a **closed course / pad**

---

## 7. Future Logger & Dashcam Workflow

### 7.1 Live ESP32-S3 Logger (`logger/`, `gli_logger_v2`)
Avoid splicing into the powertrain CAN bus—poll through the **OBD-II port (`J1962`, pins 6/14)**, which the PQ35 CAN Gateway (`J533`) isolates:

- **Active hardware stack (`logger/WIRING.md`):** `ESP32-S3-N16R8` (`16 MB` Flash / `8 MB` Octal PSRAM), internal **TWAI** + `SN65HVD230` (`VP230`, `3.3 V`) transceiver with **switchable 120 Ω termination** (`ON` on bench, `OFF` in car), **`ISM330DHCX`** 6-DoF IMU (`I2C0` Qwiic, `416 Hz`, `±16 g` / `±500 °/s`, die temp), **`SEQuRE M10-25Q`** GPS (`UART1`, `10 Hz` `UBX-NAV-PVT` + `NAV-SAT`, UTC lock), `SSD1351` 1.5" `128×128` RGB OLED (`SPI2`, 5 pages w/ cold-boot rail settle), and dedicated MicroSD (`SPI3`, `gli_logger_v2` 24-col CSV).
- **Boot & runtime behavior:**
  - **One-shot `17-Instruments` (`0x17`, Group `002`)** query **`>= 5 s` post-boot** (`400/300 ms` bounded timeout, disconnects `0xA8` cleanly before reopening `01-Engine`) records `odo_km`, `fuel_L`, `fuel_kg` (`× 0.745`), `fuel_ohm`, and raw hex triplets in `# cluster: ...` CSV header and Web UI **Diag** tab.
  - **`01-Engine` (`MED9.1`) VW TP 2.0 + Turbo Mode**: **`30–34 Hz`**, `E=00`, `DRP=0`. Default **Core Fast** (`002`, `054`, `115`) + **Slow Carousel** (`~3 Hz`: `118`, `004`, `003`, `020`, `032`, `106`, `113`). See [`logger/POLLING_STRATEGY.md`](../logger/POLLING_STRATEGY.md).
  - **Phone Web UI (`http://gli.log` / `192.168.4.1`)**: 6-tab offline UI (`Live`, `Charts`, `GPS`, `Blocks`, `DTCs`, `Diag`) with **SD Card Log Download** (`/api/logs`, `/api/logs/dl`) in `4 KB` chunks (active file marked `LIVE`).
- **Status:**
  - [x] Bench `MED9.1` `TWAI`/`VP230` `TP 2.0 Turbo` (`34 Hz E=00`) & MicroSD (`gli_logger_v2`, `DRP=0`)
  - [x] `M10-25Q` `10 Hz` `3D FIX` + UTC lock + `GPIO42` `1 PPS` (`+8.958 ppm`) + OLED cold-rail re-init + Web UI log download
  - [x] `ISM330DHCX` `INT1` DRDY (`GPIO6`, `441 Hz`) + first full in-car Stage 2 drive (`LOG_0029.CSV`, `451.2 s`, `215,787` rows, `0` drops, `0` seq gaps, `-X` fwd, `corr(ay, v×gz/g) = -0.9318`)
  - [x] VCDS-verified KWP2000 formulas patched in `tp20_kwp.c` (`0x19` MAF, `0x53` HPFP rail, `0x1B` timing) + rebuilt `gli_logger.bin` (`0xff5c0` B, `75%` free)
  - [ ] Flash rebuilt `gli_logger.bin`, verify `RAW Gxxx` triplets (esp. `G032 c0`), and run **`002 + 031 + 032 + 230`** fuel-trim diagnostic drive
  - [ ] Build bridge from `migrate_log_v2.py` (`*_merged_10hz.csv`) into `simulation/data/observations.jsonl`

### 7.2 Viofo A329S Dashcam Processing Prep (4K Front / 2K Rear / 2K Interior)
Treat dashcam footage (~1 Hz embedded GPS) as a **visual QA and secondary-extraction layer**:

- **Front 4K / Rear 2K:** horizon-based pitch & roll (dive/squat/body roll in deg/G), road grade/surface/curb context, and dynamics cross-checking.
- **Interior 2K:** steering wheel angle tracking, shift/gear timing, cluster RPM/speed/boost sanity checks, and cockpit FOV/lighting reference.
- **Sync & storage:** align clips to telemetry logs via the start-of-run sync marker (or embedded GPS timestamp + audio shift cuts); keep raw videos outside `simulation/public/`.
- **Local tool readiness (verified):** `ffmpeg`, `ffprobe`, `tesseract`, and `python3` (`numpy`, `scipy`, `cv2`, `PIL`, `matplotlib`) are installed for building and running the `simulation/tools/` dashcam pipeline.

### 7.3 Dashcam Sidecar Storage Format & Scripts
Raw MP4s stay in git-ignored `simulation/tmp/dashcam/<trio_id>/`. Each processed trio writes an open, human-readable sidecar bundle (`<trio_dir>/processed/`):

- **`manifest.json`**: schema version (`1.0`), `ffprobe` stream specs, camera config notes, GPS origin, column units/sources, and event summary (easy to ingest via Python/TS/`jq`).
- **`telemetry.csv`**: flat `1 Hz` table keyed by clip-relative `t_s` (`utc_iso`, `gps_active`, `gps_stale`, `lat_deg`, `lon_deg`, `east_m`, `north_m`, `speed_mph`, `speed_ms`, `bearing_deg`, `gps_accel_ms2`, `voltage_v`, `stamp_speed_mph`, `audio_*_rms_db`/`peak_db`). New future CV or OBD-II columns append cleanly without breaking older readers; high-rate (`200+ Hz`) MCU logs can later export the exact same schema to Apache Parquet.
- **`events.json`** & **`contact_sheet.jpg`**: auto-detected markers (`gps_lock`, `first_movement`, `peak_speed`, `voltage_min`/`max`, `parked_audio_peak`) and a 3-row (`F`/`I`/`R`) visual QA strip.

```bash
cd simulation
python3 tools/process_dashcam.py --trio-dir tmp/dashcam/dashcam_session_a
python3 tools/extract_cv_features.py --trio-dir tmp/dashcam/dashcam_session_a
python3 tools/overlay_dashcam.py --trio-dir tmp/dashcam/dashcam_session_a --start 124 --duration 15
```

- **Phase 2 video-only extraction (`extract_cv_features.py`):** writes `telemetry_cv.csv` (`5 Hz`), updates `telemetry.csv` (`1 Hz`), `cv_report.json`, and `cv_diagnostics.png`. Every lens gets a `0..1` quality score and flags (`dark`, `glare`, `blur`, `occluded`, `rain_streaks`, `visor_block`, `ice_haze`); low-confidence outputs are left blank instead of emitting garbage, and Front/Rear optical flow falls back cleanly to a single clear camera when one is blocked. It also applies `EmblemSteeringTracker` sign-corrected rotation and automatic per-camera pitch-tilt yaw→roll decoupling (`|corr| >= 0.25 && |slope| >= 0.04`).
- **Verified baseline (`dashcam_session_a`):** `corr(vis_yaw, gps_yaw) = 0.902`, `corr(steer_est_deg, gps_yaw) = 0.910`, `97.7%` pitch/roll/yaw coverage, `F/R consistency = 0.755` post-decoupling (up from `0.692`; `steer_est_deg` handles full `360°+` turns and sunvisor occlusion).

Note on Viofo A329S (`dashcam_session_a`): all 3 MP4s embed the Novatek `moov.'gps '` / `mdat 'freeGPS '` index (92 bytes used per chunk, GPS only—no embedded G-sensor), share the **same mono cabin mic audio stream**, and carry cached pre-fix GPS coordinates flagged automatically as `gps_stale=1` until live lock.

