# Stage 1 Sync & Localization Strategy (No Logger GPS Yet)

While waiting for the dedicated **`10 Hz` u-blox M10 GPS**, we already have two strong data sources on every drive:
1. **Your Viofo A329S dashcam** — embeds `1 Hz` GPS (`utc_iso`, `lat_deg`, `lon_deg`, `speed_ms`, `bearing_deg`, `gps_accel_ms2`) in the Novatek `freeGPS` atom, **plus** `4K` Front / `2K` Rear / `2K` Interior video and cabin audio (already parsed by [`../simulation/tools/process_dashcam.py`](../simulation/tools/process_dashcam.py) and [`../simulation/tools/extract_cv_features.py`](../simulation/tools/extract_cv_features.py)).
2. **This Stage 1 ESP32-S3 logger** — records `200–400 Hz` **`ADXL345` acceleration** and `10–25 Hz` **OBD-II speed (`0x0D`) + RPM (`0x0C`)** on one monotonic microsecond clock (`esp_timer_get_time()`).

That means **we do NOT need to rely solely on blurry visual acceleration from video** — we can align the logger to the dashcam to **`~10–50 ms`**, inherit the dashcam's GPS track, and fill in smooth high-rate position between 1 Hz fixes!

---

## 1. Ranked Alignment Methods (Best → Fallback)

### Method 1 — Shared Physical Sync Marker (**`±10–33 ms`**, Primary Gold Standard)
Create **one crisp event** at the start (and ideally end) of each recording session so clock offset **`Δt`** AND any tiny clock drift **`drift_ppm`** are solved in closed form:

- **Option A (Easiest & cleanest in-car):** With the logger running and dashcam recording, press the logger's **Mark button** to trigger:
  1. A **2-frame bright white/magenta flash on the 1.5" RGB display** *(if visible in the 2K Interior camera)*, OR
  2. A **loud double-clap / short piezo chirp** *(captured cleanly in the cabin mic audio track!)* + **1 sharp brake tap** while rolling straight at ~15–20 mph.
- Why both **start AND end** markers? Crystal drift between ESP32-S3 and Novatek camera is typically `20–100 ppm` (`~0.1–0.3 s` over an hour). Two markers solve `t_video = a * t_logger + b` cleanly!

### Method 2 — Cross-Correlation on Longitudinal Speed & Accel (**`±50–150 ms`**, Zero User Effort)
Even if you forget to clap or tap the button, our offline aligner can cross-correlate:
1. **`v_obd(t)`** (from `MCP2515` PID `0x0D` at `10–25 Hz`) vs. **`speed_ms(t)`** (from Viofo `freeGPS` `1 Hz` — lag-corrected!).
   - *Advantage:* Immune to `ADXL345` mounting tilt, road bumps, and engine vibration! Works instantly as soon as there is 1 stop/start or speed change.
2. **`dv_obd/dt` and `ADXL345 a_long(t)`** vs. **`gps_accel_ms2(t)`** (from `process_dashcam.py`) for fine sub-second lock.
3. Notice our earlier phone log showed `1 Hz` phone GPS lags real motion by **`~0.5 s`**. Compare `v_obd` rising edge against `freeGPS` **and** a Method 1 visual/audio marker on your first test drive to measure the **exact Viofo `freeGPS` receiver latency once** and freeze it as a constant!

### Method 3 — Dead-Reckoning Arc Length Along Known Track (**Between 1 Hz Fixes**)
Between each `1 Hz` Viofo GPS sample (or when briefly under trees/overpasses):
- Integrate **`s(t) = ∫ v_obd(t) dt`** (accurate to `~1–2%` using your locked `225/45R17` rolling radius).
- Use `s(t)` to interpolate smoothly along the Viofo GPS polyline **and** estimate exact distance/speed at every `200 Hz` `ADXL345` sample.

### Method 4 — Pure Video Acceleration + Optical Flow (**Fallback When `gps_stale=1`**)
Useful during **cold-start garage/tunnel windows** before the Viofo locks satellites (flagged `gps_stale=1` by `process_dashcam.py`):
- Run [`extract_cv_features.py`](../simulation/tools/extract_cv_features.py) to get Front/Rear optical-flow motion and visual yaw rate `ω_vis`.
- Match **`ADXL345 a_long`** peaks (braking / throttle tip-in / gearshift notches) against optical-flow longitudinal accel, and **`ADXL345 a_lat`** against `v_obd × ω_vis`.
- Also use **2K Interior audio RPM/shift cuts** (or cluster needle ticks) to cross-check exact gearshift timing against `OBD` `RPM` drops!

---

## 2. Offline Post-Drive Workflow (Planned `logger/tools/align_logger_dashcam.py`)

```text
  SD Card Log (200–400 Hz ADXL345 + 10–25 Hz OBD)      Viofo A329S MP4 Trio (F / I / R)
                       │                                              │
                       │                                    process_dashcam.py
                       │                                   (1 Hz freeGPS + audio)
                       │                                              │
                       ▼                                              ▼
              ┌──────────────────────────────────────────────────────────────┐
              │       1. Rough offset Δt: xcorr(v_obd, viofo_gps_speed)      │
              │       2. Fine offset + drift: sync marker / a_long xcorr     │
              │       3. Interpolate lat/lon/bearing onto logger t_us        │
              │       4. Subtract 15s stationary level gravity bias (uUp)    │
              │       5. Emit QA overlay PNG (speed, accel, residual ms)     │
              └──────────────────────────────────────────────────────────────┘
                                             │
                                             ▼
                    aligned_session.csv  ──► simulation/data/observations.jsonl
                                         ──► fit_vehicle_truth.py
```

---

## 3. Recording Habits That Make Alignment Trivial

- **15 s level stationary window** at start **and** end of every drive (calibrates `ADXL345` tilt + gravity vector `g`).
- **1 sync marker** (button double-flash / clap + 1 firm brake tap) at start **and** end of the trip.
- **Keep the cupholder pod rigidly seated** (friction-fit twin-cupholder adapter printed in PETG/ASA/ABS with zero rattle; `ADXL345` bolted hard to the pod floor, `+X` forward, `+Y` left, `+Z` up) — mark the forward arrow on the pod body.
- **Write down `boot_id` / filename** in `session_notes.txt` (since the ESP32-S3 has no RTC/GPS clock yet, sequential `LOG_0001.CSV`, `LOG_0002.CSV` files avoid overwriting across resets!).

---

## 4. Stage 2 Live Status (`M10-25Q` `10 Hz` GPS + `1 PPS` Verified)

Stage 2 is now live on the logger (`LOG_0029.CSV`, `451.2 s`, `0` drops):
1. `M10-25Q` `10 Hz` `UBX-NAV-PVT` logs directly on `UART1` (`GPIO38 / 39`) with UTC lock.
2. `GPIO42` (`TIMEPULSE`, active-LOW high-Z `GPIO_INTR_NEGEDGE`) logs `REC_PPS = 7` edges (`1,000,009 ± 1 µs` on bench, **`+8.958 ppm`** linear crystal drift corrected by [`tools/migrate_log_v2.py`](tools/migrate_log_v2.py)).
3. Cross-checking against a night/rain Viofo A329S trio confirmed **`MAE = 0.274 mph`** OCR speed lock and **`r = +0.9966`** `vis_yaw` vs `ISM330DHCX` `+gz` at **`lag = -0.45 s`**, pinning down the ~`450 ms` dashcam GPS/OCR latency. Viofo footage is now needed mainly for visual QA and (when unpinned) IR interior steering-wheel tracking until `03-ABS` `G85` is polled.
