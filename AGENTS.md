# AGENTS.md — Mk5 GLI Model, Simulation & Data Logger

Repository guide for AI coding agents. Keep this file short and focused on hard rules, traps, and pointers to sources of truth. Do **not** mirror volatile stats (tri counts, mesh counts, tuning tables) here — read the linked JSON/code directly.

## 1. Hard Rules & Git/PII Boundaries
- **NEVER push `typescript_physics_engine` or `master` directly to `origin`.** Their history contains raw multi-GB `.blend` blobs. Push **only** via the clean orphan `publish` branch (`git push origin publish:main`), built from `HEAD^{tree}` with a temporary `GIT_INDEX_FILE`.
- **Keep PII local.** The `publish` tree must exclude `real_data.py` (contains local GPS origin + absolute paths) and anonymize dashcam recording timestamps (`viofo_a329s_2026_*`, `2026_1127_*`, `2026_1116_*`, `2026_0706_*`) across public JSONs, docs, and tools. Do not commit city names, `/home/<user>/`, raw CSV logs, dashcam MP4s, or `real_drive_replay.json`.
- **Do not touch/modify** source `.blend` files, raw `.csv` logs, `Audio from Jan 23/`, or unrelated dirty root files (`GLI Model7.blend`, `gearbox test4.blend`, `real_data.py`) unless explicitly asked.
- **No replay view in simulator.** `TelemetryReplay` / real-drive replay mode was intentionally removed from `simulation/`.

## 2. Repo Map & Sources of Truth
| Path | Purpose / Source of Truth |
| --- | --- |
| `GLI Model7.blend` | Authoring vehicle model (zero external linked libs; hood saved closed; independent `Rear Wheels` + `Rear Brake Rotor`). |
| `simulation/` | Vite + Three.js + pure-TS 6-DOF driving simulator (`base: './'`). |
| `simulation/public/models/car_manifest.json` | Exported vehicle dimensions, wheel hubs/quaternions, `hood`, `steeringWheel`, `driverEyePosition`, `clusterNeedles`, `engineAnimation`. |
| `simulation/public/data/vehicle_truth.json` | Canonical MAP-fitted vehicle parameters & `±1σ` posteriors (`fit_vehicle_truth.py`). Layer order: defaults → manifest hub anchors → `bpy_calibrated_profile.json` → `vehicle_truth.json` → `localStorage`. |
| `simulation/public/data/bpy_calibrated_profile.json` | Logged RPM/boost/MAF/torque curves & elevation (`860 m` / `910 mbar` OK to keep). |
| `simulation/src/vehicle/` | Pure-TS physics (`VehicleDynamics.ts`, `Powertrain.ts`, `PerformanceCalc.ts`, `VehicleConfig.ts`) — **keep DOM/Three.js out** so `npm run test:sim` runs headless in Node. |
| `simulation/src/camera/CameraRig.ts` | Must slerp & lock cockpit/hood/wheel views to `bodyQuat` + `rideHeightOffsetM`. Cabin Y look is inverted by default (`Invert Camera Look (X & Y)` toggle). |
| `simulation/tools/` | `export_car.py`, `analyze_log.py`, `prepare_audio.py`, `process_dashcam.py`, `extract_cv_features.py`, `overlay_dashcam.py`, `fit_vehicle_truth.py`, `uncertainty_report.py`. |
| `logger/` | Stage 1 ESP32-S3-N16R8 (ESP-IDF 6.0) hardware logger & Wi-Fi AP web UI (`GLI-Logger`, `http://192.168.4.1`). |
| `logger/firmware/main/board_config.h` | Authoritative GPIO pinout, SPI/I2C clocks, and SoftAP config. |
| `MED91_FLASH_NOTES.md` | Standalone ECU flash/SKC/PIN reference (not part of logger firmware). |

## 3. Canonical Commands
```bash
# Simulator build & headless physics/manifest verification
cd simulation && npm run build && npm run test:sim

# Dev server (0.0.0.0:5173)
cd simulation && npm run dev

# Re-export GLB (static-merged + Draco lvl 6) & car_manifest.json from repo root
/usr/local/blender/blender --background "GLI Model7.blend" --python simulation/tools/export_car.py

# Regenerate calibrated profile / audio / truth posteriors
cd simulation && python3 tools/analyze_log.py && python3 tools/prepare_audio.py
cd simulation && python3 tools/fit_vehicle_truth.py && python3 tools/uncertainty_report.py

# ESP32-S3 logger firmware (ESP-IDF 6.0 at $HOME/esp/)
source "$HOME/esp/export.sh" && cd logger/firmware && idf.py build flash monitor
```

## 4. Non-Obvious Traps (Read Before Changing)
- **`applyCalibratedProfile()` returns a new object** — always assign the return value; do not ignore it.
- **Physics invariants (`simulation/PHYSICS_ARCHITECTURE.md`)**: Single unified 6-DOF quaternion rigid body (`240 Hz` internal substeps). **Never** add fake `-m*a*cgH` pitch/roll torques, skip `powertrain.step()` on steep slopes/flips, or pull wheels down when airborne (`Fn >= 0` only).
- **Blender export (`simulation/MODEL_ASSEMBLY.md`)**: Never call `mesh.materials.clear()` without saving/restoring `poly.material_index`. Key legacy material caches by `(name, library)`. Force `metalness = 0.0` on dielectrics and solid paints. Keep animated node prefixes (`Susp_*`, `Wheel_*`, `Cluster*`, `Hood*`) out of static mesh merging. Cap tie rod tris via `TIE_ROD_TRI_CAP = 4_000`.
- **Photogrammetry scans**: Use `File → Append` into `Temp_Scan_Ref`, model clean geometry, delete the temp hierarchy, and run `Recursive Unused Data-Blocks`.
- **Logger hardware (`logger/WIRING.md`, `logger/TP20_MED91.md`)**: `TLV1117LV` is **`5.5 V` max input** — never feed raw `12 V` battery power. Keep MCP2515 `120 Ω` jumper **`ON`** on bench and **`OFF`** in the car. `MCP2515` uses an **`8 MHz`** crystal (`CNF=00 91 01`); add `1k/2k` dividers on `SO`/`INT` if running at `5 V`. `ESP32-S3-N16R8` uses Octal PSRAM — keep `GPIO26–37` free. Use ESP-IDF 6.0 `driver/i2c_master.h`.
- **Dashcam CV (`extract_cv_features.py`)**: Convert numpy booleans with `bool(...)` before JSON serialization; keep `EmblemSteeringTracker` sign fix and per-camera pitch-tilt yaw→roll decoupling.

## 5. Deep-Dive Docs (Read Only When Relevant)
- Simulation: `simulation/PHYSICS_ARCHITECTURE.md`, `simulation/MODEL_ASSEMBLY.md`, `simulation/TRUTH_PIPELINE.md`, `simulation/DESIGN.md`, `simulation/DATA_COLLECTION.md`
- Logger: `logger/WIRING.md`, `logger/TP20_MED91.md`, `logger/POLLING_STRATEGY.md`, `logger/SCHEMA_AND_DISPLAY.md`, `logger/SYNC_STRATEGY.md`, `logger/README.md`
