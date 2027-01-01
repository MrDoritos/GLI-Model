# Mk5 GLI Data Logger — Stage 1 (On-Hand Prototype, No GPS)

Standalone ESP32-S3 vehicle telemetry logger & live dashboard for the **Mk5 VW Jetta GLI (2006–2008, 2.0T FSI BPY Tuned, VW 02Q 6MT, MED9.1 ECU, MK60 ABS)**, built from parts currently on hand **before** the 10 Hz GPS and `ISM330DHCX` IMU arrive.

Related project docs:
- Long-term BOM & mounting plan: [`../simulation/ESP32_LOGGER_BOM.md`](../simulation/ESP32_LOGGER_BOM.md)
- Field test protocol: [`../simulation/DATA_COLLECTION.md`](../simulation/DATA_COLLECTION.md)
- Dashcam telemetry pipeline: [`../simulation/tools/process_dashcam.py`](../simulation/tools/process_dashcam.py) · [`../simulation/tools/extract_cv_features.py`](../simulation/tools/extract_cv_features.py)
- Ground-truth fitting pipeline: [`../simulation/TRUTH_PIPELINE.md`](../simulation/TRUTH_PIPELINE.md)

---

## 1. Stage 1 Goals

1. **Live Display:** Show real-time vehicle telemetry (`RPM`, `Boost`, `Speed`, `MAF`, `IAT`/`Timing`, `G-force`, `SD`/`CAN` status) on the **Waveshare 1.5" 128×128 16-bit RGB SPI display**.
2. **Reliable SD Logging:** Record unified-clock sensor streams (`ADXL345` at `200–400 Hz` + `MCP2515` diagnostic CAN/OBD-II at `10–25 Hz` + manual sync markers) to MicroSD without dropped frames.
3. **Zero-Risk Integration:** Use the **male + female OBD-II pigtails** as a non-intrusive pass-through harness (diagnostic CAN through `J533` gateway; optional inline VCDS sniffing).
4. **GPS-Free Synchronization:** Align logger data with existing **Viofo A329S** dashcam footage (which already carries `1 Hz` embedded `freeGPS` + 2K interior audio/video) so every high-rate logger sample still gets geolocated until the dedicated `10 Hz` GPS arrives.

---

## 2. On-Hand Hardware vs. Stage 2 Upgrade Path

| Subsystem | Stage 1 (On Hand Now) | Stage 2 (Upgrade Later) | Firmware Swap Effort |
| --- | --- | --- | --- |
| **MCU** | **ESP32-S3-WROOM-1-N16R8** (`16 MB` Flash / `8 MB` Octal PSRAM) | Same | None |
| **Firmware SDK** | **ESP-IDF 6.0** (CMake, native `driver/i2c_master.h` + `spi_master.h`) | Same | None |
| **CAN Interface** | **MCP2515** (`8 MHz` crystal, tested on diagnostic CAN) | Internal **TWAI** + **`Diymore SN65HVD230 (VP230)`** (`3.3 V`) | Swap `can_bus` backend (frees `SPI3` for SD!) |
| **IMU** | **ADXL345** (3-axis accel only, I2C `400 Hz`) | **`SparkFun Micro ISM330DHCX (Qwiic)`** (`I2C0` `400–500 Hz`, 6-axis) | Swap `imu_sensor` driver (`0x6A`/`0x6B`) |
| **GPS** | *None yet* — time-synced to **Viofo A329S `freeGPS`** | **`SEQuRE M10-25Q`** (`10 Hz` `UART1`, `25×25 mm` patch, skip `QMC5883L`) | Enable `gps_task` & append cols |
| **Display** | **Waveshare 1.5" 128×128 16-bit RGB OLED (`SSD1351`)** | Same (or dim/sleep in drive mode) | Keep as-is |
| **Storage** | **SD card SPI breakout** | Same + High-Endurance `32 GB` card | Keep as-is |
| **OBD-II Harness** | **Male + female J1962 pigtails** (pass-through!) | Same + inline `2 A` fuse + automotive buck | Keep as-is |
| **3.3 V Regulation** | **`TLV1117LV33`** SOT-223 (**`5.5 V` max input!**) | **`9–36 V → 5 V`** automotive buck + TVS/Schottky | Hardware only |
| **Enclosure / Mount** | **Friction-fit twin-cupholder pod** (center tunnel, linked cupholders index yaw) | Same rigid pod (PETG/ASA/ABS) + hard-mounted IMU | None |

> **All-in-one cupholder mount advantage:** Placing the single pod in the Mk5 GLI's twin linked cupholders puts the `ADXL345` **closer to lateral centerline (`Y ≈ 0`)** than the driver's seat rail, naturally indexes front/back yaw alignment, eliminates long sensor wiring looms, and keeps the `SSD1351` OLED positioned cleanly for passenger checks and **2K interior camera sync flashes**. Print the adapter in **PETG/ASA/ABS** (avoid PLA for cabin heat), use thin compliant ribs/EPDM tape to stop rattle, bolt the `ADXL345` hard to the pod floor, and run the `15 s` level stationary window at start/end to calibrate any console tilt.

### Stage 1 Limitations to Keep in Mind
- **No gyroscope (`ADXL345` is accel-only):** Great for longitudinal acceleration, lateral G, vertical bump ring-down, static tilt gravity calibration, and braking/blip sync markers. It cannot directly measure yaw/pitch/roll angular rates (use dashcam CV `extract_cv_features.py` for yaw/pitch/roll angles until `ISM330DHCX` arrives).
- **No direct logger GPS:** Position comes from aligning logger timestamps to the Viofo A329S MP4 (`freeGPS` `1 Hz` + `OBD` speed integration between fixes). See [`SYNC_STRATEGY.md`](SYNC_STRATEGY.md).
- **Power safety:** Your **`TLV1117LV`** is the low-voltage variant (**`5.5 V` max input!**). Never connect it to raw `12–14.4 V` car battery power. Power Stage 1 strictly from a **`5 V` USB car adapter** or bench PSU (`5 V → 3.3 V`).

---

## 3. Folder Layout

```text
logger/
├── README.md              # Stage 1 overview, hardware matrix & roadmap (this file)
├── WIRING.md              # ESP32-S3 pinout, voltage-level traps, OBD-II pass-through & TLV1117 notes
├── SYNC_STRATEGY.md       # No-GPS time alignment & geolocation via Viofo A329S + OBD speed + sync taps
├── SCHEMA_AND_DISPLAY.md  # SD log format, dual-core ring buffer, 4-page OLED UI & Wi-Fi AP web API
├── POLLING_STRATEGY.md    # Core Fast + Slow Carousel TP 2.0 scheduler rationale
├── TP20_MED91.md          # Captured MED9.1 VW TP 2.0 + Turbo Mode handshake blueprint
├── .gitignore             # Ignores builds, firmware binaries, and raw SD logs
└── firmware/main/         # ESP-IDF 6.0 CMake project: main, mcp2515, tp20_kwp, kwp_catalog,
                           #   dtc_lookup, adxl345, sd_logger, ssd1351, web_ui, board_config, app_state
```

---

## 4. Stage 1 Bring-Up Milestones

### Phase 1 — Bench Power, Bus & Sensor Smoke Test
- [x] Confirm **MCU board variant**: `ESP32-S3-WROOM-1-N16R8` (`16 MB` Flash / `8 MB` Octal PSRAM — keep `GPIO26–37` free).
- [x] Confirm **`MCP2515` crystal**: `8 MHz` (`MCP_8MHZ` timing for `500 kbps`). *Not yet 3.3 V-modded* — add `1 kΩ / 2 kΩ` dividers on `SO` & `INT` if running `VCC = 5 V`, and keep `120 Ω` jumper **`OFF`** in car.
- [x] Confirm **regulator**: Currently **`AMS1117-33`** installed; **`TLV1117LV`** (`5.5 V` max input!) on hand as spare — feed strictly from `5 V`!
- [x] Confirm **ESP-IDF 6.0.0** installed at `$HOME/esp/`.
- [x] Verify **SD breakout** `3.3 V` logic & `MISO` tri-state (verified clean alongside `MCP2515` on `SPI3` @ `1 MHz` — `LOG_0023.CSV`, `15 GB` free).
- [x] Light up `SSD1351` test screen on `SPI2` (ESP-IDF 6.0, `20 MHz`).
- [x] Read `ADXL345` device ID (`0xE5`) over `I2C` (`driver/i2c_master.h`) at `400 kHz` and log to SD.
- [x] Test **zero-drop SD writes** via Core 1 → **Octal PSRAM** ring buffer (`16,384` recs / `1152 KB`) → Core 0 flush with `esp_timer_get_time()` microsecond timestamps.

### Phase 2 — Workbench `MED9.1` CAN Integration (`120 Ω = ON`)
- [x] Re-verify `MCP2515` receive at `500 kbps` (`8 MHz` crystal, `CNF=00 91 01`, `75%` sample point, `LOOPBACK PASS`) + clean `MED9.1` frames (`0x280`, `0x288`, `0x284`, `0x380`, `0x480`, `0x488`, `0x580`, `0x588`).
- [x] **Native `VW TP 2.0 + Turbo Mode` poller verified live on `MED9.1` (`3C0 907 115 S`)** — **`33 Hz` total (`11 Hz/group` across `002`, `115`, `118`)**, `500 Hz` IMU, `DRP=0`, `E=00` (exact match to VCDS!).
- [x] **Internal `TWAI` + `Diymore SN65HVD230 (VP230)` verified live on `MED9.1` (`3C0 907 115 S`)** — **`30–31 Hz` TP 2.0 Turbo w/ SD (`34 Hz` solo), `E=00`**, `SPI3` now dedicated solely to MicroSD.
- [x] **`SEQuRE M10-25Q` `10 Hz` GPS verified live** — `UBX-MON-VER`: `ROM SPG 5.10 (7b202e)` / `HW 000A0000` / `PROTVER 34.10`; **`3D FIX` (`6–7` used / `13–17` tracked, `hAcc = 1.1 m`, `10 Hz`, UTC `v=0x07`)** + **OLED Page 4 GPS Debug Screen**. *(Note: `UBX-MGA-DBD` and `UBX-MON-RF` return `0` data frames on this module — removed `MGA-DBD` polling.)*
- [x] Render live telemetry + `CAN` / `SD` health badges on the `128×128` RGB display (**5-page** `SSD1351` UI: **Blocks** default, **Drive**, **G-Meter**, **Diag**, **GPS Debug**).
- [x] **Wi-Fi SoftAP phone web UI** (`GLI-Logger` / `mk5gli20t` → `http://gli.log` / `192.168.4.1`): 6-tab offline UI (`Live`, `Charts`, `GPS`, `Blocks`, `DTCs`, `Diag`) with SD card log downloads (`/api/logs`, `/api/logs/dl`), Core+Carousel selector, 135-group KWP catalog, and DTC manager.
- [x] **One-shot boot `17-Instruments` (`0x17`, Group `002`) query** (`>= 5 s` boot delay, `400/300 ms` bounded timeout, clean `0xA8` disconnect) + **`SSD1351` cold-rail re-init** (`~2.8 s` post-boot).
- [x] **Hardware-IRQ timing active & verified:** **`ISM330DHCX` `INT1` DRDY** on `GPIO6` (**`441 Hz`**, 10 ms poll fallback) + **`M10-25Q` `1 PPS`** on `GPIO42` (active-LOW high-Z, **`1,000,009 ± 1 µs`**, `REC_PPS = 7`) + `Sync IRQ` Web UI diagnostics.
- [x] Passively sniff VCDS reading `01-Engine` blocks (`002`, `115`, `118`) + **Turbo Mode** (`83 03 ...` → `2.0×` faster polling!) — full blueprint & VCDS-verified formulas (`0x19`, `0x53`, `0x1B`) saved to [`TP20_MED91.md`](TP20_MED91.md).

### Phase 3 — First In-Car Drive Test (`120 Ω = OFF!`) — `LOG_0029.CSV` Verified!
- [x] **First full Stage 2 in-car log (`LOG_0029.CSV`, `451.2 s`, `215,787` rows, `100%` lossless):** `0` bad rows, `0` seq gaps, `0` drops (`IMU` `440.7 Hz`, `PPS` `452/452` in-spec `+8.958 ppm`, `GPS` `10.00 Hz` `1.478 mi` / `44.8 mph`, `CAN`/`KWP` `26.5 Hz`, `1` `MARK`). Axis/physics lock: **`-X` = forward**, `corr(ay, v×gz/g) = -0.9318`, mount tilt `-2.55° / -3.72°`.
- [x] **VCDS cross-check complete (no flash needed):** Patched `0x19` MAF (`(256A+B)/180`) and `0x53` HPFP rail pressure (`0.01*(256A+B)`) alongside `0x1B` timing (`0.01*A*(B-128)`) in `tp20_kwp.c`; rebuilt `gli_logger.bin` (`0xff5c0` B, `75%` free). **`G032 c0` (`-2.76%` vs VCDS `0.1%` grid)** remains flagged for raw `(type, A, B)` verification.
- [x] **Reusable pre-fix log migrator:** [`tools/migrate_log_v2.py`](tools/migrate_log_v2.py) (`G003` timing `÷10`, linear `PPS` drift fix, 10 Hz merged CSV, JSON report).
- [ ] **Next in-car pass:** Flash rebuilt `gli_logger.bin` (`0xff5c0` B), verify `RAW Gxxx` (`0x1000|grp`, `0x2000|grp`) triplets (esp. `G032 c0`), and run a focused **`002 + 031 + 032 + 230`** fuel-trim diagnostic drive (`G032 c1` logged `+19.5%`, consistent with historical VCDS `+25.0%` lean partial trim!).

### Phase 4 — Align Log to Viofo Dashcam & Feed Simulation
- [ ] Build `logger/tools/align_logger_dashcam.py` to solve exact `Δt` offset (`OBD dv/dt` + `ADXL345 a_long` vs. Viofo `freeGPS` + sync marker) and attach lat/lon/bearing to the logger timeline.
- [ ] Verify correlation plots (`OBD speed` vs `Viofo GPS speed` + `ADXL345 a_long` vs `gps_accel_ms2`).
- [ ] Export high-quality coastdown / WOT / bump runs into `simulation/data/observations.jsonl` and re-run `fit_vehicle_truth.py`.
- [ ] Drop in `u-blox M10` GPS (Stage 2) once delivered to eliminate post-drive alignment entirely.
