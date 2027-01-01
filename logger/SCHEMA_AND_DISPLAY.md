# SD Log Schema, Firmware Architecture & 128×128 Display Layout

Designed so **Stage 1 runs fast and rock-solid** on the parts on hand, while staying forward-compatible with the Stage 2 `ISM330DHCX` IMU + `10 Hz` `u-blox M10` GPS and the existing `simulation/` Python tools.

---

## 1. Dual-Core Firmware Architecture (ESP-IDF 6.0 / FreeRTOS)

Built as a native **ESP-IDF 6.0** CMake project targeting **`esp32s3` (`N16R8`: `16 MB` Flash, `8 MB` Octal PSRAM)**:
- Use modern ESP-IDF 6.0 drivers: **`driver/i2c_master.h`** (not legacy `i2c.h`), **`driver/spi_master.h`**, **`esp_vfs_fat_sdspi_mount`**, **`esp_timer_get_time()`**, and **NVS (`nvs_flash`)** for monotonic `LOG_XXXX.CSV` boot counters.
- Allocate a generous **`512 KB–1 MB` lock-free ring buffer in Octal PSRAM** (zero internal SRAM pressure!) so even rare `100–250 ms` MicroSD wear-leveling stalls never drop a single `400 Hz` IMU or `20 Hz` CAN frame.

Never write to an SD card or push display frames inside a sensor read loop — SPI flash writes occasionally stall `20–150 ms`!

```text
  ┌──────────────── Core 1 (Real-Time Acquisition) ────────────────┐
  │  • ADXL345 Task (200–400 Hz, I2C0 / INT1 DRDY)                 │
  │  • CAN Poll Task (MCP2515, SPI3, 500 kbps ISO 15765-4)         │
  │    - Fast cycle (10–20 Hz): RPM, Speed, MAP, MAF, Throttle     │
  │    - Slow cycle (1–2 Hz):   IAT, Timing, Pedal, Coolant, Volt  │
  │  • Button / Sync Marker ISR (GPIO1)                            │
  │  • Single hardware clock: esp_timer_get_time() (uint64 µs)     │
  └──────────────────────────┬─────────────────────────────────────┘
                             │ Lock-free ring buffer (SRAM / PSRAM)
                             ▼
  ┌─────────────── Core 0 (Storage, Display & UI) ─────────────────┐
  │  • SD Writer Task: batch flush (4–8 KB chunks) every 250 ms,   │
  │    periodic fsync() every 2 s (power-loss safe!)               │
  │  • Display Task (SPI2, 15–20 Hz): dirty-rect / sprite buffer   │
  │    128×128×2 = 32 KB (fits effortlessly in internal RAM!)      │
  └────────────────────────────────────────────────────────────────┘
```

### SD File Naming & Crash Safety
- Without RTC/GPS in Stage 1, store a monotonic counter in **ESP32 NVS (`Preferences`)** so every boot creates a fresh file: `/logs/LOG_0001.CSV`, `/logs/LOG_0002.CSV`, etc.
- Write a **comment header** (lines starting with `#`) recording firmware version, hardware config (`ADXL345`, `MCP2515 8MHz`, `no_gps`), range (`±16g`, `400Hz`), and boot reason.
- Flush & `fsync()` every `2 s` (and immediately on `MARK` or low-voltage detect) so pulling USB/power loses at most `2 s` of data.

---

## 2. Unified CSV Log Schema (`gli_logger_v2` — 24 Columns)

Flat **event-tagged CSV** where high-rate IMU rows don't waste bandwidth duplicating unchanged CAN values, and every row type emits the exact same **24 columns** (`23` commas):

```csv
# schema=gli_logger_v2,fw=1.1-stg2,imu=ISM330DHCX_416Hz_16g_500dps,can=TWAI_VP230_500k,mount=cupholder,gps=M10_25Q_10Hz
# cluster: odo_km=...,fuel_L=...,fuel_kg=...,fuel_ohm=...,raw=XX:YYYY;...
t_us,seq,rec,ax_g,ay_g,az_g,rpm,speed_kph,map_kpa,maf_gs,thr_pct,pedal_pct,iat_c,timing_deg,coolant_c,ecu_v,mark,lat_deg,lon_deg,gps_ms,gx_dps,gy_dps,gz_dps,imu_temp_c
1000250,1,IMU,0.012,-0.008,0.998,,,,,,,,,,,,,,,0.12,-0.08,0.05,28.40
1005110,2,CAN,,,,812,0.0,32.0,3.10,12.5,0.0,24.0,7.5,88.0,13.90,,,,,,,,
1005250,3,MARK,0.011,-0.007,0.999,,,,,,,,,,,1,,,,0.10,-0.05,0.02,28.40
1006000,4,GPS,,,,,0.0,,,,,,,,,0,XX.XXXXXXX,YY.YYYYYYY,123456000,,,,
```

| Column | Type / Unit | Source | Notes |
| --- | --- | --- | --- |
| `t_us` | `uint64` (`µs`) | `esp_timer_get_time()` | Single monotonic clock for every row |
| `seq` | `uint32` | Firmware | Detects any dropped samples immediately |
| `rec` | `IMU \| CAN \| KWP \| MARK \| GPS \| TP20` | Firmware | Row type tag |
| `ax_g, ay_g, az_g` | `float` (`g`) | `ISM330DHCX` (`±16 g`) | `416 Hz` accel |
| `rpm` | `float` (`RPM`) | TP 2.0 `002/054/115/118` | Fast poll (~`10–11 Hz`/group) |
| `speed_kph` | `float` (`km/h`) | OBD-II `0x0D` / `GPS` | `GPS` rows store 10 Hz `u-blox` speed |
| `map_kpa` | `float` (`kPa abs`) | TP 2.0 `115/118` | `boost_psi = (map_kpa - 91.0) * 0.145038` |
| `maf_gs` | `float` (`g/s`) | TP 2.0 `002` | Engine airflow |
| `thr_pct, pedal_pct` | `float` (`%`) | TP 2.0 `054` | Pedal vs. throttle angle |
| `iat_c, coolant_c` | `float` (`°C`) | TP 2.0 `118`, `004` | Slow carousel / custom |
| `timing_deg` | `float` (`° BTDC`) | TP 2.0 `003` | Slow carousel / custom |
| `ecu_v` | `float` (`V`) | TP 2.0 `004` | Slow carousel / custom |
| `mark` | `0 \| 1` | Button (`GPIO1`) / Web UI | Sync marker event (magenta flash) |
| `lat_deg, lon_deg, gps_ms` | `double / uint32` | `M10-25Q` (`10 Hz`) | `gps_ms` = `iTOW` ms |
| `gx_dps, gy_dps, gz_dps` | `float` (`°/s`) | `ISM330DHCX` (`±500 °/s`) | Roll/pitch/yaw angular rates |
| `imu_temp_c` | `float` (`°C`) | `ISM330DHCX` | Die temperature for bias drift tracking |

- **Boot `17-Instruments` comment:** Queried **once** at boot (`0x17`, Group `002`, `≤ 180 ms` timeout on bench, clean `0xA8` disconnect). Writes `# cluster: odo_km=...,fuel_L=...,fuel_kg=...,fuel_ohm=...,raw=...` into each CSV once both SD and cluster data are ready.
- **`KWP` rows:** Custom and Slow Carousel groups log group `#` in `ax_g` col and decoded block values in `ay_g, az_g, rpm, speed_kph` cols (masked by the 4-bit block mask).

> **Why CSV?** At `416 Hz` IMU + `34 Hz` CAN + `10 Hz` GPS, a `16–32 GB` card holds hundreds of hours and every file opens straight in Python/pandas/Excel. Binary packed frames aren't needed until sample rates exceed `1 kHz`.

---

## 3. Waveshare 1.5" `128×128` 16-bit RGB Display Layout

Use a `128×128` RGB565 in-memory framebuffer (`32 KB`) rendered at **`15–20 Hz`** (fast enough for smooth boost/RPM bars, light on CPU). **Short press** on `GPIO1` cycles between **4 pages** (implemented in `firmware/main/ssd1351.c`):

### Page 0 — Live Measuring Blocks (Default)
Displays the currently active **Core Fast + Slow Carousel** TP 2.0 groups and decoded cell values directly alongside `CAN`/`IMU`/`SD`/`GPS` status badges and poll rate (`Hz`). Keeping block updates decoupled from the Drive page avoids interrupting CAN polling.

### Page 1 — Drive Telemetry
```text
┌────────────────────────────┐
│ [CAN●] [SD●]  LOG_0007 12m │ 14 px status bar (green=OK, amber=wait, red=err)
├────────────────────────────┤
│ ████████████████░░░  +14.2 │ Boost PSI bar (cyan vac -> amber -> red >18 PSI)
│                        PSI │
├───────────────┬────────────┤
│    3,420      │     48     │ Large RPM & MPH digits
│     RPM       │    MPH     │
├───────────────┴────────────┤
│  MAF 118 g/s  |  IAT 29°C  │ Secondary live pair
│  THR  82%     |  13.9 V    │
└────────────────────────────┘
```

### Page 2 — G-Force & Sync Page (Mount Calibration / Brake Tests)
```text
┌────────────────────────────┐
│ [CAN●] [SD●]  IMU 400Hz    │
├────────────────────────────┤
│         ╭─────╮            │
│       ╭─┤  •  ├─╮  +1.0g   │ Live friction-circle dot (ax/ay)
│         ╰─────╯    ring    │ + peak hold diamond (resets on long press)
├────────────────────────────┤
│ AX +0.34g  AY -0.18g       │
│ AZ +0.98g  (NO GPS)        │
└────────────────────────────┘
```

### Page 3 — Health & Diagnostics (Bench / Bring-Up)
```text
┌────────────────────────────┐
│ GLI LOGGER v1  (STAGE 1)   │
├────────────────────────────┤
│ CAN: OK  500k  22 Hz       │ Actual poll rate & error counters
│ ERR: RX=0 TX=0 BO=0        │
│ IMU: OK  400 Hz  ID=0xE5   │
│ SD : OK  24.3 MB  DROP=0   │ Free space & ring-buffer drops
│ ECU: 13.9V  CLT 88°C       │
│ TIME: 00:12:44  MK: 2      │ Uptime + mark count
└────────────────────────────┘
```

---

## 4. Wi-Fi SoftAP Phone Web UI (`firmware/main/web_ui.c`)

On boot, the logger starts a WPA2 SoftAP (**SSID:** `GLI-Logger`, **Pass:** `mk5gli20t`) with a UDP `:53` DNS responder resolving **`http://gli.log`** (also `gli.local` / `http://192.168.4.1`) serving a **6-tab zero-CDN dark mobile UI** (`Live`, `Charts`, `GPS`, `Blocks`, `DTCs`, `Diag`):

| Endpoint | Method | Purpose |
| --- | --- | --- |
| `/` | `GET` | 6-tab offline UI (Live gauges/IMU, 60 s Canvas2D charts, GPS/relative track, Blocks, DTCs, Diag + SD log downloads) |
| `/api/catalog` | `GET` | Full MED9.1 measuring-block catalog metadata (`kwp_catalog.c`) |
| `/api/status` | `GET` | Live CAN/TP 2.0, 6-DoF IMU, GPS, SD, DTC, boot `17-Instruments` cluster snapshot, and active group/carousel state |
| `/api/logs` | `GET` | List up to 64 files in `/sdcard/logs` (active `LIVE` file pinned first, with sizes & free MB) |
| `/api/logs/dl?name=<file>` | `GET` | Stream log CSV in `4 KB` chunks (validated filename, yields between chunks so CAN/SD never stall) |
| `/api/groups` | `POST` | Set Core Fast groups & 4-bit block masks (persisted in NVS) |
| `/api/carousel` | `POST` | Enable/disable Slow Carousel groups (see [`POLLING_STRATEGY.md`](POLLING_STRATEGY.md)) |
| `/api/dtc/read` | `POST` | Read active fault codes with detailed descriptions (`dtc_lookup.c`) |
| `/api/dtc/clear` | `POST` | Clear ECU fault codes |
| `/api/dtc/save` | `POST` | Persist fault snapshot to NVS / SD |
| `/api/dtc/csv` | `GET` | Download saved fault codes as CSV |
| `/api/mark` | `POST` | Insert a manual `MARK` sync event into the active SD log |

### Display Practical Tips (`SSD1351` OLED)
- **Burn-in protection:** Keep background **true black (`#000000`)**, avoid maxed-out pure white static boxes, and shift UI `±1–2 px` every minute or dim brightness (`0xC1` contrast command) after idle.
- **Safety:** In-car viewing is for a **passenger**, parked checks, or brief glances at stops — never stare at a tiny screen while driving hard.
- **Sync Flash Mode:** Holding `GPIO1` (`1 s`) or double-pressing flashes the screen **solid magenta/white for `100 ms`** (`2–3 frames` in the 2K Interior camera) while writing a `MARK` row to SD — instant frame-accurate video sync!
