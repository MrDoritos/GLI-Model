# Polling Strategy & Bandwidth Allocation — Mk5 GLI Data Logger

Design rationale for balancing the **`~33 Hz` VW TP 2.0 wire limit** against the signals needed to calibrate the Mk5 VW Jetta GLI (`2.0T FSI BPY`, `MED9.1`) physics simulation alongside a **`500 Hz` IMU** and future **`10 Hz` GPS**.

---

## 1. Measured Hardware Bandwidth (`ESP32-S3` + `MCP2515` + `MED9.1`)

- **TP 2.0 Turbo Mode (`83 03 00 FF 00 FF 00`):** **`~29–30 ms`** round-trip per measuring-block query → **`~33–34 Hz` total** across all `01-Engine` groups.
- **Flat round-robin penalty:** Polling `N` groups equally gives `33 / N` Hz each:
  - `3` groups → `~11 Hz` each
  - `6` groups → `~5.5 Hz` each
  - `8` groups → `~4.1 Hz` each (too slow for spool transients, lift-bleed, and shift cuts)
- **Why `03-ABS` (`MK60`) is deferred for now:**
  - Switching/maintaining dual diagnostic controllers across `J533` adds complexity without live car verification yet.
  - Combined with **`500 Hz` IMU + `10 Hz` GPS**, `01-Engine` alone captures almost everything needed for baseline calibration (`mass`, `Cd/Crr`, `engineBrake`, `boost/spool/bleed`, `MAF/torque`, `springs/dampers`, `roll/pitch`, `tire μ`, `braking torque`).
  - `03-ABS` (`001` 4× wheel speeds, `004` `G85`/`G200`/`G202`, `005` `G201` brake pressure) is saved for dedicated closed-pad braking/skidpad sessions later.

---

## 2. What Can Be Extrapolated vs. What Needs High Rate

| Extrapolation Class | Channels | Dynamics / Bandwidth | Polling Strategy |
| --- | --- | --- | --- |
| **Redundant / already covered** | `RPM`, `Actual Boost` (duplicated across `002/003/054/115/118`), `Vehicle Speed` (`GPS` + `IMU` integration + `RPM × gear × r_eff`, verified within `±1.8 mm`) | — | Never spend extra CAN slots just for duplicates or speed |
| **Slow — safely extrapolated** | `118` (`IAT`), `004` (`Coolant` / `Battery V`), `032` (`LTFT`), `106` (`LPFP`), `113` (`Baro`) | Seconds to minutes | **`0.3–0.5 Hz`** (every `2–3 s`) — negligible interpolation error |
| **Fast — cannot extrapolate** | **`115`** (`Spec vs Act Boost`), **`002`** (`MAF / Load / Inj`), **`054`** (`Pedal G79 / Throttle G187`) | `50–300 ms` transients (K03 spool, DV lift, shift cuts) | **`~10 Hz` each** (`~30 Hz` total) |
| **Event-driven / tuning** | **`020`** (`Knock`), **`003`** (`Timing`), **`014–016`** (`Misfires`), **`031`** (`Lambda`) | Sharp spikes under load | Slow carousel normally; manual locked preset when tuning |

> **Note on `118` (`N75`):** `IAT` changes slowly, while `N75` duty moves rapidly. During normal drives `118` runs in the slow carousel; when specifically tuning/troubleshooting boost control, switch to the manual **Boost** preset (`002, 115, 118` @ `11 Hz` each).

---

## 3. Why Core Fast + Slow Carousel Beats Alternatives

| Strategy | Pros | Cons | Verdict |
| --- | --- | --- | --- |
| **Random selection at boot** | Diverse dataset across drives | Risks missing key channels (`115`/`054`) on a great pull or rare stumble | Not recommended |
| **Equal rotation while driving** | Uniform coverage | Drops `115`/`054` to `~3–4 Hz`, blurring spool and shift-cut edges | Not recommended |
| **Core Fast + Slow Carousel** | Crisp `~10 Hz` dynamic truth **plus** full context coverage every `~2.3 s` | Slightly trims core from `11 Hz` → `10 Hz` | **Default boot mode** |
| **Manual Locked Presets** | Full `33 Hz` focused on chosen groups (`Boost`, `Timing/Knock`, `Fuel/HPFP`) | Requires toggling when changing test type | **Available 1-tap in UI** |

---

## 4. Default Boot Configuration

1. **FAST Core (`~30 Hz` budget → `~10 Hz` per group):**
   - **`002`** (`RPM`, `Load %`, `Inj ms`, `MAF g/s`)
   - **`054`** (`RPM`, `Load %`, `Pedal G79 %`, `Throttle G187 %`)
   - **`115`** (`RPM`, `Load %`, `Spec Boost mbar`, `Act Boost mbar`)
2. **SLOW Background Carousel (`~3 Hz` budget — 1 poll every `333 ms`):**
   - Deterministically cycles through **`[118, 004, 003, 020, 032, 106, 113]`** (skipping any group already in the active core list).
   - Every slow/health/context channel logs once every **`~2.3 seconds`** automatically with zero manual switching.
3. **Manual Override (Phone Web UI at `http://gli.log` / `192.168.4.1`):**
   - Toggle **Auto Slow Carousel** `OFF` to dedicate all `33 Hz` strictly to your selected `1–6` groups / browser `localStorage` presets.
   - **Fuel-trim diagnostic preset:** Lock **`002 + 031 + 032 + 230`** (MAF/inj, lambda, LTFT idle/partial, HPFP rail spec vs actual) to isolate the `+19.5%` partial-load lean trim observed in `LOG_0029.CSV`.

---

## 5. Future Expansion Path

- **Stage 2 (`10 Hz` GPS + `ISM330DHCX` 6-axis IMU — LIVE & VERIFIED):** Active via **`M10-25Q` (`10 Hz` + `GPIO42` `1 PPS`, `+8.958 ppm`)** and **`ISM330DHCX` `INT1` DRDY (`441 Hz`)** with zero CAN bus cost.
- **Closed-pad `03-ABS` (`MK60`):** Add dedicated single-controller ABS profiles (`001` 4× wheel speeds, `004` `G85` steering angle, `005` `G201` brake pressure) for threshold braking and skidpad days.
- **Dedicated `SPI3` MicroSD (COMPLETE):** Moving CAN to internal **`TWAI` + `VP230`** freed `SPI3` solely for MicroSD — `LOG_0029.CSV` logged `215,787` rows (`451.2 s`) with **`0` drops and `0` seq gaps**.
- **Long-term (`50–100 Hz` zero-poll):** Passive listener on the powertrain CAN bus (`0x280`, `0x4A0`/`0x5A0`) if ultra-high-rate wheel speeds/steering/torque are ever needed.
