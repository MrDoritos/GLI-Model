# ESP32-S3 Telemetry Logger — Shopping List (BOM) & Build Plan

Target vehicle: **Mk5 VW Jetta GLI (2006–2008, 2.0T FSI BPY Tuned, VW 02Q 6MT, MED9.1 ECU, MK60 ABS)**  
Related guides: [`DATA_COLLECTION.md`](DATA_COLLECTION.md) · [`UNCERTAINTY_REPORT.md`](UNCERTAINTY_REPORT.md) · [`TRUTH_PIPELINE.md`](TRUTH_PIPELINE.md)

---

## 1. Shopping List (BOM)

**Estimated total:** **`~$100–$150 USD`** (quality breakouts, safe automotive power protection, zero splicing into the car harness).

| Qty | Category | Recommended Part | Est. Cost | Notes / Why This Part |
| :---: | --- | --- | ---: | --- |
| 1 | **MCU** | **ESP32-S3-DevKitC-1 (N16R8)** (`16 MB` Flash / `8 MB` PSRAM, dual USB-C) | `$12–$16` | Built-in **TWAI** (CAN 2.0B controller), dual-core `240 MHz`, PSRAM ring buffer prevents SD write stalls, Wi-Fi/BLE for wireless log pulls. |
| 1 | **CAN Transceiver** | **`Diymore SN65HVD230 (VP230)`** 4-pack *(selected; alt: `TJA1051T/3` w/ `VIO`)* | `$8–$12` | Native `3.3 V` straight to ESP32-S3 **TWAI** + yellow `120R` jumper (`ON` bench, `OFF` car — verify open w/ multimeter). Avoid non-`/3` `TJA1051T` (`5 V` `CRX` trap). |
| 1 | **Bus Termination** | **Onboard `120R` jumper** *(or SPST toggle + `120 Ω` resistor)* | `$0–$4` | **CRITICAL:** **`ON`** on workbench `MED9.1`, **`OFF`** in the car (`J533` / Mk5 bus already terminated). |
| 1 | **IMU (`400–500 Hz`)** | **`SparkFun Micro ISM330DHCX (Qwiic)`** *(selected — `I2C0` @ `400 kHz`)* | `~$28` | Genuine low-noise/low-drift 6-axis (`±16 g` / `±4000 dps`). `I2C`-only + **1 screw hole** — add a **Qwiic-to-jumper cable** and seat in a keyed pocket on the **dead-level center peanut bridge**. *(Alt if in stock: Adafruit `#4502` or SparkFun `SEN-19764` for SPI + 2–4 holes.)* |
| 1 | **GPS (`10 Hz`)** | **`SEQuRE M10-25Q`** (`25×25 mm` integrated patch + `PPS`) | `$15–$22` | Verified **`3D FIX` `hAcc = 1.1 m` @ `10 Hz`** (`ROM SPG 5.10 (7b202e)` / `HW 000A0000` / `PROTVER 34.10`). Leave `QMC5883L` disconnected initially; `UBX-MGA-DBD` / `MON-RF` return `0` frames on this board. |
| 1 | **GPS Housing / Cable** | **Small `PETG/ASA/ABS` windshield-corner pod + 4-wire run** | `$2–$5` | Integrated patch (no `SMA`/`U.FL` coax) — mount ceramic-side up at windshield corner, run `V/G/TX/RX` down to cupholder pod. |
| 1 | **SD Breakout** | **`3.3 V` MicroSD SPI breakout** (no `5 V`-only level shifter trap) | `$3–$6` | Shares SPI bus with IMU using a separate CS pin. |
| 1 | **SD Card** | **`32 GB` High-Endurance MicroSD** (SanDisk Max Endurance or Samsung PRO Endurance) | `$9–$12` | Rated for cabin heat extremes and continuous write cycles. |
| 1 | **Buck Converter** | **`9–36 V → 5 V` automotive buck** (Pololu `D24V10F5` or equivalent) | `$8–$12` | Handles starter cranking dips and alternator voltage (`14.4 V` nominal) cleanly. |
| 1 | **Power Protection** | **Inline `2 A` blade/glass fuse holder + `2 A` fuse**, **`SMBJ18A` TVS diode**, **`SS34` Schottky diode** | `$4–$6` | Protects against load-dump spikes, shorts, and accidental reverse polarity. |
| 1 | **OBD-II Cable** | **J1962 16-pin male pigtail (`1–1.5 m`)** | `$8–$12` | Pins **`6` (`CAN-H`)**, **`14` (`CAN-L`)**, **`16` (`+12 V`)**, **`4/5` (`GND`)** — non-intrusive via `J533` gateway. |
| 1 | **Enclosure** | **Rigid ABS or aluminum Hammond-style project box** (`~90×60×35 mm`+) | `$6–$10` | Keeps IMU rigidly coupled with zero plastic flex/rattle. |
| 1 | **Controls & Hardware** | **Momentary mark/sync button**, **dual-color or RGB LED + `330 Ω` resistors**, `22–24 AWG` silicone wire, heat-shrink, zip ties, `3M VHB` tape / `M4` mounting bolts | `$4–$8` | Visual status (`CAN OK`, `GPS 3D`, `SD LOG`) + manual event markers. |

### Optional / Nice-to-Have Extras
- **Spare bench breadboard + Dupont jumper kit (`~$8`)** for Phase A/B desk bring-up.
- **Logic analyzer (`$10–$15` 24 MHz Saleae clone)** for passively inspecting **VW TP 2.0** or SPI timing if needed.
- **Short right-angle OBD-II extension** if you want the cable tucked tightly above the driver's left kick panel.

---

## 2. Mk5 GLI Mounting Plan

1. **Main Logger Pod + `SparkFun Micro ISM330DHCX` IMU**
   - **Active cupholder mount:** Rigid closed-ring **ABS** insert (`logger/cad/`) resting strictly on the tapered Mk5 GLI twin cupholder sidewalls (poured silicone strips in outer pockets, zero bottoming out). Hard-mount the `ISM330DHCX` **dead-level in a keyed pocket on the central peanut bridge** (prevents pivoting around its single screw hole); keep the **rear cup free** and mount the **OLED flat/horizon-level** over the front cup.
   - **Hidden alternative:** Bolted flat **under the passenger or driver seat** to the steel seat-rail crossmember/floorpan. Record `(Δx, Δy, Δz)` offset from CG in `session_notes.txt` for software lever-arm correction.
   - **Mounting:** Rigid ABS bracket or heavy-duty `3M VHB` on bare structural metal/floor — **avoid** glovebox lids, dash plastic, foam padding, seat pockets, or suction cups.
   - **Orientation:** Align IMU `+X / +Y / +Z` square with car forward / left / up (keep the `15 s` level stationary startup window to remove residual tilt).
2. **`SEQuRE M10-25Q` GPS Puck**
   - Mount **ceramic patch UP** at the far **base corner of the windshield/dash** (at A-pillar, in a **PETG/ASA/ABS** clip/housing — never PLA). Run **4 thin wires (`V, G, TX, RX`)** down A-pillar trim to the cupholder pod.
3. **OBD-II Cable**
   - Plugs into the **pink J1962 port** above the driver's left dead pedal. Zip-tie high behind the lower knee bolster well clear of clutch/brake pedal travel.
4. **Mark Button & Status LED**
   - Near the shift boot / cupholder for quick status checks before rolling.

---

## 3. Phased Bring-Up Checklist

- [ ] **Phase A — Desk Sensor Bring-Up (USB power):** Confirm `ISM330DHCX` at `400–500 Hz` (`I2C0` @ `400 kHz`), `SEQuRE M10-25Q` at `10 Hz` (`UART1`, `Automotive` mode, `UBX-NAV-PVT`, `115200` baud), MicroSD solo on `SPI3` via Core 1 → **PSRAM ring buffer** → Core 0 flush with one shared `esp_timer_get_time()` microsecond clock.
- [ ] **Phase B — Workbench `MED9.1` ECU (`120 Ω` switch = `ON`):**
  - [ ] Start in `TWAI_MODE_LISTEN_ONLY` at `500 kbps` and confirm zero bus errors.
  - [ ] Poll standard OBD-II (`ISO 15765-4`, `0x7DF`/`0x7E0` → `0x7E8`): RPM, Speed, MAF, Throttle, MAP, Timing, IAT, Pedal.
  - [ ] Passively sniff VCDS reading `01-Engine` blocks (`002`, `115`, `118`) to record exact **VW TP 2.0 (`0x200`) + KWP2000** handshake & byte scaling.
- [ ] **Phase C — Firmware & Pipeline Hookup:**
  - [ ] Automatic `15 s` stationary level-calibration window at run start/end.
  - [ ] Optional parked Wi-Fi AP download mode so logs pull wirelessly.
  - [ ] Convert logger files into [`data/observations.jsonl`](data/observations.jsonl) and re-run `python3 tools/fit_vehicle_truth.py`.
- [ ] **Phase D — First In-Car Deploy (`120 Ω` switch = `OFF`!):**
  - [ ] Confirm **zero dash faults** via OBD-II / `J533` gateway.
  - [ ] Add `03-ABS` (`MK60`) polling: `001` (4× wheel speeds), `004` (`G85` / `G200` / `G202`), `005` (`G201` brake pressure).
  - [ ] Run prioritized tests: bi-directional coastdown, speed-bump ring-down, and closed-pad skidpad/braking.

> **Pre-plug safety check:** Verify the `120 Ω` termination switch is **`OFF`** and the inline **`2 A` fuse** is installed right at OBD-II pin `16` before plugging into the car.
