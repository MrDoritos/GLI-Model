# Stage 1 / Stage 2 Wiring, Pinout & Electrical Safety Guide

Hardware target: **ESP32-S3-WROOM-1-N16R8** (`16 MB` Flash, `8 MB` Octal PSRAM, **ESP-IDF 6.0**, FW `1.1-stg2`).

> [!CAUTION]
> **The ESP32-S3 is strictly `3.3 V` logic — its GPIOs are NOT `5 V` tolerant.**
> Never feed raw `12 V` battery power to `AMS1117` or `TLV1117LV` (`5.5 V` max input!), and verify `MISO`/`INT` levels whenever using `5 V` parts (legacy `MCP2515`).

---

## 0. Master ESP32-S3-N16R8 Pin Enumeration (Quick Workbench Sheet)

| GPIO | Bus / Domain | Active / Stage 1 | Stage 2 Migration | Notes / Level Check |
| --- | --- | --- | --- | --- |
| **`GPIO1`** | Control | **Mark / Page Button** | Same | Active LOW to `GND` (internal pull-up) |
| **`GPIO2`** | Control | Status LED *(optional)* | Same | `330 Ω` series resistor |
| **`GPIO4`** | **`I2C0` `SDA`** | **`ADXL345` `SDA`** (`0x53`) | **`ISM330DHCX` `SDA`** (`0x6A`/`0x6B`) + **`QMC5883L` `SDA`** (`0x0D`)* | Shared `3.3 V` I2C @ `400 kHz` (zero address conflict!) |
| **`GPIO5`** | **`I2C0` `SCL`** | **`ADXL345` `SCL`** (`0x53`) | **`ISM330DHCX` `SCL`** (`0x6A`/`0x6B`) + **`QMC5883L` `SCL`** (`0x0D`)* | Shared `3.3 V` I2C @ `400 kHz` |
| **`GPIO6`** | **`I2C0` DRDY** | `ADXL345` `INT1` *(opt.)* | **`ISM330DHCX` `INT1`** *(active)* | Rising-edge `441 Hz` pulsed DRDY (pull-down, 10 ms poll fallback) |
| **`GPIO7`** | **`SPI3` `CS`** | **`MicroSD` `CS`** | **`MicroSD` `CS`** *(solo on `SPI3`)* | Active LOW |
| **`GPIO8`** | **`SPI2` `RST`** | **`SSD1351` OLED `RST`** | Same | Hardware reset |
| **`GPIO9`** | **`SPI2` `DC`** | **`SSD1351` OLED `DC`** | Same | Data / Command |
| **`GPIO10`** | **`SPI2` `CS`** | **`SSD1351` OLED `CS`** | Same | Active LOW |
| **`GPIO11`** | **`SPI2` `MOSI`** | **`SSD1351` OLED `DIN`** | Same | Write-only @ `20 MHz` |
| **`GPIO12`** | **`SPI2` `SCLK`** | **`SSD1351` OLED `CLK`** | Same | `20 MHz` |
| **`GPIO15`** | **`SPI3` `MOSI`** | **`MicroSD` `DI`** (+ legacy `MCP2515` `SI`) | **`MicroSD` `DI`** *(solo)* | `10 MHz` |
| **`GPIO16`** | **`SPI3` `MISO`** | **`MicroSD` `DO`** (+ legacy `MCP2515` `SO`) | **`MicroSD` `DO`** *(solo)* | `3.3 V` *(1k/2k divider only if legacy 5V `MCP2515`)* |
| **`GPIO17`** | **`SPI3` `SCLK`** | **`MicroSD` `SCK`** (+ legacy `MCP2515` `SCK`) | **`MicroSD` `SCK`** *(solo)* | `10 MHz` |
| **`GPIO18`** | **CAN / `TWAI`** | **`TWAI_TX` → `VP230` `TX`** *(legacy: `MCP2515` `CS`)* | Same (`CAN_USE_TWAI=1`) | Native `3.3 V` (`500 kbps`) |
| **`GPIO21`** | **CAN / `TWAI`** | **`TWAI_RX` ← `VP230` `RX`** *(legacy: `MCP2515` `INT`)* | Same (`CAN_USE_TWAI=1`) | Native `3.3 V` *(1k/2k divider only if legacy 5V `MCP2515`)* |
| **`GPIO38`** | **`UART1` `TX`** | **`M10-25Q` GPS `RX`** (`115200`) | Same | Cross-wired `ESP TX → GPS RX` (`3.3 V`) |
| **`GPIO39`** | **`UART1` `RX`** | **`M10-25Q` GPS `TX`** (`115200`) | Same | Cross-wired `ESP RX ← GPS TX` (`3.3 V`) |
| **`GPIO40`** | Spare | *Unassigned* | Spare / alt `TWAI_TX` | Available (e.g., buzzer / extra button) |
| **`GPIO41`** | Spare | *Unassigned* | Spare / alt `TWAI_RX` | Available |
| **`GPIO42`** | **GPS `PPS`** | **`M10-25Q` `TIMEPULSE`** *(active)* | **1PPS falling-edge input** (`GPIO_INTR_NEGEDGE`) | High-Z (`gpio_reset_pin(42)`); verified `1,000,009 ± 1 µs` |

*\*`QMC5883L` magnetometer note: shares `I2C0` (`GPIO4/5`, `0x0D`) with zero address conflict against `ADXL345` (`0x53`) or `ISM330DHCX` (`0x6A`/`0x6B`). Check two gotchas before connecting from the windshield-corner GPS puck: (1) verify its `SDA/SCL` pull-ups are to **`3.3 V`** (not `5 V`!), and (2) long wire runs (`>30–50 cm`) add capacitance that can degrade `400 kHz` I2C (if flaky, drop `I2C` to `100 kHz` or add `2.2 kΩ` pull-ups at `3.3 V`). Keep in mind cabin steel/heater ducts distort compass readings until hard/soft-iron calibrated.*

**Reserved — DO NOT USE on `ESP32-S3-N16R8`:**
- **`GPIO0`, `GPIO3`, `GPIO45`, `GPIO46`** — boot/strapping pins
- **`GPIO19`, `GPIO20`** — native USB D−/D+ (`/dev/ttyACM0`)
- **`GPIO26–GPIO37`** — internal Octal Flash / `8 MB` Octal PSRAM
- **`GPIO43`, `GPIO44`** — UART0 console

**IMU Migration Summary (`I2C0` — pin-for-pin drop-in!):**
- `ADXL345` (`0x53`, 3-axis accel only) → **`SparkFun Micro ISM330DHCX (Qwiic)`** (`0x6A`/`0x6B`, 6-axis accel + gyro, `3.3 V` `I2C`-only).
- Exact same pins (`3V3`, `GND`, `GPIO4 SDA`, `GPIO5 SCL`, opt. `GPIO6 INT1`); **no SPI/harness changes**. You can even wire both in parallel briefly on `I2C0` (`0x53` vs `0x6A/6B`) for side-by-side bench validation.

---

## 1. Bus Architecture (Minimizing SPI Contention)

Separating high-bandwidth display writes, slow polled I2C accel reads, and CAN/SD transfers keeps frame rates smooth and eliminates bus stalls:

| Bus | Device(s) | Speed | Why Assigned Here |
| --- | --- | --- | --- |
| **`I2C0`** | `ADXL345` (`0x53`) | `400 kHz` | Leaves SPI buses clear; easily sustains `400 Hz` accel sampling (`INT1` data-ready). |
| **`SPI2 (FSPI)`** | **Waveshare 1.5" RGB (`128×128`)** | `20 MHz`* | Write-only DMA push (`no MISO`!). Zero contention with SD writes or CAN interrupts. |
| **`SPI3 (HSPI)`** | **`MCP2515` + `MicroSD`** | `8–10 MHz` | Shares one SPI host with separate `CS` pins. *Check SD `MISO` tri-state behavior (Section 4).* |

*\*Start `SSD1351` at `10 MHz`, then bump to `20 MHz` once stable (datasheet max is ~20 MHz).*

---

## 2. Recommended ESP32-S3-WROOM-1 Pinout

Chosen specifically to **avoid**:
- Strapping pins: `GPIO0`, `GPIO3`, `GPIO45`, `GPIO46`
- Native USB D−/D+: `GPIO19`, `GPIO20`
- UART0 console: `GPIO43`, `GPIO44`
- Octal Flash/PSRAM (on `N16R8` / `R8` variants): `GPIO26–GPIO37`

### `I2C0` — `ADXL345` (3.3 V)
| ESP32-S3 Pin | ADXL345 Pin | Notes |
| --- | --- | --- |
| `3V3` | `VCC` | Strictly `3.3 V` |
| `GND` | `GND` | Common ground |
| `GPIO4` | `SDA` | `4.7 kΩ` pull-up usually onboard |
| `GPIO5` | `SCL` | `4.7 kΩ` pull-up usually onboard |
| `GPIO6` | `INT1` | Optional (recommended for jitter-free `400 Hz` DRDY) |
| `3V3` | `CS` | **Tie `CS` HIGH** to force I2C mode |
| `GND` | `SDO / ALT` | Selects I2C address `0x53` (`HIGH` = `0x1D`) |

### `SPI2 (FSPI)` — Waveshare 1.5" 128×128 RGB OLED (`SSD1351`)
| ESP32-S3 Pin | Waveshare Pin | Notes |
| --- | --- | --- |
| `3V3` *(or `5V`)* | `VCC` | Check module sticker: Waveshare 1.5" RGB OLED accepts `3.3–5 V` (onboard regulator). Use `3.3 V` only if jumper/board supports it; `5 V` gives full brightness cleanly and inputs are `3.3 V` compatible on Waveshare's translator. |
| `GND` | `GND` | Common ground |
| `GPIO11` | `DIN` (`MOSI`) | Write-only display data |
| `GPIO12` | `CLK` (`SCLK`) | `10–20 MHz` |
| `GPIO10` | `CS` | Display chip select |
| `GPIO9` | `DC` | Data / Command select |
| `GPIO8` | `RST` | Hardware reset |

### `SPI3 (HSPI)` — `MCP2515` CAN + `MicroSD` Breakout
| ESP32-S3 Pin | MCP2515 Pin | MicroSD Pin | Notes |
| --- | --- | --- | --- |
| `GPIO15` | `SI` (`MOSI`) | `MOSI` / `DI` | Shared MOSI |
| `GPIO16` | `SO` (`MISO`) | `MISO` / `DO` | **⚠️ Divide `MCP2515 SO` `5 V → 3.3 V` if running at `5 V`!** |
| `GPIO17` | `SCK` | `SCK` / `CLK` | Shared clock (`8–10 MHz`) |
| `GPIO18` | `CS` | — | CAN chip select (active LOW) |
| `GPIO21` | `INT` | — | **⚠️ Divide `MCP2515 INT` `5 V → 3.3 V` if running at `5 V`!** |
| `GPIO7` | — | `CS` | SD chip select (active LOW) |

### Controls & Future Stage 2 Spare Pins
| ESP32-S3 Pin | Function | Notes |
| --- | --- | --- |
| `GPIO1` | **Mark / Page Button** | Wire to `GND` (uses internal pull-up): short press = cycle screen, long/double press = sync mark |
| `GPIO2` | **Status LED** *(optional)* | `330 Ω` series resistor (or use on-screen indicator) |
| `GPIO38 / 39` | Reserved for Stage 2 **`SEQuRE M10-25Q` GPS** `UART1` (`TX/RX`) | Keep uncommitted in Stage 1 (see Section 7) |
| `GPIO40 / 41 / 42` | Spare (`GPIO42`: optional GPS `PPS`) | `GPIO40/41` available for buzzer or alt `TWAI` (`VP230` / `TJA1051T/3`) |

---

## 3. Critical `MCP2515` Gotchas

1. **`5 V` vs `3.3 V` Transceiver Trap (Most Common Blue Module)**
   - Typical blue `MCP2515` modules pair `MCP2515` with a **`TJA1050`** transceiver, which requires **`VCC = 5 V`** to drive valid CAN bus levels.
   - At `VCC = 5 V`, **`SO (MISO)` and `INT` output `5 V`!**
   - **Safe fix:** Add a simple resistor divider on **`SO`** and **`INT`** before entering the ESP32-S3:
     - `MCP2515 SO ──[1 kΩ]──┬──> GPIO16` (and `[2 kΩ]` to `GND` → `3.33 V`)
     - `MCP2515 INT ─[1 kΩ]──┬──> GPIO21` (and `[2 kΩ]` to `GND` → `3.33 V`)
   - *(Note: `1 kΩ / 2 kΩ` keeps edges crisp at `8–10 MHz` SPI. **Your module is NOT yet `3.3 V`-modded** — keep these dividers installed until you perform the split-rail mod!)*
2. **Crystal Frequency (`8 MHz` — Locked)**
   - Your board uses an **`8 MHz`** crystal → configure **`MCP_8MHZ`** (`500 kbps` bit timing = `8 TQ/bit` @ `BRP = 0`: `CNF1 = 0x00`, `CNF2 = 0x90`, `CNF3 = 0x02` — double-check with `LISTEN_ONLY` against the bench `MED9.1`!).
3. **`120 Ω` Termination Jumper (`J1`)**
   - **Workbench `MED9.1`:** **`ON`** (closed) if no other terminator is present.
   - **In the Mk5 GLI (`J1962`):** **`OFF`** (open)! The car's `J533` CAN bus is already properly terminated.

---

## 4. MicroSD `MISO` Tri-State Check

Some inexpensive blue/black MicroSD breakouts tie the `LVC125A` output-enable incorrectly so `MISO` stays driven even when `CS` is HIGH, **breaking `MCP2515` reads** on the same SPI bus.

**2-minute bench test:**
1. Initialize **only** `MCP2515` + read bus/register OK with SD card **unplugged**.
2. Plug the SD module onto `SPI3` (with `GPIO7` held `HIGH`), re-run the `MCP2515` register read.
3. If `MCP2515` suddenly returns `0x00` or `0xFF`, the SD breakout is holding `MISO`.
   - **Workaround A (simplest):** Move `SD Card` to **`SD_MMC` 1-bit mode** or soft-rework the `LVC125A` OE pin to `CS`.
   - **Workaround B (zero soldering):** Put **`MCP2515` on `SPI2` alongside the display?** No — display needs `MOSI/SCLK` only, so swap **`SD` → `SPI2` (no, display is write-only!)**:
     - Actually **YES!** Since the Waveshare display does **not** use `MISO`, you can share **`SPI2` (`MOSI`/`SCLK`) between `Display` + `SD Card`** (SD owns `MISO` exclusively!) and keep **`MCP2515` completely alone on `SPI3`**! *(Downside: display frame pushes wait briefly during SD writes, which at `10–20 MHz` is `< 2 ms` per partial dirty-rect redraw — still super smooth!)*

Keep **Workaround B** ready in your pocket if your SD breakout fails the `MISO` test.

---

## 5. `AMS1117` (Installed) / `TLV1117LV` (Spare) Power Supply Notes

> [!WARNING]
> **The ESP32-S3 board currently uses `AMS1117-33`. Your spare `TLV1117LV` (low-voltage, low-dropout) variant has `V_in max = 5.5 V` ONLY!**
> Do **not** install `TLV1117LV` if `V_in` can ever exceed `5.5 V` (raw `12–14.4 V` car battery or a `9 V` supply will **instantly destroy it**).

1. **`TLV1117LV` swap (optional, strictly on a regulated `5 V` rail):**
   - Input: regulated **`5.0 V` USB** (keep `V_in ≤ 5.25 V`, add `10 µF` ceramic/tantalum caps on input & output per datasheet).
   - Dropout is much lower than standard `1117` (`~0.4–0.5 V` typical vs `1.2 V`), and dissipation at `350 mA` is only `(5.0 − 3.3) × 0.35 ≈ 0.6 W` — runs cool inside the cupholder pod.
2. **Never feed raw car `12–14.4 V` directly to ANY linear `3.3 V` regulator:**
   - Automotive load-dump transients can exceed `40 V`.
3. **Clean Stage 1 Power Plan (using parts you already have):**
   - **Bench testing:** `5 V` USB power into DevKit `USB` or `5V` pin.
   - **First in-car test:** Power the cupholder pod from a **`12 V → 5 V` USB cigarette-lighter adapter** (`2 A` rated), keeping OBD-II pin `16` unconnected for now.
   - **Permanent harness (Stage 2):** Add the inline **`2 A` fuse + `SMBJ18A` TVS + `SS34` Schottky + `9–36 V → 5 V` buck** from [`../simulation/ESP32_LOGGER_BOM.md`](../simulation/ESP32_LOGGER_BOM.md).

---

## 6. OBD-II Male + Female Pass-Through Pigtail Harness

Wiring male + female J1962 pigtails straight through lets you plug **VCDS or another scanner inline** while the logger listens or polls!

```text
Car J1962 (pink) ──[ Male Pigtail ]──┬──[ Female Pigtail ]──> VCDS / Scanner (optional)
                                     │
                                     ├── Pin 6  (CAN-H) ────> MCP2515 H
                                     ├── Pin 14 (CAN-L) ────> MCP2515 L
                                     ├── Pin 4/5 (GND)  ────> Common GND
                                     └── Pin 16 (+12V)  ────> [2A Fuse] -> Stage 2 Buck (leave open in Stage 1 USB test!)
```

- **Twist `CAN-H` and `CAN-L` tightly** (`~1 twist per cm`) and keep the stub to the `MCP2515` short (`< 15 cm` from the pass-through splice).
- Always double-check continuity & pin numbers on the pigtail **wire colors never match standard assumptions**!

---

## 7. Stage 2 Migration Wiring (`TWAI` + `VP230` + `ISM330DHCX` + `SEQuRE M10-25Q`)

When upgrading from Stage 1 to Stage 2, the core display, SD, and button pins stay **identical** — only CAN, IMU, and GPS change:

### Stage 2 Bus Summary (Zero Shared-SPI Contention!)
| Bus | Device | Pins | Speed / Mode | Change vs. Stage 1 |
| --- | --- | --- | --- | --- |
| **`I2C0`** | **`SparkFun Micro ISM330DHCX (Qwiic)`** (`0x6A`/`0x6B`) | `GPIO4 SDA`, `GPIO5 SCL`, `GPIO6 INT1` (opt.) | `400 kHz` (`400–500 Hz` ODR) | Replaces `ADXL345` (`0x53`); **I2C-only**, native `3.3 V`. Can briefly coexist on `I2C0` for bench comparison (`0x6A/6B` vs `0x53`). |
| **`TWAI`** *(internal CAN)* | **`Diymore SN65HVD230 (VP230)`** (`3.3 V`) | **`GPIO18 TX`**, **`GPIO21 RX`** *(alt: `GPIO40/41` if dual-testing)* | `500 kbps` | **Retires `MCP2515`!** Native `3.3 V` — **no `1 kΩ / 2 kΩ` dividers**. |
| **`UART1`** | **`SEQuRE M10-25Q`** (`25×25 mm` patch) | **`GPIO38 TX → GPS RX`**, **`GPIO39 RX ← GPS TX`**, `GPIO42 PPS` (opt.) | `115200` baud (`10 Hz` `UBX-NAV-PVT`) | New! Leave `QMC5883L` `SCL/SDA` pads **disconnected** initially. |
| **`SPI2 (FSPI)`** | **Waveshare 1.5" `SSD1351` OLED** | `GPIO11/12/10/9/8` | `20 MHz` | Unchanged (mounted horizon-level in front cup). |
| **`SPI3 (HSPI)`** | **`MicroSD` (`32 GB` High-Endurance)** | `GPIO15/16/17/7` | `10 MHz` | **Now completely solo** (no `MCP2515` bus sharing or mux stalls!). |
| **Controls** | Mark/Page button, Status LED (opt.) | `GPIO1`, `GPIO2` | Active LOW | Unchanged. |

> *Still keeps `GPIO26–37` (Octal Flash/PSRAM), `GPIO0/3/45/46` (strapping), `GPIO19/20` (native USB), and `GPIO43/44` (UART0 console) completely free.*

### Stage 2 Module-Specific Wiring & Gotchas

#### A. `Diymore SN65HVD230 (VP230)` CAN Transceiver (`3.3 V`)
| ESP32-S3 Pin | `VP230` Pin | Notes |
| --- | --- | --- |
| `3V3` | `3.3V` | **Strictly `3.3 V`** (`DC 3.0–3.6 V`) |
| `GND` | `GND` | Common ground with car OBD-II pin `4/5` |
| `GPIO18` *(TWAI TX)* | `TX` *(or `CTX`)* | Verify silkscreen (`TX` = driver input from ESP32) |
| `GPIO21` *(TWAI RX)* | `RX` *(or `CRX`)* | Verify silkscreen (`RX` = receiver output to ESP32) |
| — | `CANH` / `CANL` | Twisted pair to OBD-II pins **`6` (`CAN-H`)** and **`14` (`CAN-L`)** |

- **`120R` yellow jumper:** **`ON`** on bench `MED9.1`, **`OFF`** in the Mk5 GLI (`J533` already terminated). *Multimeter check before first plug-in:* verify removing the jumper reads **open circuit** across `CANH`/`CANL` (some cheap boards bypass the jumper).
- **Why not `GODIYMODULES TJA1051T` (non-`/3`)?** That purple module lacks a `VIO` pin, so `CRX` outputs **`5 V`** (needs `1 kΩ / 2 kΩ` divider + tying `S → GND` + SMD `120 Ω` check). Stick with native `3.3 V` `VP230` (or a true `TJA1051T/3` with `VIO = 3.3 V`).
- **Bench QA:** Budget `VP230` 4-packs occasionally ship a flaky clone — verify clean `500 kbps` RX/TX on the bench `MED9.1` first.

#### B. `SparkFun Micro ISM330DHCX (Qwiic)` (`6-axis IMU`, `3.3 V`)
| ESP32-S3 Pin | Qwiic Wire / Pad | Notes |
| --- | --- | --- |
| `3V3` | Red (`3.3V`) | `1.71–3.6 V` — strictly `3.3 V` |
| `GND` | Black (`GND`) | Common ground |
| `GPIO4` | Blue (`SDA`) | `I2C0` @ `400 kHz` (14-byte burst ≈ `0.4 ms` → supports `400–500 Hz`) |
| `GPIO5` | Yellow (`SCL`) | `I2C0` @ `400 kHz` |
| `GPIO6` | `INT1` solder pad | **Active (`441 Hz` DRDY):** `DRDY_PULSE_CFG=0x80`, `INT1_CTRL=0x01`, rising edge + pull-down |

- **Mechanical lock (single mounting hole!):** The Micro board has only **1 screw hole** — seat it squarely inside a **tight keyed pocket on the dead-level center peanut bridge** (hard-mounted, no foam under the IMU) so it cannot pivot under braking/cornering G-loads.
- **Note:** This board is **`I2C`-only** (no SPI pins). Keep wire runs short (`< 10 cm`) to minimize noise.

#### C. `SEQuRE M10-25Q` (`10 Hz` GNSS, integrated `25×25 mm` patch)
| ESP32-S3 Pin | `M10-25Q` Pad / JST | Notes |
| --- | --- | --- |
| `5V` *(verify board spec)* | `V` (`3.3–5.5 V`*) | Regulated `5 V` from USB/buck (**never raw `12 V`!**) |
| `GND` | `G` (`GND`) | Common ground |
| `GPIO38` *(UART1 TX)* | `RX` (`R`) | Cross-wired! Sends `UBX-CFG-VALSET` at boot |
| `GPIO39` *(UART1 RX)* | `TX` (`T`) | Cross-wired! Receives `10 Hz` `UBX-NAV-PVT` |
| `GPIO42` | `TIMEPULSE` pad (active-LOW) | **Active (`GPIO_INTR_NEGEDGE`, high-Z):** verified `1,000,009 ± 1 µs` (`+8.958 ppm` in `LOG_0029.CSV`). *Trap:* do **not** tap the LED anode/resistor side (stays ~`3.0–3.3 V`); solder to the pulled-down `TIMEPULSE` pad. |
| `GPIO4` / `GPIO5` *(opt.)* | `SDA` / `SCL` (`QMC5883L`) | Shares **`I2C0`** (`0x0D` — no conflict with `0x53` or `0x6A`/`0x6B`); verify **`3.3 V` pull-ups** & check capacitance on long windshield wire runs |

*\*Confirm the listing/silkscreen voltage range (`3.3–5.5 V` typical; onboard LDO feeds the M10). If a `3.3 V`-only header is marked, feed strictly from `3V3`.*
- **Mounting:** Place **ceramic patch UP** at the front windshield corner / dash (in **PETG/ASA/ABS**, never PLA) and run **4 thin wires (`V, G, TX, RX`)** down to the cupholder pod.
- **Boot config in firmware:** Send `UBX-CFG-VALSET` to lock **`Automotive` dynamic model**, **`10 Hz` (`100 ms`)**, **`115200` baud**, binary **`UBX-NAV-PVT`**, `GPS + GAL + BDS + GLO + SBAS` (`QZSS` off), and **`CFG-ANA-ENABLE=1`**.
- **Verified hardware notes (`MON-VER`):** Reports **`SW='ROM SPG 5.10 (7b202e)'`**, **`HW='000A0000'`**, **`PROTVER=34.10`** (`GPS;GLO;GAL;BDS;SBAS;QZSS`). Verified **`3D FIX` (`6–7` sats used / `13–17` tracked, `hAcc = 1.1 m`, `10 Hz`, UTC `v=0x07`)**.
- **Quirk (do not rely on `MGA-DBD` / `MON-RF`):** This module returns generic `UBX-ACK-ACK` on `0x01/0x35`, `0x0A/0x38` (`MON-RF`), and `0x13/0x80` (`MGA-DBD`), with **`0` data frames** returned for `MON-RF` and `MGA-DBD`. `UBX-MGA-DBD` NVS caching was intentionally removed; BBR preserves hot-start lock across brief reboots (`< 2 s` lock verified).
- **Cold USB power-on note (`DevKitC-1` clone):** With all peripherals loaded, `app_main()` occasionally waits for a manual `RESET` on cold plug-in (undersized `EN` RC delay; optional hardware fix: `1–10 µF` cap `EN → GND`). Firmware runs a one-shot `SSD1351` reset + re-init at `~2.8 s` post-boot so the OLED recovers cleanly once running.

### Stage 2 Hardwired Automotive Power (`OBD-II Pin 16`, Optional Permanent Install)
```text
OBD-II Pin 16 (+12 V) ──[ 2 A Fuse ]──[ SS34 Schottky ]──┬──[ 9–36 V -> 5 V Buck ]──> ESP32 5V (and M10-25Q if 5 V-rated)
                                                         │
                                                    [ SMBJ18A TVS ]
                                                         │
                                                        GND (OBD-II Pin 4/5)
```
- **Never** connect OBD-II `+12 V` directly to `AMS1117` or `TLV1117LV` (`5.5 V` max!). Keep Stage 1/early Stage 2 on a **`5 V` USB car adapter** until the fuse + Schottky + TVS + buck stage is assembled.
