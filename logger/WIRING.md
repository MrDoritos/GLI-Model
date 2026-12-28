# Stage 1 Wiring, Pinout & Electrical Safety Guide

Hardware target (Stage 1 locked): **ESP32-S3-WROOM-1-N16R8** (`16 MB` Flash, `8 MB` Octal PSRAM, **ESP-IDF 6.0**) + **MCP2515 (`8 MHz` crystal)** + **MicroSD SPI** + **Waveshare 1.5" 128×128 16-bit RGB OLED (`SSD1351`)** + **ADXL345** + **Male/Female OBD-II Pigtails** + **`TLV1117LV` (`5.5 V` max!)** regulator.

> [!CAUTION]
> **The ESP32-S3 is strictly `3.3 V` logic — its GPIOs are NOT `5 V` tolerant.**
> Check **`MCP2515` `SO (MISO)` & `INT`**, and verify your **SD breakout's `MISO`** voltage before powering up with the ESP32-S3 connected.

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
| `GPIO38 / 39` *(if free)* | Reserved for Stage 2 **`u-blox M10` GPS** UART (`TX/RX`) | Keep uncommitted in Stage 1 |
| `GPIO40 / 41 / 42` | Spare | Available for buzzer (`sync chirp`) or future `TWAI` (`TJA1051T/3`) |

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
