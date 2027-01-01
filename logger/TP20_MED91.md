# Captured VW TP 2.0 + KWP2000 Blueprint — Mk5 GLI `MED9.1` (`3C0 907 115 S`)

Captured passively on the bench ECU using `CAN_SNIFF_TP20 = 1` (`LOG_0027.CSV`, **`4,030` frames, `0` drops, `eflg=0x00`** via hardware-filtered `MCP2515` @ `1 MHz` SPI, `8 MHz` crystal, `500 kbps`).

---

## 1. Why TP 2.0 Matters on This ECU

`OBD CAPS` queried from `MED9.1` (`3C0 907 115 S`) over standard `ISO 15765-4`:
- `PID 0x00 = BE 1F A8 13` → **`PID 0x0B` (MAP) is NOT advertised** over standard OBD-II Mode `01`!
- `PID 0x20 = A0 05 B0 11` → `0x33` (Barometric Pressure) *is* supported.
- Therefore, **real boost pressure (`Group 115` / `118`) requires VW TP 2.0 + KWP2000**.

---

## 2. Exact Handshake Sequence (`0x200` → `0x201` → `0x740` ↔ `0x300`)

```text
1. Open 01-Engine channel (app = 0x01)
   TX-> 0x200 [7]: 01 C0 00 10 00 03 01
   <-RX 0x201 [7]: 00 D0 00 03 40 07 01     (tester_rx = 0x300, ecu_rx = 0x740)

2. Negotiate TP 2.0 channel parameters
   TX-> 0x740 [6]: A0 0F 8A FF 32 FF
   <-RX 0x300 [6]: A1 0F 8A FF 4A FF

3. Start KWP2000 diagnostic session (0x89)
   TX-> 0x740 [5]: 10 00 02 10 89
   <-RX 0x300 [1]: B1
   <-RX 0x300 [5]: 10 00 02 50 89           (Session 0x89 active)
   TX-> 0x740 [1]: B1

4. Channel keep-alive (when idle, ~500 ms)
   TX-> 0x740 [1]: A3
   <-RX 0x300 [6]: A1 0F 8A FF 4A FF
```

*(Note: `1F C0 00 10 00 03 01` seen briefly before `01 C0 ...` was VCDS probing/opening broadcast/gateway before addressing `0x01`.)*

---

## 3. VCDS Turbo Mode Difference (`2.0×` Faster Polling!)

Measured directly across **`547` measuring-block requests (`002`, `115`, `118`)**:

| Mode | Avg Request Interval | Min / Max | Total Rate | Per-Group (3 groups) |
| --- | ---: | ---: | ---: | ---: |
| **Normal (`10 89`)** | `96.4 ms` | `82 / 123 ms` | **`10.4 Hz`** | `~3.5 Hz` |
| **Turbo (`83 03 ...`)** | **`48.9 ms`** | **`39 / 102 ms`** | **`20.5 Hz`** | **`~6.8 Hz`** |

Exact Turbo Mode enable sequence sent by VCDS at `t = 61,072 ms`:
```text
TX-> 0x740: 10 86                      (attempt session switch; not required)
<-RX 0x300: 7F 10 33                   (securityAccessDenied — stays in 0x89)
TX-> 0x740: 83 00                      (AccessTimingParameter: read current)
<-RX 0x300: C3 00 00 FF 00 FF 00       (current limits)
TX-> 0x740: 83 03 00 FF 00 FF 00       (set P2_min=0, P3_min=0, P4_min=0!)
<-RX 0x300: C3 03                      (accepted -> 2.0x polling speed!)
```

Without USB-dongle latency, the ESP32-S3 can poll straight at the wire limit (**`~26–27 ms` round trip → `~35 Hz` total** across `1` group, or `~12 Hz` each across `002`, `115`, `118`).

---

## 4. Captured Measuring Block Replies (`21 <group>` → `61 <group>`)

Each cell is a 3-byte KWP2000 formula triplet `(type, A, B)`. All three groups return 8 cells (`cell[0..3]` standard VCDS boxes + `cell[4..7]` extra ECU fields).

| Group | Req | Raw `cell[0..3]` on Bench (`3C0 907 115 S`) | Exact VCDS Display |
| --- | --- | --- | --- |
| **`002`** | `21 02` | `(0x01, 200, 0)` · `(0x21, 133, 133)` · `(0x16, 255, 0)` · `(0x19, 0, 0)` | **`0 /min`** · **`100.0 %`** · **`0.00 ms`** · **`0.00 g/s`** |
| **`115`** | `21 73` | `(0x01, 200, 0)` · `(0x21, 133, 133)` · `(0x12, 250, 42)` · `(0x60, 200, 134)` | **`0 /min`** · **`100.0 %`** · **`420.0 mbar`** · **`2680.0 mbar`** |
| **`118`** | `21 76` | `(0x01, 200, 0)` · `(0x05, 10, 52)` · `(0x21, 255, 0)` · `(0x60, 200, 134)` | **`0 /min`** · **`-48.0 °C`** · **`0.0 %`** · **`2680.0 mbar`** |

### Verified KWP2000 Cell Scaling Formulas (`0x61 <group>`)

| Type | Formula | Verification | Status |
| :---: | --- | --- | --- |
| **`0x01`** | `0.2 * A * B` (`RPM`) | `40 RPM` exact step (`G001/G003/G004/G113`) | ✅ **Bench + VCDS-verified** |
| **`0x05`** | `0.1 * A * (B - 100)` (`°C`) | `0.1 × 10 × (52 − 100) = -48.0 °C` | ✅ **Bench-verified** |
| **`0x12`** | `0.04 * A * B` (`mbar`) | `0.04 × 250 × 42 = 420.0 mbar`, `905 mbar` baro | ✅ **Bench + in-car verified** |
| **`0x14`** | `0.01 * A * (B - 128)` (`%`) | `G032 c1 = +19.5%` fits VCDS `0.3906%` step (`100/256`); **`G032 c0 = -2.76%` does NOT lie on VCDS `G032_F0`'s `0.1%` grid** | ⚠️ **Verify `c0` via raw `(type, A, B)`** |
| **`0x16`** | `0.001 * A * B` (`ms`) | `0.001 × 255 × 0 = 0.00 ms` | Confirm non-zero in car |
| **`0x19`** | `(256 * A + B) / 180` (`g/s`) | All `174/174` `LOG_0029` `G003 c1` rows satisfy `(256A+B) % 5 == 0` (`1/36 g/s = 0.1 kg/h`); cold idle `4.08`, warm idle `2.86 g/s`, matches VCDS `new_maf` (`4,786` rows, max rounding err `0.16 < 0.18`) | ✅ **VCDS-verified (patched in `tp20_kwp.c`)** |
| **`0x1B`** | `0.01 * A * (B - 128)` (`°BTDC`) | Exact `0.75°/LSB`, matches VCDS `G003_F3` diffs `[7.5, 0.8, 0.7, 0.8, ...]` *(fixed `0.1 → 0.01`)* | ✅ **VCDS-verified (patched in `tp20_kwp.c`)** |
| **`0x21`** | `100.0 * B / A` (`%`, guard `A=0`) | `100 × 133 / 133 = 100.0%` & `100 × 0 / 255 = 0.0%` | ✅ **Bench-verified (2 pts)** |
| **`0x53`** | `0.01 * (256 * A + B)` (`bar`) | All `173/173` `LOG_0029` `G106 c0` rows map cleanly to `45–130 bar`; idle `48.7–52.8 bar` (e.g. `3629 = 19×191 → 50.55`, `4009 = 19×211 → 50.75`) matches VCDS `G230 F0 = 50.00 bar` | ✅ **VCDS-verified (patched in `tp20_kwp.c`)** |
| **`0x60`** | `0.1 * A * B` (`mbar`) | `0.1 × 200 × 134 = 2680.0 mbar` | ✅ **Bench-verified** |

> **One-shot raw triplet capture:** Updated firmware logs the first reply of each group as two `REC_TP20` frames (`can_id = 0x1000 | grp` with `[type, A]` pairs and `0x2000 | grp` with `[A, B]` pairs) plus serial `RAW Gxxx (...)` so offline tools can audit any remaining formula (especially `G032 c0`) directly.

### Block-Specific Gotchas (Same Unit ≠ Same Range/Resolution!)
- **`G054` `cell[0]` (`RPM`) vs `G002/G003/G004/G113/G115` `cell[0]`:** **`G054` steps by `10 RPM` (4× finer!) but hard-clips at `2,550 RPM` (`255 × 10`).** Never mix `G054` RPM into a shared `rpm` column without rejecting/gating `>= 2,550` — prefer `G054` only below `2,550 RPM` and use `G002`/`G115` (`40 RPM` step, full range) above.
- **Note on `LOG_0029.CSV`:** `main.c` currently writes `G054 c0` into the shared `CAN` `rpm` column, causing a `2,550 ↔ 4,320` sawtooth whenever `G054` polls above `2,550 RPM`. Keep `G054` `rpm` gated or separated per group in offline analysis and future firmware.

---

## 5. ECU Identification Captured (`1A 9B` / `1A 9A` / `1A 91`)
- `5A 9B`: `3C0907115S  0020` / `2.0l R4/4V TFSI`
- `5A 91`: `8P0907115B` (hardware part number)
- `71 B8`: Supported basic/routine IDs `01, 03, 02, 06, 07, 08, 0D, 18`

---

## 6. On-Demand Full Group Scan (`001–255`)

Disabled by default so normal logging starts straight at `33 Hz`. Trigger it yourself in either way:
1. **Zero-recompile:** Hold **`GPIO1`** button LOW during boot/reset.
2. **Compile-time:** Set `#define CAN_TP20_SCAN_ALL 1` in [`firmware/main/board_config.h`](firmware/main/board_config.h).

The logger sweeps `001–255` once over Turbo Mode (`~10–20 s`), shows `SCAN xxx/255` on the OLED, prints every responding group's `(type, A, B, val)` triplets to serial, saves `/sdcard/logs/SCAN_01.CSV`, and automatically resumes normal `002/115/118` logging afterward.

> **Note on VCDS label files:** `.CLB` files (like `06F-907-115-AXX.CLB`) are encrypted by Ross-Tech and cannot be parsed directly; use plain-text `.LBL` files or Ross-Tech's published measuring-block documentation to map cell names onto `SCAN_01.CSV`.
