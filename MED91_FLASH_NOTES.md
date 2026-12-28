# Bosch MED9.1 Memory Reading, SKC/PIN & Backup Notes

Standalone reference notes for Mk5 VW PQ35 `MED9.1` ECUs (e.g., 2.0T FSI BPY; bench reference unit `3C0 907 115 S`). Kept outside `logger/` for later use in a separate repository.

---

## 1. Memory Layout

| Chip / Region | Size | Contents |
| --- | --- | --- |
| **`MPC562` MCU** | Internal | Firmware execution core, config, and part of the calibration/security environment |
| **`M58BW016` (external parallel flash)** | `2 MB` | Engine calibration maps, program code, checksum/RSA blocks, and the `0x27` Security Access seed-key routine |
| **`ST95160` (8-pin SPI EEPROM)** | `2 KB` | Immobilizer & identity/adaptation data: SKC/PIN, VIN, Component Security (CS) bytes, immo status, coding/adaptation mirrors, fault counters |

---

## 2. Why the SKC/PIN Does Not Work in `01-Engine` Security Access

1. **Wrong login context:** The **SKC/PIN** is only used for **immobilizer / cluster / ECU-swap matching** (`25-Immobilizer`, `17-Instruments`), **not** for `01-Engine` KWP2000 `0x27` Security Access.
   - `01-Engine` `0x27` Security Access (used for flashing/boot/calibration access) uses a rotating **seed-key algorithm** inside the main `MPC562` / `M58BW016` firmware.
   - Standard `01-Engine` Coding-II logins (e.g., cruise control enable) are fixed public codes, not the SKC.
2. **EEPROM encryption on `MED9.1`:** Unlike older `ME7.x` ECUs, the `ST95160` EEPROM contents are encrypted/masked using a key derived from the main flash/MPC. Reading the raw `2 KB` SPI dump alone does not yield a usable plaintext PIN without pairing/decoding it with the matching flash/MPC data.
3. **Immo 4 & lockout timers:** Mk5 PQ35 (`Immo 4`) often requires **Component Security (CS) bytes** in addition to a PIN, and invalid Security Access attempts trigger a **lockout timer** (typically ~10 minutes with ignition ON before another attempt is accepted).

---

## 3. Reading `MED9.1` Memory via OBD

Mk5 `MED9.1` communicates over **500 kbps CAN** using **VW TP 2.0 + KWP2000**. Standard OBD-II / VCDS diagnostics alone cannot dump flash memory.

### Requirements
- **CAN-capable flashing interface:** J2534 pass-thru adapter or dedicated flashing tool cable.
  - Older dumb K-line cables will not work.
  - The free **NefMoto** GUI supports `ME7.x` (K-line) only—not `MED9.1` CAN.
- **Protocol software:** A tool implementing `TP 2.0` + `KWP2000` `0x27` Security Access + RAM loader for `MED9.1` (e.g., MPPS, KESS, PCMflash, or equivalent).
- **Stable power supply:** Regulated bench PSU or steady `12.5–13.5 V` battery maintainer/charger in-car. Do not allow voltage to sag during read/write operations.

### Critical Caveat: Virtual Read (VR) vs. Real Read
- Many commercial OBD tools perform a **Virtual Read** on `MED9.1`: they only query the ECU software ID and download a matching **OEM stock file** from a server.
- To back up an **unknown tune already on the car**, a Virtual Read will **not** capture it—you need a **real read**.
- Aftermarket tunes on `MED9.1` sometimes include **OBD read-lock / anti-readout** patches that block or reject OBD flash dumps.

---

## 4. Recommended Backup Workflow (Bench / BDM)

When the goal is backing up an unknown tune and having guaranteed disaster recovery:

1. **Practice on the bench ECU first** with a full **BDM** read (via the internal BDM pad header using a compatible programmer such as K-TAG, KT200, BDM100, etc.)—or a no-open bench-mode tool if supported.
   - Bypasses OBD read-locks completely.
   - Captures `MPC562`, full `M58BW016` (`2 MB`) flash, and `ST95160` EEPROM as a bit-exact recovery clone.
2. **Keep the original backup untouched** and store separate labeled copies before modifying anything.
3. **Verify hardware/software/calibration IDs** before comparing against OEM files (unknown tunes may also contain non-stock patches such as map switching, NLS, or custom checksum/anti-read changes).
4. **Correct checksums/RSA blocks** before any future flash write; writing invalid checksums on `MED9.1` can lock out normal OBD flashing until recovered via BDM.
5. **Leave the `ST95160` EEPROM untouched** for engine calibration work; modifying or bypassing immobilizer data is not needed to back up or compare engine tunes.
