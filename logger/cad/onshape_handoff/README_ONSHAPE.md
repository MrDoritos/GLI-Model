# Onshape Handoff Pack — Mk5 GLI Cupholder Logger Pod

All files are in **millimeters**, centered on **`(0, 0)`**, **car-level (`+Z` up = horizon)**, with:
- **`-Y` (`≈ -56.0 mm`)**: **Shallow FRONT cup** (closer to shifter — electronics bay + flat OLED/button lid)
- **`Y ≈ -1.0 mm`**: **Center peanut bridge** (solid dead-level IMU mounting deck)
- **`+Y` (`≈ 54.0 mm`)**: **Deep REAR cup** (further from shifter — keep open!)

## Key Verified Datums (Relative to `Z = 0` Base Bottom)
- **Base bottom (`Z = 0 mm`):** `5.0 mm` clear above the highest point of the center bridge (rests on tapers, never bottoms out)
- **Base top (`Z = 27.42 mm`):** Just below lowest front rim (`car Y = -354.33 mm`)
- **Higher rear/shifter rim edge:** `+45.30 mm` (`5.5°` factory rim tilt)
- **Nominal outer wall clearance:** `1.65 mm` (+ `0.55 mm` extra relief at concave peanut waist, strictly undercut-free draft)

## Files Included
| File | Purpose |
| --- | --- |
| `cupholder_profile_bottom_z0.dxf` | Clean 2D sketch at `Z = 0.0 mm` (`CAVITY_RAW`, `INSERT_OUTER`, `INSERT_INNER` layers) |
| `cupholder_profile_mid_z14.dxf` | Clean 2D sketch at `Z = 14.22 mm` |
| `cupholder_profile_top_z27p4.dxf` | Clean 2D sketch at `Z = 27.42 mm` |
| `pod_top_lid_sketch.dxf` | Flat lid sketch: outer contour, `30×30 mm` OLED window, `40.0×31.5 mm` OLED holes, `16.0×13.0 mm` button cutout, cable notch, `4× Ø3.4 mm` M3 lid holes |
| `pod_imu_plate_sketch.dxf` | Modular dead-level IMU plate (`44×34 mm`, `34×24 mm` M3 hole grid) |
| `ref_vw_cupholder_cavity_level_mm.stl` | Unmodified VW cavity aligned to the exact same origin (for interference/clearance checking) |
| `ref_insert_smooth_solid_mm.stl` | Watertight, zero-defect smooth solid insert (`0` open edges, ready for vase-mode test!) |
| `ref_insert_smooth_shell_mm.stl` | Watertight, zero-defect smooth hollow `3.5 mm` shell (`0` open edges) |

## Fastest Onshape Rebuild (3 Minutes, True Smooth Solids!)
1. Create **3 offset planes**: `Top` (`Z = 0`), `Mid` (`Z = 14.22 mm`), `Rim` (`Z = 27.42 mm`).
2. **Import (`Insert DXF`)** `cupholder_profile_bottom_z0.dxf`, `mid`, and `top` onto those 3 planes (units: **Millimeters**).
3. **Loft** the 3 `INSERT_OUTER` profiles → instant butter-smooth NURBS solid body!
4. **Shell** (`3.5 mm` inward, removing top & bottom faces) — or extrude `5.0 mm` across the center peanut bridge first so your IMU bridge is monolithic and rock-solid!
5. Add full-height **bosses / ribs** (starting from `Z = 0` or `45°` chamfered ramps so nothing floats!), silicone pad pockets (`0.6–0.7 mm` deep with top/bottom lips), and M3 hex nut pockets (`5.85 mm` AF × `2.8 mm` deep).
6. Import `pod_top_lid_sketch.dxf` and `pod_imu_plate_sketch.dxf` and **Extrude** `3.5 mm` / `3.0 mm`!
7. Drop in `ref_vw_cupholder_cavity_level_mm.stl` in an Assembly/Part Studio to verify clearances visually.
