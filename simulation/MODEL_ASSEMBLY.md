# Mk5 GLI Model — Intermediary Formats, Assembly Guide & `.blend` Quirks

Reference guide for rebuilding, exporting, or porting the custom **Mk5 Volkswagen Jetta GLI (2.0T FSI BPY)** model from [`GLI Model7.blend`](../GLI%20Model7.blend) (and legacy [`real_data_test.blend`](../real_data_test.blend)) into any simulator or game engine — web or desktop.

---

## 1. Recommended Intermediary Formats (Non-Web Simulators)

For real-time simulators outside the browser, **do not export directly from Blender's messy multi-library rigs into every target engine independently**. Instead, maintain `GLI Model7.blend` as the authoring source, export **one clean normalized master interchange asset**, and pair it with the JSON rig/physics manifest ([`car_manifest.json`](public/models/car_manifest.json)).

### Format Comparison

| Format | Best For | Strengths | Limitations / Watch-outs |
| --- | --- | --- | --- |
| **OpenUSD (`.usdc` / `.usd`)** *(Recommended master)* | **Unreal Engine 5**, **NVIDIA Omniverse / Isaac Sim**, Houdini, Blender round-tripping, long-term archival | Native external file layering & referencing (maps naturally to `gearbox test4.blend`, `instruments.blend`, etc.), preserves rigid & skeletal hierarchies, custom attributes/metadata (stroke, cam ratio, wheel camber/toe, physics tags), and MaterialX / PBR shaders. Binary `.usdc` is fast and compact. | Larger tool ecosystem overhead for small custom engines; runtime loaders exist mainly in AAA/sim engines (UE5, Omniverse, USD-based viewers). |
| **glTF 2.0 (`.gltf` + `.bin` / `.glb`)** *(Best lean runtime)* | **Godot 4**, **Unity (`glTFast`)**, **Bevy**, Three.js, custom C++/Rust renderers | Open standard, strict PBR spec, deterministic `+Y` up / `+Z` forward, exact node transforms, embedded textures, fast zero-surprise loaders across nearly every modern engine. Uncompressed `.gltf` + `.bin` is diff-friendly in Git. | No native multi-file layering or rich physics/constraint graphs (store pivots, stroke, and offsets in a companion JSON manifest like `car_manifest.json`). |
| **FBX (`.fbx`)** | **Assetto Corsa (`ksEditor`)**, legacy **Unity / Unreal** pipelines requiring multi-take skeletal animations | Broad legacy support; carries multi-take animation stacks and smoothing groups. | Proprietary, inconsistent unit/axis conversion (`-Z` fwd / `Y` up quirks vs Blender), brittle PBR material translation (clearcoat/emission/glass often lost). |
| **COLLADA (`.dae`)** | **BeamNG.drive**, legacy **ROS / Gazebo URDF** | Plain-text XML, supports simple node hierarchies and JBeam/URDF pairing. | Dated material model, slow on high-poly meshes (`2.4M` raw tris), largely superseded by OpenUSD and glTF. |
| **Alembic (`.abc`)** | Offline VFX / baked deforming simulations only | Stores vertex-baked deformations (e.g., the Blender **Cloth** modifier on `Shift Boot`) frame by frame. | Huge files, static topology cache only — not suited for interactive physics-driven simulators. |

### Recommended Non-Web Pipeline
1. **Master interchange**: Export a **normalized, single-frame OpenUSD (`.usdc`)** (or uncompressed **`.gltf` + `.bin`** for lightweight engines) from [`GLI Model7.blend`](../GLI%20Model7.blend) using the exact rules in Section 2.
2. **Companion manifest**: Pair it with [`car_manifest.json`](public/models/car_manifest.json) carrying semantic rig metadata that 3D formats don't standardize cleanly across engines:
   - Exact normalized wheel hub positions, camber/toe `mountQuaternion`, radii, widths, and radial runout.
   - `hood` 4-bar hinge `pivot`, `openOffset`, and `openAngleDeg`.
   - `steeringWheel` hub position & column `mountQuaternion`.
   - `interior.driverEyePosition`.
   - `engineAnimation` (`strokeMeters`, `crankRadiusMeters`, `conrodLengthMeters`, `camGearRatio`).
3. **Engine-native shaders**: Treat exported materials strictly as **slot assignments + embedded textures** (`instrumentstexture.png`, `filter.png`). Recreate automotive metallic flake paint, Fresnel glass, clear lenses, and emissive tail/head/cluster lamps natively in the target engine (Unreal Material Graph / MaterialX / Godot Shader / Three.js `MeshPhysicalMaterial`).

---

## 2. `GLI Model7.blend` & `real_data_test.blend` Assembly Rules & Quirks

Every quirk below was measured directly from the `.blend` files and enforced in [`tools/export_car.py`](tools/export_car.py).

### 2.1 Coordinate Frame, Scale & Wheelbase
- **`GLI Model7.blend`** is already centered in car-local Blender coordinates:
  - `Vehicle Center Origin Empty` sits at `(0, 0, 0)`.
  - Axes: **`-Y` forward**, **`+Z` up**, **`+X` driver-left**, **`-X` passenger-right**.
  - When converting to glTF / standard right-handed `+Y`-up engines (`+Z` forward, `+Y` up, `+X` left): `(x, y, z)_blender -> (x, z, -y)_gltf`.
- **`real_data_test.blend`** (legacy wrapper) nests the car under **`Car Orientation`** — transform every object by `Car Orientation.matrix_world.inverted()` first.
- **Scale normalization**: Raw wheelbase is `~3.8576` Blender units. Normalize to the real **Mk5 VW Jetta GLI (A5/1K)** wheelbase of **`2.578 m`** (`scaleFactor = 0.668285` in current `GLI Model7.blend`, `0.663706` in `real_data_test.blend`). Center `X`/`Y` on the midpoint of all 4 wheel hubs and shift `Z` so the lowest tire contact vertex sits at `0.0 m`.
- **Non-uniform object scale**: `Body` carries scale `(0.7248, 1.0907, 0.7248)` and `Dash` carries `(1.0, 0.3521, 1.0)`. Always bake evaluated vertices through `eo.matrix_world` rather than assuming unit scale.

### 2.2 Wheel Balance, Independent Rear Corners & Camber/Toe Hub Rig
- **Current `GLI Model7.blend` layout**: Front and rear wheels are now **separate instances** (`Suspension → Front Wheels / Rear Wheels`).
  - Front: `Tire Basic`, `Rim 2`, `Rim 2 Center Cap`, `Bolts`, `Rotor Alignment Circle` (aligned to `tireeempyty` / `Rim 2 Empty.local_z`, mirrored across `X = 0`).
  - Rear: `Rear Tire Basic`, `Rear Rims`, `Rear Rim Center Cap`, `Rear Bolts`, `Rear Brake Rotor` — aligned to global axes via independent **`Rear Tire Empty`** and **`Rear Rim Empty`** (no front-to-rear Y mirror required when those empties are present).
- **Spin-axis wobble trap**: Rotating front wheel vertices around world `+X` introduces **`4.5–11.6 mm` radial wobble** because front wheels carry static camber/toe (`Rim 2 Empty.local_z` is slightly tilted from world `+X`).
- **Exact balanced rig (`0.300 mm` runout on all 4 corners)**:
  1. Take `FR` hub center/axis from `tireeempyty` / `Rim 2 Empty.local_z` (mirrored to `FL`), and `RL`/`RR` from `Rear Tire Empty` / `Rear Rim Empty` when present (falling back to `Wheel Empty Mirror Y` on legacy blends).
  2. Transform vertices into an orthonormal right-handed wheel-local basis with **`local +X` = exact spin axis**.
  3. Mount in the runtime engine using a **3-node hierarchy**:
     ```text
     WheelPivot (suspension heave Y + steering yaw Y)
       └─ WheelMount (static camber/toe mountQuaternion from Blender empty)
            └─ WheelSpin (pure rotation around local +X)
     ```
- **Brake rotors**: All 4 corners support rotors (`Rotor Alignment Circle` on front, `Rear Brake Rotor` on rear).
- **Missing material slot**: `Bolts` / `Rear Bolts` have empty material lists — assign a metallic fallback (`Lug Bolt`).

### 2.3 Hood 4-Bar Hinge Pose Quirk
- `Hood` is parented to **`Hood Pivot Empty`**, driven by a 4-bar hinge (`Hood Pivot EmptyAction`).
- **Current state**: `GLI Model7.blend` now saves the hood **closed** flush at the cowl (`pivot = [0.0, 0.92228, 1.26647] m`, `openOffset = [0.0, 0.0, 0.0]`, `openAngleDeg = 0.0`).
- **Legacy hovering-hood trap**: On older saves where the hood was left open (`location = (0, +0.0776, +0.2744)`, `rotation_euler = (-53.13°, 0, 0)`), zeroing only `rotation_euler` leaves it hovering **`+18.4 cm` too high** — always zero **both** `location` and `rotation_euler` if exporting an open-hood save.

### 2.4 Duplicate Geometry, Multi-Collection Links & Excluded Scans
- **Duplicate front seats trap**: `Front Seat Bottom` has `BOOLEAN (UNION)` modifiers pulling in `Front Seat Top` and `Front Seat Headrest`, plus an `ARRAY(count=2)` modifier creating the passenger seat. Exporting the standalone `Front Seat Top` / `Front Seat Headrest` objects from `Linked Assets → Driver Seat` causes severe Z-fighting duplicates — **exclude them**, keeping only `Front Seat Adjustment`.
- **Multi-collection objects**: Several objects (`Steering Wheel 2`, side windows, `Shifter` sub-collection) are linked into more than one Blender collection. Always deduplicate by **`obj.as_pointer()`**, never by walking collections blindly.
- **Misaligned linked intake**: `Linked Assets → Intake.001 → Linked` is an old misaligned copy (`col.hide_render = True`) from `gearbox test4.blend`. Only export direct (non-recursive) objects inside `Intake.001` (`Cylinder.018`, `Cylinder.019`).
- **Photogrammetry scans & broken sub-rigs to exclude**:
  - `RC 2` (`~18M` polys), `Samsung A54 Cameras` (`~11.4M`), `RealityCapture` (`~6.2M`)
  - `Head Model Pair` (`~2M`, plus broken `Exhaust Valve` bounds `-12.8..32.2`)
  - `Turbo Mixed` (`~2M`)
  - `head_ground_Model_3` (`~1M` polys inside `Engine`)
  - `Old Grille`, `Wheels` (old), `Misc`, `Empty`, `Armature`, `fSpy`, `Lights`, and all camera collections.
- **Helper objects that have `hide_render = False`** (must be explicitly blocklisted):
  - `For Cursor`, `nov gli for cursor`, `Rotating Assembly Alignment Cylinder`, `Crank Stroke Circle`, `Fender alignment`, `RPM Ring`, `Temp Ring`, `Front Seat Top`, `Front Seat Headrest`, and raw guide curves (`BézierCurve.004/.005/.006`, `Shift Cable 1/2 Bezier`).
- **Modifier viewport vs. render discrepancy**: `TailLamp`, `Trunk`, and `Trunk TailLamp` have `SUBSURF` with `show_viewport = True` and `show_render = False`. Standard depsgraph evaluation uses viewport state, which produces smoother geometry.

### 2.5 External `.blend` Links & Self-Contained Local Workflow
- **Current `GLI Model7.blend` has zero linked external libraries (`LIBS: []`)** — assets previously linked from `EngineBayResizedMeshroom.blend`, `gearbox test4.blend`, `head_mixed.blend`, `instruments.blend`, `seat_driver.blend`, and `turbo_mixed.blend` have been localized.
- **Bringing in new photogrammetry scans cleanly (zero cross-links)**: Use `File → Append` (never `Link`) into a temporary `Temp_Scan_Ref` collection, align/remodel your clean mesh against it, then delete the `Temp_Scan_Ref` hierarchy and run `File → Clean Up → Recursive Unused Data-Blocks` so heavy scans never bloat `GLI Model7.blend`.
- **Legacy linked-blend note**: Older saves still guard `mat.library is None` before renaming temporary materials, and `OBArmature` / `gearbox test4.blend` bone/gear constraint cycles are harmless for static mesh evaluation.

### 2.6 Steering Wheel, Cluster Needles, Suspension & Engine Rigs
- **Steering Wheel (`SteeringWheel`)**:
  - 6 children belong to **`Steering Wheel Empty 2`**: `Steering Wheel 2`, `Steering Wheel Airbag`, `Steering Wheel Airbag Emblem`, `Steering Wheel Buttons`, `Steering Wheel Emblem`, and `Steering Column Cover`.
  - Align `local +X` along `Steering Wheel Empty 2.local_z` pointing toward the driver (`y > 0` in Blender / `-Z` in glTF) so **positive rotation turns CCW (left steer)**.
  - Stationary steering column parts (`Cube`, `Cylinder.002`, `Cylinder.004`, `Cylinder.005`) stay under `Grp_InteriorDetail` and do not spin.
- **Live Cluster Needles (`ClusterRpmNeedle`, `ClusterSpeedNeedle`)**:
  - Split from the mirrored `RPMNeedle` mesh into two independently pivoted nodes centered on their dial axes and exported under `car_manifest.json → clusterNeedles`.
- **Live Suspension Arms (`Susp_<side>_<tag>`)**:
  - Control arms, axles, shocks, and tie rods are exported as live animated nodes (excluded from static merge) and driven from per-corner wheel compression. High-poly tie rod geometry is capped on all platforms via **`TIE_ROD_TRI_CAP = 4,000`**.
- **2.0T FSI BPY Engine Internals (`Grp_Engine`)**:
  - **`Block`** intentionally has `hide_render = True` so the reciprocating internals remain visible when the hood is open.
  - **15.3° tilted cylinder bore axis** (`Cylinder 1 Bore Top Empty.local_Z`): `(-0.0101, +0.2631, +0.9647)` in Blender.
  - **`Pistons` 4-cylinder split**: Split evaluated mesh into 4 equal-width X buckets along the transverse crank axis:
    - Outer pair (Cyl 1 & 4) → `EnginePistons_14` (modeled at BDC)
    - Inner pair (Cyl 2 & 3) → `EnginePistons_23` (modeled at TDC)
    - Current manifest stroke: **`94.63 mm`** (`crankRadius = 47.31 mm`). Both pairs are shifted to **exact mid-stroke at `position = 0`**, then driven with the slider-crank equation:
      `disp(θ) = R·cos(θ) + sqrt(L² - (R·sin(θ))²) - L` (`L = 0.144 m`).
  - **`EngineCrankPulley`**: Spins **`1×`** crank angle around `Crankshaft Empty.local_Y` (`+X` transverse).
  - **`EngineCamGear`**: Spins **`0.5×`** crank angle around `-Camshaft Gear.local_Z` (`+X` transverse; wrap crank angle modulo `4π` for seamless rotation).
  - **`EngineConrod`** (`Stroke Conrod`): Pivoted at the Cyl 1 small-end wrist pin (shifted to mid-stroke to stay locked to `EnginePistons_14`), translates with `disp(θ)` and rocks by `asin(R·sin(θ) / L)`.

### 2.7 Materials, Multi-Material Slots, Normals & Textures
- **Blender `materials.clear()` trap**: Calling `mesh.materials.clear()` silently resets every polygon's `material_index` to `0` — collapsing multi-material meshes (`TailLamp`, `Trunk TailLamp`, `Front Doors`, `Rear Doors`, `Mirror Body`, `Headlight 2`, `Pedal Face`, `Steering Wheel 2`). **Always save `poly.material_index` beforehand, replace slots in-place when lengths match, and restore/clamp indices before `mesh.validate()`.**
- **Cross-library material name collisions**: Linked `.blend` files reuse generic names like `Material`, `Material.012`, and `Material.002`. Key material caches by **`(mat.name, mat.library.name if mat.library else "local")`**:
  - `("Material", "local")` = chrome VW emblem vs `("Material", "instruments.blend")` → **`Cluster Gauge Face`** (`instrumentstexture.png`).
  - `("Material.012", "local")` = Hood car paint vs `("Material.012", "gearbox test4.blend")` → **`Gearbox Dark Metal`**.
  - `("Material.002", "local")` → **`Airbag Trim`**.
  - `("Material.019"–"027", "gearbox test4.blend")` → `Intake Pipe`, `Intake Filter` (`filter.png`), `Intake Filter Cap`, `Intake Filter Trim`, `Shift Bolt Bronze`, `Shift Boot Leather`, `Shifter Rubber`.
- **Incorrect `Metallic` values on Blender dielectrics**: Several interior/glass/fabric materials carry high `Metallic` values in Blender (`0.67–0.91` on `Floorpan Carpet`, `Seat Material`, `Soft Touch Plastic Interior`, `New Tinted Glass`, `Clear Plastic`, `Glossy Black (Mirror Body)`). Force **`metalness = 0.0`** in PBR exports for all plastics, glass, rubber, leather, fabric, carpets, lamps, and solid non-metallic paints (`Fahrenheit Yellow LY1C`, `Fahrenheit Orange LD1B`, `Tornado Red LY3D`, `Candy White LB9A`).
- **Untextured fallback meshes**: Assign sensible defaults to meshes with empty material slots (`Bolts` → `Lug Bolt`, `Front Seat Adjustment` → `Interior ABS Black`, `Temp Back` → `Matte Cluster Plastic`, `Digital screen` → `Cluster Screen`, steel shift cables → `stamped steel`). Deduplicate fallback keys against real exported material names to avoid `.001` duplicates.
- **Open shells & culling**: Several exterior/trim panels are single-sided open shells with mixed normals. Render materials **double-sided** (`DoubleSide`) and only cast shadows from opaque exterior panels + wheels to avoid self-shadow acne.
- **Render-group partitioning, static merge & Draco compression** (`2,496,865` raw → `816,261` exported tris, **`5.2 MB` GLB**):
  - High-poly hotspots that dominate raw triangle count if left undecimated: `Rim 2` / `Rear Rims`, `Pistons`, `Steering tie rod` (capped at `TIE_ROD_TRI_CAP = 4,000` on all platforms), `Pedal Face`, `Headlight 2`, `Cylinder Head Faces, Array`, `Rotor Alignment Circle`, `Shifter Ball`, `Headlight Lamps`, `Back Seat Top`, `Circle` / `Circle.001` shift springs.
  - Pre-merge layer split under `Chassis`: `Grp_Exterior` (`37`), `Grp_Interior` (`33`), `Grp_InteriorDetail` (`6`), `Grp_Exhaust` (`6`), `Grp_Engine` (`15`), `Grp_Underbody` (`76`), and `wheels` (`4`).
  - `merge_static_group_children()` merges static meshes per group while preserving animated prefixes (`Susp_*`, `Wheel_*`, `Cluster*`, `Hood*`), reducing **`179` meshes → `40` glTF meshes** (`51` nodes), then exports with **Draco level-6 compression** (`pos=14`, `normal=10`, `uv=12`, decoded via `public/draco/`).
