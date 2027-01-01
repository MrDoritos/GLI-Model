# Mk5 GLI Web Simulation — Compiled Design Parameters & Architecture

An interactive 3D web driving simulation and banked speedway experience built around the custom **Mk5 Volkswagen Jetta GLI (2006–2008, 2.0T FSI BPY Tuned, VW 02Q 6-speed manual, FWD)** exported from [`GLI Model7.blend`](../GLI%20Model7.blend), calibrated from a local VCDS + IMU + GPS log, and voiced with real exhaust recordings.

For non-web intermediary format recommendations (OpenUSD, glTF, FBX, etc.) and the full catalog of `.blend` assembly rules and quirks, see [`MODEL_ASSEMBLY.md`](MODEL_ASSEMBLY.md).

For prioritized real-world logging, static measurements, VCDS/MK60 measuring blocks, and audio recording steps to replace remaining estimated defaults, see [`DATA_COLLECTION.md`](DATA_COLLECTION.md).

For parameter uncertainty bounds (`±1σ` / `95% CI`), Monte Carlo variance propagation, and the `225/45R17` rolling-radius verification, see [`UNCERTAINTY_REPORT.md`](UNCERTAINTY_REPORT.md).

For the 3-layer ground-truth observation store and bounded robust MAP estimator (`fit_vehicle_truth.py` → `vehicle_truth.json`), see [`TRUTH_PIPELINE.md`](TRUTH_PIPELINE.md).

---

## 1. Compiled Design Parameters

### 1.1 Vehicle Geometry & Wheel Balance (`car_manifest.json`)
Exported via [`tools/export_car.py`](tools/export_car.py) from `GLI Model7.blend` (curated Exterior, Interior, Exhaust, Engine/Intake/Shifter Linkage, and balanced Wheel + Front Rotor assemblies; photogrammetry scans, camera rigs, duplicates, and stray helpers excluded):

| Parameter | Value | Notes |
| --- | ---: | --- |
| Source blend | `GLI Model7.blend` | Backward-compatible with `real_data_test.blend` |
| Wheelbase | `2.578 m` | Mk5 Jetta GLI (A5/1K) reference (`scaleFactor = 0.668285`) |
| Track (Front / Rear) | `1.4888 m` / `1.4888 m` | Symmetric mirrored wheel hubs |
| Length (incl. hitch) | `4.751 m` | Body + rear hitch ball |
| Width (incl. mirrors) | `2.0021 m` | Mirror-to-mirror |
| Height (hood closed) | `1.4148 m` | Saved closed in `GLI Model7.blend` |
| Ground clearance | `0.1046 m` | Lowest underbody / chassis bounding plane |
| Tire radius / width | `0.3083 m` / `0.2147 m` | Measured perpendicular to empty spin axis |
| Wheel radial runout | **`0.300 mm`** (all 4) | Independent rear empties + balanced front rotors |
| Raw → exported tris | `2,496,865` → `816,261` | `179` pre-merge → **`40` merged glTF meshes** (`51` nodes), **`5.2 MB` Draco GLB** |
| Coordinate system | `+Z` fwd, `+Y` up, `+X` left | glTF 2.0 standard (`export_yup=True`) |

#### Exported Mesh Breakdown (`GLI Model7.blend`, pre-merge)
| Category | Meshes | Raw Tris | Exported Tris | Key Assemblies |
| --- | ---: | ---: | ---: | --- |
| Exterior | `37` | `678,532` | `351,762` | `Body`, pivoted `HoodPivot`→`Hood`, doors, windows, lamps, mirrors, bumper, trunk, hitch, emblem |
| Interior | `33` | `424,082` | `191,036` | `Dash`, `Floorpan/carpet`, console, front & rear seats, pillars, rearview mirror, `SteeringWheel`, textured `RPM Face` / live `ClusterRpmNeedle` & `ClusterSpeedNeedle` |
| Interior Detail | `6` | `77,493` | `18,202` | Pedals, seat adjuster, trunk hardware |
| Exhaust | `6` | `39,384` | `35,428` | `Exhaust Curve`, `Resonator`, `Muffer`, `Exhaust Tips Y`, `Exhaust Tips` |
| Engine | `15` | `277,272` | `69,496` | `Valve Cover`, cylinder head, intake, animated `Pistons`/`Conrod`/`Crank Pulley`/`Camshaft Gear`, intercooler, cold-air intake |
| Underbody | `76` | `245,870` | `72,074` | Shifter linkage & cables, live `Susp_*` arms/axles/shocks, decimated tie rod (`TIE_ROD_TRI_CAP = 4,000`) |
| Wheels & Brakes | `4` | `754,128` | `78,159` | `Wheel_FL`/`FR` + independent `Wheel_RL`/`RR` (`Tire` + `Rim` + `Lug Bolt` + `Rotor`) |

#### Interactive Rig Metadata (`car_manifest.json`)
- **4-Bar Pivoted Hood**: `HoodPivot` saved closed flush at the cowl (`y = 0.9223 m`, `openAngleDeg: 0.0`, smoothly animated via `O` or HUD button)
- **Live Steering Wheel**: `SteeringWheel` at `[0.3458, 0.8696, 0.3967]` aligned to `Steering Wheel Empty 2` (rotates CCW for left turns at `13.5×` wheel angle)
- **Live Cluster Needles**: `ClusterRpmNeedle` and `ClusterSpeedNeedle` split from the mirrored needle mesh and pivoted on their own local dial axes
- **Cockpit Driver Eye**: `[0.3598, 1.1292, -0.1158]` (`driverEyePitchRad = -0.1597`), derived from Blender's `Driver View` camera, with configurable **Cabin FOV** and **Invert Camera Look (X & Y)**
- **Live Suspension Arms**: `Susp_<side>_<tag>` nodes animated from per-wheel compression
- **Animated 2.0T FSI Engine Internals (`Grp_Engine`)**: `EngineCrankPulley` (`1×` RPM), `EngineCamGear` (`0.5×` RPM), `EngineBoreFrame` containing `EnginePistons_14` / `EnginePistons_23` (`stroke = 94.63 mm`, `crankRadius = 47.31 mm`) and `EngineConrod` (`L = 0.144 m`). Speed modes: `Real 1×` (default), `Slow 1/10×`, `Inspect 1/60×`, `Off`.

#### Graphics Quality Modes & Anti-Flicker Pipeline
- **6 Render Groups under `Chassis`**: `Grp_Exterior`, `Grp_Interior`, `Grp_InteriorDetail` (pedals, seat adjuster, trunk hardware), `Grp_Exhaust`, `Grp_Engine`, `Grp_Underbody` (under-floor shifter linkage, cables, suspension arms/shocks).
- **Presets**: `Low` (exterior + wheels, no shadows), `Medium` (adds interior & exhaust; auto-shows engine when hood opens, 1024 shadow map), **`High`** *(default — all except hidden underbody meshes, 2048 shadow map)*, `Ultra` (100% of meshes). Individual checkboxes allow toggling any group or shadows live.
- **Anti-Flicker Fixes**: Fixed-timestep `120 Hz` physics-to-render `alpha` interpolation (`main.ts`), texel-snapped `40 m` shadow frustum with `normalBias: 0.04` & sky dome anchored to car (`TestTrack.ts`), shadow casting restricted strictly to opaque exterior panels & wheels (`CarModel.ts`), tightened exterior `near = 0.25 / far = 1000` with framerate-independent exponential camera smoothing (`CameraRig.ts`), and distance-faded Voronoi metallic flake sparkle (`CarShaders.ts`).

### 1.2 Chassis, Suspension, Steering & Tire Dynamics (`VehicleConfig.ts`)
| Parameter | Default Value |
| --- | ---: |
| Curb mass (incl. driver) | `1,540 kg` |
| Front / Rear weight bias | `60%` / `40%` (`cgHeight = 0.50 m`) |
| Inertias (pitch / roll / yaw) | `2,320` / `720` / `2,520 kg·m²` |
| Ride height offset (live) | `0 mm` (`-55 .. +45 mm`, adjusts CG & visual chassis height) |
| Suspension rest / max travel | `0.31 m` / `±0.12 m` |
| Spring rates (F / R) | `36,000` / `30,000 N/m` per corner |
| Bump / Rebound damping (F) | `3,800` / `4,800 N·s/m` (`× live scale`) |
| Bump / Rebound damping (R) | `3,100` / `4,100 N·s/m` (`× live scale`) |
| Anti-roll bars (F / R) | `16,000` / `11,000 N/m` (full `track × arbForce` couple, clamped ±65%) |
| Max steering angle (low / high speed) | `34°` → `3.2°` (`1 / (1 + (v/12.5)^1.45)`, speed-scaled caster return) |
| Peak tire friction (`μ`) | `1.18` (load sensitivity `1.6e-5 / N`, progressive Pacejka `1.36 / -0.55`) |
| Cornering stiffness (F / R) | `14.0` / `17.5` (scaled by `rearGripBalance`) |
| Brake torque / bias / EBD / handbrake | `2,650 N·m` / `68% front` / `78% rear max (non-HB)` / `3,200 N·m rear` |
| Drag (`Cd × A`) / Air density | `0.31 × 2.22 m²` / `1.11 kg/m³` (~860 m elevation) |
| FWD XDS differential bias | `0.42` |

### 1.3 Real-Data Calibrated Powertrain (`bpy_calibrated_profile.json`)
Extracted via [`tools/analyze_log.py`](tools/analyze_log.py) from `149,248` VCDS + IMU + GPS samples (`1,220.1 s`, `20.67 km` @ `122.3 Hz`, ~`860 m` elevation):

| Parameter | Calibrated Value | Notes |
| --- | ---: | --- |
| GPS lag alignment | `0.523 s` | `corrLong = 0.910`, `corrLat = 0.660`, `corrYaw = 0.787` |
| Ambient pressure / elevation | `910.0 mbar` / `860.0 m` | Pre-throttle charge-pipe G31 MAP sensor |
| Idle / Max logged / Redline RPM | `800` / `6,559` / `6,800 RPM` | Rev-matched shifting in auto mode |
| Peak actual boost | **`+18.01 PSI`** (`2,151.7 mbar` abs) | Tuned K03: `+17.0` @ 2.5k → `+9.9` @ 6.5k |
| Peak MAF | **`203.6 g/s`** | G70 sensor |
| Estimated peak torque / power | **`357.9 Nm`** @ 4,000 RPM / **`254.1 hp`** @ 6,500 RPM | Wheel accel + MAF anchor |
| Boost spool / BOV bleed rate | `2.93` / `4.50` | 1st-order rate constants |
| Manual shift duration | `0.45 s` | Measured from WOT upshift gaps |
| VW 02Q total ratios (1–6) | `[12.53, 8.16, 5.70, 4.29, 3.37, 2.83]` | Dual final drive (`3.944` 1–4, `3.087` 5–6) |
| Reverse total ratio | `12.54` | `3.18 × 3.944` |
| Drivetrain efficiency | `0.88` | FWD transaxle |
| Driving envelope (excl. first/last 30 s) | `+0.477G` / `-0.544G` / `0.524G` lat / `96.8 mph` | `roadVertRms = 1.085 m/s²` |

#### Calibrated RPM Breakpoint Curves
| RPM | 800 | 1500 | 2000 | 2500 | 3000 | 3500 | 4000 | 4500 | 5000 | 5500 | 6000 | 6500 | 6800 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Boost (PSI) | 0.0 | 6.0 | 11.3 | 17.0 | 16.4 | 14.7 | 16.4 | 16.1 | 14.7 | 13.2 | 11.0 | 9.9 | 8.9 |
| MAF (g/s) | 3.2 | 48.1 | 71.9 | 102.0 | 116.1 | 127.0 | 156.4 | 170.9 | 183.7 | 192.1 | 199.1 | 202.4 | 202.5 |
| WOT Torque (Nm) | 95 | 261 | 342 | 358 | 354 | 357 | 358 | 340 | 318 | 300 | 292 | 278 | 265 |

### 1.4 Live Tuning Parameters & Presets (`Hud.ts`)
- **Surface Presets (`trackGripMultiplier`)**: `Dry (1.00×)`, `Sticky (1.28×)`, `Damp (0.82×)`, `Wet (0.60×)`, `Ice (0.28×)`
- **Tire & Balance Sliders**: Track Grip `0.20–1.40×`, Tire `μ` `0.40–1.60`, Rear Balance `0.60–1.30×`
- **Suspension & Chassis Presets & Sliders**:
  - Presets: `OEM GLI` (default), `Track` (`-32 mm`, `58/50 kN/m`, `1.45/1.55×`, `28/24 kN/m`), `Comfort` (`+15 mm`, `26/22 kN/m`, `0.72/0.78×`, `10/7 kN/m`), `AutoX` (`-25 mm`, `48/44 kN/m`, `1.25/1.35×`, `22/28 kN/m`).
  - Sliders: Ride Height `-55..+45 mm`, Front/Rear Springs `18–75` / `16–68 kN/m`, Bump & Rebound Dampers `0.35–2.20×`, Front/Rear Sway Bars `0–45 kN/m`.
- **Joystick / Gamepad / Racing Wheel Input (`InputController.ts` + `ForceFeedback.ts`)**: `Auto` *(default — triggers-only on `standard` dual-stick pads like PS3/PS4/PS5/Xbox; auto-detects Logitech G29/G920/G923/T300/Fanatec/Moza/Simucube wheels w/ `0.4%` deadzone, linear `1:1` `directSteering`, 3-step interactive pedal calibration wizard for rubber brake bumpers, and G29 paddle mappings)*, `Triggers`, `Stick Y`, `Wheel / Pedals`. Logitech **G29 WebHID FFB** (`ForceFeedback.ts`) keeps hardware autocenter (`0xF5`) permanently **OFF** (eliminates helical-gear decel clicking) and streams `100 Hz` `1-LSB` LPF + slew-limited constant force (`0x11`), smoothstepped to `0.0` at a full stop and airborne, with `Invert FFB` toggle persisted via `ConfigStore.ts`.
- **Audio Default-On**: `SoundEngine` initializes and attempts autoplay immediately on load; if a browser policy suspends audio, the first click, key press, touch, or gamepad input resumes it automatically (and plays the cold-start clip once).
- **Engine Stage Presets** (synced between HUD drawer and **Tuning Studio**, `U` key):
  - `Stock K03`: boost `0.72×`, power `0.90×`, spool `2.6`, redline `6,500`, shift `0.45 s` (`~205 hp / 207 lb-ft @ 12.2 PSI`)
  - `BPY Tune` (logged baseline): boost `1.00×`, power `1.00×`, spool `2.9`, redline `6,800`, shift `0.45 s` (`~254 hp / 264 lb-ft @ 17.0 PSI`)
  - `K04 Upgrade`: boost `1.28×`, power `1.14×`, spool `3.3`, redline `7,200`, shift `0.24 s` (`~335 hp / 343 lb-ft @ 21.7 PSI`)
  - `Stage 3+ Big Turbo`: boost `1.56×`, power `1.26×`, spool `4.0`, redline `7,600`, shift `0.16 s` (`~424 hp / 425 lb-ft @ 26.5 PSI`)
- **Transmission Options**: VW `02Q` 6MT (default) or simulated **`DQ250` 6-speed DSG** (`D`/`S`/`M` modes, optional DQ250 ratios `4.059 / 3.136 FD`, Launch Control by holding Brake + Gas while stopped in `S`/`M`).
- **Tuning Studio (`TuningScreen.ts`, `U` key)**: Full-screen overlay with live **KPI strip** (HP, WHP, torque, boost, 0–60, 0–100, 1/4 mi, 60–0, top speed, peak G, 70 mph cruise HP), 3 interactive Canvas2D charts (power/torque/boost curve, gearing sawtooth, acceleration profile), expanded names + `?` tooltips with `vehicle_truth.json` tier/posterior badges, and two-way sync with the HUD drawer. Computed by pure-TS `PerformanceCalc.ts`.
- **Engine Sliders**: Boost Scale `0.45–1.75×`, Power Scale `0.60–1.80×`, Spool Rate `1.0–8.0`, Redline `6,000–8,000`, Shift Time `0.08–0.60 s`, Final Drive `0.80–1.25×`

### 1.5 Paint Presets & Material Classification (`CarShaders.ts`)
All car materials render `THREE.DoubleSide` with `mesh.frustumCulled = false` so open shells and inward-normal trims never cull. Material slots are preserved in-place by `export_car.py` (`TailLamp` has `['New Paint', 'Material.004']`, `Trunk TailLamp` has `['Material.004']`, windows have `['New Tinted Glass']`, `Headlight 2` has `['Clear Plastic', 'Matte Plastic']`).

| Paint Preset | Finish Type | `metalness` | `flakeStrength` | `flopStrength` |
| --- | --- | ---: | ---: | ---: |
| **Platinum Gray Metallic (`LD7X`)** *(default)* | Metallic flake + clearcoat | `0.82` | `0.34` | `0.72` |
| United Gray Metallic (`LA7T`) | Metallic flake + clearcoat | `0.78` | `0.32` | `0.68` |
| **Fahrenheit Yellow (`LY1C`)** | **Solid non-metallic gloss** | **`0.00`** | **`0.00`** | `0.14` |
| Fahrenheit Orange (`LD1B`) | **Solid non-metallic gloss** | **`0.00`** | **`0.00`** | `0.14` |
| Tornado Red (`LY3D`) | **Solid non-metallic gloss** | **`0.00`** | **`0.00`** | `0.14` |
| Blue Graphite Pearl (`LC5F`) | Metallic flake + clearcoat | `0.78` | `0.38` | `0.72` |
| Reflex Silver Metallic (`LA7W`) | Metallic flake + clearcoat | `0.88` | `0.36` | `0.65` |
| Black Magic Pearl (`LC9Z`) | Metallic flake + clearcoat | `0.74` | `0.28` | `0.68` |
| Candy White (`LB9A`) | **Solid non-metallic gloss** | **`0.00`** | **`0.00`** | `0.10` |

- **Non-metallic dielectrics (`metalness: 0.0`)**:
  - Exterior: `New Tinted Glass`, `Tinted Glass`, `Clear Plastic`, `Xenon Lens`, `Material.004` (vivid ruby brake lamps, `0.95` running / `4.8` braking), `Xenon Bulb`, `Tire`, `Old Tire`, `Glossy Black (Mirror Body)` (piano black clearcoat), `Indicator Orange/Frosted`, `Rear Facia`, `Matte Plastic`, `Wheelwell Carpet`, `hitch holder`.
  - Interior & Cluster: `Soft Touch Plastic Interior`, `Soft Touch 2`, `Seat Material` (anthracite fabric sheen), `Floorpan Carpet`, `Lighter Carpet`, `Steering Wheel Flat` / `Dots` (smooth & perforated leather), `Interior ABS Black`, `Airbag Trim`, `Pedal Rubber`, `Shift Boot Leather`, `Shiffter Gloss Top` (clearcoated gloss), `Matte Cluster Plastic`, `Cluster Gauge Face` (embedded `instrumentstexture.png` + subtle backlight), `Cluster Glow`, `Cluster Screen`.
  - Engine/Intake/Shifter plastics & rubber: `Oil Safe Engine Plastic`, `Intake Filter` (embedded `filter.png`), `Intake Filter Cap`, `Intake Filter Trim`, `Shift Tube Rubber`, `Shifter Rubber`, `Shifter Link Plastic`, `Plastic Bushing`, `shifter nylon white`, `Cable Guide`.
- **True metals (`metalness: 0.76–1.0`)**:
  - Exterior/Wheels: `Rim` (`0.90`, clearcoated), `Mirror` / `Mirror.001` (`1.00`), `exhaust tips` / `Material` / `hitch ball` (`0.96`), `exhaust` (`0.76`), `Lug Bolt` (`0.92`), `Rotor Face` (`0.88`).
  - Interior/Engine/Shifter hardware: `Pedal Metal` (`0.92`), `Engine Aluminum Alloy` (`0.84`), `cast allu` (`0.78`), `Intake Pipe` (`0.85`), `Shifter Metallic` / `shifter shiny allu` / `Matte Cluster Chrome` / `Shift Pin` / `Shift Spring` / `Gas Piston Cyl` (`0.90–0.95`), `stamped steel` / `Gearbox Dark Metal` / `Gas Piston` / `Material.001` (`0.78`), `Shift Metal` (`0.76`), `Shift Bolt Bronze` (`0.82`).

### 1.6 Audio Pipeline (`prepare_audio.py` & `SoundEngine.ts`)
All recorded loops are RMS-normalized (zero digital clipping) and routed through a **`DynamicsCompressorNode` soft limiter** (`threshold: -10 dB`, `knee: 14`, `ratio: 8`) with equal-power (`sqrt`) crossfades and gentle lowpass filtering (`650–3,200 Hz`, `Q = 0.7`):

| Clip | Source Recording | Window | Duration | `refRpm` | Normalization |
| --- | --- | --- | ---: | ---: | --- |
| `startup.wav` | `cold start.flac` | `13.8–17.0 s` | `3.20 s` | — | Peak `-4 dBFS` |
| `idle_loop.wav` | `cold start.flac` | `122.0–125.0 s` | `2.65 s` | `800` | RMS `-16 dBFS` (0.35 s xfade) |
| `mid_loop.wav` | `Voice 006.m4a` | `165.6–168.4 s` | `2.45 s` | `3,200` | RMS `-15 dBFS` (0.35 s xfade) |
| `high_loop.wav` | `Voice 006.m4a` | `372.6–375.2 s` | `2.25 s` | `5,100` | RMS `-15 dBFS` (0.35 s xfade) |

Layered procedural FX: K03 turbo spool whistle (`> +1.5 PSI`), diverter-valve BOV whoosh on rapid boost drop / shift, tire scrub/screech (`slipRatio > 0.45`), and highway wind rush.

### 1.7 Tracks & World Modes
- **Proving Ground** (`TestTrack.ts`): `800 × 800 m` asphalt pad, `402 m` quarter-mile strip, `15/30/45 m` skidpad circles, slalom cones, cosine speed bumps, articulation bumps, and test ramp.
- **Banked Speedway Loop** (`BankedTrack.ts` / `BankedTrackMath.ts`): `1,205.5 m` closed stadium oval (`320 m` straights, `90 m` turn radius, `18 m` wide asphalt, progressive **`18°` banking** easing smoothly onto flat straights, red/white curbing, chevron boards, outer SAFER barrier wall-slide constraint, start/finish gantry, live lap timer).
- **Mountain Pass** (`MountainTrack.ts` / `MountainTrackMath.ts`): Seeded procedural alpine loop (`~3 km`, shelf roads, switchbacks, bored rock tunnels, partial cliffside guardrails with open drop-offs, `NEW` seed regen).
- **Infinite Open World** (`InfiniteWorld.ts` / `InfiniteWorldMath.ts`): Seeded chunk-streamed rolling highway & terrain (`±10 km+`, 3- and 4-way intersections with STOP/street signs, elevation-hugging crossroads, biome labels, odometer, `NEW` seed regen).
- **6-DOF Physics & Camera Lock**: Unified 6-DOF quaternion rigid-body solver (`VehicleDynamics.ts`, `240 Hz` substeps — see [`PHYSICS_ARCHITECTURE.md`](PHYSICS_ARCHITECTURE.md)). `CameraRig.ts` slerps and locks cockpit/hood/wheel views directly to `bodyQuat` + `rideHeightOffsetM` to prevent clipping during flips or heavy inclines; cabin view inverts Y look by default (drag UP looks UP), with a persisted **Invert Camera Look (X & Y)** toggle.

### 1.8 Server & Controls
- **Dev / Preview Server** (`vite.config.ts`): Listens on **`0.0.0.0:5173`** (preview `0.0.0.0:4173`).
- **Keyboard & Mouse**:
  - `WASD` / Arrows: Drive & Steer | `Space`: Handbrake
  - `MMB` Drag: Orbit / look around | `Shift+MMB` / `RMB` Drag: Pan target | `Scroll` (`1.1–24 m`) / `V` (or double `MMB`): Zoom / Reset camera
  - `C`: Cycle Camera (`Chase` / **`Cockpit`** / `Hood` / `Orbit` / `Wheel`) | **`O`**: Open / Close Hood (animated `HoodPivot`)
  - `L`: Switch Track | `Q`/`E`: Shift | `M`: Auto/Manual | `U`: Tuning Studio | `P`: FPS Debug Overlay | `H`: Headlights (also dims cluster glow) | `N`/`K`: Mute / Cold Start | `R`: Reset
- **Joystick / Gamepad (`InputController.ts`)**:
  - Standard Gamepads (`Xbox/PS/Switch`): `LS` steer (`0.08` deadzone, `1.35` curve), `RT`/`LT` analog gas/brake, `A`/`B` handbrake, `LB`/`RB` shift, `X` auto/manual, `Y` camera, `RS` orbit cam, `R3` reset cam, `Start` reset car, `D-pad Up/Right` lights/track.
  - Generic Joysticks / Wheels: `axis 0` steer, `axis 1` throttle/brake, trigger handbrake, buttons shift/camera/reset.
- **Mobile Landscape Layout & Multi-Touch (`utils/mobile.ts`, `Hud.ts`, `CameraRig.ts`)**:
  - Auto-detects coarse-pointer / mobile UAs (`isMobileDevice()` / `isTouchCapable()`), shows a portrait-rotate prompt (`Continue Anyway` dismissible), auto-selects **`Medium`** graphics (`1024` shadows, `dpr <= 1.25`, auto-shows Engine when hood opens), hides the desktop tachometer & drawer behind **`MENU`**, and displays a compact safe-area-padded top HUD strip (`MPH`, `Gear`, `RPM`, `Boost`, `CAM`, `HOOD`, `TRACK`, `AUDIO`, `MENU`, `⛶`).
  - Multi-touch thumb clusters (`setPointerCapture` per pointer ID): left `◀`/`▶` steering + `HB`/`Q−`/`E+`/`AUTO`; right `BRAKE`/`GAS` + `RST`/`LIGHTS`. Canvas gestures: 1-finger drag orbit/look, 2-finger pinch zoom (`1.1–24 m`), double-tap reset. Manual toggle via **`Touch Controls`** checkbox in `Graphics & Engine`.

### 1.9 GitHub Pages Deployment Readiness
- `vite.config.ts` sets `base: './'` and all runtime fetches (`models/`, `data/`, `audio/`) flow through [`src/utils/assets.ts`](src/utils/assets.ts) (`assetUrl()`), so `dist/` deploys cleanly under any subpath (`https://<user>.github.io/<repo>/`).
- **Important for a separate GitHub Pages repo**: `gli_car.glb` and `audio/*.wav` (`0.67 MB`) are **git-ignored** in this workspace (or shipped via the clean publish branch). Deploy the built `simulation/dist/` folder (e.g., via `gh-pages` or GitHub Actions artifact upload) rather than committing source `.blend`/`.csv` files.
- **Model & audio footprint**: `gli_car.glb` uses static mesh merging (`179` → `40` glTF meshes) and **Draco level-6 compression** (**`5.2 MB`**, decoded from `public/draco/`). Audio WAV loops total `0.67 MB`. A built-in **FPS Debug Overlay (`P`)** reports live FPS, frame ms, draw calls, triangles, geometries/textures, shader programs, active preset/DPR, and heap usage.

---

## 2. Project Structure & Commands

```
simulation/
├── DESIGN.md                        # Compiled design parameters & architecture
├── MODEL_ASSEMBLY.md                # Non-web intermediary formats, assembly guide & .blend quirks
├── DATA_COLLECTION.md               # Real-world data, VCDS/MK60 & audio collection protocol
├── UNCERTAINTY_REPORT.md            # Parameter posteriors, MC propagation & measurement ROI
├── TRUTH_PIPELINE.md                # 3-layer observation store & robust MAP truth estimator spec
├── package.json / tsconfig.json / vite.config.ts (host: 0.0.0.0)
├── tools/
│   ├── export_car.py                # Blender -> GLB + car_manifest.json (Mk5 2.578 m, 0.30 mm runout)
│   ├── analyze_log.py               # VCDS/IMU/GPS CSV -> bpy_calibrated_profile.json (local optional replay export)
│   └── prepare_audio.py             # FLAC/M4A -> seamless RMS-normalized WAV loops + audio_manifest.json
├── public/
│   ├── models/  (car_manifest.json tracked; gli_car.glb git-ignored)
│   ├── data/    (bpy_calibrated_profile.json, vehicle_truth.json, uncertainty_posterior.json)
│   ├── draco/   (Draco WASM/JS decoder)
│   └── audio/   (audio_manifest.json tracked; *.wav git-ignored)
└── src/
    ├── main.ts, style.css
    ├── audio/SoundEngine.ts
    ├── camera/CameraRig.ts          # 6-DOF bodyQuat-locked cabin/hood/wheel + chase/orbit
    ├── input/InputController.ts     # Keyboard + HTML5 Gamepad/Joystick + touch
    ├── ui/ (Hud.ts, ParameterHelp.ts, TuningScreen.ts)
    ├── utils/ (assets.ts, ConfigStore.ts, mobile.ts)
    ├── world/ (TestTrack.ts, BankedTrackMath.ts, BankedTrack.ts, MountainTrackMath.ts, MountainTrack.ts, InfiniteWorldMath.ts, InfiniteWorld.ts)
    └── vehicle/ (VehicleConfig.ts, CarShaders.ts, PerformanceCalc.ts, Powertrain.ts, VehicleDynamics.ts, CarModel.ts, __verify_sim.ts)
```

```bash
# Regenerate assets from repo root / simulation/
/usr/local/blender/blender --background "GLI Model7.blend" --python simulation/tools/export_car.py
cd simulation && python3 tools/analyze_log.py && python3 tools/prepare_audio.py

# Run server (0.0.0.0:5173), build, and physics verification
cd simulation
PATH="/usr/share/bin:$PATH" npm run dev
PATH="/usr/share/bin:$PATH" npm run build
PATH="/usr/share/bin:$PATH" npm run test:sim
```
