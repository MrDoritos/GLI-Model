# Unified 6-DOF TypeScript Physics Engine — Requirements & Architecture

> **Status**: Implemented on branch `typescript_physics_engine` (also includes `TuningScreen.ts` + `PerformanceCalc.ts` and `bodyQuat`-locked camera views)
> **Vehicle Target**: Mk5 VW Jetta GLI (A5/1K, 2006–2008, 2.0T FSI BPY Tuned, FWD, 02Q 6MT / simulated DQ250 DSG)

---

## 1. Platform Targets

| Target | Constraint / Goal |
| :--- | :--- |
| **Web / GitHub Pages** | 100% pure TypeScript, zero WASM binaries, zero COOP/COEP header requirements, static subpath-safe bundle (`./`). |
| **Desktop Browsers** | Steady 60 FPS render loop with `240 Hz` internal physics substeps (`< 0.4 ms` CPU/frame for physics). |
| **Mobile Landscape** | Smooth on Chrome/Safari mobile (Android & iOS) alongside multi-touch steering wheel & pedals. |
| **Headless Node Verification** | Zero browser/DOM/Three.js dependencies inside `VehicleDynamics.ts` and `Powertrain.ts` so `npm run test:sim` runs deterministically in `tsx`. |
| **Reproducibility** | Deterministic fixed-timestep integration; all parameters layered from `vehicle_truth.json` + `car_manifest.json` + `ConfigStore.ts`. |

---

## 2. Why Replace the Previous Hybrid Solver?

The previous `VehicleDynamics.ts` welded two incompatible solvers together:
1. A **2.5D road-plane Euler solver** (`roadPitch`, `roadRoll`, `pitch`, `roll`, `heave`, `y = avgRoadH` gluing, and explicit `-m * a * cgH` weight-transfer torques).
2. A **3D rigid-body quaternion solver** (`bodyQuat`, `omegaWorld`, `vy`, `stepTumbling()`, and 8 chassis probes).

This produced persistent cross-regime bugs:
- **FWD wheelies under WOT**: Double-counting pitch torque (suspension force deficit *plus* fake `-m * a * cgH`) caused sustained nose-up torque whenever front wheels briefly unloaded.
- **Floating/detached wheels**: `WheelPivot` lived outside `chassisGroup`, letting the two frames visually diverge under hard bumps/roll.
- **Steep-cliff deadlocks**: `roadPitch + pitch` triggered `stepTumbling()`, which skipped `powertrain.step()` and froze gears/RPM/boost.
- **Trampoline bank launches**: Adding centripetal banking load to vertical suspension force launched the body skyward in world `+Y`.

---

## 3. Physics Requirements

1. **Single Unified 6-DOF Rigid Body (Zero Mode Switches)**:
   - One state vector at all times: `pos (x, y, z)` (world CG/origin), `vel (vx, vy, vz)`, unit quaternion `quat [x, y, z, w]`, world angular velocity `omega [wx, wy, wz]`.
   - Zero `roadPitch`, `roadRoll`, `heave`, `isTumbling`, or `stepTumbling()` modes.
   - Zero Euler angle clamps — unlimited pitch, roll, yaw, air-time, single flips, and multi-roll tumbling with zero gimbal lock.
2. **True Raycast Suspension with Hard Bump/Droop Limits**:
   - 4 wheel struts cast straight along the chassis' **local down axis** (`-up`).
   - Realistic Mk5 GLI travel from resting stance:
     - Droop (extension): `maxSuspensionTravelM = 0.085 m` (`85 mm`)
     - Bump (compression): `maxBumpTravelM = 0.068 m` (`68 mm`, adjusted by `rideHeightOffsetM`, clamped `[0.032, 0.095]`)
   - Grounded condition: wheel contact point penetrates `surfaceQuery(x, z).height` (`compression >= -maxDroop`).
   - Springs push **outward only** (`Fn >= 0`) — never pull downward toward the ground, making crest air-time and jumps emerge naturally.
   - Progressive bump stop engages past `maxBump` to absorb hard landings smoothly without numerical explosion.
   - Wheels that exceed full droop (`grounded = false`) apply zero normal force and zero tire drive/brake/lateral force.
3. **True Contact-Patch Weight Transfer (`r × F`) — Zero Fake Torques**:
   - All weight transfer (squat, dive, roll, yaw, pitch stability) emerges **strictly** from real tire forces and suspension normal forces applied at their actual 3D lever arms `r_contact = p_contact - p_cg`.
   - No explicit `-m * a * cgH` fake pitch/roll torque term.
   - Anti-roll bars transfer real opposing normal forces between grounded left/right wheels across each axle.
   - Therefore, a **FWD car cannot wheelie** on flat ground under positive forward acceleration.
4. **Combined-Slip Tire Model (Pacejka Magic Formula)**:
   - Preserves Continental SportContact 225/45R17 progressive curve, `tireMuPeak`, `tireLoadSensitivity`, `trackGripMultiplier`, `rearGripBalance`, `XDS` front brake-vectoring diff split, ABS, EBD, and handbrake rear lock.
   - Grip-aware speed-sensitive steering envelope with Ackermann geometry, `steeringSensitivity`, and `steeringLinearity`.
   - Forces resolved in the **local ground tangent plane** orthogonal to the terrain normal, so banked turns naturally generate centripetal support and steep slopes naturally obey gravity (`F_grav = (0, -m*g, 0)`).
5. **Exact Energy Conservation & Steep-Slope Responsiveness**:
   - Pure Newtonian gravity `(0, -m*g, 0)` + normal reaction forces orthogonal to the surface yield natural energy conservation on slopes and crests without artificial slope gluing or velocity hacks.
   - `powertrain.step()` runs **every tick** regardless of orientation, slope, or air-time — never freezing gears, shifts, RPM, or boost on steep cliffs or during flips.
6. **Chassis/Roof Collision, Multi-Roll Tumbling & Auto-Righting**:
   - 8 body collision probes in car local space (4 roof corners, 2 front bumper, 2 rear bumper) with spring-damper normal response and exact `r × F` torque.
   - High roof scraping friction (`muRoof = 1.25`, body/bumper `muBody = 0.72`) brings an inverted sliding car smoothly to a halt.
   - Auto-righting triggers **only** when inverted/on-side relative to the local terrain normal AND settled (`speed < 0.85 m/s`, `|omega| < 0.65 rad/s`) for `1.2 s` — letting multiple rolls and roof slides finish naturally first.
7. **Always-Live Powertrain & Truth Layer Integration**:
   - Zero breaking changes to `Powertrain.ts` (02Q 6MT / DQ250 DSG), `VehicleConfig.ts`, `vehicle_truth.json`, `ConfigStore.ts`, `CarModel.ts`, `CameraRig.ts`, or `SoundEngine.ts`.
   - `VehicleTelemetry` always provides `bodyQuat` (gimbal-free rendering in `CarModel.ts`) plus derived `yaw`, `pitch`, `roll`, `roadPitch`, `roadRoll`, `heave` for HUD, camera, and legacy assertions.

---

## 4. Equations of Motion & Coordinate Frame

- **World frame**: `+X` left, `+Y` up, `+Z` forward (glTF / Three.js convention).
- **Body origin**: Car rest ground plane center (`y = 0` when tires rest flush on `h = 0`).
- **Center of gravity (local)**: `cgLocal = (0, effCgHeightM, 0)`.
- **World inertia tensor**: Computed each substep from diagonal body-frame principal moments `(I_pitch, I_yaw, I_roll)` rotated by `R = mat3(quat)`:
  - `I_world^-1 = R * diag(1/I_xx, 1/I_yy, 1/I_zz) * R^T`
  - `alpha = I_world^-1 * (torque_world - omega × (I_world * omega))`
- **Timestep**: Caller calls `step(FIXED_DT)` at `120 Hz`; `VehicleDynamics` executes **`2` internal substeps at `240 Hz`** (`h = dt / 2`) using semi-implicit symplectic Euler + unit quaternion integration:
  - `v += (F / m) * h`
  - `p += v * h`
  - `omega += alpha * h`
  - `quat = normalize(quat + 0.5 * [omega, 0] * quat * h)`
- **Exact Static Equilibrium at Spawn**:
  - Initial CG height is anchored cleanly so at rest `compression = 0`, `springForce = staticLoad`, `sum(F) = 0`, `sum(tau) = 0`, `v = 0.000 m/s`.

---

## 5. Verification Matrix (`npm run test:sim`)

All existing tests plus strict 6-DOF assertions must pass:
- Idle stays stationary (`0.000 m/s`, zero bounce/drift).
- 6s WOT accelerates cleanly (`> 24.5 m/s`, **no wheelie**: all 4 wheels stay grounded under FWD WOT!).
- Braking stops cleanly (`0.00 m/s`); reverse engages smoothly.
- 18° banked turn stays planted with true roll tilt and barrier containment.
- Ride height & sway bar changes measurably affect steady-state roll angle.
- High-speed lane change settles smoothly without spinout.
- 25% uphill/downhill grade conserves mechanical energy (`E1/E0` within `±0.5%`).
- Ramp launch achieves genuine air-time with all 4 wheels at full droop (`-85 mm`).
- Steep `+110.5%` rock face stays fully responsive, finishes shifting, and slides naturally.
- `CameraRig.ts` slerps and locks cockpit/hood/wheel views directly to `bodyQuat` + `rideHeightOffsetM` (`0.00` position/up error during flips/inclines); cabin view inverts Y look by default with a persisted `Invert Camera Look (X & Y)` toggle.
- `PerformanceCalc.ts` + `TuningScreen.ts` (`U` key) derive live HP/WHP/torque/boost curves, gearing sawtooth, 0–60, 0–100, 1/4 mi, 60–0, top speed, and 70 mph cruise HP directly from `VehicleConfig`.
- Flip onto roof slides to a halt via high roof friction and auto-rights cleanly.
- Strong rotational impulse produces multiple consecutive flips (`> 450°` total rotation).
- All Mountain Pass, Infinite Open World, DSG, truth-layer, manifest, and PS3 gamepad checks remain green.
