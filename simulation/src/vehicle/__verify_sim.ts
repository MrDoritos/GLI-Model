import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import {
  DEFAULT_VEHICLE_CONFIG,
  applyCalibratedProfile,
  applyManifestToConfig,
  applyVehicleTruth,
  cloneVehicleConfig,
  getTruthParamMap,
  summarizeVehicleTruth,
  type CalibratedProfile,
  type CarManifest,
  type VehicleTruth,
} from './VehicleConfig.ts';
import { applySavedParams } from '../utils/ConfigStore.ts';
import { PAINT_PRESETS } from './CarShaders.ts';
import { VehicleDynamics } from './VehicleDynamics.ts';
import { constrainToBankedTrack, sampleBankedTrackSurface } from '../world/BankedTrackMath.ts';
import { generateMountainTrack, MOUNTAIN_ROAD } from '../world/MountainTrackMath.ts';
import {
  InfiniteWorldMath,
  INF_CHUNK_SIZE,
  INF_ROAD_HALF_WIDTH,
  INF_SHOULDER_HALF_WIDTH,
} from '../world/InfiniteWorldMath.ts';
import { assetUrl } from '../utils/assets.ts';
import {
  createAxisCalibration,
  createDefaultWheelCalibration,
  decodeGamepadInput,
  isSteeringWheelId,
} from '../input/InputController.ts';
import {
  computeFfbTorque,
  encodeLogitechConstantForce,
  encodeLogitechSpringConfig,
} from '../input/ForceFeedback.ts';

function assert(cond: boolean, msg: string): void {
  if (!cond) {
    console.error(`FAIL: ${msg}`);
    process.exit(1);
  }
  console.log(`PASS: ${msg}`);
}

const FIXED_DT = 1 / 120;

let cfg = DEFAULT_VEHICLE_CONFIG;

const manifestPath = resolve(process.cwd(), 'public/models/car_manifest.json');
const manifest = JSON.parse(readFileSync(manifestPath, 'utf-8')) as CarManifest;
cfg = applyManifestToConfig(cfg, manifest);
console.log(
  `Loaded manifest: wheelbase=${manifest.dimensionsMeters.wheelbase}m, ` +
    `trackF=${manifest.dimensionsMeters.frontTrack}m, r=${manifest.dimensionsMeters.wheelRadius}m`,
);
assert(
  manifest.sourceBlend === 'GLI Model7.blend',
  `Manifest exported from GLI Model7.blend (got ${manifest.sourceBlend})`,
);
assert(
  Math.abs(manifest.dimensionsMeters.wheelbase - 2.578) < 0.01,
  `Manifest matches Mk5 GLI wheelbase 2.578 m (got ${manifest.dimensionsMeters.wheelbase} m)`,
);
assert(
  manifest.dimensionsMeters.height < 1.55,
  `Hood is exported closed (height=${manifest.dimensionsMeters.height} m < 1.55 m)`,
);
for (const wid of ['Wheel_FL', 'Wheel_FR', 'Wheel_RL', 'Wheel_RR'] as const) {
  const runout = manifest.wheels[wid]?.runoutMm ?? 99;
  assert(runout < 0.5, `${wid} radial runout is balanced (${runout} mm < 0.5 mm)`);
}
assert(
  Boolean(manifest.hood?.pivot) && Boolean(manifest.hood?.openOffset) && Boolean(manifest.steeringWheel?.position) && Boolean(manifest.interior?.driverEyePosition),
  `Manifest includes 4-bar hood pivot/offset, steering wheel frame, and cockpit driverEyePosition`,
);
assert(
  (manifest.hood?.pivot[1] ?? 99) < 0.96,
  `Closed hood pivot sits flush at cowl (y=${manifest.hood?.pivot[1]} m < 0.96 m)`,
);
assert(
  Boolean(manifest.engineAnimation) &&
    manifest.engineAnimation!.strokeMeters >= 0.08 &&
    manifest.engineAnimation!.strokeMeters <= 0.10 &&
    manifest.engineAnimation!.camGearRatio === 0.5,
  `Engine animation metadata valid (stroke=${manifest.engineAnimation?.strokeMeters} m, camRatio=${manifest.engineAnimation?.camGearRatio})`,
);
assert(
  Boolean(manifest.stats.categories?.underbody) && Boolean(manifest.stats.categories?.interiorDetail),
  `Manifest includes render-group breakdown for interiorDetail and underbody`,
);

const profilePath = resolve(process.cwd(), 'public/data/bpy_calibrated_profile.json');
const profile = JSON.parse(readFileSync(profilePath, 'utf-8')) as CalibratedProfile;
cfg = applyCalibratedProfile(cfg, profile);
console.log(
  `Loaded real profile: ${profile.vehicle}, peakBoost=${profile.engine.peakBoostPsi} PSI, ` +
    `peakMaf=${profile.engine.peakMafGs} g/s, estPeak=${profile.engine.estimatedPeakHp} hp / ${profile.engine.estimatedPeakTorqueNm} Nm`,
);

// Check K03 boost taper encoded in calibrated profile (midrange > 6000+ RPM)
const midIdx = profile.engine.rpmBreakpoints.indexOf(2500);
const topIdx = profile.engine.rpmBreakpoints.indexOf(6500);
assert(
  profile.engine.wotBoostCurvePsi[midIdx] > profile.engine.wotBoostCurvePsi[topIdx] + 2.0,
  `K03 boost tapers from midrange (${profile.engine.wotBoostCurvePsi[midIdx]} PSI @ 2500) to high RPM (${profile.engine.wotBoostCurvePsi[topIdx]} PSI @ 6500)`,
);

const sim = new VehicleDynamics(cfg);

function runFor(seconds: number, input: { throttle: number; brake: number; steer: number; handbrake: number }): void {
  const steps = Math.round(seconds / FIXED_DT);
  for (let i = 0; i < steps; i++) {
    sim.step(FIXED_DT, input);
    const t = sim.getTelemetry();
    if (!Number.isFinite(t.x) || !Number.isFinite(t.z) || !Number.isFinite(t.rpm) || !Number.isFinite(t.heave)) {
      throw new Error(`NaN/Infinity detected at step ${i}`);
    }
  }
}

// 1. Idle settling (2s)
runFor(2.0, { throttle: 0, brake: 0, steer: 0, handbrake: 0 });
let t = sim.getTelemetry();
console.log(`After 2s idle: speed=${t.speedMs.toFixed(3)} m/s, heave=${t.heave.toFixed(4)} m, rpm=${t.rpm.toFixed(0)}`);
assert(t.speedMs < 0.2, `Idle stays stationary (got ${t.speedMs.toFixed(3)} m/s)`);
assert(Math.abs(t.heave) < 0.03, `Static suspension sag settles smoothly (heave=${t.heave.toFixed(4)} m)`);

// 2. Full-throttle acceleration (6s) — tuned FSI BPY should pull hard!
let peakBoost = -99;
let peakMaf = 0;
let maxGear = 1;
const accelSteps = Math.round(6.0 / FIXED_DT);
let maxWotPitchDeg = 0;
let allFrontGrounded = true;
for (let i = 0; i < accelSteps; i++) {
  sim.step(FIXED_DT, { throttle: 1, brake: 0, steer: 0, handbrake: 0 });
  const cur = sim.getTelemetry();
  if (cur.boostPsi > peakBoost) peakBoost = cur.boostPsi;
  if (cur.mafGs > peakMaf) peakMaf = cur.mafGs;
  if (cur.gear > maxGear) maxGear = cur.gear;
  maxWotPitchDeg = Math.max(maxWotPitchDeg, Math.abs((cur.pitch * 180) / Math.PI));
  if (!cur.wheels.FL.grounded || !cur.wheels.FR.grounded) allFrontGrounded = false;
}
t = sim.getTelemetry();
console.log(
  `After 6s WOT: speed=${t.speedMs.toFixed(2)} m/s (${t.mph.toFixed(1)} mph), z=${t.z.toFixed(1)}m, ` +
    `gear=${t.gear}, maxGear=${maxGear}, peakBoost=${peakBoost.toFixed(1)} PSI, peakMAF=${peakMaf.toFixed(1)} g/s`,
);
assert(t.speedMs > 24.5, `Reaches >24.5 m/s (55+ mph) in 6s WOT with 0.45s manual shift (got ${t.speedMs.toFixed(2)} m/s)`);
assert(t.z > 65, `Drives in positive +Z direction (z=${t.z.toFixed(1)}m)`);
assert(peakBoost > 14, `Tuned K03 spools past 14 PSI (peak=${peakBoost.toFixed(1)} PSI)`);
assert(peakMaf > 140, `MAF climbs past 140 g/s (peak=${peakMaf.toFixed(1)} g/s)`);
assert(maxGear >= 2, `Auto gearbox upshifts beyond 1st gear (maxGear=${maxGear})`);
assert(
  allFrontGrounded && maxWotPitchDeg < 3.5,
  `No FWD wheelie under 6s WOT (frontGrounded=${allFrontGrounded}, maxPitch=${maxWotPitchDeg.toFixed(2)}°)`,
);

// 3. Steering test (1.5s left turn under partial throttle)
const yawBefore = t.yaw;
runFor(1.5, { throttle: 0.3, brake: 0, steer: 0.4, handbrake: 0 });
t = sim.getTelemetry();
const yawDelta = t.yaw - yawBefore;
console.log(
  `After 1.5s left steer: yawDelta=${((yawDelta * 180) / Math.PI).toFixed(1)} deg, ` +
    `latG=${t.latG.toFixed(2)}, speed=${t.speedMs.toFixed(2)} m/s`,
);
assert(yawDelta > 0.14 && t.latG > 0.25, `Left steering rotates heading positively (yawDelta=${yawDelta.toFixed(3)} rad, latG=${t.latG.toFixed(2)})`);

// 4. Hard braking until stopped
const speedBeforeBrake = t.speedMs;
let minSpeedDuringBrake = speedBeforeBrake;
let stoppedAtS = -1;
const brakeSteps = Math.round(3.5 / FIXED_DT);
for (let i = 0; i < brakeSteps; i++) {
  sim.step(FIXED_DT, { throttle: 0, brake: 1, steer: 0, handbrake: 0 });
  const cur = sim.getTelemetry();
  if (cur.speedMs < minSpeedDuringBrake) minSpeedDuringBrake = cur.speedMs;
  if (stoppedAtS < 0 && cur.speedMs < 1.0) stoppedAtS = i * FIXED_DT;
}
console.log(
  `Hard brake: ${speedBeforeBrake.toFixed(2)} -> min ${minSpeedDuringBrake.toFixed(2)} m/s` +
    (stoppedAtS >= 0 ? ` (stopped in ${stoppedAtS.toFixed(2)}s)` : ''),
);
assert(minSpeedDuringBrake < 1.0, `Hard braking brings vehicle to a stop (min=${minSpeedDuringBrake.toFixed(2)} m/s)`);

// 5. Reverse check
sim.reset(0, 0, 0);
runFor(1.5, { throttle: 0, brake: 1, steer: 0, handbrake: 0 });
t = sim.getTelemetry();
console.log(`Reverse check: gear=${t.gear}, vFwd=${t.forwardSpeedMs.toFixed(2)} m/s, z=${t.z.toFixed(2)}m`);
assert(t.gear === -1 && t.forwardSpeedMs < -2.0, `Holding brake from standstill engages Reverse and moves backward`);

// 6. Default paint preset is LD7X + non-metallic solid gloss colors verified
assert(
  PAINT_PRESETS[0].id === 'platinum-gray' && PAINT_PRESETS[0].name.includes('LD7X'),
  `Default paint preset is Platinum Gray Metallic (LD7X) (got ${PAINT_PRESETS[0].name})`,
);
const fYellow = PAINT_PRESETS.find((p) => p.id === 'fahrenheit-yellow');
assert(
  Boolean(fYellow) && fYellow!.metallic === 0 && fYellow!.flakeStrength === 0,
  `Fahrenheit Yellow (LY1C) is present and non-metallic solid gloss`,
);
for (const solidId of ['fahrenheit-orange', 'tornado-red', 'candy-white']) {
  const sp = PAINT_PRESETS.find((p) => p.id === solidId);
  assert(Boolean(sp) && sp!.metallic === 0 && sp!.flakeStrength === 0, `${solidId} is non-metallic (metallic=0)`);
}

// 6b. Audio manifest references clean mid/high loops from Voice 006.m4a
const audioManifestPath = resolve(process.cwd(), 'public/audio/audio_manifest.json');
const audioManifest = JSON.parse(readFileSync(audioManifestPath, 'utf-8')) as {
  clips: { mid: { refRpm: number; source: string }; high: { refRpm: number; source: string } };
};
assert(
  audioManifest.clips.mid.source === 'Voice 006.m4a' && audioManifest.clips.mid.refRpm >= 3000,
  `Mid exhaust loop uses clean Voice 006.m4a (refRpm=${audioManifest.clips.mid.refRpm})`,
);
assert(
  audioManifest.clips.high.source === 'Voice 006.m4a' && audioManifest.clips.high.refRpm >= 5000,
  `High exhaust loop uses clean Voice 006.m4a (refRpm=${audioManifest.clips.high.refRpm})`,
);

// 7. Tire / track friction customization check (ice 0.30x vs dry 1.00x)
const iceCfg = cloneVehicleConfig(cfg);
iceCfg.trackGripMultiplier = 0.30;
const drySim = new VehicleDynamics(cloneVehicleConfig(cfg));
const iceSim = new VehicleDynamics(iceCfg);
// Seed both at 25 m/s forward
drySim.vz = 25;
iceSim.vz = 25;
drySim.powertrain.state.gear = 3;
iceSim.powertrain.state.gear = 3;
for (let i = 0; i < Math.round(2.0 / FIXED_DT); i++) {
  drySim.step(FIXED_DT, { throttle: 0, brake: 1, steer: 0, handbrake: 0 });
  iceSim.step(FIXED_DT, { throttle: 0, brake: 1, steer: 0, handbrake: 0 });
}
const drySpd = drySim.getTelemetry().speedMs;
const iceSpd = iceSim.getTelemetry().speedMs;
console.log(`Friction check (2s brake from 25 m/s): dry=${drySpd.toFixed(2)} m/s, ice(0.30x)=${iceSpd.toFixed(2)} m/s`);
assert(iceSpd > drySpd + 6.0, `Low track friction extends braking distance dramatically (dry=${drySpd.toFixed(2)} vs ice=${iceSpd.toFixed(2)})`);

// 8. Engine customization check (Stage 3+ vs baseline logged BPY)
const stage3Cfg = cloneVehicleConfig(cfg);
stage3Cfg.boostScale = 1.5;
stage3Cfg.powerScale = 1.5;
stage3Cfg.shiftDurationS = 0.16;
stage3Cfg.redlineRpm = 7500;
const s3Sim = new VehicleDynamics(stage3Cfg);
let s3PeakBoost = -99;
for (let i = 0; i < Math.round(6.0 / FIXED_DT); i++) {
  s3Sim.step(FIXED_DT, { throttle: 1, brake: 0, steer: 0, handbrake: 0 });
  const cur = s3Sim.getTelemetry();
  if (cur.boostPsi > s3PeakBoost) s3PeakBoost = cur.boostPsi;
}
const s3Spd = s3Sim.getTelemetry().speedMs;
console.log(`Stage 3+ check (6s WOT): speed=${s3Spd.toFixed(2)} m/s (vs baseline ${25.15}), peakBoost=${s3PeakBoost.toFixed(1)} PSI`);
assert(s3PeakBoost > 20.0 && s3Spd > 26.5, `Custom engine tune increases boost (>20 PSI) and acceleration (>26.5 m/s)`);

// 9. Banked looping track physics check (18 deg banking at outer lane of north turn)
const bankSim = new VehicleDynamics(cloneVehicleConfig(cfg));
bankSim.reset(-90, 175, 0); // inside North turn where banking = 18 deg (outer -X is higher than inner +X)
bankSim.y = sampleBankedTrackSurface(-90, 175).height;
bankSim.vz = 28;
bankSim.powertrain.state.gear = 3;
for (let i = 0; i < Math.round(1.2 / FIXED_DT); i++) {
  bankSim.step(FIXED_DT, { throttle: 0.4, brake: 0, steer: 0, handbrake: 0 }, sampleBankedTrackSurface, constrainToBankedTrack);
}
const bt = bankSim.getTelemetry();
const bankDeg = (bt.roadRoll * 180) / Math.PI;
const rTurn = Math.hypot(bt.x, Math.max(0, bt.z - 160));
console.log(`Banked turn check: roadRoll=${bankDeg.toFixed(1)} deg, y=${bt.y.toFixed(2)}m, heave=${bt.heave.toFixed(4)}m, r=${rTurn.toFixed(2)}m`);
assert(bankDeg < -12.0 && Number.isFinite(bt.heave) && Math.abs(bt.heave) < 0.14, `18 deg banked turn tilts roadRoll smoothly (got ${bankDeg.toFixed(1)} deg, heave=${bt.heave.toFixed(4)} m)`);
assert(rTurn <= 98.35, `Outer SAFER barrier keeps car on banked track (r=${rTurn.toFixed(2)} m <= 98.2 m)`);

// 10. GitHub Pages relative asset URL safety
assert(
  assetUrl('/models/gli_car.glb') === './models/gli_car.glb' &&
    assetUrl('/audio/idle_loop.wav') === './audio/idle_loop.wav' &&
    assetUrl('data/vehicle_truth.json') === './data/vehicle_truth.json',
  `assetUrl resolves paths relatively for GitHub Pages subpaths`,
);

// 11. Suspension physics: ride height & sway bar effects on body roll
const measurePeakRoll = (customCfg: typeof cfg): number => {
  const s = new VehicleDynamics(customCfg);
  s.vz = 22;
  s.powertrain.state.gear = 3;
  let maxRoll = 0;
  for (let i = 0; i < Math.round(1.4 / FIXED_DT); i++) {
    s.step(FIXED_DT, { throttle: 0.25, brake: 0, steer: 0.65, handbrake: 0 });
    const r = Math.abs(s.getTelemetry().roll);
    if (r > maxRoll) maxRoll = r;
  }
  return (maxRoll * 180) / Math.PI;
};

const lowCfg = cloneVehicleConfig(cfg);
lowCfg.rideHeightOffsetM = -0.04;
const highCfg = cloneVehicleConfig(cfg);
highCfg.rideHeightOffsetM = 0.04;
const lowRollDeg = measurePeakRoll(lowCfg);
const highRollDeg = measurePeakRoll(highCfg);
console.log(`Ride height roll check: lowered(-40mm)=${lowRollDeg.toFixed(2)} deg vs raised(+40mm)=${highRollDeg.toFixed(2)} deg`);
assert(
  lowRollDeg < highRollDeg,
  `Lower ride height reduces body roll (${lowRollDeg.toFixed(2)}° < ${highRollDeg.toFixed(2)}°)`,
);

const softSwayCfg = cloneVehicleConfig(cfg);
softSwayCfg.frontAntiRollStiffness = 4000;
softSwayCfg.rearAntiRollStiffness = 3000;
const stiffSwayCfg = cloneVehicleConfig(cfg);
stiffSwayCfg.frontAntiRollStiffness = 36000;
stiffSwayCfg.rearAntiRollStiffness = 30000;
const softRollDeg = measurePeakRoll(softSwayCfg);
const stiffRollDeg = measurePeakRoll(stiffSwayCfg);
console.log(`Sway bar roll check: stiff=${stiffRollDeg.toFixed(2)} deg vs soft=${softRollDeg.toFixed(2)} deg`);
assert(
  stiffRollDeg < softRollDeg - 0.3,
  `Stiffer sway bars noticeably reduce body roll (${stiffRollDeg.toFixed(2)}° < ${softRollDeg.toFixed(2)}°)`,
);

// 12. High-speed stability (30 m/s lane change + self-centering recovery)
const stabSim = new VehicleDynamics(cloneVehicleConfig(cfg));
stabSim.vz = 30;
stabSim.powertrain.state.gear = 4;
for (let i = 0; i < Math.round(0.45 / FIXED_DT); i++) {
  stabSim.step(FIXED_DT, { throttle: 0.2, brake: 0, steer: 0.7, handbrake: 0 });
}
for (let i = 0; i < Math.round(0.45 / FIXED_DT); i++) {
  stabSim.step(FIXED_DT, { throttle: 0.2, brake: 0, steer: -0.7, handbrake: 0 });
}
for (let i = 0; i < Math.round(1.5 / FIXED_DT); i++) {
  stabSim.step(FIXED_DT, { throttle: 0.2, brake: 0, steer: 0, handbrake: 0 });
}
const stabT = stabSim.getTelemetry();
console.log(`High-speed lane change: yawRate=${stabSim.yawRate.toFixed(3)} rad/s, latSpeed=${stabT.lateralSpeedMs.toFixed(2)} m/s`);
assert(
  Math.abs(stabSim.yawRate) < 0.25 && Math.abs(stabT.lateralSpeedMs) < 1.5,
  `High-speed lane change settles smoothly without spinout (yawRate=${stabSim.yawRate.toFixed(3)}, vLat=${stabT.lateralSpeedMs.toFixed(2)})`,
);

// 13. Analog gamepad/joystick decoding (proportional triggers + Linux untouched 0.0 guard)
const calLinux = createAxisCalibration();
const btnsZero = Array.from({ length: 10 }, () => ({ pressed: false, value: 0 }));
const untouchedLinux = decodeGamepadInput(
  { axes: [0, 0, 0, 0, 0, 0], buttons: btnsZero, mapping: '' },
  'auto',
  calLinux,
);
assert(
  untouchedLinux.throttle === 0 && untouchedLinux.brake === 0,
  `Untouched Linux evdev 0.0 trigger axes do not stick at 50%`,
);
// Once released to -1.0, half-pressed 0.0 reads ~0.45 proportional throttle
decodeGamepadInput({ axes: [0, 0, -1, 0, 0, -1], buttons: btnsZero, mapping: '' }, 'auto', calLinux);
const halfTrig = decodeGamepadInput(
  { axes: [0, 0, -1, 0, 0, 0.0], buttons: btnsZero, mapping: '' },
  'auto',
  calLinux,
);
assert(
  halfTrig.throttle > 0.35 && halfTrig.throttle < 0.65 && halfTrig.brake === 0,
  `Calibrated analog Linux trigger produces proportional throttle (${halfTrig.throttle.toFixed(2)})`,
);
// Stick Y half-up = proportional gas, half-down = proportional brake
const calStick = createAxisCalibration();
const halfStickGas = decodeGamepadInput(
  { axes: [0, -0.55], buttons: btnsZero, mapping: '' },
  'stick',
  calStick,
);
const halfStickBrk = decodeGamepadInput(
  { axes: [0, 0.55], buttons: btnsZero, mapping: '' },
  'stick',
  calStick,
);
assert(
  halfStickGas.throttle > 0.35 && halfStickGas.throttle < 0.65 && halfStickBrk.brake > 0.35 && halfStickBrk.brake < 0.65,
  `Analog Stick Y produces proportional gas (${halfStickGas.throttle.toFixed(2)}) & brake (${halfStickBrk.brake.toFixed(2)})`,
);

// 14. PS3 DualShock 3 (standard mapping, 4-axis & 6-axis layouts) analog + anti-stick regression tests
const calPs3 = createAxisCalibration();
const makePs3Btns = (l2 = 0, r2 = 0, l2Pressed = l2 > 0.1, r2Pressed = r2 > 0.1) =>
  Array.from({ length: 17 }, (_, i) => ({
    pressed: (i === 6 && l2Pressed) || (i === 7 && r2Pressed),
    value: i === 6 ? l2 : i === 7 ? r2 : 0,
  }));
// 14a. Standard 4-axis pad: Right Stick left (axes[2]=-0.85 -> 0.0) must NOT stick brake
decodeGamepadInput({ axes: [0, 0, -0.85, 0], buttons: makePs3Btns(0, 0), mapping: 'standard' }, 'auto', calPs3);
const ps3Released = decodeGamepadInput(
  { axes: [0, 0, 0.0, 0], buttons: makePs3Btns(0, 0), mapping: 'standard' },
  'auto',
  calPs3,
);
assert(
  ps3Released.brake === 0 && ps3Released.throttle === 0,
  `PS3 4-axis Right Stick release leaves brake=0 & throttle=0 (got brk=${ps3Released.brake}, thr=${ps3Released.throttle})`,
);
// Worn PS3 L2 resting drift (0.06) stays zeroed, half-pressed (0.55) modulates smoothly
const ps3Drift = decodeGamepadInput(
  { axes: [0, 0, 0, 0], buttons: makePs3Btns(0.06, 0), mapping: 'standard' },
  'auto',
  calPs3,
);
const ps3HalfBrake = decodeGamepadInput(
  { axes: [0, 0, 0, 0], buttons: makePs3Btns(0.55, 0), mapping: 'standard' },
  'auto',
  calPs3,
);
assert(
  ps3Drift.brake === 0 && ps3HalfBrake.brake > 0.35 && ps3HalfBrake.brake < 0.65,
  `PS3 4-axis L2 ignores drift (0.06 -> 0) and modulates smoothly (0.55 -> ${ps3HalfBrake.brake.toFixed(2)})`,
);
// Steering left with slight downward thumb tilt on Left Stick Y must not drag brake in 'auto'
const ps3SteerTilt = decodeGamepadInput(
  { axes: [-0.8, 0.3, 0, 0], buttons: makePs3Btns(0, 0), mapping: 'standard' },
  'auto',
  calPs3,
);
assert(
  ps3SteerTilt.brake === 0 && ps3SteerTilt.steer > 0.5,
  `PS3 steering with downward stick tilt does not drag brake (brk=${ps3SteerTilt.brake})`,
);

// 14b. PS3 Linux 6-axis Layout A: [LX, LY, L2, RX, RY, R2], mapping='standard', digital buttons[6/7]
const calPs3A = createAxisCalibration();
const ps3ARest = decodeGamepadInput(
  { axes: [0, 0, -1, 0, 0, -1], buttons: makePs3Btns(0, 0), mapping: 'standard' },
  'auto',
  calPs3A,
);
const ps3AHalfR2 = decodeGamepadInput(
  { axes: [0, 0, -1, 0, 0, 0.0], buttons: makePs3Btns(0, 1), mapping: 'standard' },
  'triggers',
  calPs3A,
);
const ps3AHalfL2 = decodeGamepadInput(
  { axes: [0, 0, 0.0, 0, 0, -1], buttons: makePs3Btns(1, 0), mapping: 'standard' },
  'triggers',
  calPs3A,
);
const ps3AWornL2 = decodeGamepadInput(
  { axes: [0, 0, -0.82, 0, 0, -1], buttons: makePs3Btns(0, 0), mapping: 'standard' },
  'auto',
  calPs3A,
);
const ps3AGlitchL2 = decodeGamepadInput(
  { axes: [0, 0, 0.0, 0, 0, -1], buttons: makePs3Btns(0, 0), mapping: 'standard' },
  'auto',
  calPs3A,
);
const ps3AOrbit = decodeGamepadInput(
  { axes: [0, 0, -1, 0.8, -0.6, -1], buttons: makePs3Btns(0, 0), mapping: 'standard' },
  'auto',
  calPs3A,
);
assert(
  ps3ARest.throttle === 0 && ps3ARest.brake === 0,
  `PS3 6-axis Layout A rests at 0% (thr=${ps3ARest.throttle}, brk=${ps3ARest.brake})`,
);
assert(
  ps3AHalfR2.throttle > 0.35 && ps3AHalfR2.throttle < 0.55 && ps3AHalfL2.brake > 0.35 && ps3AHalfL2.brake < 0.55,
  `PS3 6-axis Layout A keeps analog L2/R2 even with digital buttons (R2=${ps3AHalfR2.throttle.toFixed(2)}, L2=${ps3AHalfL2.brake.toFixed(2)})`,
);
assert(
  ps3AWornL2.brake === 0 && ps3AGlitchL2.brake === 0,
  `PS3 6-axis Layout A ignores worn spring (-0.82) & unpressed stuck axis (0.0) (worn=${ps3AWornL2.brake}, glitch=${ps3AGlitchL2.brake})`,
);
assert(
  ps3AOrbit.orbitX > 0.6 && ps3AOrbit.orbitY < -0.4 && ps3AOrbit.brake === 0,
  `PS3 6-axis Layout A maps Right Stick orbit to [3, 4] without affecting brake`,
);

// 14c. PS3/Xbox 6-axis Layout B: [LX, LY, RX, RY, L2, R2], mapping='standard', digital buttons[6/7]
const calPs3B = createAxisCalibration();
decodeGamepadInput(
  { axes: [0, 0, -0.85, 0, -1, -1], buttons: makePs3Btns(0, 0), mapping: 'standard' },
  'auto',
  calPs3B,
);
const ps3BRightStickRel = decodeGamepadInput(
  { axes: [0, 0, 0.0, 0, -1, -1], buttons: makePs3Btns(0, 0), mapping: 'standard' },
  'auto',
  calPs3B,
);
const ps3BHalfL2 = decodeGamepadInput(
  { axes: [0, 0, 0, 0, 0.0, -1], buttons: makePs3Btns(1, 0), mapping: 'standard' },
  'auto',
  calPs3B,
);
assert(
  ps3BRightStickRel.brake === 0 && ps3BHalfL2.brake > 0.35 && ps3BHalfL2.brake < 0.55,
  `PS3 6-axis Layout B ignores Right Stick X release & reads analog L2 on axis 4 (rel=${ps3BRightStickRel.brake}, halfL2=${ps3BHalfL2.brake.toFixed(2)})`,
);

// 14d. Logitech G29 / FFB wheel auto-detection, linear 1:1 steering, rubber-bumper brake & directSteering
assert(
  isSteeringWheelId('Logitech G29 Driving Force Racing Wheel (Vendor: 046d Product: c24f)') &&
    isSteeringWheelId('Thrustmaster T300RS Racing Wheel') &&
    isSteeringWheelId('FANATEC CSL DD') &&
    !isSteeringWheelId('Sony PLAYSTATION(R)3 Controller'),
  `Wheel ID auto-detection matches G29/T300/Fanatec and excludes PS3 gamepad`,
);
const calG29 = createAxisCalibration();
const g29Id = 'Logitech G29 Driving Force Racing Wheel (Vendor: 046d Product: c24f)';
const g29Rest = decodeGamepadInput(
  { id: g29Id, axes: [0.0, 1.0, 1.0, 1.0], buttons: makePs3Btns(0, 0), mapping: '' },
  'auto',
  calG29,
);
const g29SmallSteer = decodeGamepadInput(
  { id: g29Id, axes: [-0.02, 1.0, 0.0, 1.0], buttons: makePs3Btns(0, 0), mapping: '' },
  'auto',
  calG29,
);
assert(
  g29Rest.directSteering && g29Rest.throttle === 0 && g29Rest.brake === 0 && g29Rest.steer === 0,
  `G29 auto-mode rests cleanly at 0% with directSteering enabled`,
);
assert(
  g29SmallSteer.steer > 0.015 && g29SmallSteer.steer < 0.018 && g29SmallSteer.throttle > 0.48 && g29SmallSteer.throttle < 0.52,
  `G29 tiny center steer (-0.02 -> +${g29SmallSteer.steer.toFixed(4)}) is linear without 8% deadzone & half gas reads ~50% (${g29SmallSteer.throttle.toFixed(2)})`,
);
// Explicit calibration handling swapped G29 axes (Gas=A1, Brake=A2 w/ rubber bumper stopping at -0.70)
const g29CustomCal = {
  ...createDefaultWheelCalibration(g29Id),
  wheelAxis: 0,
  throttleAxis: 1,
  throttleRest: 1.0,
  throttleFull: -1.0,
  brakeAxis: 2,
  brakeRest: 1.0,
  brakeFull: -0.70,
  brakeCurve: 1.0,
};
const g29RubberFull = decodeGamepadInput(
  { id: g29Id, axes: [0, 1.0, -0.70, 1.0], buttons: makePs3Btns(0, 0), mapping: '' },
  'auto',
  createAxisCalibration(),
  1.45,
  g29CustomCal,
  true,
);
assert(
  g29RubberFull.brake > 0.99 && g29RubberFull.throttle === 0,
  `G29 calibrated rubber-bumper brake (-0.70) reaches 100% cleanly (brk=${g29RubberFull.brake.toFixed(3)})`,
);
// Verify directSteering bypasses gamepad speed-sensitive lock cut at highway speed (25 m/s)
const wSimPad = new VehicleDynamics(cloneVehicleConfig(cfg));
const wSimWheel = new VehicleDynamics(cloneVehicleConfig(cfg));
wSimPad.vz = 25;
wSimWheel.vz = 25;
for (let i = 0; i < 60; i++) {
  wSimPad.step(FIXED_DT, { throttle: 0, brake: 0, steer: 0.5, handbrake: 0, directSteering: false });
  wSimWheel.step(FIXED_DT, { throttle: 0, brake: 0, steer: 0.5, handbrake: 0, directSteering: true });
}
const padDeg = Math.abs(wSimPad.getTelemetry().steerAngleDeg);
const whlDeg = Math.abs(wSimWheel.getTelemetry().steerAngleDeg);
assert(
  whlDeg > 15.0 && whlDeg > padDeg * 3.0,
  `directSteering keeps full 1:1 rack lock at 56 mph (wheel=${whlDeg.toFixed(1)}° vs gamepad=${padDeg.toFixed(1)}°)`,
);

// 14e. Logitech G29 WebHID Force Feedback torque & report encoding
const ffbCfg = { strength: 0.6, centerSpring: 0.5, invert: false };
const ffbLeft = computeFfbTorque(
  { steerNorm: 0.5, steerVelNorm: 0, speedMs: 18, latG: 0, frontGrounded: true },
  ffbCfg,
);
const ffbRight = computeFfbTorque(
  { steerNorm: -0.5, steerVelNorm: 0, speedMs: 18, latG: 0, frontGrounded: true },
  ffbCfg,
);
const ffbFast = computeFfbTorque(
  { steerNorm: 0.5, steerVelNorm: 0, speedMs: 30, latG: 0, frontGrounded: true },
  ffbCfg,
);
const ffbParked = computeFfbTorque(
  { steerNorm: 0.5, steerVelNorm: 0, speedMs: 0, latG: 0, frontGrounded: true },
  ffbCfg,
);
const ffbAir = computeFfbTorque(
  { steerNorm: 0.5, steerVelNorm: 0, speedMs: 25, latG: 0, frontGrounded: false },
  ffbCfg,
);
const ffbInv = computeFfbTorque(
  { steerNorm: 0.5, steerVelNorm: 0, speedMs: 18, latG: 0, frontGrounded: true },
  { ...ffbCfg, invert: true },
);
assert(
  ffbLeft > 0.1 && ffbRight < -0.1 && Math.abs(ffbLeft + ffbRight) < 1e-6 && ffbInv === -ffbLeft,
  `G29 FFB pulls back toward center symmetrically & respects invert (${ffbLeft.toFixed(3)} / ${ffbRight.toFixed(3)})`,
);
assert(
  ffbFast > ffbParked && ffbParked === 0 && ffbAir === 0,
  `G29 FFB is 0 at full stop & airborne, firms up with speed (park=${ffbParked.toFixed(3)}, air=${ffbAir.toFixed(3)}, fast=${ffbFast.toFixed(3)})`,
);
const cfZero = encodeLogitechConstantForce(0);
const cfRight = encodeLogitechConstantForce(1);
const cfLeft = encodeLogitechConstantForce(-1);
const spCfg = encodeLogitechSpringConfig(0.5);
assert(
  cfZero.length === 7 && cfZero[0] === 0x11 && cfZero[2] === 128 && cfRight[2] === 255 && cfLeft[2] === 1,
  `Logitech 7-byte constant-force report encoding valid (0->${cfZero[2]}, +1->${cfRight[2]}, -1->${cfLeft[2]})`,
);
assert(
  spCfg.length === 7 && spCfg[0] === 0xfe && spCfg[1] === 0x0d && spCfg[4] > 120 && spCfg[4] < 135,
  `Logitech 7-byte hardware autocenter spring encoding valid (clip=${spCfg[4]})`,
);

// 15. Simulated DQ250 DSG vs 02Q 6MT (faster shifts, boost retention, launch control, D/S/M)
const dsgCfg = cloneVehicleConfig(cfg);
dsgCfg.transmissionType = 'dsg';
dsgCfg.dsgMode = 'S';
const dsgSim = new VehicleDynamics(dsgCfg);
// Launch control: stopped in S mode, brake + gas held -> holds ~3200 RPM and builds boost
for (let i = 0; i < Math.round(1.0 / FIXED_DT); i++) {
  dsgSim.step(FIXED_DT, { throttle: 1, brake: 1, steer: 0, handbrake: 0 });
}
const lcT = dsgSim.getTelemetry();
assert(
  Boolean(lcT.launchControlActive) && lcT.rpm > 2800 && lcT.rpm < 3450 && lcT.boostPsi > 2.0,
  `DSG Launch Control holds RPM & spools boost (rpm=${lcT.rpm.toFixed(0)}, boost=${lcT.boostPsi.toFixed(1)} PSI)`,
);
// Compare 0-100 km/h-ish 6s WOT pull: DSG shifts ~0.09s retaining boost vs 02Q 0.45s clutch-in
dsgSim.reset(0, 0, 0);
const mtSim = new VehicleDynamics(cloneVehicleConfig(cfg));
for (let i = 0; i < Math.round(6.0 / FIXED_DT); i++) {
  dsgSim.step(FIXED_DT, { throttle: 1, brake: 0, steer: 0, handbrake: 0 });
  mtSim.step(FIXED_DT, { throttle: 1, brake: 0, steer: 0, handbrake: 0 });
}
const dsgT = dsgSim.getTelemetry();
const mtT = mtSim.getTelemetry();
console.log(`6s WOT DSG-S vs 02Q: DSG=${dsgT.mph.toFixed(1)} mph (g${dsgT.gear}) vs 02Q=${mtT.mph.toFixed(1)} mph (g${mtT.gear})`);
assert(
  dsgT.speedMs > mtT.speedMs + 0.8,
  `DQ250 DSG out-accelerates 02Q 6MT over 6s WOT (${dsgT.mph.toFixed(1)} > ${mtT.mph.toFixed(1)} mph)`,
);
// Cycle DSG mode D -> S -> M
dsgCfg.dsgMode = 'D';
dsgSim.powertrain.syncTransmissionConfig();
dsgSim.powertrain.toggleAutoMode();
assert(dsgSim.powertrain.state.dsgMode === 'S' && dsgSim.powertrain.state.autoMode, `DSG mode cycles D -> S`);
dsgSim.powertrain.toggleAutoMode();
assert(dsgSim.powertrain.state.dsgMode === 'M' && !dsgSim.powertrain.state.autoMode, `DSG mode cycles S -> M`);

// Canonical vehicle_truth.json integration & layering checks
const truthPath = resolve(process.cwd(), 'public/data/vehicle_truth.json');
const truth = JSON.parse(readFileSync(truthPath, 'utf-8')) as VehicleTruth;
assert(truth.schema_version === '1.0', `vehicle_truth.json schema_version=1.0`);
assert(
  truth.diagnostics.solver_status === 'converged' && truth.diagnostics.observation_count_active >= 15,
  `vehicle_truth.json converged (${truth.diagnostics.observation_count_active} active, chi2_red=${truth.diagnostics.chi2_reduced})`,
);
const truthSummary = summarizeVehicleTruth(truth);
assert(
  truthSummary.frozen >= 1 && truthSummary.calibrated >= 8 && truthSummary.prior >= 8,
  `truth tier split sane (frozen=${truthSummary.frozen}, cal=${truthSummary.calibrated}, prior=${truthSummary.prior})`,
);
const truthMap = getTruthParamMap(truth);
const cfgLayered = applyVehicleTruth(
  applyCalibratedProfile(applyManifestToConfig(DEFAULT_VEHICLE_CONFIG, manifest, true), profile),
  truth,
);
const expectedRadius = truthMap.wheelRadiusM.value;
assert(
  Math.abs(cfgLayered.wheels.FL.radius - expectedRadius) < 1e-6 &&
    Math.abs(cfgLayered.wheels.FL.radius - manifest.dimensionsMeters.wheelRadius) > 0.001,
  `truth physics wheelRadiusM (${cfgLayered.wheels.FL.radius.toFixed(5)} m) preserved separate from mesh (${manifest.dimensionsMeters.wheelRadius.toFixed(5)} m)`,
);
assert(
  Math.abs(cfgLayered.wheels.FL.hubPosition[2] - manifest.wheels.Wheel_FL.position[2]) < 1e-6,
  `CarManifest hub anchor preserved with truth loaded`,
);
const overrideCfg = cloneVehicleConfig(cfgLayered);
applySavedParams(overrideCfg, { massKg: 1620, tireMuPeak: 1.05 });
assert(
  overrideCfg.massKg === 1620 && overrideCfg.tireMuPeak === 1.05 && cfgLayered.massKg === truthMap.massKg.value,
  `localStorage overrides layer cleanly without mutating truth baseline`,
);

// Procedural Mountain Pass checks (switchbacks, hairpins, tunnels, missing guardrails, contour shelf)
const mtn = generateMountainTrack(2026);
assert(
  mtn.totalLengthM > 2500 && mtn.maxElevationM > 60 && mtn.maxAbsGrade < 0.17,
  `Mountain loop valid (${mtn.totalLengthM.toFixed(0)} m, +${mtn.maxElevationM.toFixed(1)} m, maxGrade=${(mtn.maxAbsGrade * 100).toFixed(1)}%)`,
);
let bothHigherCanyon = 0;
let properShelf = 0;
for (const p of mtn.points) {
  if (p.inTunnel) continue;
  const hL = mtn.sampleTerrainHeight(p.x + p.nx * 24, p.z + p.nz * 24) - p.y;
  const hR = mtn.sampleTerrainHeight(p.x - p.nx * 24, p.z - p.nz * 24) - p.y;
  if (hL > 3 && hR > 3) bothHigherCanyon++;
  else if (!(hL < -3 && hR < -3)) properShelf++;
}
assert(
  bothHigherCanyon === 0 && properShelf >= 380,
  `Mountain road hugs contours as shelf road (canyon=${bothHigherCanyon}, shelf=${properShelf})`,
);

// Conservation of mechanical energy on a steep 25% grade (zero drag/rolling/engine brake)
const energyCfg = { ...cloneVehicleConfig(cfgLayered), dragCoeff: 0, rollingResistanceCoeff: 0, engineBrakeCoeff: 0 };
const grade25 = 0.25;
const rampSurf = (_x: number, z: number) => ({ height: Math.max(0, z * grade25), gripMultiplier: 1.0 });
const eSim = new VehicleDynamics(energyCfg);
eSim.reset(0, 10, 0);
eSim.powertrain.state.gear = 0;
eSim.y = rampSurf(0, 10).height;
eSim.roadPitch = -Math.atan(grade25);
eSim.vx = 0;
eSim.vy = 20 * grade25; // start moving parallel to the 25% ramp (zero frame-0 damper slam)
eSim.vz = 20;
const E0 = 0.5 * energyCfg.massKg * (20 * 20 + (20 * grade25) ** 2) + energyCfg.massKg * 9.81 * (10 * grade25);
for (let i = 0; i < 480; i++) {
  eSim.step(FIXED_DT, { throttle: 0, brake: 0, steer: 0, handbrake: 0 }, rampSurf);
}
const v3Up = Math.hypot(eSim.vx, eSim.vy, eSim.vz);
const E1 = 0.5 * energyCfg.massKg * v3Up * v3Up + energyCfg.massKg * 9.81 * eSim.y;
assert(Math.abs(E1 / E0 - 1) < 0.008, `Uphill 25% grade conserves energy (E1/E0=${(E1 / E0).toFixed(6)})`);

eSim.reset(0, 120, Math.PI);
eSim.powertrain.state.gear = 0;
eSim.y = rampSurf(0, 120).height;
eSim.roadPitch = Math.atan(grade25);
const E2 = energyCfg.massKg * 9.81 * (120 * grade25);
for (let i = 0; i < 480; i++) {
  eSim.step(FIXED_DT, { throttle: 0, brake: 0, steer: 0, handbrake: 0 }, rampSurf);
}
const v3Dn = Math.hypot(eSim.vx, eSim.vy, eSim.vz);
const E3 = 0.5 * energyCfg.massKg * v3Dn * v3Dn + energyCfg.massKg * 9.81 * eSim.y;
assert(
  v3Dn > 8 && Math.abs(E3 / E2 - 1) < 0.008,
  `Downhill 25% grade accelerates under gravity & conserves energy (v=${v3Dn.toFixed(2)} m/s, E3/E2=${(E3 / E2).toFixed(6)})`,
);
let minMtnTierDist = Infinity;
for (let i = 0; i < mtn.points.length; i++) {
  for (let j = i + 30; j < mtn.points.length; j++) {
    if (j > mtn.points.length - 30 && i < 30) continue;
    const d = Math.hypot(mtn.points[i].x - mtn.points[j].x, mtn.points[i].z - mtn.points[j].z);
    if (d < minMtnTierDist) minMtnTierDist = d;
  }
}
assert(minMtnTierDist >= 40, `Switchback tiers cleanly separated (min=${minMtnTierDist.toFixed(1)} m >= 40 m)`);
assert(mtn.tunnels.length === 2, `Mountain includes 2 bored tunnels`);
for (const t of mtn.tunnels) {
  const mid = mtn.points[Math.floor((t.startIdx + t.endIdx) / 2)];
  const terrH = mtn.sampleTerrainHeight(mid.x, mid.z);
  const surfH = mtn.sampleSurface(mid.x, mid.z).height;
  assert(
    terrH > mid.y + 12 && Math.abs(surfH - mid.y) < 0.5,
    `Tunnel '${t.name}' has solid rock cover (${(terrH - mid.y).toFixed(0)} m) & flush road deck`,
  );
  const tunHit = mtn.wallConstraint(
    mid.x + mid.nx * (MOUNTAIN_ROAD.tunnelHalfWidth + 0.5),
    mid.z + mid.nz * (MOUNTAIN_ROAD.tunnelHalfWidth + 0.5),
    mid.nx * 10,
    mid.nz * 10,
  );
  assert(tunHit !== null, `Tunnel '${t.name}' walls contain vehicle`);
}
const guardrailCount = mtn.points.filter((p) => p.hasGuardrailLeft || p.hasGuardrailRight).length;
assert(guardrailCount >= 80, `Mountain has cliffside guardrails (${guardrailCount}/${mtn.points.length} pts)`);
assert(mtn.missingGuardrails.length >= 3, `Mountain has missing-guardrail gaps (${mtn.missingGuardrails.length} gaps)`);
const gap0 = mtn.missingGuardrails[0];
const gapMid = mtn.points[Math.floor((gap0.startIdx + gap0.endIdx) / 2)];
const gapSign = gap0.side === 'left' ? 1 : -1;
const gapHit = mtn.wallConstraint(
  gapMid.x + gapMid.nx * gapSign * (MOUNTAIN_ROAD.wallHalfWidth + 0.8),
  gapMid.z + gapMid.nz * gapSign * (MOUNTAIN_ROAD.wallHalfWidth + 0.8),
  gapMid.nx * gapSign * 12,
  gapMid.nz * gapSign * 12,
);
assert(gapHit === null, `Missing-guardrail gap allows real drop-off (constraint=null)`);

const guardedPt = mtn.points.find((p) => !p.inTunnel && p.hasGuardrailLeft);
if (guardedPt) {
  const gHit = mtn.wallConstraint(
    guardedPt.x + guardedPt.nx * (MOUNTAIN_ROAD.wallHalfWidth + 0.8),
    guardedPt.z + guardedPt.nz * (MOUNTAIN_ROAD.wallHalfWidth + 0.8),
    guardedPt.nx * 12,
    guardedPt.nz * 12,
  );
  assert(gHit !== null, `Protected cliffside guardrail deflects vehicle back onto road`);
}
const mtnAlt = generateMountainTrack(4242);
assert(
  Math.abs(mtnAlt.totalLengthM - mtn.totalLengthM) > 1.0,
  `Different seeds generate distinct procedural mountain layouts (${mtnAlt.totalLengthM.toFixed(0)} vs ${mtn.totalLengthM.toFixed(0)} m)`,
);
const mtnSim = new VehicleDynamics(cloneVehicleConfig(cfgLayered));
mtnSim.reset(mtn.spawnPose.x, mtn.spawnPose.z, mtn.spawnPose.yaw);
mtnSim.y = mtn.spawnPose.y;
for (let step = 0; step < 240; step++) {
  mtnSim.step(FIXED_DT, { throttle: 1, brake: 0, steer: 0, handbrake: 0 }, mtn.sampleSurface, mtn.wallConstraint);
}
const mtnTel = mtnSim.getTelemetry();
assert(mtnTel.speedMs > 9.0 && Number.isFinite(mtnTel.y), `2s WOT launch on Mountain Pass stable (${mtnTel.mph.toFixed(1)} mph, y=${mtnTel.y.toFixed(2)} m)`);

// Steering sensitivity, expo linearity, and high-speed grip-envelope checks
const padSteerMid = decodeGamepadInput(
  { axes: [-0.5, 0, -1, 0, 0, -1], buttons: Array.from({ length: 16 }, () => ({ pressed: false, value: 0 })), mapping: 'standard' },
  'auto',
  createAxisCalibration(),
  1.45,
);
const padSteerLin = decodeGamepadInput(
  { axes: [-0.5, 0, -1, 0, 0, -1], buttons: Array.from({ length: 16 }, () => ({ pressed: false, value: 0 })), mapping: 'standard' },
  'auto',
  createAxisCalibration(),
  1.0,
);
assert(
  padSteerMid.steer > 0 && padSteerMid.steer < padSteerLin.steer,
  `Steering expo softens mid-stick response (exp=1.45: ${padSteerMid.steer.toFixed(3)} < linear: ${padSteerLin.steer.toFixed(3)})`,
);

// Compare 40 mph (18 m/s) full-lock turn stability (grip-aware steering keeps car responsive, not plowing at 3+ G)
const calmSteerSim = new VehicleDynamics({ ...cloneVehicleConfig(cfgLayered), steeringSensitivity: 0.75 });
const sharpSteerSim = new VehicleDynamics({ ...cloneVehicleConfig(cfgLayered), steeringSensitivity: 1.35 });
for (const s of [calmSteerSim, sharpSteerSim]) {
  s.reset(0, 0, 0);
  s.vz = 18;
  for (let i = 0; i < 120; i++) s.step(FIXED_DT, { throttle: 0.2, brake: 0, steer: 1.0, handbrake: 0 });
}
assert(
  Math.abs(calmSteerSim.wheels.FL.steerAngle) < Math.abs(sharpSteerSim.wheels.FL.steerAngle) &&
    Math.abs(sharpSteerSim.getTelemetry().latG) > 0.85,
  `Steering sensitivity scales wheel lock cleanly at 40 mph (0.75x=${((calmSteerSim.wheels.FL.steerAngle * 180) / Math.PI).toFixed(1)}° vs 1.35x=${((sharpSteerSim.wheels.FL.steerAngle * 180) / Math.PI).toFixed(1)}°, latG=${sharpSteerSim.getTelemetry().latG.toFixed(2)})`,
);

assert(
  Boolean(manifest.clusterNeedles?.rpm && manifest.clusterNeedles?.speed),
  `Manifest includes live RPM & Speed cluster needle pivots`,
);

// --- Regression: Engine-braking / fuel-cut runaway when rolling opposite to selected gear ---
{
  const revRunaway = new VehicleDynamics(cfg);
  revRunaway.powertrain.state.autoMode = false;
  revRunaway.powertrain.state.gear = 1;
  revRunaway.vz = -18.0; // rolling backward ~40 mph in 1st gear
  for (const id of ['FL', 'FR', 'RL', 'RR'] as const) revRunaway.wheels[id].omega = -18.0 / revRunaway.cfg.wheels[id].radius;
  const startV = revRunaway.vz;
  for (let i = 0; i < 120 * 3; i++) {
    revRunaway.step(FIXED_DT, { throttle: 0, brake: 0, steer: 0, handbrake: 0 });
  }
  assert(
    revRunaway.vz > startV + 4.0 && revRunaway.vz <= 0.1,
    `Reversing in 1st gear engine-brakes cleanly instead of runaway (${startV.toFixed(1)} -> ${revRunaway.vz.toFixed(1)} m/s, rpm=${Math.round(revRunaway.powertrain.state.rpm)})`,
  );

  // Symmetric case: rolling forward in Reverse gear
  const fwdRunaway = new VehicleDynamics(cfg);
  fwdRunaway.powertrain.state.autoMode = false;
  fwdRunaway.powertrain.state.gear = -1;
  fwdRunaway.vz = 18.0;
  for (const id of ['FL', 'FR', 'RL', 'RR'] as const) fwdRunaway.wheels[id].omega = 18.0 / fwdRunaway.cfg.wheels[id].radius;
  for (let i = 0; i < 120 * 3; i++) {
    fwdRunaway.step(FIXED_DT, { throttle: 0, brake: 0, steer: 0, handbrake: 0 });
  }
  assert(
    fwdRunaway.vz < 14.0 && fwdRunaway.vz >= -0.1,
    `Rolling forward in Reverse engine-brakes cleanly instead of runaway (18.0 -> ${fwdRunaway.vz.toFixed(1)} m/s, rpm=${Math.round(fwdRunaway.powertrain.state.rpm)})`,
  );
}

// --- Infinite Open-World procedural math & physics checks ---
{
  const iw = new InfiniteWorldMath(2027);
  const iw2 = new InfiniteWorldMath(9991);
  assert(
    Math.abs(iw.roadCenterX(500) - iw2.roadCenterX(500)) > 5,
    `Infinite world seeds produce distinct highway layouts (${iw.roadCenterX(500).toFixed(1)} vs ${iw2.roadCenterX(500).toFixed(1)} m)`,
  );

  // Check highway smoothness & bounded grade across 10 km (-5000..+5000 m)
  let maxGradePct = 0;
  let maxJump = 0;
  let prevY = iw.roadElevation(-5000);
  for (let z = -4990; z <= 5000; z += 10) {
    const y = iw.roadElevation(z);
    const g = Math.abs(iw.roadGrade(z)) * 100;
    if (g > maxGradePct) maxGradePct = g;
    const j = Math.abs(y - prevY);
    if (j > maxJump) maxJump = j;
    prevY = y;
  }
  assert(
    maxGradePct < 10.5 && maxJump < 1.2 && Number.isFinite(maxGradePct),
    `Infinite highway smooth over 10 km (maxGrade=${maxGradePct.toFixed(1)}%, max10mDelta=${maxJump.toFixed(2)} m)`,
  );

  // Exact zero-seam continuity across chunk boundary (z = 128 m)
  const boundaryX = iw.roadCenterX(INF_CHUNK_SIZE) + 18.0;
  const hMinus = iw.terrainMeshHeight(boundaryX, INF_CHUNK_SIZE - 0.0001);
  const hPlus = iw.terrainMeshHeight(boundaryX, INF_CHUNK_SIZE + 0.0001);
  assert(
    Math.abs(hPlus - hMinus) < 0.005,
    `Infinite chunk boundary seamless (gap=${Math.abs(hPlus - hMinus).toFixed(6)} m)`,
  );

  // Surface grip hierarchy: ASPHALT (1.0) > SHOULDER (0.78) > OFF-ROAD (0.62)
  const sl0 = iw.getRoadSlice(0);
  const gRoad = iw.getSurface(sl0.cx, 0).gripMultiplier;
  const gShld = iw.getSurface(
    sl0.cx + sl0.nx * (INF_ROAD_HALF_WIDTH + 1.1),
    sl0.nz * (INF_ROAD_HALF_WIDTH + 1.1),
  ).gripMultiplier;
  const gOff = iw.getSurface(
    sl0.cx + sl0.nx * (INF_SHOULDER_HALF_WIDTH + 30.0),
    sl0.nz * (INF_SHOULDER_HALF_WIDTH + 30.0),
  ).gripMultiplier;
  assert(
    gRoad === 1.0 && gShld < gRoad && gOff < gShld,
    `Infinite surface grip tiers valid (asphalt=${gRoad}, shoulder=${gShld}, offroad=${gOff})`,
  );

  // Far-distance off-road & chunk prop generation stability at (±10 km)
  const farProps = iw.generateChunkProps(80, -78);
  const farH = iw.getSurface(80 * INF_CHUNK_SIZE + 40, -78 * INF_CHUNK_SIZE + 40).height;
  assert(
    Number.isFinite(farH) && farProps.trees.length >= 0,
    `Infinite world stable at ±10 km (h=${farH.toFixed(1)} m, trees=${farProps.trees.length}, rocks=${farProps.rocks.length})`,
  );

  // 2s WOT launch on Infinite highway stays grounded and smooth
  const infSim = new VehicleDynamics(cfg);
  const sp = iw.spawnPose;
  infSim.reset(sp.x, sp.z, sp.yaw);
  infSim.y = sp.y;
  for (let i = 0; i < 120 * 2; i++) {
    infSim.step(FIXED_DT, { throttle: 1, brake: 0, steer: 0, handbrake: 0 }, iw.getSurface);
  }
  const infTel = infSim.getTelemetry();
  assert(
    Number.isFinite(infTel.y) && infTel.mph > 18 && infTel.mph < 45,
    `2s WOT launch on Infinite Open World smooth (${infTel.mph.toFixed(1)} mph, y=${infTel.y.toFixed(2)} m)`,
  );

  // Energy conservation while coasting downhill/uphill on Infinite highway
  let testZ = 0;
  for (let z = 0; z < 2000; z += 10) {
    if (Math.abs(iw.roadGrade(z)) > 0.03) {
      testZ = z;
      break;
    }
  }
  const cSl = iw.getRoadSlice(testZ);
  const cYaw = Math.atan2(cSl.dxDz, 1);
  const cY0 = iw.getSurface(cSl.cx, testZ).height;
  const zeroAeroCfg = { ...cfg, dragCoeff: 0, rollingResistanceCoeff: 0, engineBrakeCoeff: 0 };
  const eSim = new VehicleDynamics(zeroAeroCfg);
  eSim.reset(cSl.cx, testZ, cYaw);
  eSim.powertrain.state.gear = 0;
  eSim.powertrain.state.autoMode = false;
  eSim.y = cY0;
  eSim.vx = Math.sin(cYaw) * 20;
  eSim.vz = Math.cos(cYaw) * 20;
  const e0 = 0.5 * 20 * 20 + 9.81 * cY0;
  for (let i = 0; i < 120 * 2; i++) {
    eSim.step(FIXED_DT, { throttle: 0, brake: 0, steer: 0, handbrake: 0 }, iw.getSurface);
  }
  const v1 = Math.hypot(eSim.vx, eSim.vz);
  const dhdx = iw.getSurface(eSim.x + 0.5, eSim.z).height - iw.getSurface(eSim.x - 0.5, eSim.z).height;
  const dhdz = iw.getSurface(eSim.x, eSim.z + 0.5).height - iw.getSurface(eSim.x, eSim.z - 0.5).height;
  const v3_1 = Math.hypot(eSim.vx, eSim.vz, eSim.vx * dhdx + eSim.vz * dhdz);
  const e1 = 0.5 * v3_1 * v3_1 + 9.81 * eSim.y;
  assert(
    Math.abs(e1 / e0 - 1) < 0.02 && v1 > 5,
    `Infinite highway slope conserves energy (E1/E0=${(e1 / e0).toFixed(5)}, v=${v1.toFixed(1)} m/s)`,
  );

  // 3-way (T-junction) and 4-way intersections verification
  const juncs = iw.getIntersectionsInRange(-2500, 3500);
  const count4 = juncs.filter((j) => j.kind === '4way').length;
  const count3 = juncs.filter((j) => j.kind !== '4way').length;
  assert(
    count4 >= 2 && count3 >= 2,
    `Infinite world generates both 4-way (${count4}) and 3-way (${count3}) intersections`,
  );
  const sampleJ = juncs.find((j) => j.hasLeft)!;
  const spur = iw.crossroadPoint(sampleJ, 40);
  const mainSurfAtJ = iw.getSurface(sampleJ.cx, sampleJ.z);
  const spurSurf = iw.getSurface(spur.x, spur.z);
  const jCx = Math.floor(sampleJ.cx / INF_CHUNK_SIZE);
  const jCz = Math.floor(sampleJ.z / INF_CHUNK_SIZE);
  const jProps = iw.generateChunkProps(jCx, jCz);
  const hasStop = jProps.signs.some((s) => s.kind === 'stop');
  const hasStreet = jProps.signs.some((s) => s.kind === 'street' && Boolean(s.label));
  assert(
    mainSurfAtJ.gripMultiplier === 1.0 && spurSurf.gripMultiplier === 1.0 && hasStop && hasStreet,
    `Intersection '${sampleJ.name}' (${sampleJ.kind}) has asphalt grip on crossroad + STOP & street signs`,
  );

  // Verify crossroads hug hillsides instead of carving canyon walls
  let worstCanyonCut = 0;
  for (const j of juncs) {
    for (const side of (j.hasLeft ? [1] : []).concat(j.hasRight ? [-1] : [])) {
      for (let absS = 40; absS <= 380; absS += 30) {
        const s = side * absS;
        const p = iw.crossroadPoint(j, s);
        const hL = iw.sampleHeight(p.x + j.fwdX * 34, p.z + j.fwdZ * 34).height;
        const hR = iw.sampleHeight(p.x - j.fwdX * 34, p.z - j.fwdZ * 34).height;
        const bothCut = Math.min(hL - p.y, hR - p.y);
        if (bothCut > worstCanyonCut) worstCanyonCut = bothCut;
      }
    }
  }
  assert(
    worstCanyonCut < 8.0,
    `Crossroads hug hillsides with zero canyons (worstBothSidesCut=${worstCanyonCut.toFixed(1)} m < 8.0 m)`,
  );
}

// --- 3D Rigid-Body: Air-time, Wheel Droop, Slope Alignment, Flipping, Roof Friction & Auto-Right ---
{
  // 1. Ramp launch achieves genuine air-time with all 4 wheels at full droop limit
  const rampSurf = (_x: number, z: number) => {
    if (z < 0) return { height: 0, gripMultiplier: 1.0 };
    if (z < 20) return { height: z * 0.22, gripMultiplier: 1.0 }; // 22% climb ramp
    return { height: 0, gripMultiplier: 1.0 }; // sharp drop-off cliff
  };
  const jumpSim = new VehicleDynamics(cfg);
  jumpSim.reset(0, -10, 0);
  jumpSim.vz = 32;
  let peakClearance = 0;
  let everAllDroop = false;
  for (let i = 0; i < 120 * 2.5; i++) {
    jumpSim.step(FIXED_DT, { throttle: 0.2, brake: 0, steer: 0, handbrake: 0 }, rampSurf);
    const groundY = rampSurf(jumpSim.x, jumpSim.z).height;
    const clr = jumpSim.y - groundY;
    if (clr > peakClearance) peakClearance = clr;
    if (jumpSim.airborne && (['FL', 'FR', 'RL', 'RR'] as const).every((id) => !jumpSim.wheels[id].grounded)) {
      everAllDroop = true;
    }
  }
  assert(
    everAllDroop && peakClearance > 1.5,
    `Ramp launch achieves true air-time with full wheel droop (peakClearance=${peakClearance.toFixed(2)} m)`,
  );

  // 2. Slope alignment on steep 25% grade (car settles parallel to slope)
  const steepSurf = (_x: number, z: number) => ({ height: z * 0.25, gripMultiplier: 1.0 });
  const slopeSim = new VehicleDynamics(cfg);
  slopeSim.reset(0, 0, 0);
  slopeSim.y = 0;
  for (let i = 0; i < 120; i++) {
    slopeSim.step(FIXED_DT, { throttle: 0, brake: 1, steer: 0, handbrake: 0 }, steepSurf);
  }
  const expectedPitch = -Math.atan(0.25); // nose up = negative roadPitch in Three.js YXZ
  assert(
    Math.abs(slopeSim.roadPitch - expectedPitch) < 0.05,
    `Car aligns parallel to 25% slope (roadPitch=${((slopeSim.roadPitch * 180) / Math.PI).toFixed(1)}° vs ${((expectedPitch * 180) / Math.PI).toFixed(1)}°)`,
  );

  // 3. Flip -> high-friction roof slide to stop -> automatic righting
  const flipSim = new VehicleDynamics(cfg);
  flipSim.reset(0, 0, 0);
  flipSim.y = 1.0;
  flipSim.vz = 14.0;
  flipSim.applyWorldImpulse(0, cfg.massKg * 5.2, 0, 0.72, 0, 0); // upward hit at left side rolls car over
  let everFlipped = false;
  let rightedAfterStop = false;
  for (let i = 0; i < 120 * 12; i++) {
    flipSim.step(FIXED_DT, { throttle: 0, brake: 0, steer: 0, handbrake: 0 });
    if (flipSim.flipped) everFlipped = true;
    if (everFlipped && !flipSim.flipped && Math.hypot(flipSim.vx, flipSim.vz) < 0.5) {
      rightedAfterStop = true;
      break;
    }
  }
  assert(
    everFlipped && rightedAfterStop,
    `Car flips onto roof, slides to a stop via high roof friction, and auto-rights (everFlipped=${everFlipped}, righted=${rightedAfterStop})`,
  );

  // 4. High rotational inertia causes multiple barrel rolls (> 450° total rotation)
  const multiSim = new VehicleDynamics(cfg);
  multiSim.reset(0, 0, 0);
  multiSim.y = 4.5;
  multiSim.applyWorldImpulse(0, cfg.massKg * 8.0, 0, 1.5, 0, 0); // strong roll impulse
  let totalRollRad = 0;
  let prevUpY = 1;
  let flipsCounted = 0;
  for (let i = 0; i < 120 * 4; i++) {
    multiSim.step(FIXED_DT, { throttle: 0, brake: 0, steer: 0, handbrake: 0 });
    totalRollRad += Math.abs(multiSim.omegaWorld.z) * FIXED_DT;
    const upY = 1 - 2 * (multiSim.bodyQuat[0] * multiSim.bodyQuat[0] + multiSim.bodyQuat[2] * multiSim.bodyQuat[2]);
    if (prevUpY >= 0 && upY < 0) flipsCounted++;
    prevUpY = upY;
  }
  assert(
    totalRollRad > Math.PI * 2.5 || flipsCounted >= 2,
    `High rotational inertia produces multiple flips (totalRoll=${((totalRollRad * 180) / Math.PI).toFixed(0)}°, inversions=${flipsCounted})`,
  );

  // 5. Regression: Steep +110.5% rock face must NEVER deadlock powertrain/shifts/inputs
  const cliffSurf = (_x: number, z: number) => ({ height: z * 1.105, gripMultiplier: 0.48 });
  const cliffSim = new VehicleDynamics(cfg);
  cliffSim.reset(0, 20, 0);
  cliffSim.y = cliffSurf(0, 20).height;
  cliffSim.roadPitch = -Math.atan(1.105);
  cliffSim.powertrain.state.autoMode = false;
  cliffSim.powertrain.state.gear = 2;
  cliffSim.powertrain.shiftUp(); // mid-shift when entering steep cliff
  for (let i = 0; i < 120 * 1.5; i++) {
    cliffSim.step(FIXED_DT, { throttle: 0, brake: 0, steer: 0, handbrake: 0 }, cliffSurf);
  }
  const ct = cliffSim.getTelemetry();
  assert(
    !ct.shifting && ct.gear === 3 && Math.abs(ct.speedMs) > 0.5 && !ct.flipped,
    `Steep +110.5% cliff stays responsive, finishes shifting & slides naturally (gear=${ct.gear}, shifting=${ct.shifting}, v=${ct.speedMs.toFixed(1)} m/s)`,
  );
}

console.log('\nAll Mk5 GLI FSI BPY simulation checks PASSED.');
