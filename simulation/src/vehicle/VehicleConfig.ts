import { assetUrl } from '../utils/assets.ts';

export type WheelId = 'FL' | 'FR' | 'RL' | 'RR';
export type TransmissionType = '02q' | 'dsg';
export type DsgMode = 'D' | 'S' | 'M';

export interface ManifestWheel {
  position: [number, number, number]; // glTF (+X left, +Y up, +Z forward)
  mountQuaternion?: [number, number, number, number];
  radius: number;
  width: number;
  runoutMm?: number;
  isFront: boolean;
  isLeft: boolean;
}

export interface ManifestCategoryStats {
  meshCount: number;
  rawTriangles: number;
  exportedTriangles: number;
}

export interface CarManifest {
  sourceBlend: string;
  modelFile: string;
  exportedAt?: number;
  scaleFactor: number;
  coordinateSystem: {
    forward: string;
    up: string;
    left: string;
  };
  dimensionsMeters: {
    width: number;
    length: number;
    height: number;
    wheelbase: number;
    frontTrack: number;
    rearTrack: number;
    wheelRadius: number;
    tireWidth: number;
    groundClearance: number;
  };
  wheels: Record<`Wheel_${WheelId}`, ManifestWheel>;
  hood?: {
    pivot: [number, number, number];
    openOffset?: [number, number, number];
    openAngleDeg: number;
  };
  steeringWheel?: {
    position: [number, number, number];
    mountQuaternion: [number, number, number, number];
  };
  interior?: {
    driverEyePosition: [number, number, number];
    driverEyePitchRad?: number;
  };
  engineAnimation?: {
    strokeMeters: number;
    crankRadiusMeters: number;
    conrodLengthMeters: number;
    camGearRatio: number;
  };
  clusterNeedles?: {
    rpm?: { nodeName: string; position: [number, number, number]; mountQuaternion: [number, number, number, number] };
    speed?: { nodeName: string; position: [number, number, number]; mountQuaternion: [number, number, number, number] };
  };
  stats: {
    rawTriangles: number;
    exportedTriangles: number;
    meshCount: number;
    highRes: boolean;
    categories?: Record<string, ManifestCategoryStats>;
  };
}

export interface ReplayBookmark {
  label: string;
  startSec: number;
  endSec: number;
  summary: string;
}

export interface CalibratedProfile {
  vehicle: string;
  transmission: string;
  sourceCsv: string;
  sampleCount: number;
  durationSeconds: number;
  distanceKm: number;
  sampleRateHz: number;
  gpsLagSeconds: number;
  ambientPressureMbar: number;
  elevationM: number;
  imuCalibration: {
    uUp: [number, number, number];
    uFwd: [number, number, number];
    uLeft: [number, number, number];
    idleGravityMs2: number;
    corrLongGps: number;
    corrLatGps: number;
    corrYawGps: number;
  };
  gearbox: {
    kRpmPerMs: number[];
    totalGearRatios: number[];
    reverseTotalRatio: number;
    estimatedShiftDurationS: number;
    idleRpm: number;
    maxObservedRpm: number;
    redlineRpm: number;
  };
  engine: {
    rpmBreakpoints: number[];
    wotBoostCurvePsi: number[];
    wotMafCurveGs: number[];
    wotTorqueCurveNm: number[];
    naBaseTorqueCurveNm: number[];
    estimatedPeakTorqueNm: number;
    estimatedPeakTorqueRpm: number;
    estimatedPeakHp: number;
    estimatedPeakHpRpm: number;
    peakBoostPsi: number;
    peakMafGs: number;
    boostSpoolRate: number;
    boostBleedRate: number;
  };
  dynamicsEnvelope: {
    maxAccelG: number;
    p99AccelG: number;
    maxBrakeG: number;
    p99BrakeG: number;
    maxLatG: number;
    p99LatG: number;
    maxSpeedMph: number;
    roadVertRmsMs2: number;
  };
  bookmarks: ReplayBookmark[];
}

export interface WheelSpec {
  id: WheelId;
  hubPosition: [number, number, number];
  radius: number;
  width: number;
  isFront: boolean;
  isLeft: boolean;
}

export interface VehicleConfig {
  name: string;
  massKg: number;
  frontWeightBias: number; // fraction on front axle (e.g. 0.60)
  cgHeightM: number;
  wheelbaseM: number;
  frontTrackM: number;
  rearTrackM: number;
  pitchInertia: number; // kg*m^2
  rollInertia: number; // kg*m^2
  yawInertia: number; // kg*m^2

  // Suspension
  rideHeightOffsetM: number; // -0.055 .. +0.045 m (negative = lowered)
  suspensionRestLengthM: number;
  maxSuspensionTravelM: number; // max droop (extension) from resting stance, m
  maxBumpTravelM?: number; // max bump (compression) from resting stance, m
  frontSpringRate: number; // N/m per wheel
  rearSpringRate: number; // N/m per wheel
  frontBumpDamping: number; // N*s/m
  frontReboundDamping: number; // N*s/m
  rearBumpDamping: number; // N*s/m
  rearReboundDamping: number; // N*s/m
  bumpDampingScale: number; // live multiplier (0.35 .. 2.20)
  reboundDampingScale: number; // live multiplier (0.35 .. 2.20)
  frontAntiRollStiffness: number; // N/m difference
  rearAntiRollStiffness: number; // N/m difference
  roadVertRmsMs2: number; // empirical road roughness RMS (m/s^2)

  // Steering
  maxSteerDegLowSpeed: number;
  maxSteerDegHighSpeed: number;
  steerHighSpeedRefMs: number;
  steerAckermann: number;
  steeringSensitivity: number; // multiplier on grip-aware speed steering envelope (0.35 .. 1.80)
  steeringLinearity: number; // expo curve on analog stick/wheel (1.0 = linear, 1.45 = gentle center)

  // Tires & Brakes
  tireMuPeak: number;
  trackGripMultiplier: number;
  rearGripBalance: number;
  tireLoadSensitivity: number;
  tireCorneringStiffnessFront: number;
  tireCorneringStiffnessRear: number;
  rollingResistanceCoeff: number;
  maxBrakeTorquePerWheel: number; // N*m
  frontBrakeBias: number;
  handbrakeRearTorque: number; // N*m

  // Aero & Environment
  dragCoeff: number;
  frontalAreaM2: number;
  airDensity: number;
  ambientPressureMbar: number;

  // Powertrain (Mk5 VW Jetta GLI 2.0T FSI BPY Tuned + 02Q 6MT or simulated DQ250 DSG)
  transmissionType: TransmissionType;
  dsgMode: DsgMode;
  useDsgRatios: boolean;
  dsgShiftDurationS: number; // ~0.09 s wet dual-clutch handoff
  dsgTorqueCutFrac: number; // 0..1 fraction of torque cut during DSG upshift (0.55 = keeps 45%)
  dsgLaunchRpm: number; // launch control hold RPM (S/M mode while braked)
  dsgGearRatios: number[]; // Mk5 DQ250 dual FD: 4.059 (1-4), 3.136 (5-6)
  idleRpm: number;
  redlineRpm: number;
  engineInertia: number;
  engineBrakeCoeff: number;
  maxBoostPsi: number;
  boostScale: number;
  powerScale: number;
  finalDriveScale: number;
  vacuumPsi: number;
  boostSpoolRate: number;
  boostBleedRate: number;
  totalGearRatios: number[]; // index 0 = 1st .. 5 = 6th (gear * final drive)
  reverseTotalRatio: number;
  shiftDurationS: number;
  drivetrainEfficiency: number;
  xdsDiffLock: number; // 0..1 electronic differential lock on FWD front axle

  // Calibrated RPM-indexed curves (from real VCDS log)
  rpmBreakpoints: number[];
  wotBoostCurvePsi: number[];
  wotMafCurveGs: number[];
  naBaseTorqueCurveNm: number[];

  wheels: Record<WheelId, WheelSpec>;
}

// Defaults calibrated to Mk5 VW Jetta GLI (2006-2008, 2.0T FSI BPY Tuned, VW 02Q 6MT)
export const DEFAULT_VEHICLE_CONFIG: VehicleConfig = {
  name: 'Mk5 VW Jetta GLI 2.0T FSI (BPY Tuned)',
  massKg: 1540, // curb ~1465 kg + driver (prior_estimate ±55 kg; CAT scale target ±5 kg)
  frontWeightBias: 0.60,
  cgHeightM: 0.50,
  wheelbaseM: 2.578,
  frontTrackM: 1.4916, // VW Classix 1K0601025AN8Z8KT (17x7J ET54) matched to GLI Model7.blend
  rearTrackM: 1.4916,
  pitchInertia: 2320,
  rollInertia: 720,
  yawInertia: 2520,

  rideHeightOffsetM: 0.0,
  suspensionRestLengthM: 0.31,
  maxSuspensionTravelM: 0.085, // ~85 mm droop (realistic sport-lowered Mk5 GLI, not 120 mm)
  maxBumpTravelM: 0.068, // ~68 mm bump before progressive bump stop
  frontSpringRate: 36000,
  rearSpringRate: 30000,
  frontBumpDamping: 3800,
  frontReboundDamping: 4800,
  rearBumpDamping: 3100,
  rearReboundDamping: 4100,
  bumpDampingScale: 1.0,
  reboundDampingScale: 1.0,
  frontAntiRollStiffness: 16000,
  rearAntiRollStiffness: 11000,
  roadVertRmsMs2: 0.95,

  maxSteerDegLowSpeed: 34,
  maxSteerDegHighSpeed: 3.2,
  steerHighSpeedRefMs: 38,
  steerAckermann: 0.65,
  steeringSensitivity: 1.0,
  steeringLinearity: 1.45,

  tireMuPeak: 1.18,
  trackGripMultiplier: 1.0,
  rearGripBalance: 1.0,
  tireLoadSensitivity: 0.000016,
  tireCorneringStiffnessFront: 14.0,
  tireCorneringStiffnessRear: 17.5,
  rollingResistanceCoeff: 0.013,
  maxBrakeTorquePerWheel: 2650,
  frontBrakeBias: 0.68,
  handbrakeRearTorque: 3200,

  dragCoeff: 0.31,
  frontalAreaM2: 2.22,
  airDensity: 1.11, // ~860 m elevation
  ambientPressureMbar: 910,

  transmissionType: '02q',
  dsgMode: 'S',
  useDsgRatios: true,
  dsgShiftDurationS: 0.09,
  dsgTorqueCutFrac: 0.55,
  dsgLaunchRpm: 3200,
  // Mk5 2.0T FSI DQ250 6-speed wet DSG (4.059 FD 1st-4th, 3.136 FD 5th-6th)
  dsgGearRatios: [14.052, 8.321, 5.277, 3.661, 2.866, 2.371],
  idleRpm: 800,
  redlineRpm: 6800,
  engineInertia: 0.24,
  engineBrakeCoeff: 0.018,
  maxBoostPsi: 18.0,
  boostScale: 1.0,
  powerScale: 1.0,
  finalDriveScale: 1.0,
  vacuumPsi: -10.0,
  boostSpoolRate: 3.6,
  boostBleedRate: 7.5,
  // VW 02Q dual final drive: 3.944 (1st-4th), 3.087 (5th-6th)
  totalGearRatios: [13.24, 8.23, 5.79, 4.29, 3.42, 2.82],
  reverseTotalRatio: 12.54,
  shiftDurationS: 0.26,
  drivetrainEfficiency: 0.88,
  xdsDiffLock: 0.42,

  rpmBreakpoints: [800, 1500, 2000, 2500, 3000, 3500, 4000, 4500, 5000, 5500, 6000, 6500, 6800],
  wotBoostCurvePsi: [0.0, 5.5, 11.5, 16.8, 15.8, 14.5, 15.1, 15.0, 13.8, 11.9, 10.1, 9.2, 8.8],
  wotMafCurveGs: [3.2, 42.0, 79.0, 104.0, 118.0, 134.0, 157.0, 174.0, 185.0, 193.0, 196.0, 195.0, 192.0],
  naBaseTorqueCurveNm: [95, 128, 168, 172, 182, 194, 184, 170, 160, 152, 144, 138, 130],

  // 225/45R17 Continental SportContact on VW Classix 17x7J (unloaded 0.3172 m; VCDS-implied loaded 0.3107 ± 0.0027 m; mesh 0.3089 m)
  wheels: {
    FL: { id: 'FL', hubPosition: [0.74582, 0.30928, 1.289], radius: 0.31068, width: 0.225, isFront: true, isLeft: true },
    FR: { id: 'FR', hubPosition: [-0.74582, 0.30928, 1.289], radius: 0.31068, width: 0.225, isFront: true, isLeft: false },
    RL: { id: 'RL', hubPosition: [0.74582, 0.30928, -1.289], radius: 0.31068, width: 0.225, isFront: false, isLeft: true },
    RR: { id: 'RR', hubPosition: [-0.74582, 0.30928, -1.289], radius: 0.31068, width: 0.225, isFront: false, isLeft: false },
  },
};

export type TruthTier = 'frozen' | 'calibrated' | 'prior_estimate';

export interface TruthParamNode {
  value: number;
  sigma: number;
  unit: string;
  scope: string;
  tier: TruthTier;
  prior_mean: number;
  prior_sigma: number;
  ci95: [number, number];
  shrinkage_pct: number;
  sources: string[];
  notes: string;
}

export interface VehicleTruth {
  schema_version: string;
  generated_utc: string;
  generator: string;
  vehicle: string;
  active_tire_profile: string;
  reference_state: {
    description: string;
    driver_kg: number;
    passenger_kg: number;
    cargo_kg: number;
    fuel_frac: number;
    surface: string;
    rim_spec: string;
  };
  scopes: {
    geometry: Record<string, TruthParamNode>;
    chassis: Record<string, TruthParamNode>;
    powertrain: Record<string, TruthParamNode>;
    environment: Record<string, TruthParamNode>;
  };
  tire_profiles: Record<
    string,
    {
      label: string;
      tire_spec: string;
      tire_model: string;
      unloaded_radius_m: number;
      mesh_radius_m: number;
      params: Record<string, TruthParamNode>;
    }
  >;
  diagnostics: {
    observation_count_total: number;
    observation_count_active: number;
    observation_count_excluded: number;
    solver_status: string;
    chi2_reduced: number;
    outliers: Array<{ id: string; z: number }>;
  };
}

export function applyManifestToConfig(
  base: VehicleConfig,
  manifest: CarManifest,
  preserveWheelRadius = false,
): VehicleConfig {
  const wheels: Record<WheelId, WheelSpec> = { ...base.wheels };
  const ids: WheelId[] = ['FL', 'FR', 'RL', 'RR'];

  for (const id of ids) {
    const mw = manifest.wheels[`Wheel_${id}`];
    if (mw) {
      wheels[id] = {
        id,
        hubPosition: [...mw.position] as [number, number, number],
        radius: preserveWheelRadius ? base.wheels[id].radius : mw.radius,
        width: mw.width,
        isFront: mw.isFront,
        isLeft: mw.isLeft,
      };
    }
  }

  return {
    ...base,
    wheelbaseM: manifest.dimensionsMeters.wheelbase || base.wheelbaseM,
    frontTrackM: manifest.dimensionsMeters.frontTrack || base.frontTrackM,
    rearTrackM: manifest.dimensionsMeters.rearTrack || base.rearTrackM,
    wheels,
  };
}

export function getTruthParamMap(truth: VehicleTruth): Record<string, TruthParamNode> {
  const out: Record<string, TruthParamNode> = {};
  for (const scope of Object.values(truth.scopes)) {
    for (const [k, node] of Object.entries(scope)) {
      out[k] = node;
    }
  }
  const activeTp = truth.tire_profiles[truth.active_tire_profile];
  if (activeTp) {
    for (const [k, node] of Object.entries(activeTp.params)) {
      out[k] = node;
    }
  }
  return out;
}

export function summarizeVehicleTruth(truth: VehicleTruth): {
  tireProfile: string;
  frozen: number;
  calibrated: number;
  prior: number;
} {
  let frozen = 0;
  let calibrated = 0;
  let prior = 0;
  for (const node of Object.values(getTruthParamMap(truth))) {
    if (node.tier === 'frozen') frozen++;
    else if (node.tier === 'calibrated') calibrated++;
    else prior++;
  }
  return {
    tireProfile: truth.active_tire_profile,
    frozen,
    calibrated,
    prior,
  };
}

export function applyVehicleTruth(base: VehicleConfig, truth: VehicleTruth): VehicleConfig {
  const p = getTruthParamMap(truth);
  const next = cloneVehicleConfig(base);
  const num = (key: string, fallback: number): number => {
    const v = p[key]?.value;
    return typeof v === 'number' && Number.isFinite(v) ? v : fallback;
  };

  // Geometry
  next.wheelbaseM = num('wheelbaseM', next.wheelbaseM);
  next.frontTrackM = num('frontTrackM', next.frontTrackM);
  next.rearTrackM = num('rearTrackM', next.rearTrackM);

  // Chassis
  next.massKg = num('massKg', next.massKg);
  next.frontWeightBias = num('frontWeightBias', next.frontWeightBias);
  next.cgHeightM = num('cgHeightM', next.cgHeightM);
  next.frontSpringRate = num('frontSpringRate', next.frontSpringRate);
  next.rearSpringRate = num('rearSpringRate', next.rearSpringRate);
  next.frontAntiRollStiffness = num('frontAntiRollStiffness', next.frontAntiRollStiffness);
  next.rearAntiRollStiffness = num('rearAntiRollStiffness', next.rearAntiRollStiffness);
  next.bumpDampingScale = num('bumpDampingScale', next.bumpDampingScale);
  next.reboundDampingScale = num('reboundDampingScale', next.reboundDampingScale);
  next.dragCoeff = num('dragCoeff', next.dragCoeff);
  next.frontalAreaM2 = num('frontalAreaM2', next.frontalAreaM2);
  next.frontBrakeBias = num('frontBrakeBias', next.frontBrakeBias);
  next.maxBrakeTorquePerWheel = num('maxBrakeTorquePerWheel', next.maxBrakeTorquePerWheel);

  // Powertrain (scalar truth values; RPM curves come from bpy_calibrated_profile.json)
  next.drivetrainEfficiency = num('drivetrainEfficiency', next.drivetrainEfficiency);
  next.shiftDurationS = num('shiftDurationS', next.shiftDurationS);
  next.boostSpoolRate = num('boostSpoolRate', next.boostSpoolRate);
  next.boostBleedRate = num('boostBleedRate', next.boostBleedRate);

  // Environment
  next.airDensity = num('airDensity', next.airDensity);
  next.ambientPressureMbar = num('ambientPressureMbar', next.ambientPressureMbar);

  // Active tire profile (physics rolling radius kept separate from CarManifest hubPositions)
  const rPhys = num('wheelRadiusM', next.wheels.FL.radius);
  for (const id of ['FL', 'FR', 'RL', 'RR'] as WheelId[]) {
    next.wheels[id].radius = rPhys;
  }
  next.tireMuPeak = num('tireMuPeak', next.tireMuPeak);
  next.rollingResistanceCoeff = num('rollingResistanceCoeff', next.rollingResistanceCoeff);

  return next;
}

export function applyCalibratedProfile(base: VehicleConfig, profile: CalibratedProfile): VehicleConfig {
  const airDensity = 1.225 * Math.exp(-profile.elevationM / 8500);
  return {
    ...base,
    name: profile.vehicle,
    airDensity,
    ambientPressureMbar: profile.ambientPressureMbar,
    roadVertRmsMs2: profile.dynamicsEnvelope.roadVertRmsMs2,
    idleRpm: profile.gearbox.idleRpm || base.idleRpm,
    redlineRpm: profile.gearbox.redlineRpm || base.redlineRpm,
    totalGearRatios: [...profile.gearbox.totalGearRatios],
    reverseTotalRatio: profile.gearbox.reverseTotalRatio,
    shiftDurationS: profile.gearbox.estimatedShiftDurationS,
    maxBoostPsi: Math.max(...profile.engine.wotBoostCurvePsi, profile.engine.peakBoostPsi),
    boostSpoolRate: profile.engine.boostSpoolRate,
    boostBleedRate: profile.engine.boostBleedRate,
    rpmBreakpoints: [...profile.engine.rpmBreakpoints],
    wotBoostCurvePsi: [...profile.engine.wotBoostCurvePsi],
    wotMafCurveGs: [...profile.engine.wotMafCurveGs],
    naBaseTorqueCurveNm: [...profile.engine.naBaseTorqueCurveNm],
  };
}

export function cloneVehicleConfig(cfg: VehicleConfig): VehicleConfig {
  return {
    ...cfg,
    totalGearRatios: [...cfg.totalGearRatios],
    dsgGearRatios: [...cfg.dsgGearRatios],
    rpmBreakpoints: [...cfg.rpmBreakpoints],
    wotBoostCurvePsi: [...cfg.wotBoostCurvePsi],
    wotMafCurveGs: [...cfg.wotMafCurveGs],
    naBaseTorqueCurveNm: [...cfg.naBaseTorqueCurveNm],
    wheels: {
      FL: { ...cfg.wheels.FL, hubPosition: [...cfg.wheels.FL.hubPosition] as [number, number, number] },
      FR: { ...cfg.wheels.FR, hubPosition: [...cfg.wheels.FR.hubPosition] as [number, number, number] },
      RL: { ...cfg.wheels.RL, hubPosition: [...cfg.wheels.RL.hubPosition] as [number, number, number] },
      RR: { ...cfg.wheels.RR, hubPosition: [...cfg.wheels.RR.hubPosition] as [number, number, number] },
    },
  };
}

export async function loadCarManifest(url = assetUrl('models/car_manifest.json')): Promise<CarManifest | null> {
  try {
    const res = await fetch(url, { cache: 'no-store' });
    if (!res.ok) return null;
    return (await res.json()) as CarManifest;
  } catch {
    return null;
  }
}

export async function loadCalibratedProfile(
  url = assetUrl('data/bpy_calibrated_profile.json'),
): Promise<CalibratedProfile | null> {
  try {
    const res = await fetch(url);
    if (!res.ok) return null;
    return (await res.json()) as CalibratedProfile;
  } catch {
    return null;
  }
}

export async function loadVehicleTruth(
  url = assetUrl('data/vehicle_truth.json'),
): Promise<VehicleTruth | null> {
  try {
    const res = await fetch(url);
    if (!res.ok) return null;
    return (await res.json()) as VehicleTruth;
  } catch {
    return null;
  }
}
