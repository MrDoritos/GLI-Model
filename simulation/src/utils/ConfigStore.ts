import type { DsgMode, TransmissionType, VehicleConfig } from '../vehicle/VehicleConfig.ts';
import type { EngineAnimMode, GraphicsPreset } from '../vehicle/CarModel.ts';
import type { GamepadPedalMode, WheelCalibrationData } from '../input/InputController.ts';
import type { FfbSettings } from '../input/ForceFeedback.ts';

export const CONFIG_STORAGE_KEY = 'gli_sim_config_v1';

export interface SavedSimParams {
  transmissionType: TransmissionType;
  dsgMode: DsgMode;
  useDsgRatios: boolean;
  dsgShiftDurationS: number;
  dsgTorqueCutFrac: number;
  dsgLaunchRpm: number;
  trackGripMultiplier: number;
  tireMuPeak: number;
  rearGripBalance: number;
  rideHeightOffsetM: number;
  frontSpringRate: number;
  rearSpringRate: number;
  bumpDampingScale: number;
  reboundDampingScale: number;
  frontAntiRollStiffness: number;
  rearAntiRollStiffness: number;
  boostScale: number;
  powerScale: number;
  boostSpoolRate: number;
  boostBleedRate: number;
  redlineRpm: number;
  shiftDurationS: number;
  finalDriveScale: number;
  massKg: number;
  frontWeightBias: number;
  cgHeightM: number;
  dragCoeff: number;
  rollingResistanceCoeff: number;
  drivetrainEfficiency: number;
  xdsDiffLock: number;
  engineBrakeCoeff: number;
  tireCorneringStiffnessFront: number;
  tireCorneringStiffnessRear: number;
  frontBrakeBias: number;
  maxBrakeTorquePerWheel: number;
  maxSteerDegLowSpeed: number;
  steeringSensitivity: number;
  steeringLinearity: number;
}

export interface SavedSimConfig {
  version: 1;
  savedAt: string;
  paintPresetId?: string;
  graphicsPreset?: GraphicsPreset;
  engineAnimMode?: EngineAnimMode;
  gamepadPedalMode?: GamepadPedalMode;
  wheelCalibration?: WheelCalibrationData | null;
  ffbSettings?: FfbSettings;
  touchSteerMode?: 'wheel' | 'buttons';
  cockpitFovDeg?: number;
  invertCameraLook?: boolean;
  advancedOpen?: boolean;
  params: Partial<SavedSimParams>;
}

const NUMERIC_BOUNDS: Record<Exclude<keyof SavedSimParams, 'transmissionType' | 'dsgMode' | 'useDsgRatios'>, [number, number]> = {
  dsgShiftDurationS: [0.04, 0.25],
  dsgTorqueCutFrac: [0.15, 0.95],
  dsgLaunchRpm: [2200, 4500],
  trackGripMultiplier: [0.2, 1.4],
  tireMuPeak: [0.4, 1.6],
  rearGripBalance: [0.6, 1.3],
  rideHeightOffsetM: [-0.055, 0.045],
  frontSpringRate: [18000, 75000],
  rearSpringRate: [16000, 68000],
  bumpDampingScale: [0.35, 2.2],
  reboundDampingScale: [0.35, 2.2],
  frontAntiRollStiffness: [0, 45000],
  rearAntiRollStiffness: [0, 45000],
  boostScale: [0.45, 1.75],
  powerScale: [0.6, 1.8],
  boostSpoolRate: [1.0, 8.0],
  boostBleedRate: [1.5, 12.0],
  redlineRpm: [6000, 8000],
  shiftDurationS: [0.08, 0.6],
  finalDriveScale: [0.8, 1.25],
  massKg: [1200, 2000],
  frontWeightBias: [0.5, 0.68],
  cgHeightM: [0.38, 0.65],
  dragCoeff: [0.22, 0.45],
  rollingResistanceCoeff: [0.006, 0.025],
  drivetrainEfficiency: [0.78, 0.95],
  xdsDiffLock: [0.0, 1.0],
  engineBrakeCoeff: [0.005, 0.045],
  tireCorneringStiffnessFront: [8.0, 26.0],
  tireCorneringStiffnessRear: [8.0, 26.0],
  frontBrakeBias: [0.5, 0.85],
  maxBrakeTorquePerWheel: [1500, 4200],
  maxSteerDegLowSpeed: [24, 42],
  steeringSensitivity: [0.35, 1.8],
  steeringLinearity: [1.0, 2.5],
};

function clamp(v: number, min: number, max: number): number {
  return v < min ? min : v > max ? max : v;
}

export function extractParams(cfg: VehicleConfig): SavedSimParams {
  return {
    transmissionType: cfg.transmissionType,
    dsgMode: cfg.dsgMode,
    useDsgRatios: cfg.useDsgRatios,
    dsgShiftDurationS: cfg.dsgShiftDurationS,
    dsgTorqueCutFrac: cfg.dsgTorqueCutFrac,
    dsgLaunchRpm: cfg.dsgLaunchRpm,
    trackGripMultiplier: cfg.trackGripMultiplier,
    tireMuPeak: cfg.tireMuPeak,
    rearGripBalance: cfg.rearGripBalance,
    rideHeightOffsetM: cfg.rideHeightOffsetM,
    frontSpringRate: cfg.frontSpringRate,
    rearSpringRate: cfg.rearSpringRate,
    bumpDampingScale: cfg.bumpDampingScale,
    reboundDampingScale: cfg.reboundDampingScale,
    frontAntiRollStiffness: cfg.frontAntiRollStiffness,
    rearAntiRollStiffness: cfg.rearAntiRollStiffness,
    boostScale: cfg.boostScale,
    powerScale: cfg.powerScale,
    boostSpoolRate: cfg.boostSpoolRate,
    boostBleedRate: cfg.boostBleedRate,
    redlineRpm: cfg.redlineRpm,
    shiftDurationS: cfg.shiftDurationS,
    finalDriveScale: cfg.finalDriveScale,
    massKg: cfg.massKg,
    frontWeightBias: cfg.frontWeightBias,
    cgHeightM: cfg.cgHeightM,
    dragCoeff: cfg.dragCoeff,
    rollingResistanceCoeff: cfg.rollingResistanceCoeff,
    drivetrainEfficiency: cfg.drivetrainEfficiency,
    xdsDiffLock: cfg.xdsDiffLock,
    engineBrakeCoeff: cfg.engineBrakeCoeff,
    tireCorneringStiffnessFront: cfg.tireCorneringStiffnessFront,
    tireCorneringStiffnessRear: cfg.tireCorneringStiffnessRear,
    frontBrakeBias: cfg.frontBrakeBias,
    maxBrakeTorquePerWheel: cfg.maxBrakeTorquePerWheel,
    maxSteerDegLowSpeed: cfg.maxSteerDegLowSpeed,
    steeringSensitivity: cfg.steeringSensitivity,
    steeringLinearity: cfg.steeringLinearity,
  };
}

export function applySavedParams(cfg: VehicleConfig, params: Partial<SavedSimParams>): void {
  if (params.transmissionType === '02q' || params.transmissionType === 'dsg') {
    cfg.transmissionType = params.transmissionType;
  }
  if (params.dsgMode === 'D' || params.dsgMode === 'S' || params.dsgMode === 'M') {
    cfg.dsgMode = params.dsgMode;
  }
  if (typeof params.useDsgRatios === 'boolean') {
    cfg.useDsgRatios = params.useDsgRatios;
  }
  for (const [k, [lo, hi]] of Object.entries(NUMERIC_BOUNDS) as Array<
    [keyof typeof NUMERIC_BOUNDS, [number, number]]
  >) {
    const val = params[k];
    if (typeof val === 'number' && Number.isFinite(val)) {
      cfg[k] = clamp(val, lo, hi);
    }
  }
}

export function saveConfigToStorage(snapshot: SavedSimConfig): boolean {
  try {
    localStorage.setItem(CONFIG_STORAGE_KEY, JSON.stringify(snapshot));
    return true;
  } catch {
    return false;
  }
}

export function loadConfigFromStorage(): SavedSimConfig | null {
  try {
    const raw = localStorage.getItem(CONFIG_STORAGE_KEY);
    if (!raw) return null;
    const parsed = JSON.parse(raw) as SavedSimConfig;
    if (!parsed || parsed.version !== 1 || typeof parsed.params !== 'object') return null;
    return parsed;
  } catch {
    return null;
  }
}

export function clearStoredConfig(): void {
  try {
    localStorage.removeItem(CONFIG_STORAGE_KEY);
  } catch {
    // ignore storage errors in private mode
  }
}

export function downloadConfigJson(snapshot: SavedSimConfig): void {
  const blob = new Blob([JSON.stringify(snapshot, null, 2)], { type: 'application/json' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = `gli-setup-${snapshot.params.transmissionType ?? '02q'}.json`;
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}
