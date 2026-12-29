import type { VehicleConfig } from './VehicleConfig.ts';

const G = 9.80665;
const MS_TO_MPH = 2.23693629;
const MS_TO_KMH = 3.6;
const M_TO_FT = 3.2808399;
const NM_TO_LBFT = 0.73756215;
const QUARTER_MILE_M = 402.336;
const SIXTY_MPH_MS = 60 / MS_TO_MPH;
const HUNDRED_MPH_MS = 100 / MS_TO_MPH;

export interface DynoPoint {
  rpm: number;
  torqueNm: number;
  torqueLbFt: number;
  hp: number;
  wheelHp: number;
  wheelTorqueLbFt: number;
  boostPsi: number;
  mafGs: number;
}

export interface DynoCurveResult {
  points: DynoPoint[];
  peakHp: number;
  peakHpRpm: number;
  peakWheelHp: number;
  peakTorqueNm: number;
  peakTorqueLbFt: number;
  peakTorqueRpm: number;
  peakBoostPsi: number;
  peakMafGs: number;
}

export interface GearInfo {
  gear: number;
  totalRatio: number;
  maxSpeedMph: number;
  maxSpeedKmh: number;
  shiftDropRpm: number | null; // landing RPM in next gear when shifting at redline
  peakWheelForceN: number;
  accelCurve: Array<{ mph: number; accelG: number }>; // WOT steady-boost net G across speed range
}

export interface GearingResult {
  transmissionLabel: string;
  useDsgRatios: boolean;
  gears: GearInfo[];
  topSpeedAeroMph: number;
  topSpeedGearMph: number;
  topSpeedEffectiveMph: number;
  wheelRadiusM: number;
}

export interface TracePoint {
  tS: number;
  mph: number;
  accelG: number;
  gear: number;
}

export interface TheoreticalAccelResult {
  zeroToSixtyS: number | null;
  zeroToHundredS: number | null;
  quarterMileS: number | null;
  quarterMileTrapMph: number | null;
  peakAccelG: number;
  tractionLimitedSec: number;
  stopping60To0M: number;
  stopping60To0Ft: number;
  peakLatG: number;
  cruise70MphHp: number;
  powerToWeightHpPerTon: number; // metric hp / metric ton
  trace: TracePoint[];
}

export interface TuningMetrics {
  dyno: DynoCurveResult;
  gearing: GearingResult;
  accel: TheoreticalAccelResult;
}

function sampleCurve(rpm: number, breakpoints: number[], values: number[]): number {
  if (breakpoints.length === 0 || values.length === 0) return 0;
  const clamped = Math.max(breakpoints[0], Math.min(breakpoints[breakpoints.length - 1], rpm));
  for (let i = 0; i < breakpoints.length - 1; i++) {
    const r0 = breakpoints[i];
    const r1 = breakpoints[i + 1];
    if (clamped >= r0 && clamped <= r1) {
      const f = (clamped - r0) / Math.max(1e-6, r1 - r0);
      return values[i] + (values[i + 1] - values[i]) * f;
    }
  }
  return values[values.length - 1];
}

function getActiveGearRatios(cfg: VehicleConfig): number[] {
  const base =
    cfg.transmissionType === 'dsg' && cfg.useDsgRatios ? cfg.dsgGearRatios : cfg.totalGearRatios;
  return base.map((r) => r * cfg.finalDriveScale);
}

function getEffectiveWheelRadius(cfg: VehicleConfig): number {
  return Math.max(0.2, cfg.wheels.FL.radius);
}

function wotGrossTorqueNm(rpm: number, boostPsi: number, cfg: VehicleConfig): number {
  const positiveBoostPsi = Math.max(0, boostPsi);
  const boostMult = 1 + (positiveBoostPsi / 14.7) * 0.85;
  const baseTq = sampleCurve(rpm, cfg.rpmBreakpoints, cfg.naBaseTorqueCurveNm);
  return baseTq * boostMult * cfg.powerScale;
}

export function computeDynoCurve(cfg: VehicleConfig, stepRpm = 100): DynoCurveResult {
  const startRpm = Math.max(800, Math.floor(cfg.idleRpm / 100) * 100);
  const endRpm = Math.max(startRpm + 500, Math.round(cfg.redlineRpm));
  const points: DynoPoint[] = [];

  let peakHp = -1;
  let peakHpRpm = startRpm;
  let peakWheelHp = -1;
  let peakTorqueNm = -1;
  let peakTorqueRpm = startRpm;
  let peakBoostPsi = -1;
  let peakMafGs = -1;

  const pushPoint = (rpm: number) => {
    const boostPsi = sampleCurve(rpm, cfg.rpmBreakpoints, cfg.wotBoostCurvePsi) * cfg.boostScale;
    const baseBoost = sampleCurve(rpm, cfg.rpmBreakpoints, cfg.wotBoostCurvePsi);
    const boostRatio = Math.max(
      0.25,
      Math.min(1.6, (14.7 + Math.max(0, boostPsi)) / Math.max(14.7, 14.7 + Math.max(0, baseBoost))),
    );
    const mafGs = sampleCurve(rpm, cfg.rpmBreakpoints, cfg.wotMafCurveGs) * cfg.powerScale * boostRatio;
    const torqueNm = Math.max(0, wotGrossTorqueNm(rpm, boostPsi, cfg));
    const torqueLbFt = torqueNm * NM_TO_LBFT;
    const hp = (torqueNm * rpm) / 7120.752;
    const wheelHp = hp * cfg.drivetrainEfficiency;
    const wheelTorqueLbFt = torqueLbFt * cfg.drivetrainEfficiency;

    points.push({ rpm, torqueNm, torqueLbFt, hp, wheelHp, wheelTorqueLbFt, boostPsi, mafGs });
    if (hp > peakHp) {
      peakHp = hp;
      peakHpRpm = rpm;
    }
    if (wheelHp > peakWheelHp) peakWheelHp = wheelHp;
    if (torqueNm > peakTorqueNm) {
      peakTorqueNm = torqueNm;
      peakTorqueRpm = rpm;
    }
    if (boostPsi > peakBoostPsi) peakBoostPsi = boostPsi;
    if (mafGs > peakMafGs) peakMafGs = mafGs;
  };

  for (let rpm = startRpm; rpm < endRpm; rpm += stepRpm) {
    pushPoint(rpm);
  }
  pushPoint(endRpm);

  return {
    points,
    peakHp: Math.max(0, peakHp),
    peakHpRpm,
    peakWheelHp: Math.max(0, peakWheelHp),
    peakTorqueNm: Math.max(0, peakTorqueNm),
    peakTorqueLbFt: Math.max(0, peakTorqueNm * NM_TO_LBFT),
    peakTorqueRpm,
    peakBoostPsi: Math.max(0, peakBoostPsi),
    peakMafGs: Math.max(0, peakMafGs),
  };
}

export function computeGearing(cfg: VehicleConfig, dyno: DynoCurveResult): GearingResult {
  const ratios = getActiveGearRatios(cfg);
  const rW = getEffectiveWheelRadius(cfg);
  const aeroK = 0.5 * cfg.airDensity * cfg.dragCoeff * cfg.frontalAreaM2;
  const fRoll = cfg.rollingResistanceCoeff * cfg.massKg * G;
  const effMu = cfg.tireMuPeak * cfg.trackGripMultiplier;
  const tractionBoost = 0.96 + 0.04 * cfg.xdsDiffLock;

  const gears: GearInfo[] = ratios.map((ratio, idx) => {
    const maxOmegaWheel = (cfg.redlineRpm * 2 * Math.PI) / (60 * ratio);
    const maxSpeedMs = maxOmegaWheel * rW;
    const maxSpeedMph = maxSpeedMs * MS_TO_MPH;
    const maxSpeedKmh = maxSpeedMs * MS_TO_KMH;
    const nextRatio = idx + 1 < ratios.length ? ratios[idx + 1] : null;
    const shiftDropRpm = nextRatio !== null ? Math.round(cfg.redlineRpm * (nextRatio / ratio)) : null;

    const accelCurve: Array<{ mph: number; accelG: number }> = [];
    let peakWheelForceN = 0;

    // Sample steady-WOT thrust curve from 1,500 RPM (or 1,000 in 1st) to redline
    const startRpm = idx === 0 ? Math.max(1000, cfg.idleRpm) : 1500;
    const samples = 24;
    for (let s = 0; s <= samples; s++) {
      const rpm = startRpm + ((cfg.redlineRpm - startRpm) * s) / samples;
      const vMs = ((rpm * 2 * Math.PI) / (60 * ratio)) * rW;
      const boostPsi = sampleCurve(rpm, cfg.rpmBreakpoints, cfg.wotBoostCurvePsi) * cfg.boostScale;
      const engTq = Math.max(0, wotGrossTorqueNm(rpm, boostPsi, cfg));
      const fWheelRaw = (engTq * ratio * cfg.drivetrainEfficiency) / rW;
      if (fWheelRaw > peakWheelForceN) peakWheelForceN = fWheelRaw;

      const fDrag = aeroK * vMs * vMs + fRoll;
      // Iterative FWD dynamic weight transfer cap (exact match to 1D solver)
      const estNet = Math.max(0, fWheelRaw - fDrag);
      const fzFront = Math.max(
        cfg.massKg * G * 0.25,
        cfg.massKg * G * cfg.frontWeightBias - (estNet * cfg.cgHeightM) / cfg.wheelbaseM,
      );
      const fTracCap = fzFront * effMu * tractionBoost;
      const fNet = Math.min(fWheelRaw, fTracCap) - fDrag;
      accelCurve.push({ mph: vMs * MS_TO_MPH, accelG: fNet / (cfg.massKg * G) });
    }

    return {
      gear: idx + 1,
      totalRatio: ratio,
      maxSpeedMph,
      maxSpeedKmh,
      shiftDropRpm,
      peakWheelForceN,
      accelCurve,
    };
  });

  // Aero-limited top speed from peak wheel power: P_wheel = (0.5*rho*Cd*A*v^3 + Crr*m*g*v)
  const pWheelW = dyno.peakWheelHp * 745.7;
  let lo = 0;
  let hi = 130;
  for (let i = 0; i < 40; i++) {
    const mid = 0.5 * (lo + hi);
    const pReq = aeroK * mid * mid * mid + fRoll * mid;
    if (pReq > pWheelW) hi = mid;
    else lo = mid;
  }
  const topSpeedAeroMph = lo * MS_TO_MPH;
  const topSpeedGearMph = gears[gears.length - 1]?.maxSpeedMph ?? 0;

  return {
    transmissionLabel:
      cfg.transmissionType === 'dsg'
        ? cfg.useDsgRatios
          ? 'DQ250 6-Speed DSG'
          : '02Q Ratios (DSG Shifts)'
        : 'VW 02Q 6-Speed Manual',
    useDsgRatios: cfg.transmissionType === 'dsg' && cfg.useDsgRatios,
    gears,
    topSpeedAeroMph,
    topSpeedGearMph,
    topSpeedEffectiveMph: Math.min(topSpeedAeroMph, topSpeedGearMph),
    wheelRadiusM: rW,
  };
}

export function computeTheoreticalAccel(cfg: VehicleConfig): TheoreticalAccelResult {
  const ratios = getActiveGearRatios(cfg);
  const rW = getEffectiveWheelRadius(cfg);
  const m = cfg.massKg;
  const aeroK = 0.5 * cfg.airDensity * cfg.dragCoeff * cfg.frontalAreaM2;
  const fRoll = cfg.rollingResistanceCoeff * m * G;
  const isDsg = cfg.transmissionType === 'dsg';
  const effMu = cfg.tireMuPeak * cfg.trackGripMultiplier;
  const tractionBoost = 0.96 + 0.04 * cfg.xdsDiffLock;
  const shiftDur = isDsg ? cfg.dsgShiftDurationS : cfg.shiftDurationS;
  const upshiftRpm = isDsg ? cfg.redlineRpm - 150 : cfg.redlineRpm - 450;

  const dt = 0.005;
  const maxT = 26.0;
  let t = 0;
  let v = 0;
  let dist = 0;
  let gear = 1;
  let shifting = false;
  let shiftTimer = 0;
  let lastNetF = 0;
  let tractionLimitedSec = 0;

  // Launch state (matches Powertrain.ts launch control & clutch slip feel)
  const startRpm = isDsg && cfg.dsgMode !== 'M' ? cfg.dsgLaunchRpm : isDsg ? cfg.dsgLaunchRpm : 2500;
  let rpm = startRpm;
  const launchBoostCap = sampleCurve(startRpm, cfg.rpmBreakpoints, cfg.wotBoostCurvePsi) * cfg.boostScale;
  let boostPsi = isDsg ? Math.min(launchBoostCap * 0.55, 9.5 * cfg.boostScale) : 1.5 * cfg.boostScale;

  let zeroToSixtyS: number | null = null;
  let zeroToHundredS: number | null = null;
  let quarterMileS: number | null = null;
  let quarterMileTrapMph: number | null = null;
  let peakAccelG = 0;

  const trace: TracePoint[] = [{ tS: 0, mph: 0, accelG: 0, gear: 1 }];
  let nextSampleT = 0.1;

  while (t < maxT) {
    const ratio = ratios[gear - 1];
    const wheelOmega = v / rW;
    const wheelRpm = Math.abs(wheelOmega * ratio) * (60 / (2 * Math.PI));

    if (shifting) {
      shiftTimer -= dt;
      const bleedMult = isDsg ? 0.22 : 1.35;
      boostPsi += (cfg.vacuumPsi * 0.45 - boostPsi) * Math.min(1, dt * cfg.boostBleedRate * bleedMult);
      const nextRatio = ratios[Math.min(ratios.length - 1, gear)];
      const matchRpm = Math.max(cfg.idleRpm, Math.min(cfg.redlineRpm, Math.abs(wheelOmega * nextRatio) * (60 / (2 * Math.PI))));
      rpm += (matchRpm - rpm) * Math.min(1, dt * (isDsg ? 26 : 8));
      if (shiftTimer <= 0) {
        gear = Math.min(ratios.length, gear + 1);
        shifting = false;
      }
    } else {
      const targetRpm = Math.max(startRpm * (v < 4.5 ? 1 - v / 6.5 : 0), cfg.idleRpm, wheelRpm);
      rpm += (targetRpm - rpm) * Math.min(1, dt * (isDsg ? 28 : 18));
      rpm = Math.min(cfg.redlineRpm, rpm);
      const wotBoost = sampleCurve(rpm, cfg.rpmBreakpoints, cfg.wotBoostCurvePsi) * cfg.boostScale;
      const spoolFactor = Math.max(0.25, Math.min(1.1, (rpm - 1200) / 1400));
      const bRate = wotBoost > boostPsi ? cfg.boostSpoolRate * spoolFactor : cfg.boostBleedRate;
      boostPsi += (wotBoost - boostPsi) * Math.min(1, dt * bRate);
      boostPsi = Math.max(cfg.vacuumPsi, Math.min(Math.max(cfg.maxBoostPsi * cfg.boostScale, wotBoost), boostPsi));

      if (rpm >= upshiftRpm && gear < ratios.length && v > 3.2) {
        shifting = true;
        shiftTimer = shiftDur;
      }
    }

    const effTorqueMult = shifting
      ? isDsg
        ? Math.max(0.1, Math.min(0.85, 1 - cfg.dsgTorqueCutFrac))
        : 0
      : 1;
    const engTq = Math.max(0, wotGrossTorqueNm(rpm, boostPsi, cfg)) * effTorqueMult;
    const fWheelRaw = (engTq * ratio * cfg.drivetrainEfficiency) / rW;

    const fzFront = Math.max(
      m * G * 0.25,
      m * G * cfg.frontWeightBias - (Math.max(0, lastNetF) * cfg.cgHeightM) / cfg.wheelbaseM,
    );
    const fTracCap = fzFront * effMu * tractionBoost;
    let fDrive = fWheelRaw;
    if (fWheelRaw > fTracCap && effTorqueMult > 0) {
      fDrive = fTracCap;
      tractionLimitedSec += dt;
    }

    const fResist = aeroK * v * v + fRoll;
    const fNet = fDrive - fResist;
    const a = fNet / m;
    lastNetF = fNet;

    const prevV = v;
    const prevDist = dist;
    v = Math.max(0, v + a * dt);
    dist += 0.5 * (prevV + v) * dt;
    t += dt;

    const accelG = a / G;
    if (accelG > peakAccelG) peakAccelG = accelG;

    if (zeroToSixtyS === null && v >= SIXTY_MPH_MS) {
      const f = (SIXTY_MPH_MS - prevV) / Math.max(1e-6, v - prevV);
      zeroToSixtyS = t - dt + f * dt;
    }
    if (zeroToHundredS === null && v >= HUNDRED_MPH_MS) {
      const f = (HUNDRED_MPH_MS - prevV) / Math.max(1e-6, v - prevV);
      zeroToHundredS = t - dt + f * dt;
    }
    if (quarterMileS === null && dist >= QUARTER_MILE_M) {
      const f = (QUARTER_MILE_M - prevDist) / Math.max(1e-6, dist - prevDist);
      quarterMileS = t - dt + f * dt;
      quarterMileTrapMph = (prevV + f * (v - prevV)) * MS_TO_MPH;
    }

    if (t >= nextSampleT) {
      trace.push({ tS: Number(t.toFixed(2)), mph: v * MS_TO_MPH, accelG, gear });
      nextSampleT += 0.1;
    }

    // Stop once we have both quarter-mile and 0-100 mph (plus 1.5s visual tail)
    if (quarterMileS !== null && t >= quarterMileS + 1.5 && (zeroToHundredS !== null || t > 18)) {
      break;
    }
  }

  // Theoretical 60-0 mph braking distance (consistent with fit_vehicle_truth.py model)
  const brakeForceCap = (4 * cfg.maxBrakeTorquePerWheel) / rW;
  const biasPenalty = 1 - 0.18 * Math.abs(cfg.frontBrakeBias - 0.72);
  const aStop = Math.min(0.95 * effMu * G, brakeForceCap / m) * biasPenalty;
  const stopping60To0M = (SIXTY_MPH_MS * SIXTY_MPH_MS) / Math.max(0.5, 2 * aStop);

  // Theoretical peak steady-state lateral grip (weighted by axle balance)
  const frontLatMu = effMu;
  const rearLatMu = effMu * cfg.rearGripBalance;
  const peakLatG = Math.min(frontLatMu, rearLatMu * 1.04, effMu * 1.02);

  // Steady 70 mph cruise wheel HP requirement
  const v70 = 70 / MS_TO_MPH;
  const cruise70MphHp = ((aeroK * v70 * v70 + fRoll) * v70) / 745.7;

  const dynoPeakHp = computeDynoCurve(cfg, 250).peakHp;
  const powerToWeightHpPerTon = dynoPeakHp / (m / 1000);

  return {
    zeroToSixtyS,
    zeroToHundredS,
    quarterMileS,
    quarterMileTrapMph,
    peakAccelG,
    tractionLimitedSec,
    stopping60To0M,
    stopping60To0Ft: stopping60To0M * M_TO_FT,
    peakLatG,
    cruise70MphHp,
    powerToWeightHpPerTon,
    trace,
  };
}

export function computeAllTuningMetrics(cfg: VehicleConfig): TuningMetrics {
  const dyno = computeDynoCurve(cfg, 100);
  const gearing = computeGearing(cfg, dyno);
  const accel = computeTheoreticalAccel(cfg);
  return { dyno, gearing, accel };
}
