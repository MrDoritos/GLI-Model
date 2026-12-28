import type { DsgMode, TransmissionType, VehicleConfig } from './VehicleConfig.ts';

export type Gear = -1 | 0 | 1 | 2 | 3 | 4 | 5 | 6;

export interface PowertrainState {
  rpm: number;
  boostPsi: number;
  mafGs: number;
  gear: Gear;
  autoMode: boolean;
  transmissionType: TransmissionType;
  dsgMode: DsgMode;
  launchControlActive: boolean;
  shifting: boolean;
  shiftTimer: number;
  shiftDurationCur: number;
  clutch: number; // 0 = disengaged, 1 = engaged
  engineTorqueNm: number;
  wheelDriveTorqueNm: number; // total at front axle
  limiterActive: boolean;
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

function clamp(v: number, min: number, max: number): number {
  return v < min ? min : v > max ? max : v;
}

export class Powertrain {
  private readonly cfg: VehicleConfig;
  public state: PowertrainState;
  private pendingGear: Gear | null = null;
  private shiftIsUpshift = false;
  private shiftCooldown = 0;

  constructor(cfg: VehicleConfig) {
    this.cfg = cfg;
    this.state = {
      rpm: cfg.idleRpm,
      boostPsi: cfg.vacuumPsi * 0.85,
      mafGs: 3.2,
      gear: 1,
      autoMode: true,
      transmissionType: cfg.transmissionType,
      dsgMode: cfg.dsgMode,
      launchControlActive: false,
      shifting: false,
      shiftTimer: 0,
      shiftDurationCur: cfg.shiftDurationS,
      clutch: 1,
      engineTorqueNm: 0,
      wheelDriveTorqueNm: 0,
      limiterActive: false,
    };
  }

  public reset(): void {
    this.pendingGear = null;
    this.shiftIsUpshift = false;
    this.shiftCooldown = 0;
    this.state = {
      rpm: this.cfg.idleRpm,
      boostPsi: this.cfg.vacuumPsi * 0.85,
      mafGs: 3.2,
      gear: 1,
      autoMode: this.state.autoMode,
      transmissionType: this.cfg.transmissionType,
      dsgMode: this.cfg.dsgMode,
      launchControlActive: false,
      shifting: false,
      shiftTimer: 0,
      shiftDurationCur: this.cfg.shiftDurationS,
      clutch: 1,
      engineTorqueNm: 0,
      wheelDriveTorqueNm: 0,
      limiterActive: false,
    };
  }

  public syncTransmissionConfig(): void {
    this.state.transmissionType = this.cfg.transmissionType;
    this.state.dsgMode = this.cfg.dsgMode;
    if (this.cfg.transmissionType === 'dsg') {
      this.state.autoMode = this.cfg.dsgMode !== 'M';
    }
  }

  public toggleAutoMode(): boolean {
    if (this.cfg.transmissionType === 'dsg') {
      const order: DsgMode[] = ['D', 'S', 'M'];
      const next = order[(order.indexOf(this.cfg.dsgMode) + 1) % order.length];
      this.cfg.dsgMode = next;
      this.state.dsgMode = next;
      this.state.autoMode = next !== 'M';
      return this.state.autoMode;
    }
    this.state.autoMode = !this.state.autoMode;
    return this.state.autoMode;
  }

  public shiftUp(): void {
    if (this.state.shifting || this.state.gear >= 6) return;
    this.beginShift((this.state.gear + 1) as Gear);
  }

  public shiftDown(): void {
    if (this.state.shifting || this.state.gear <= -1) return;
    this.beginShift((this.state.gear - 1) as Gear);
  }

  public setGear(target: Gear): void {
    if (target === this.state.gear || this.state.shifting) return;
    this.beginShift(target);
  }

  private beginShift(target: Gear): void {
    const isDsg = this.cfg.transmissionType === 'dsg';
    const dur = isDsg ? this.cfg.dsgShiftDurationS : this.cfg.shiftDurationS;
    this.pendingGear = target;
    this.shiftIsUpshift = target > this.state.gear && this.state.gear >= 1;
    this.state.shifting = true;
    this.state.shiftTimer = dur;
    this.state.shiftDurationCur = dur;
    this.state.clutch = isDsg && this.shiftIsUpshift ? clamp(1 - this.cfg.dsgTorqueCutFrac, 0.1, 0.85) : 0;
    this.shiftCooldown = isDsg ? 0.22 : 0.55;
  }

  /** Total engine-to-wheel ratio (VW 02Q 6MT or DQ250 DSG ratios, scaled by finalDriveScale). */
  public getTotalRatio(gear: Gear): number {
    const scale = this.cfg.finalDriveScale;
    if (gear === 0) return 0;
    if (gear === -1) return -this.cfg.reverseTotalRatio * scale;
    const ratios =
      this.cfg.transmissionType === 'dsg' && this.cfg.useDsgRatios
        ? this.cfg.dsgGearRatios
        : this.cfg.totalGearRatios;
    return ratios[gear - 1] * scale;
  }

  public step(
    dt: number,
    throttle: number,
    frontWheelAvgOmega: number,
    forwardSpeedMs: number,
    brake = 0,
  ): PowertrainState {
    const s = this.state;
    const c = this.cfg;
    const isDsg = c.transmissionType === 'dsg';
    s.transmissionType = c.transmissionType;
    s.dsgMode = c.dsgMode;

    if (this.shiftCooldown > 0) this.shiftCooldown = Math.max(0, this.shiftCooldown - dt);

    // Handle active shift timer
    if (s.shifting && this.pendingGear !== null) {
      s.shiftTimer -= dt;
      // DSG retains most boost during the rapid ~90 ms dual-clutch handoff; 02Q bleeds through DV
      const bleedMult = isDsg ? 0.22 : 1.35;
      s.boostPsi += (c.vacuumPsi * 0.45 - s.boostPsi) * Math.min(1, dt * c.boostBleedRate * bleedMult);
      if (s.shiftTimer <= 0) {
        s.gear = this.pendingGear;
        this.pendingGear = null;
        this.shiftIsUpshift = false;
        s.shifting = false;
        s.clutch = 1;
        this.shiftCooldown = isDsg ? 0.24 : 0.65;
      }
    }

    // Automatic / DSG shift scheduling (adapts cleanly to customized redline RPM)
    if (!s.shifting && this.shiftCooldown <= 0 && s.gear >= 1) {
      if (isDsg) {
        const mode = c.dsgMode;
        if (mode === 'D') {
          const upshiftRpm =
            throttle > 0.85
              ? c.redlineRpm - 220
              : throttle > 0.5
                ? c.redlineRpm * 0.58
                : c.redlineRpm * 0.36;
          const downshiftRpm = throttle > 0.85 ? c.redlineRpm * 0.48 : c.redlineRpm * 0.23;
          if (s.rpm > upshiftRpm && s.gear < 6 && forwardSpeedMs > 3.0) {
            this.beginShift((s.gear + 1) as Gear);
          } else if (s.rpm < downshiftRpm && s.gear > 1) {
            const nextRatio = Math.abs(this.getTotalRatio((s.gear - 1) as Gear));
            const projectedRpm = Math.abs(frontWheelAvgOmega) * nextRatio * (60 / (2 * Math.PI));
            if (projectedRpm < c.redlineRpm * 0.90) {
              this.beginShift((s.gear - 1) as Gear);
            }
          }
        } else if (mode === 'S') {
          const upshiftRpm =
            throttle > 0.8
              ? c.redlineRpm - 150
              : throttle > 0.45
                ? c.redlineRpm * 0.74
                : c.redlineRpm * 0.52;
          const downshiftRpm = throttle > 0.75 ? c.redlineRpm * 0.60 : c.redlineRpm * 0.38;
          if (s.rpm > upshiftRpm && s.gear < 6 && forwardSpeedMs > 3.2) {
            this.beginShift((s.gear + 1) as Gear);
          } else if (s.rpm < downshiftRpm && s.gear > 1) {
            const nextRatio = Math.abs(this.getTotalRatio((s.gear - 1) as Gear));
            const projectedRpm = Math.abs(frontWheelAvgOmega) * nextRatio * (60 / (2 * Math.PI));
            if (projectedRpm < c.redlineRpm * 0.93) {
              this.beginShift((s.gear - 1) as Gear);
            }
          }
        } else if (mode === 'M') {
          // Real Mk5 DSG safety upshift right at redline
          if (s.rpm >= c.redlineRpm - 40 && s.gear < 6 && forwardSpeedMs > 3.5) {
            this.beginShift((s.gear + 1) as Gear);
          }
        }
      } else if (s.autoMode) {
        const upshiftRpm =
          throttle > 0.8
            ? c.redlineRpm - 450
            : throttle > 0.45
              ? c.redlineRpm * 0.66
              : c.redlineRpm * 0.44;
        const downshiftRpm = throttle > 0.85 ? c.redlineRpm * 0.53 : c.redlineRpm * 0.29;
        if (s.rpm > upshiftRpm && s.gear < 6 && forwardSpeedMs > 3.5) {
          this.beginShift((s.gear + 1) as Gear);
        } else if (s.rpm < downshiftRpm && s.gear > 1) {
          const nextRatio = Math.abs(this.getTotalRatio((s.gear - 1) as Gear));
          const projectedRpm = Math.abs(frontWheelAvgOmega) * nextRatio * (60 / (2 * Math.PI));
          if (projectedRpm < c.redlineRpm * 0.92) {
            this.beginShift((s.gear - 1) as Gear);
          }
        }
      }
    }

    // Simulated DSG Launch Control (S/M mode, near standstill, brake + gas held)
    const launchActive =
      isDsg &&
      (c.dsgMode === 'S' || c.dsgMode === 'M') &&
      s.gear === 1 &&
      Math.abs(forwardSpeedMs) < 1.2 &&
      brake > 0.45 &&
      throttle > 0.45 &&
      !s.shifting;
    s.launchControlActive = launchActive;

    const totalRatio = this.getTotalRatio(s.gear);
    const effThrottle = s.shifting
      ? isDsg && this.shiftIsUpshift
        ? throttle * clamp(1 - c.dsgTorqueCutFrac, 0.1, 0.85)
        : 0
      : throttle;

    // Wheel-coupled engine speed
    const wheelRpm = Math.abs(frontWheelAvgOmega * totalRatio) * (60 / (2 * Math.PI));

    if (launchActive) {
      s.rpm += (c.dsgLaunchRpm - s.rpm) * Math.min(1, dt * 14.0);
      s.clutch = 0.08;
    } else if (s.gear === 0) {
      const freeTarget = c.idleRpm + effThrottle * (c.redlineRpm - c.idleRpm);
      const rate = effThrottle > 0.05 ? 6.5 : 3.2;
      s.rpm += (freeTarget - s.rpm) * Math.min(1, dt * rate);
      s.clutch = 0;
    } else if (s.shifting && this.pendingGear !== null) {
      // Rapid dual-clutch rev-match on DSG vs smoother 02Q synchro drop
      const nextRatio = Math.abs(this.getTotalRatio(this.pendingGear));
      const targetMatchRpm =
        this.pendingGear === 0
          ? c.idleRpm
          : clamp(Math.abs(frontWheelAvgOmega * nextRatio) * (60 / (2 * Math.PI)), c.idleRpm, c.redlineRpm);
      s.rpm += (targetMatchRpm - s.rpm) * Math.min(1, dt * (isDsg ? 26.0 : 8.0));
      s.clutch = isDsg && this.shiftIsUpshift ? clamp(1 - c.dsgTorqueCutFrac, 0.1, 0.85) : 0;
    } else {
      // Smooth slip clutch below ~1,900 RPM so launches feel natural and never stall
      const launchSlip = Math.abs(forwardSpeedMs) < 3.5 && effThrottle > 0.08 ? 1750 + effThrottle * 850 : 0;
      const targetRpm = Math.max(c.idleRpm, wheelRpm, launchSlip);
      const blendRate = wheelRpm > c.idleRpm + 200 ? (isDsg ? 28 : 18) : 10;
      s.rpm += (targetRpm - s.rpm) * Math.min(1, dt * blendRate);
      s.clutch = clamp(0.35 + (s.rpm - c.idleRpm) / 1400, 0.35, 1.0);
    }

    // Rev limiter fuel cut
    s.limiterActive = s.rpm >= c.redlineRpm;
    if (s.rpm > c.redlineRpm + 120) {
      s.rpm = c.redlineRpm + 60;
    }
    s.rpm = clamp(s.rpm, c.idleRpm * 0.92, c.redlineRpm + 120);

    // Tuned FSI BPY K03 boost curve scaled by live boostScale (plus launch spool):
    const wotTargetBoost = sampleCurve(s.rpm, c.rpmBreakpoints, c.wotBoostCurvePsi) * c.boostScale;
    let targetBoostPsi: number;
    if (launchActive) {
      targetBoostPsi = Math.min(wotTargetBoost * 0.55, 9.5 * c.boostScale);
    } else if (effThrottle > 0.08) {
      targetBoostPsi = c.vacuumPsi * (1 - effThrottle) + wotTargetBoost * effThrottle;
    } else {
      targetBoostPsi = c.vacuumPsi * (0.65 + 0.35 * clamp((s.rpm - c.idleRpm) / 4000, 0, 1));
    }

    const spoolFactor = clamp((s.rpm - 1200) / 1400, 0.25, 1.1);
    const boostRate = targetBoostPsi > s.boostPsi ? c.boostSpoolRate * spoolFactor : c.boostBleedRate;
    s.boostPsi += (targetBoostPsi - s.boostPsi) * Math.min(1, dt * boostRate);
    s.boostPsi = clamp(s.boostPsi, c.vacuumPsi, Math.max(c.maxBoostPsi * c.boostScale, wotTargetBoost));

    // Calibrated MAF (g/s) tracking throttle, boost, and power scale
    const wotMaf = sampleCurve(s.rpm, c.rpmBreakpoints, c.wotMafCurveGs) * c.powerScale;
    const baseTargetBoost = sampleCurve(s.rpm, c.rpmBreakpoints, c.wotBoostCurvePsi);
    const boostRatio = (14.7 + Math.max(0, s.boostPsi)) / Math.max(14.7, 14.7 + Math.max(0, baseTargetBoost));
    const targetMaf = 3.2 + Math.max(0, wotMaf - 3.2) * effThrottle * clamp(boostRatio, 0.25, 1.6);
    s.mafGs += (targetMaf - s.mafGs) * Math.min(1, dt * 10);

    // Calibrated NA base torque multiplied by manifold pressure ratio & live powerScale
    const positiveBoostPsi = Math.max(0, s.boostPsi);
    const boostMult = 1 + (positiveBoostPsi / 14.7) * 0.85;
    const baseTq = sampleCurve(s.rpm, c.rpmBreakpoints, c.naBaseTorqueCurveNm);
    const grossTq = baseTq * boostMult * c.powerScale;

    if (s.limiterActive) {
      s.engineTorqueNm = -c.engineBrakeCoeff * s.rpm;
    } else if (s.shifting && !(isDsg && this.shiftIsUpshift)) {
      s.engineTorqueNm = -c.engineBrakeCoeff * s.rpm;
    } else if (effThrottle > 0.02) {
      s.engineTorqueNm = grossTq * effThrottle - c.engineBrakeCoeff * s.rpm * (1 - effThrottle) * 0.3;
    } else {
      s.engineTorqueNm = -c.engineBrakeCoeff * (s.rpm - c.idleRpm * 0.6);
    }

    if (s.gear === 0 || (s.shifting && !(isDsg && this.shiftIsUpshift))) {
      s.wheelDriveTorqueNm = 0;
    } else {
      const mag = Math.abs(s.engineTorqueNm * totalRatio * c.drivetrainEfficiency * s.clutch);
      if (s.engineTorqueNm >= 0) {
        // Positive combustion torque always drives in the selected gear's direction.
        s.wheelDriveTorqueNm = Math.sign(totalRatio) * mag;
      } else {
        // Engine braking & rev-limiter fuel cut must ALWAYS oppose actual wheel rotation
        // (prevents positive-feedback runaway when rolling opposite to selected gear, e.g. reversing in 1st).
        const omegaFade = clamp(Math.abs(frontWheelAvgOmega) / 1.0, 0, 1);
        s.wheelDriveTorqueNm = -Math.sign(frontWheelAvgOmega) * mag * omegaFade;
      }
    }

    return s;
  }
}
