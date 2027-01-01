import { Powertrain, type Gear } from './Powertrain.ts';
import type { DsgMode, TransmissionType, VehicleConfig, WheelId } from './VehicleConfig.ts';

export interface VehicleInput {
  throttle: number; // 0..1
  brake: number; // 0..1
  steer: number; // -1 (right) .. +1 (left)
  handbrake: number; // 0..1
  directSteering?: boolean; // true for physical racing wheels (bypass gamepad speed-clamp & lag)
}

export interface SurfaceSample {
  height: number;
  gripMultiplier: number;
}

export type SurfaceQuery = (worldX: number, worldZ: number) => SurfaceSample;

export type WallConstraint = (
  x: number,
  z: number,
  vx: number,
  vz: number,
) => { x: number; z: number; vx: number; vz: number } | null;

export interface WheelRuntimeState {
  id: WheelId;
  steerAngle: number; // rad (+Y = left)
  spinAngle: number; // rad (+X = forward roll)
  omega: number; // rad/s
  suspensionOffset: number; // m relative to rest hub height (+up compression, -down droop)
  compressionRatio: number; // 0 (full droop) .. 1 (full bump)
  loadN: number;
  slipRatio: number; // normalized 0..1+ for HUD/FX
  slipAngleRad: number;
  grounded: boolean;
  contactHeight: number;
}

export interface VehicleTelemetry {
  x: number;
  y: number;
  z: number;
  yaw: number;
  pitch: number; // derived for HUD/legacy tests (+nose down relative to horizontal)
  roll: number; // derived for HUD/legacy tests (+right side down)
  roadPitch: number; // derived from local terrain normal under wheels
  roadRoll: number; // derived from local terrain normal under wheels
  heave: number; // derived CG offset relative to road plane
  rideHeightOffsetM: number; // user-adjustable ride height offset (-0.055 .. +0.045 m)
  speedMs: number;
  forwardSpeedMs: number;
  lateralSpeedMs: number;
  mph: number;
  kmh: number;
  longG: number;
  latG: number;
  steerAngleDeg: number;
  rpm: number;
  boostPsi: number;
  mafGs: number;
  gear: Gear;
  autoMode: boolean;
  transmissionType?: TransmissionType;
  dsgMode?: DsgMode;
  launchControlActive?: boolean;
  shifting: boolean;
  limiterActive: boolean;
  absActive: boolean;
  airborne?: boolean;
  flipped?: boolean;
  bodyQuat?: [number, number, number, number];
  braking: boolean;
  throttle: number;
  brake: number;
  wheels: Record<WheelId, WheelRuntimeState>;
}

type Vec3 = [number, number, number];
type Quat = [number, number, number, number]; // [x, y, z, w]

const GRAVITY = 9.81;
const WHEEL_IDS: WheelId[] = ['FL', 'FR', 'RL', 'RR'];
const SUBSTEPS = 2; // 240 Hz internal integration when called at 120 Hz

// 8 chassis collision probes in car local rest-ground frame (roof corners, front & rear bumpers)
const CHASSIS_PROBES: ReadonlyArray<{ x: number; y: number; z: number; isRoof: boolean }> = [
  { x: 0.68, y: 1.38, z: 0.85, isRoof: true },
  { x: -0.68, y: 1.38, z: 0.85, isRoof: true },
  { x: 0.68, y: 1.38, z: -0.95, isRoof: true },
  { x: -0.68, y: 1.38, z: -0.95, isRoof: true },
  { x: 0.72, y: 0.68, z: 2.08, isRoof: false },
  { x: -0.72, y: 0.68, z: 2.08, isRoof: false },
  { x: 0.72, y: 0.78, z: -2.10, isRoof: false },
  { x: -0.72, y: 0.78, z: -2.10, isRoof: false },
];

function clamp(v: number, min: number, max: number): number {
  return v < min ? min : v > max ? max : v;
}

function flatSurface(_x: number, _z: number): SurfaceSample {
  return { height: 0, gripMultiplier: 1.0 };
}

function magicFormula(x: number, stiffness: number, shape = 1.45, curvature = -0.35): number {
  const bx = stiffness * x;
  return Math.sin(shape * Math.atan(bx - curvature * (bx - Math.atan(bx))));
}

function qNorm(q: Quat): Quat {
  const l = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
  return [q[0] / l, q[1] / l, q[2] / l, q[3] / l];
}

function qMul(a: Quat, b: Quat): Quat {
  return [
    a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1],
    a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
    a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3],
    a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2],
  ];
}

function qRot(q: Quat, vx: number, vy: number, vz: number): Vec3 {
  const qx = q[0];
  const qy = q[1];
  const qz = q[2];
  const qw = q[3];
  const tx = 2 * (qy * vz - qz * vy);
  const ty = 2 * (qz * vx - qx * vz);
  const tz = 2 * (qx * vy - qy * vx);
  return [
    vx + qw * tx + (qy * tz - qz * ty),
    vy + qw * ty + (qz * tx - qx * tz),
    vz + qw * tz + (qx * ty - qy * tx),
  ];
}

function qFromYXZ(rx: number, ry: number, rz: number): Quat {
  const c1 = Math.cos(rx * 0.5);
  const s1 = Math.sin(rx * 0.5);
  const c2 = Math.cos(ry * 0.5);
  const s2 = Math.sin(ry * 0.5);
  const c3 = Math.cos(rz * 0.5);
  const s3 = Math.sin(rz * 0.5);
  return qNorm([
    s1 * c2 * c3 + c1 * s2 * s3,
    c1 * s2 * c3 - s1 * c2 * s3,
    c1 * c2 * s3 - s1 * s2 * c3,
    c1 * c2 * c3 + s1 * s2 * s3,
  ]);
}

function qIntegrateOmega(q: Quat, wx: number, wy: number, wz: number, dt: number): Quat {
  const dq = qMul([wx * 0.5 * dt, wy * 0.5 * dt, wz * 0.5 * dt, 0], q);
  return qNorm([q[0] + dq[0], q[1] + dq[1], q[2] + dq[2], q[3] + dq[3]]);
}

function dot(ax: number, ay: number, az: number, bx: number, by: number, bz: number): number {
  return ax * bx + ay * by + az * bz;
}

/**
 * Unified 6-DOF Pure TypeScript Rigid-Body Vehicle Dynamics.
 *
 * Single source of truth for all driving regimes: flat asphalt, banked turns,
 * steep slopes, crests/jumps, air-time, hard landings, flips, multi-roll tumbling,
 * high-friction roof slides, and automatic righting at rest.
 *
 * No mode switches, no slope-gluing hacks, and no fake weight-transfer torques:
 * squat, dive, roll, yaw, air-time, and flips all emerge directly from Newton-Euler
 * equations with raycast suspension and Pacejka tire forces at the real contact patch.
 */
export class VehicleDynamics {
  public readonly cfg: VehicleConfig;
  public readonly powertrain: Powertrain;

  // World rest-ground origin position (mirrors cgPos - R * cgLocal for rendering/camera/telemetry)
  public x = 0;
  public y = 0;
  public z = 0;

  // World linear velocity of the center of gravity (+Z forward, +Y up, +X left)
  public vx = 0;
  public vy = 0;
  public vz = 0;

  // Unified 3D rigid-body orientation & world angular velocity
  public bodyQuat: Quat = [0, 0, 0, 1];
  public omegaWorld: { x: number; y: number; z: number } = { x: 0, y: 0, z: 0 };

  // Derived orientation telemetry (read-only views for HUD/camera/replay/tests)
  public yaw = 0;
  public yawRate = 0;
  public pitch = 0;
  public roll = 0;
  public roadPitch = 0;
  public roadRoll = 0;
  public heave = 0;

  public airborne = false;
  public flipped = false;

  // True center-of-gravity world position
  private cgX = 0;
  private cgY = 0.5;
  private cgZ = 0;

  private upsideDownTimer = 0;
  private longAccel = 0;
  private latAccel = 0;
  private absActive = false;
  private lastInput: VehicleInput = { throttle: 0, brake: 0, steer: 0, handbrake: 0 };
  private steerAngleCenter = 0;

  public wheels: Record<WheelId, WheelRuntimeState>;

  constructor(cfg: VehicleConfig) {
    this.cfg = cfg;
    this.powertrain = new Powertrain(cfg);
    this.wheels = this.createInitialWheels();
    this.reset(0, 0, 0);
  }

  private getCgLocal(): { y: number; z: number } {
    const c = this.cfg;
    const zF = 0.5 * (c.wheels.FL.hubPosition[2] + c.wheels.FR.hubPosition[2]);
    const zR = 0.5 * (c.wheels.RL.hubPosition[2] + c.wheels.RR.hubPosition[2]);
    const cgZ = zR + (zF - zR) * c.frontWeightBias;
    const cgY = clamp(c.cgHeightM + c.rideHeightOffsetM, 0.36, 0.72);
    return { y: cgY, z: cgZ };
  }

  private createInitialWheels(): Record<WheelId, WheelRuntimeState> {
    const out = {} as Record<WheelId, WheelRuntimeState>;
    for (const id of WHEEL_IDS) {
      out[id] = {
        id,
        steerAngle: 0,
        spinAngle: 0,
        omega: 0,
        suspensionOffset: 0,
        compressionRatio: 0.5,
        loadN: this.cfg.massKg * GRAVITY * 0.25,
        slipRatio: 0,
        slipAngleRad: 0,
        grounded: true,
        contactHeight: 0,
      };
    }
    return out;
  }

  private syncOriginFromCg(): void {
    const cgL = this.getCgLocal();
    const [ox, oy, oz] = qRot(this.bodyQuat, 0, -cgL.y, -cgL.z);
    this.x = this.cgX + ox;
    this.y = this.cgY + oy;
    this.z = this.cgZ + oz;
  }

  private syncCgFromOrigin(): void {
    const cgL = this.getCgLocal();
    const [cx, cy, cz] = qRot(this.bodyQuat, 0, cgL.y, cgL.z);
    this.cgX = this.x + cx;
    this.cgY = this.y + cy;
    this.cgZ = this.z + cz;
  }

  private refreshDerivedAngles(surfaceQuery: SurfaceQuery): void {
    const [fx, fy, fz] = qRot(this.bodyQuat, 0, 0, 1);
    const [lx, ly, lz] = qRot(this.bodyQuat, 1, 0, 0);
    const [ux, uy, uz] = qRot(this.bodyQuat, 0, 1, 0);

    // Local forward heading projected on XZ
    this.yaw = Math.atan2(fx, fz);
    this.yawRate = dot(this.omegaWorld.x, this.omegaWorld.y, this.omegaWorld.z, ux, uy, uz);

    // Total pitch (+nose down) and roll (+left up / +right down) relative to horizontal world
    const fHoriz = Math.hypot(fx, fz) || 1e-6;
    const totalPitch = -Math.atan2(fy, fHoriz);
    const totalRoll = Math.atan2(ly, Math.hypot(lx, lz) || 1e-6);

    // Sample road plane beneath the 4 wheel anchors so telemetry separates slope from chassis flex
    const c = this.cfg;
    const sinY = Math.sin(this.yaw);
    const cosY = Math.cos(this.yaw);
    const hFL = surfaceQuery(
      this.x + cosY * c.wheels.FL.hubPosition[0] + sinY * c.wheels.FL.hubPosition[2],
      this.z - sinY * c.wheels.FL.hubPosition[0] + cosY * c.wheels.FL.hubPosition[2],
    ).height;
    const hFR = surfaceQuery(
      this.x + cosY * c.wheels.FR.hubPosition[0] + sinY * c.wheels.FR.hubPosition[2],
      this.z - sinY * c.wheels.FR.hubPosition[0] + cosY * c.wheels.FR.hubPosition[2],
    ).height;
    const hRL = surfaceQuery(
      this.x + cosY * c.wheels.RL.hubPosition[0] + sinY * c.wheels.RL.hubPosition[2],
      this.z - sinY * c.wheels.RL.hubPosition[0] + cosY * c.wheels.RL.hubPosition[2],
    ).height;
    const hRR = surfaceQuery(
      this.x + cosY * c.wheels.RR.hubPosition[0] + sinY * c.wheels.RR.hubPosition[2],
      this.z - sinY * c.wheels.RR.hubPosition[0] + cosY * c.wheels.RR.hubPosition[2],
    ).height;
    const avgRoadH = 0.25 * (hFL + hFR + hRL + hRR);
    const avgTrack = 0.5 * (c.frontTrackM + c.rearTrackM);
    this.roadPitch = Math.atan2(0.5 * (hRL + hRR) - 0.5 * (hFL + hFR), c.wheelbaseM);
    this.roadRoll = Math.atan2(0.5 * (hFL + hRL) - 0.5 * (hFR + hRR), avgTrack);
    this.pitch = totalPitch - this.roadPitch;
    this.roll = totalRoll - this.roadRoll;
    this.heave = this.airborne ? 0 : clamp(this.y - avgRoadH, -0.15, 0.15);
  }

  public reset(x = 0, z = 0, yaw = 0): void {
    this.x = x;
    this.z = z;
    this.y = 0;
    this.yaw = yaw;
    this.pitch = 0;
    this.roll = 0;
    this.roadPitch = 0;
    this.roadRoll = 0;
    this.heave = 0;
    this.vx = 0;
    this.vy = 0;
    this.vz = 0;
    this.yawRate = 0;
    this.bodyQuat = qFromYXZ(0, yaw, 0);
    this.omegaWorld = { x: 0, y: 0, z: 0 };
    this.airborne = false;
    this.flipped = false;
    this.upsideDownTimer = 0;
    this.longAccel = 0;
    this.latAccel = 0;
    this.absActive = false;
    this.steerAngleCenter = 0;
    this.syncCgFromOrigin();
    this.powertrain.reset();
    this.wheels = this.createInitialWheels();
  }

  /** Apply a world-space force impulse at local offset (rx, ry, rz) relative to CG. */
  public applyWorldImpulse(ix: number, iy: number, iz: number, rx = 0, ry = 0, rz = 0): void {
    const c = this.cfg;
    this.vx += ix / c.massKg;
    this.vy += iy / c.massKg;
    this.vz += iz / c.massKg;
    const [wrx, wry, wrz] = qRot(this.bodyQuat, rx, ry, rz);
    const tx = wry * iz - wrz * iy;
    const ty = wrz * ix - wrx * iz;
    const tz = wrx * iy - wry * ix;
    const [dox, doy, doz] = this.mulInvWorldInertia(tx, ty, tz);
    this.omegaWorld.x += dox;
    this.omegaWorld.y += doy;
    this.omegaWorld.z += doz;
  }

  /** Rotate torque vector into body frame, divide by principal moments (I_pitch, I_yaw, I_roll), rotate back. */
  private mulInvWorldInertia(tx: number, ty: number, tz: number): Vec3 {
    const invQ: Quat = [-this.bodyQuat[0], -this.bodyQuat[1], -this.bodyQuat[2], this.bodyQuat[3]];
    const [bx, by, bz] = qRot(invQ, tx, ty, tz);
    const ax = bx / this.cfg.pitchInertia;
    const ay = by / this.cfg.yawInertia;
    const az = bz / this.cfg.rollInertia;
    return qRot(this.bodyQuat, ax, ay, az);
  }

  /** Compute angular momentum L = I_world * omega for the gyroscopic term omega × (I_world * omega). */
  private mulWorldInertia(wx: number, wy: number, wz: number): Vec3 {
    const invQ: Quat = [-this.bodyQuat[0], -this.bodyQuat[1], -this.bodyQuat[2], this.bodyQuat[3]];
    const [bx, by, bz] = qRot(invQ, wx, wy, wz);
    const lx = bx * this.cfg.pitchInertia;
    const ly = by * this.cfg.yawInertia;
    const lz = bz * this.cfg.rollInertia;
    return qRot(this.bodyQuat, lx, ly, lz);
  }

  /** Keep internal CG position aligned if external callers write this.x / this.y / this.z / this.roadPitch. */
  private pullExternalPoseIfMutated(): void {
    // Keep internal CG position aligned if external callers write this.x / this.y / this.z / this.roadPitch.
    // Also align velocity vector along the initial slope plane when spawned directly onto a ramp/hill.
    const cgL = this.getCgLocal();
    const [ox, oy, oz] = qRot(this.bodyQuat, 0, -cgL.y, -cgL.z);
    const expectedX = this.cgX + ox;
    const expectedY = this.cgY + oy;
    const expectedZ = this.cgZ + oz;
    const moved =
      Math.abs(this.x - expectedX) > 1e-4 ||
      Math.abs(this.y - expectedY) > 1e-4 ||
      Math.abs(this.z - expectedZ) > 1e-4;
    if (moved) {
      if (Math.abs(this.roadPitch) > 1e-4 || Math.abs(this.roadRoll) > 1e-4) {
        this.bodyQuat = qFromYXZ(this.roadPitch + this.pitch, this.yaw, this.roadRoll + this.roll);
      } else if (Math.abs(this.yaw) > 1e-4 && this.omegaWorld.x === 0 && this.omegaWorld.z === 0) {
        this.bodyQuat = qFromYXZ(0, this.yaw, 0);
      }
      this.syncCgFromOrigin();
    }
  }

  public step(
    dt: number,
    input: VehicleInput,
    surfaceQuery: SurfaceQuery = flatSurface,
    wallConstraint?: WallConstraint,
  ): void {
    this.pullExternalPoseIfMutated();

    const throttle = clamp(input.throttle, 0, 1);
    const brake = clamp(input.brake, 0, 1);
    const steerIn = clamp(input.steer, -1, 1);
    const handbrake = clamp(input.handbrake, 0, 1);
    this.lastInput = { throttle, brake, steer: steerIn, handbrake };

    const h = dt / SUBSTEPS;
    for (let s = 0; s < SUBSTEPS; s++) {
      this.substep(
        h,
        throttle,
        brake,
        steerIn,
        handbrake,
        Boolean(input.directSteering),
        surfaceQuery,
        wallConstraint,
      );
    }

    this.syncOriginFromCg();
    this.refreshDerivedAngles(surfaceQuery);
  }

  private substep(
    dt: number,
    throttle: number,
    brake: number,
    steerIn: number,
    handbrake: number,
    directSteering: boolean,
    surfaceQuery: SurfaceQuery,
    wallConstraint?: WallConstraint,
  ): void {
    const c = this.cfg;
    const cgL = this.getCgLocal();

    // Local body basis in world coordinates
    const [lx, ly, lz] = qRot(this.bodyQuat, 1, 0, 0); // left
    const [ux, uy, uz] = qRot(this.bodyQuat, 0, 1, 0); // up
    const [fx, fy, fz] = qRot(this.bodyQuat, 0, 0, 1); // forward

    const vFwd = dot(this.vx, this.vy, this.vz, fx, fy, fz);
    const speed = Math.hypot(this.vx, this.vy, this.vz);

    // Intuitive automatic 1 <-> R switching when nearly stopped
    let effThrottle = throttle;
    let effBrake = brake;
    if (this.powertrain.state.autoMode && !this.powertrain.state.shifting) {
      if (this.powertrain.state.gear >= 1 && speed < 0.8 && brake > 0.15 && throttle < 0.05) {
        this.powertrain.setGear(-1);
      } else if (this.powertrain.state.gear === -1) {
        if (throttle > 0.15 && speed < 0.8) {
          this.powertrain.setGear(1);
        } else {
          effThrottle = brake;
          effBrake = throttle;
        }
      }
    }

    // 1. Steering: direct 1:1 rack mapping for racing wheels, speed-sensitive for gamepads/keys
    let delta: number;
    if (directSteering) {
      const maxSteerDeg = clamp(c.maxSteerDegLowSpeed * c.steeringSensitivity, 2.0, 42.0);
      const targetSteer = steerIn * (maxSteerDeg * (Math.PI / 180));
      // Ultra-fast anti-spike slew (~13 ms settle) preserves instantaneous countersteer & center feel
      this.steerAngleCenter += (targetSteer - this.steerAngleCenter) * (1 - Math.exp(-75.0 * dt));
      delta = this.steerAngleCenter;
    } else {
      const smoothSteerDeg =
        c.maxSteerDegHighSpeed +
        (c.maxSteerDegLowSpeed - c.maxSteerDegHighSpeed) / (1 + Math.pow(speed / 9.2, 1.5));
      const gripCapDeg =
        speed > 4.0
          ? Math.atan((c.wheelbaseM * 1.4 * GRAVITY) / (speed * speed)) * (180 / Math.PI)
          : c.maxSteerDegLowSpeed;
      const baseMaxSteerDeg = Math.max(c.maxSteerDegHighSpeed, Math.min(smoothSteerDeg, gripCapDeg));
      const maxSteerDeg = clamp(baseMaxSteerDeg * c.steeringSensitivity, 2.0, 42.0);
      const targetSteer = steerIn * (maxSteerDeg * (Math.PI / 180));
      const returning = Math.abs(targetSteer) < Math.abs(this.steerAngleCenter) - 1e-4;
      const steerRate = returning
        ? 10.5 + speed * 0.16
        : clamp(7.2 * (0.65 + 0.35 * c.steeringSensitivity), 4.2, 12.0);
      this.steerAngleCenter += (targetSteer - this.steerAngleCenter) * (1 - Math.exp(-steerRate * dt));
      delta = this.steerAngleCenter;
    }
    let steerFL = delta;
    let steerFR = delta;
    if (Math.abs(delta) > 1e-4) {
      const turnRadius = c.wheelbaseM / Math.tan(Math.abs(delta));
      const halfTrack = c.frontTrackM * 0.5;
      const inner = Math.atan(c.wheelbaseM / Math.max(0.5, turnRadius - halfTrack));
      const outer = Math.atan(c.wheelbaseM / (turnRadius + halfTrack));
      if (delta > 0) {
        steerFL = delta + (inner - delta) * c.steerAckermann;
        steerFR = delta + (outer - delta) * c.steerAckermann;
      } else {
        steerFR = delta + (-inner - delta) * c.steerAckermann;
        steerFL = delta + (-outer - delta) * c.steerAckermann;
      }
    }
    this.wheels.FL.steerAngle = steerFL;
    this.wheels.FR.steerAngle = steerFR;
    this.wheels.RL.steerAngle = 0;
    this.wheels.RR.steerAngle = 0;

    // 2. Always-live powertrain step (never freezes on steep cliffs or mid-flip!)
    const frontAvgOmega = 0.5 * (this.wheels.FL.omega + this.wheels.FR.omega);
    const pt = this.powertrain.step(dt, effThrottle, frontAvgOmega, vFwd, effBrake);

    // 3. Accumulate all real 3D forces & torques about CG
    let sumFx = 0;
    let sumFy = -c.massKg * GRAVITY; // pure Newtonian gravity in world -Y
    let sumFz = 0;
    let sumTx = 0;
    let sumTy = 0;
    let sumTz = 0;

    const addForceAt = (
      rfx: number,
      rfy: number,
      rfz: number,
      rx: number,
      ry: number,
      rz: number,
    ) => {
      sumFx += rfx;
      sumFy += rfy;
      sumFz += rfz;
      sumTx += ry * rfz - rz * rfy;
      sumTy += rz * rfx - rx * rfz;
      sumTz += rx * rfy - ry * rfx;
    };

    // Suspension limits (realistic sport-lowered Mk5 GLI)
    const maxDroop = c.maxSuspensionTravelM; // ~85 mm
    const baseBump = c.maxBumpTravelM ?? maxDroop * 0.8; // ~68 mm
    const maxBump = clamp(baseBump + c.rideHeightOffsetM * 0.55, 0.032, 0.095);

    const staticWeightF = c.massKg * GRAVITY * c.frontWeightBias * 0.5;
    const staticWeightR = c.massKg * GRAVITY * (1 - c.frontWeightBias) * 0.5;

    interface WheelHit {
      id: WheelId;
      grounded: boolean;
      comp: number;
      fn: number;
      grip: number;
      nx: number;
      ny: number;
      nz: number;
      rx: number; // contact lever arm from CG
      ry: number;
      rz: number;
      vpx: number;
      vpy: number;
      vpz: number;
    }

    const hits = {} as Record<WheelId, WheelHit>;
    let groundedCount = 0;

    // 4. Raycast each wheel along chassis local down (-up)
    for (const id of WHEEL_IDS) {
      const ws = c.wheels[id];
      const wxL = ws.hubPosition[0];
      const wzL = ws.hubPosition[2];
      // Rest contact patch point in local frame relative to CG
      const [rlx, rly, rlz] = qRot(this.bodyQuat, wxL, -cgL.y, wzL - cgL.z);
      const px = this.cgX + rlx;
      const py = this.cgY + rly;
      const pz = this.cgZ + rlz;

      const surf = surfaceQuery(px, pz);
      const dhdx = surfaceQuery(px + 0.5, pz).height - surfaceQuery(px - 0.5, pz).height;
      const dhdz = surfaceQuery(px, pz + 0.5).height - surfaceQuery(px, pz - 0.5).height;
      const nLen = Math.hypot(-dhdx, 1, -dhdz) || 1;
      const nx = -dhdx / nLen;
      const ny = 1 / nLen;
      const nz = -dhdz / nLen;

      const upDotN = dot(ux, uy, uz, nx, ny, nz);
      const dAbovePlane = (py - surf.height) * ny; // positive = wheel rest above ground
      const rawComp = upDotN > 0.25 ? -dAbovePlane / upDotN : -maxDroop - 1;

      const st = this.wheels[id];
      st.contactHeight = surf.height;

      if (upDotN <= 0.25 || rawComp <= -maxDroop) {
        st.grounded = false;
        st.suspensionOffset = -maxDroop;
        st.compressionRatio = 0;
        st.loadN = 0;
        st.slipRatio = 0;
        st.slipAngleRad = 0;
        hits[id] = {
          id,
          grounded: false,
          comp: -maxDroop,
          fn: 0,
          grip: surf.gripMultiplier,
          nx,
          ny,
          nz,
          rx: rlx,
          ry: rly,
          rz: rlz,
          vpx: 0,
          vpy: 0,
          vpz: 0,
        };
        continue;
      }

      groundedCount++;
      const comp = clamp(rawComp, -maxDroop, maxBump);
      const [clx, cly, clz] = qRot(this.bodyQuat, wxL, -cgL.y + comp, wzL - cgL.z);
      const vpx = this.vx + (this.omegaWorld.y * clz - this.omegaWorld.z * cly);
      const vpy = this.vy + (this.omegaWorld.z * clx - this.omegaWorld.x * clz);
      const vpz = this.vz + (this.omegaWorld.x * cly - this.omegaWorld.y * clx);

      const staticLoad = ws.isFront ? staticWeightF : staticWeightR;
      const k = ws.isFront ? c.frontSpringRate : c.rearSpringRate;
      const staticDeflect = staticLoad / k;

      const compVel = -dot(vpx, vpy, vpz, nx, ny, nz);
      const damping =
        compVel >= 0
          ? (ws.isFront ? c.frontBumpDamping : c.rearBumpDamping) * c.bumpDampingScale
          : (ws.isFront ? c.frontReboundDamping : c.rearReboundDamping) * c.reboundDampingScale;

      const bumpOver = Math.max(0, rawComp - maxBump);
      const springF = k * (staticDeflect + comp) + bumpOver * k * 3.0;
      const damperF = damping * compVel;
      const fn = clamp(springF + damperF, 0, c.massKg * GRAVITY * 4.5);

      st.grounded = true;
      st.suspensionOffset = comp;
      st.compressionRatio = clamp((comp + maxDroop) / (maxDroop + maxBump), 0, 1);

      hits[id] = {
        id,
        grounded: true,
        comp,
        fn,
        grip: surf.gripMultiplier,
        nx,
        ny,
        nz,
        rx: clx,
        ry: cly,
        rz: clz,
        vpx,
        vpy,
        vpz,
      };
    }

    // 5. Anti-roll bars (real opposing normal forces between left & right wheels on each axle)
    if (hits.FL.grounded || hits.FR.grounded) {
      const arbF = clamp(
        (hits.FL.comp - hits.FR.comp) * c.frontAntiRollStiffness,
        -0.7 * staticWeightF,
        0.7 * staticWeightF,
      );
      if (hits.FL.grounded) hits.FL.fn = Math.max(0, hits.FL.fn + arbF);
      if (hits.FR.grounded) hits.FR.fn = Math.max(0, hits.FR.fn - arbF);
    }
    if (hits.RL.grounded || hits.RR.grounded) {
      const arbR = clamp(
        (hits.RL.comp - hits.RR.comp) * c.rearAntiRollStiffness,
        -0.7 * staticWeightR,
        0.7 * staticWeightR,
      );
      if (hits.RL.grounded) hits.RL.fn = Math.max(0, hits.RL.fn + arbR);
      if (hits.RR.grounded) hits.RR.fn = Math.max(0, hits.RR.fn - arbR);
    }

    // 6. Apply real suspension normal + Pacejka combined-slip tire forces at each grounded contact patch
    const loadF = Math.max(100, hits.FL.fn + hits.FR.fn);
    const splitFL = 0.5 + (hits.FL.fn / loadF - 0.5) * c.xdsDiffLock;
    const splitFR = 1 - splitFL;
    let absTriggered = false;
    let sumTireFwd = 0;
    let sumTireLeft = 0;

    for (const id of WHEEL_IDS) {
      const h = hits[id];
      const st = this.wheels[id];
      const ws = c.wheels[id];
      st.loadN = h.fn;

      if (!h.grounded || h.fn <= 1) {
        st.omega += (st.omega > 0 ? -1 : 1) * Math.min(Math.abs(st.omega), dt * 1.5);
        st.spinAngle += st.omega * dt;
        continue;
      }

      // Normal reaction force strictly along terrain normal (natural slope energy conservation!)
      addForceAt(h.nx * h.fn, h.ny * h.fn, h.nz * h.fn, h.rx, h.ry, h.rz);

      // Build steered tire tangent basis projected cleanly onto ground plane perpendicular to h.n
      const cs = Math.cos(st.steerAngle);
      const sn = Math.sin(st.steerAngle);
      const sfx = fx * cs + lx * sn;
      const sfy = fy * cs + ly * sn;
      const sfz = fz * cs + lz * sn;
      const dsf = dot(sfx, sfy, sfz, h.nx, h.ny, h.nz);
      let wfx = sfx - dsf * h.nx;
      let wfy = sfy - dsf * h.ny;
      let wfz = sfz - dsf * h.nz;
      const wfLen = Math.hypot(wfx, wfy, wfz) || 1;
      wfx /= wfLen;
      wfy /= wfLen;
      wfz /= wfLen;

      // Left = groundNormal × wheelFwd (right-handed: +Y × +Z = +X)
      const wlx = h.ny * wfz - h.nz * wfy;
      const wly = h.nz * wfx - h.nx * wfz;
      const wlz = h.nx * wfy - h.ny * wfx;

      const vWheelLong = dot(h.vpx, h.vpy, h.vpz, wfx, wfy, wfz);
      const vWheelLat = dot(h.vpx, h.vpy, h.vpz, wlx, wly, wlz);
      const effectiveMu =
        Math.max(0.18, c.tireMuPeak - c.tireLoadSensitivity * h.fn) * h.grip * c.trackGripMultiplier;
      const maxTireForce = effectiveMu * h.fn;

      const driveTq = ws.isFront ? pt.wheelDriveTorqueNm * (id === 'FL' ? splitFL : splitFR) : 0;
      let brakeTq =
        effBrake *
        c.maxBrakeTorquePerWheel *
        (ws.isFront ? c.frontBrakeBias * 2 : (1 - c.frontBrakeBias) * 2);
      if (!ws.isFront && handbrake > 0.01) brakeTq += handbrake * c.handbrakeRearTorque;

      const driveForce = driveTq / ws.radius;
      const brakeSign = Math.abs(vWheelLong) > 0.08 ? -Math.sign(vWheelLong) : 0;
      let brakeForce = brakeSign * (brakeTq / ws.radius);

      if (effBrake > 0.15 && handbrake < 0.1 && Math.abs(brakeForce) > maxTireForce * 0.96 && speed > 1.5) {
        brakeForce = brakeSign * maxTireForce * 0.92;
        absTriggered = true;
      }
      if (!ws.isFront && handbrake < 0.1 && Math.abs(brakeForce) > maxTireForce * 0.78 && speed > 1.5) {
        brakeForce = brakeSign * maxTireForce * 0.78;
      }

      const rollRes =
        -Math.sign(vWheelLong) * c.rollingResistanceCoeff * h.fn * clamp(Math.abs(vWheelLong) / 0.5, 0, 1);

      let reqLong = driveForce + brakeForce + rollRes;
      if (Math.abs(vWheelLong) < 0.25 && Math.abs(driveForce) < Math.abs(brakeTq / ws.radius) && effBrake > 0.05) {
        reqLong = clamp(-vWheelLong * h.fn * 0.8, -maxTireForce, maxTireForce);
      }

      const rearLocked = !ws.isFront && handbrake > 0.5;
      const slipAngle = Math.atan2(vWheelLat, Math.max(1.8, Math.abs(vWheelLong)));
      st.slipAngleRad = slipAngle;

      const cornerStiff = ws.isFront
        ? c.tireCorneringStiffnessFront
        : c.tireCorneringStiffnessRear * c.rearGripBalance;
      let latNorm = -magicFormula(slipAngle, cornerStiff * 0.39, 1.3, -0.85);
      if (rearLocked) latNorm *= 0.45;
      const lowSpeedFade = clamp(Math.hypot(vWheelLong, vWheelLat) / 0.5, 0, 1);
      const reqLat = latNorm * maxTireForce * lowSpeedFade;

      let fLong = reqLong;
      let fLat = reqLat;
      const totalMag = Math.hypot(fLong, fLat);
      if (totalMag > maxTireForce && totalMag > 1e-3) {
        const sc = maxTireForce / totalMag;
        fLong *= sc;
        fLat *= sc;
        st.slipRatio = clamp((totalMag / maxTireForce - 0.85) * 1.4, 0, 1);
      } else {
        st.slipRatio = clamp((totalMag / Math.max(1, maxTireForce) - 0.7) * 1.2, 0, 0.4);
      }
      st.slipRatio = Math.max(st.slipRatio, Math.min(1, Math.abs(slipAngle) / 0.35));

      const roadOmega = vWheelLong / ws.radius;
      if (rearLocked) {
        st.omega = 0;
      } else if (ws.isFront && Math.abs(reqLong) > maxTireForce && Math.abs(driveForce) > 200) {
        const spinExcess = Math.sign(driveForce) * Math.min(18, (Math.abs(reqLong) - maxTireForce) / 450);
        st.omega += (roadOmega + spinExcess - st.omega) * Math.min(1, dt * 14);
      } else {
        st.omega += (roadOmega - st.omega) * Math.min(1, dt * 20);
      }
      st.spinAngle += st.omega * dt;

      const tfx = wfx * fLong + wlx * fLat;
      const tfy = wfy * fLong + wly * fLat;
      const tfz = wfz * fLong + wlz * fLat;
      addForceAt(tfx, tfy, tfz, h.rx, h.ry, h.rz);

      sumTireFwd += dot(tfx, tfy, tfz, fx, fy, fz);
      sumTireLeft += dot(tfx, tfy, tfz, lx, ly, lz);
    }

    // 7. Chassis/roof collision probes (always active — naturally handles flips, multi-rolls & roof stop!)
    let bodyContact = false;
    for (const p of CHASSIS_PROBES) {
      const [rx, ry, rz] = qRot(this.bodyQuat, p.x, p.y - cgL.y, p.z - cgL.z);
      const wx = this.cgX + rx;
      const wy = this.cgY + ry;
      const wz = this.cgZ + rz;
      const gH = surfaceQuery(wx, wz).height;
      const pen = gH - wy;
      if (pen <= 0) continue;

      bodyContact = true;
      const vpx = this.vx + (this.omegaWorld.y * rz - this.omegaWorld.z * ry);
      const vpy = this.vy + (this.omegaWorld.z * rx - this.omegaWorld.x * rz);
      const vpz = this.vz + (this.omegaWorld.x * ry - this.omegaWorld.y * rx);

      const dhdx = surfaceQuery(wx + 0.5, wz).height - surfaceQuery(wx - 0.5, wz).height;
      const dhdz = surfaceQuery(wx, wz + 0.5).height - surfaceQuery(wx, wz - 0.5).height;
      const nLen = Math.hypot(-dhdx, 1, -dhdz) || 1;
      const nx = -dhdx / nLen;
      const ny = 1 / nLen;
      const nz = -dhdz / nLen;

      const vn = dot(vpx, vpy, vpz, nx, ny, nz);
      const fn = clamp(pen * 58000 - vn * 7200, 0, c.massKg * GRAVITY * 5.0);
      let cfx = nx * fn;
      let cfy = ny * fn;
      let cfz = nz * fn;

      // High roof friction (1.25) scrapes an inverted car cleanly to a stop so auto-right triggers
      const mu = p.isRoof ? 1.25 : 0.72;
      const vtx = vpx - vn * nx;
      const vty = vpy - vn * ny;
      const vtz = vpz - vn * nz;
      const vtMag = Math.hypot(vtx, vty, vtz);
      if (vtMag > 0.04) {
        const ff = Math.min(mu * fn, (vtMag * c.massKg * 0.3) / Math.max(dt, 0.003));
        cfx -= (vtx / vtMag) * ff;
        cfy -= (vty / vtMag) * ff;
        cfz -= (vtz / vtMag) * ff;
      }

      addForceAt(cfx, cfy, cfz, rx, ry, rz);

      if (pen > 0.25) {
        this.cgY += (pen - 0.25) * 0.4;
        if (this.vy < 0) this.vy *= 0.3;
      }
    }

    // 8. Aerodynamic drag (acts straight through CG)
    if (speed > 0.05) {
      const drag = 0.5 * c.airDensity * c.dragCoeff * c.frontalAreaM2 * speed;
      sumFx -= drag * this.vx;
      sumFy -= drag * this.vy;
      sumFz -= drag * this.vz;
    }

    this.absActive = absTriggered;
    this.airborne = groundedCount === 0 && !bodyContact;

    // 9. Integrate Newton-Euler equations of motion (pure 6-DOF, zero mode switches!)
    const aFwdNow = sumTireFwd / c.massKg;
    const aLeftNow = sumTireLeft / c.massKg;
    this.longAccel += (aFwdNow - this.longAccel) * Math.min(1, dt * 12);
    this.latAccel += (aLeftNow - this.latAccel) * Math.min(1, dt * 12);

    this.vx += (sumFx / c.massKg) * dt;
    this.vy += (sumFy / c.massKg) * dt;
    this.vz += (sumFz / c.massKg) * dt;

    // Tiny rest static-friction deadband on flat ground prevents idle micro-crawl
    if (
      effThrottle < 0.02 &&
      groundedCount >= 3 &&
      Math.hypot(this.vx, this.vz) < 0.06 &&
      Math.abs(dot(sumFx / c.massKg, sumFy / c.massKg, sumFz / c.massKg, fx, fy, fz)) < 0.16 &&
      Math.abs(dot(sumFx / c.massKg, sumFy / c.massKg, sumFz / c.massKg, lx, ly, lz)) < 0.16
    ) {
      this.vx = 0;
      this.vz = 0;
      this.omegaWorld.y *= 0.5;
    }

    this.cgX += this.vx * dt;
    this.cgY += this.vy * dt;
    this.cgZ += this.vz * dt;

    // Gyroscopic torque: tau - omega × (I * omega)
    const [Lx, Ly, Lz] = this.mulWorldInertia(this.omegaWorld.x, this.omegaWorld.y, this.omegaWorld.z);
    const gx = this.omegaWorld.y * Lz - this.omegaWorld.z * Ly;
    const gy = this.omegaWorld.z * Lx - this.omegaWorld.x * Lz;
    const gz = this.omegaWorld.x * Ly - this.omegaWorld.y * Lx;
    const [axW, ayW, azW] = this.mulInvWorldInertia(sumTx - gx, sumTy - gy, sumTz - gz);
    this.omegaWorld.x += axW * dt;
    this.omegaWorld.y += ayW * dt;
    this.omegaWorld.z += azW * dt;

    // Subtle realistic aerodynamic/drivetrain angular damping (tires provide real yaw damping!)
    const angDamp = this.airborne ? 0.998 : bodyContact ? 0.94 : 0.996;
    const dampPow = Math.pow(angDamp, dt * 60);
    this.omegaWorld.x *= dampPow;
    this.omegaWorld.y *= dampPow;
    this.omegaWorld.z *= dampPow;

    this.bodyQuat = qIntegrateOmega(
      this.bodyQuat,
      this.omegaWorld.x,
      this.omegaWorld.y,
      this.omegaWorld.z,
      dt,
    );

    // Analytical guardrails / tunnel / barrier constraints
    if (wallConstraint) {
      const hit = wallConstraint(this.cgX, this.cgZ, this.vx, this.vz);
      if (hit) {
        this.cgX = hit.x;
        this.cgZ = hit.z;
        this.vx = hit.vx;
        this.vz = hit.vz;
      }
    }

    // 10. Slope-aware flip detection & auto-righting when inverted/on-side at a full stop
    const [nux, nuy, nuz] = qRot(this.bodyQuat, 0, 1, 0);
    const gdhx = surfaceQuery(this.cgX + 0.5, this.cgZ).height - surfaceQuery(this.cgX - 0.5, this.cgZ).height;
    const gdhz = surfaceQuery(this.cgX, this.cgZ + 0.5).height - surfaceQuery(this.cgX, this.cgZ - 0.5).height;
    const gnLen = Math.hypot(-gdhx, 1, -gdhz) || 1;
    const upDotGround = dot(nux, nuy, nuz, -gdhx / gnLen, 1 / gnLen, -gdhz / gnLen);
    this.flipped = nuy < 0.35 || upDotGround < 0.38;

    const angSpd = Math.hypot(this.omegaWorld.x, this.omegaWorld.y, this.omegaWorld.z);
    if (this.flipped && speed < 0.85 && angSpd < 0.65) {
      this.upsideDownTimer += dt;
      if (this.upsideDownTimer >= 1.2) {
        const gH = surfaceQuery(this.cgX, this.cgZ).height;
        const [fdx, , fdz] = qRot(this.bodyQuat, 0, 0, 1);
        this.yaw = Math.atan2(fdx, fdz);
        this.bodyQuat = qFromYXZ(0, this.yaw, 0);
        this.omegaWorld = { x: 0, y: 0, z: 0 };
        this.vx = 0;
        this.vy = 0;
        this.vz = 0;
        this.x = this.cgX;
        this.z = this.cgZ;
        this.y = gH + 0.08;
        this.syncCgFromOrigin();
        this.flipped = false;
        this.airborne = false;
        this.upsideDownTimer = 0;
      }
    } else {
      this.upsideDownTimer = 0;
    }
  }

  public getTelemetry(): VehicleTelemetry {
    const sinY = Math.sin(this.yaw);
    const cosY = Math.cos(this.yaw);
    const forwardSpeedMs = this.vx * sinY + this.vz * cosY;
    const lateralSpeedMs = this.vx * cosY - this.vz * sinY;
    const speedMs = Math.hypot(this.vx, this.vz);
    const pt = this.powertrain.state;

    return {
      x: this.x,
      y: this.y,
      z: this.z,
      yaw: this.yaw,
      pitch: this.pitch,
      roll: this.roll,
      roadPitch: this.roadPitch,
      roadRoll: this.roadRoll,
      heave: this.heave,
      rideHeightOffsetM: this.cfg.rideHeightOffsetM,
      speedMs,
      forwardSpeedMs,
      lateralSpeedMs,
      mph: speedMs * 2.236936,
      kmh: speedMs * 3.6,
      longG: this.longAccel / GRAVITY,
      latG: this.latAccel / GRAVITY,
      steerAngleDeg: (this.steerAngleCenter * 180) / Math.PI,
      rpm: pt.rpm,
      boostPsi: pt.boostPsi,
      mafGs: pt.mafGs,
      gear: pt.gear,
      autoMode: pt.autoMode,
      transmissionType: pt.transmissionType,
      dsgMode: pt.dsgMode,
      launchControlActive: pt.launchControlActive,
      shifting: pt.shifting,
      limiterActive: pt.limiterActive,
      absActive: this.absActive,
      airborne: this.airborne,
      flipped: this.flipped,
      bodyQuat: [...this.bodyQuat],
      braking: this.lastInput.brake > 0.08 || this.lastInput.handbrake > 0.1,
      throttle: this.lastInput.throttle,
      brake: this.lastInput.brake,
      wheels: this.wheels,
    };
  }
}
