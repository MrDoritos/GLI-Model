import * as THREE from 'three';
import type { Gear } from '../vehicle/Powertrain.ts';
import type { ReplayBookmark, VehicleConfig, WheelId } from '../vehicle/VehicleConfig.ts';
import type { VehicleTelemetry, WheelRuntimeState } from '../vehicle/VehicleDynamics.ts';
import { assetUrl } from '../utils/assets.ts';

export interface ReplayDataset {
  vehicle: string;
  sourceCsv: string;
  hz: number;
  durationSeconds: number;
  distanceKm: number;
  frameCount: number;
  coordinateSystem: {
    forward: string;
    up: string;
    left: string;
  };
  bookmarks: ReplayBookmark[];
  roadPath: Array<[number, number, number]>;
  frames: {
    t: number[];
    x: number[];
    y: number[];
    z: number[];
    yaw: number[];
    speed: number[];
    rpm: number[];
    boostPsi: number[];
    maf: number[];
    throttle: number[];
    pedal: number[];
    longG: number[];
    latG: number[];
    vertG: number[];
    yawRate: number[];
    gear: number[];
  };
}

const WHEEL_IDS: WheelId[] = ['FL', 'FR', 'RL', 'RR'];

function lerp(a: number, b: number, f: number): number {
  return a + (b - a) * f;
}

function lerpAngle(a: number, b: number, f: number): number {
  let d = b - a;
  while (d > Math.PI) d -= Math.PI * 2;
  while (d < -Math.PI) d += Math.PI * 2;
  return a + d * f;
}

function clamp(v: number, min: number, max: number): number {
  return v < min ? min : v > max ? max : v;
}

export class TelemetryReplay {
  public readonly group = new THREE.Group();
  public data: ReplayDataset | null = null;
  public currentTime = 0;
  public playing = true;
  public playbackSpeed = 1.0;

  private readonly cfg: VehicleConfig;
  private spinAngle = 0;
  private smoothPitch = 0;
  private smoothRoll = 0;
  private smoothHeave = 0;
  private smoothSteer = 0;
  private wheels: Record<WheelId, WheelRuntimeState>;

  constructor(cfg: VehicleConfig) {
    this.cfg = cfg;
    this.group.visible = false;
    this.wheels = {} as Record<WheelId, WheelRuntimeState>;
    for (const id of WHEEL_IDS) {
      this.wheels[id] = {
        id,
        steerAngle: 0,
        spinAngle: 0,
        omega: 0,
        suspensionOffset: 0,
        compressionRatio: 0.5,
        loadN: (cfg.massKg * 9.81) * 0.25,
        slipRatio: 0,
        slipAngleRad: 0,
        grounded: true,
        contactHeight: 0,
      };
    }
  }

  public async load(url = assetUrl('data/real_drive_replay.json')): Promise<ReplayDataset> {
    if (this.data) return this.data;
    const res = await fetch(url);
    if (!res.ok) {
      throw new Error(`Failed to fetch replay dataset (${res.status})`);
    }
    const dataset = (await res.json()) as ReplayDataset;
    this.data = dataset;
    this.buildRoadRibbon(dataset.roadPath);
    // Start at the first bookmark with interesting driving if available
    if (dataset.bookmarks.length > 0) {
      this.currentTime = dataset.bookmarks[0].startSec;
    }
    return dataset;
  }

  public isLoaded(): boolean {
    return this.data !== null;
  }

  public getDuration(): number {
    return this.data?.durationSeconds ?? 0;
  }

  public getBookmarks(): ReplayBookmark[] {
    return this.data?.bookmarks ?? [];
  }

  public togglePlay(): boolean {
    this.playing = !this.playing;
    return this.playing;
  }

  public setSpeed(mult: number): void {
    this.playbackSpeed = mult;
  }

  public seek(timeSec: number): void {
    if (!this.data) return;
    this.currentTime = clamp(timeSec, 0, this.data.durationSeconds);
  }

  public jumpToBookmark(index: number): void {
    if (!this.data) return;
    const bm = this.data.bookmarks[index];
    if (bm) {
      this.currentTime = clamp(bm.startSec, 0, this.data.durationSeconds);
      this.playing = true;
    }
  }

  public step(dt: number): VehicleTelemetry | null {
    if (!this.data) return null;
    const f = this.data.frames;
    const n = f.t.length;
    if (n < 2) return null;

    if (this.playing) {
      this.currentTime += dt * this.playbackSpeed;
      if (this.currentTime >= this.data.durationSeconds) {
        this.currentTime = this.data.durationSeconds;
        this.playing = false;
      }
    }

    const idxFloat = this.currentTime * this.data.hz;
    const i0 = clamp(Math.floor(idxFloat), 0, n - 2);
    const i1 = i0 + 1;
    const frac = clamp(idxFloat - i0, 0, 1);

    const x = lerp(f.x[i0], f.x[i1], frac);
    const y = lerp(f.y[i0], f.y[i1], frac);
    const z = lerp(f.z[i0], f.z[i1], frac);
    const yaw = lerpAngle(f.yaw[i0], f.yaw[i1], frac);
    const speedMs = lerp(f.speed[i0], f.speed[i1], frac);
    const rpm = lerp(f.rpm[i0], f.rpm[i1], frac);
    const boostPsi = lerp(f.boostPsi[i0], f.boostPsi[i1], frac);
    const mafGs = lerp(f.maf[i0], f.maf[i1], frac);
    const thrPct = lerp(f.throttle[i0], f.throttle[i1], frac);
    const pedPct = lerp(f.pedal[i0], f.pedal[i1], frac);
    const longG = lerp(f.longG[i0], f.longG[i1], frac);
    const latG = lerp(f.latG[i0], f.latG[i1], frac);
    const vertG = lerp(f.vertG[i0], f.vertG[i1], frac);
    const yawRate = lerp(f.yawRate[i0], f.yawRate[i1], frac);
    const gear = f.gear[frac < 0.5 ? i0 : i1] as Gear;

    // Drive sprung chassis attitude directly from real logged IMU accelerations
    const targetPitch = clamp(-longG * 0.055, -0.09, 0.09); // +longG accel -> nose up (-pitch)
    const targetRoll = clamp(latG * 0.07, -0.11, 0.11); // +latG left turn -> right side down (+roll)
    const targetHeave = clamp(vertG * 0.045, -0.06, 0.06);
    const blend = Math.min(1, dt * 10);
    this.smoothPitch += (targetPitch - this.smoothPitch) * blend;
    this.smoothRoll += (targetRoll - this.smoothRoll) * blend;
    this.smoothHeave += (targetHeave - this.smoothHeave) * Math.min(1, dt * 14);

    // Estimate front wheel steer angle from real yaw rate & speed
    const estSteer =
      speedMs > 1.0
        ? clamp(Math.atan((this.cfg.wheelbaseM * yawRate) / Math.max(speedMs, 2.5)), -0.58, 0.58)
        : 0;
    this.smoothSteer += (estSteer - this.smoothSteer) * Math.min(1, dt * 10);

    // Roll wheels forward matching real GPS speed
    const wheelR = this.cfg.wheels.FL.radius;
    const omega = speedMs / wheelR;
    this.spinAngle += omega * dt * (this.playing ? this.playbackSpeed : 0);

    const halfTrack = this.cfg.frontTrackM * 0.5;
    let steerFL = this.smoothSteer;
    let steerFR = this.smoothSteer;
    if (Math.abs(this.smoothSteer) > 1e-4) {
      const turnR = this.cfg.wheelbaseM / Math.tan(Math.abs(this.smoothSteer));
      const inner = Math.atan(this.cfg.wheelbaseM / Math.max(0.5, turnR - halfTrack));
      const outer = Math.atan(this.cfg.wheelbaseM / (turnR + halfTrack));
      if (this.smoothSteer > 0) {
        steerFL = inner;
        steerFR = outer;
      } else {
        steerFR = -inner;
        steerFL = -outer;
      }
    }

    const latSlip = clamp(Math.abs(latG) / 0.85, 0, 1);
    const brakeFrac = pedPct < 8 && longG < -0.10 ? clamp((-longG - 0.08) / 0.65, 0, 1) : 0;

    for (const id of WHEEL_IDS) {
      const ws = this.cfg.wheels[id];
      const lx = ws.hubPosition[0];
      const lz = ws.hubPosition[2];
      // Apparent wheel compression opposite sprung corner displacement
      const cornerDisp = -this.smoothHeave + lz * this.smoothPitch - lx * this.smoothRoll;
      const offset = clamp(cornerDisp, -0.09, 0.09);
      const st = this.wheels[id];
      st.steerAngle = id === 'FL' ? steerFL : id === 'FR' ? steerFR : 0;
      st.spinAngle = this.spinAngle;
      st.omega = omega;
      st.suspensionOffset = offset;
      st.compressionRatio = clamp((offset + 0.1) / 0.2, 0, 1);
      st.slipRatio = latSlip * 0.65;
      st.contactHeight = y;
    }

    return {
      x,
      y,
      z,
      yaw,
      pitch: this.smoothPitch,
      roll: this.smoothRoll,
      roadPitch: 0,
      roadRoll: 0,
      heave: this.smoothHeave,
      rideHeightOffsetM: this.cfg.rideHeightOffsetM,
      speedMs,
      forwardSpeedMs: speedMs,
      lateralSpeedMs: 0,
      mph: speedMs * 2.236936,
      kmh: speedMs * 3.6,
      longG,
      latG,
      steerAngleDeg: (this.smoothSteer * 180) / Math.PI,
      rpm,
      boostPsi,
      mafGs,
      gear,
      autoMode: false,
      shifting: gear === 0 && speedMs > 3.0,
      limiterActive: rpm >= 6550,
      absActive: brakeFrac > 0.82,
      braking: brakeFrac > 0.12,
      throttle: clamp(Math.max(pedPct, thrPct) / 100, 0, 1),
      brake: brakeFrac,
      wheels: this.wheels,
    };
  }

  private buildRoadRibbon(pts: Array<[number, number, number]>): void {
    // Clear any prior geometry
    while (this.group.children.length > 0) {
      this.group.remove(this.group.children[0]);
    }
    if (pts.length < 2) return;

    const halfW = 4.25; // 8.5 m two-lane desert highway width
    const positions: number[] = [];
    const normals: number[] = [];
    const uvs: number[] = [];
    const indices: number[] = [];

    const edgeLPos: number[] = [];
    const edgeRPos: number[] = [];

    let dist = 0;
    let minY = Infinity;
    let minX = Infinity;
    let maxX = -Infinity;
    let minZ = Infinity;
    let maxZ = -Infinity;

    for (let i = 0; i < pts.length; i++) {
      const p = pts[i];
      const prev = pts[Math.max(0, i - 1)];
      const next = pts[Math.min(pts.length - 1, i + 1)];

      if (i > 0) {
        dist += Math.hypot(p[0] - prev[0], p[2] - prev[2]);
      }

      minX = Math.min(minX, p[0]);
      maxX = Math.max(maxX, p[0]);
      minY = Math.min(minY, p[1]);
      minZ = Math.min(minZ, p[2]);
      maxZ = Math.max(maxZ, p[2]);

      const tx = next[0] - prev[0];
      const tz = next[2] - prev[2];
      const tLen = Math.hypot(tx, tz) || 1;
      // Left normal in XZ for +Y up
      const nx = tz / tLen;
      const nz = -tx / tLen;

      positions.push(
        p[0] + nx * halfW, p[1] - 0.02, p[2] + nz * halfW,
        p[0] - nx * halfW, p[1] - 0.02, p[2] - nz * halfW,
      );
      normals.push(0, 1, 0, 0, 1, 0);
      uvs.push(0, dist * 0.1, 1, dist * 0.1);

      edgeLPos.push(p[0] + nx * (halfW + 0.15), p[1] + 0.04, p[2] + nz * (halfW + 0.15));
      edgeRPos.push(p[0] - nx * (halfW + 0.15), p[1] + 0.04, p[2] - nz * (halfW + 0.15));

      if (i < pts.length - 1) {
        const b = i * 2;
        indices.push(b, b + 2, b + 1, b + 1, b + 2, b + 3);
      }
    }

    // Crisp procedural road texture with yellow dashed center & white edges
    const canvas = document.createElement('canvas');
    canvas.width = 256;
    canvas.height = 256;
    const ctx = canvas.getContext('2d')!;
    ctx.fillStyle = '#2d3138';
    ctx.fillRect(0, 0, 256, 256);
    for (let i = 0; i < 2500; i++) {
      const s = 38 + Math.floor(Math.random() * 20);
      ctx.fillStyle = `rgb(${s},${s + 2},${s + 4})`;
      ctx.fillRect(Math.random() * 256, Math.random() * 256, 2, 2);
    }
    // White edge lines
    ctx.fillStyle = '#e2e8f0';
    ctx.fillRect(10, 0, 7, 256);
    ctx.fillRect(239, 0, 7, 256);
    // Dashed yellow center line
    ctx.fillStyle = '#eab308';
    ctx.fillRect(124, 16, 8, 110);

    const roadTex = new THREE.CanvasTexture(canvas);
    roadTex.wrapS = THREE.ClampToEdgeWrapping;
    roadTex.wrapT = THREE.RepeatWrapping;
    roadTex.anisotropy = 8;
    roadTex.colorSpace = THREE.SRGBColorSpace;

    const roadGeo = new THREE.BufferGeometry();
    roadGeo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    roadGeo.setAttribute('normal', new THREE.Float32BufferAttribute(normals, 3));
    roadGeo.setAttribute('uv', new THREE.Float32BufferAttribute(uvs, 2));
    roadGeo.setIndex(indices);

    const roadMat = new THREE.MeshStandardMaterial({
      map: roadTex,
      roughness: 0.88,
      metalness: 0.04,
      side: THREE.DoubleSide,
    });
    const roadMesh = new THREE.Mesh(roadGeo, roadMat);
    roadMesh.receiveShadow = true;
    this.group.add(roadMesh);

    // Subtle reflective roadside guide lines for clear elevation readability
    const lineMat = new THREE.LineBasicMaterial({ color: 0x94a3b8, transparent: true, opacity: 0.45 });
    for (const arr of [edgeLPos, edgeRPos]) {
      const g = new THREE.BufferGeometry();
      g.setAttribute('position', new THREE.Float32BufferAttribute(arr, 3));
      this.group.add(new THREE.Line(g, lineMat));
    }

    // Desert terrain reference floor underneath lowest point of the route
    const cx = 0.5 * (minX + maxX);
    const cz = 0.5 * (minZ + maxZ);
    const span = Math.max(maxX - minX, maxZ - minZ) + 1200;
    const desertGeo = new THREE.PlaneGeometry(span, span);
    desertGeo.rotateX(-Math.PI / 2);
    const desertMat = new THREE.MeshStandardMaterial({
      color: 0x8f7e66,
      roughness: 0.96,
      metalness: 0.0,
    });
    const desert = new THREE.Mesh(desertGeo, desertMat);
    desert.position.set(cx, minY - 4.0, cz);
    desert.receiveShadow = true;
    this.group.add(desert);
  }
}
