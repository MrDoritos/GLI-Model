import * as THREE from 'three';
import {
  BANKED_TRACK,
  buildBankedCenterline,
  constrainToBankedTrack,
  sampleBankedTrackSurface,
} from './BankedTrackMath.ts';
import type { SurfaceQuery, WallConstraint } from '../vehicle/VehicleDynamics.ts';

export interface LapTimerState {
  lapCount: number;
  currentLapSec: number;
  lastLapSec: number | null;
  bestLapSec: number | null;
}

export class BankedTrack {
  public readonly group = new THREE.Group();
  public readonly getSurface: SurfaceQuery = sampleBankedTrackSurface;
  public readonly wallConstraint: WallConstraint = constrainToBankedTrack;
  public readonly spawnPose = BANKED_TRACK.spawnPose;

  private passedBackstretch = false;
  private prevZ = 0;
  private lapState: LapTimerState = {
    lapCount: 0,
    currentLapSec: 0,
    lastLapSec: null,
    bestLapSec: null,
  };

  constructor() {
    this.group.visible = false;
    this.buildInfieldGround();
    this.buildTrackSurface();
    this.buildOuterWall();
    this.buildStartGantry();
    this.buildTurnChevrons();
  }

  public resetLapTimer(): void {
    this.passedBackstretch = false;
    this.prevZ = this.spawnPose.z;
    this.lapState = {
      lapCount: 0,
      currentLapSec: 0,
      lastLapSec: null,
      bestLapSec: null,
    };
  }

  public updateLapTimer(dt: number, x: number, z: number): LapTimerState {
    this.lapState.currentLapSec += dt;

    // Require visiting backstretch (x > 30) so crossing back and forth never fakes a lap
    if (x > 30) {
      this.passedBackstretch = true;
    }

    // Crossing start/finish line on front straight (x < -40, z passes from <= 0 to > 0)
    if (this.passedBackstretch && x < -40 && this.prevZ <= 0 && z > 0) {
      const completed = this.lapState.currentLapSec;
      this.lapState.lapCount += 1;
      this.lapState.lastLapSec = completed;
      if (this.lapState.bestLapSec === null || completed < this.lapState.bestLapSec) {
        this.lapState.bestLapSec = completed;
      }
      this.lapState.currentLapSec = 0;
      this.passedBackstretch = false;
    }

    this.prevZ = z;
    return this.lapState;
  }

  private buildInfieldGround(): void {
    const grassGeo = new THREE.PlaneGeometry(1000, 1000);
    grassGeo.rotateX(-Math.PI / 2);
    const grassMat = new THREE.MeshStandardMaterial({
      color: 0x365238,
      roughness: 0.96,
      metalness: 0.0,
    });
    const grass = new THREE.Mesh(grassGeo, grassMat);
    grass.position.y = -0.05;
    grass.receiveShadow = true;
    this.group.add(grass);
  }

  private buildTrackSurface(): void {
    const samples = buildBankedCenterline(36, 72);
    const nLen = samples.length;
    const nCross = 12;
    const rMin = BANKED_TRACK.innerApronRadius;
    const rMax = BANKED_TRACK.outerRadius + 0.5;

    const positions: number[] = [];
    const uvs: number[] = [];
    const indices: number[] = [];

    for (let i = 0; i <= nLen; i++) {
      const p = samples[i % nLen];
      const cx = p.x - p.nx * BANKED_TRACK.turnRadius;
      const cz = p.z - p.nz * BANKED_TRACK.turnRadius;
      const sVal = i === nLen ? samples[nLen - 1].s + Math.hypot(samples[0].x - samples[nLen - 1].x, samples[0].z - samples[nLen - 1].z) : p.s;

      for (let j = 0; j <= nCross; j++) {
        const u = j / nCross;
        const r = rMin + (rMax - rMin) * u;
        const wx = cx + p.nx * r;
        const wz = cz + p.nz * r;
        const wy = sampleBankedTrackSurface(wx, wz).height + 0.01;
        positions.push(wx, wy, wz);
        uvs.push(u, sVal / 16.0);
      }
    }

    const rowStride = nCross + 1;
    for (let i = 0; i < nLen; i++) {
      for (let j = 0; j < nCross; j++) {
        const a = i * rowStride + j;
        const b = a + 1;
        const c = (i + 1) * rowStride + j;
        const d = c + 1;
        indices.push(a, c, b, b, c, d);
      }
    }

    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    geo.setAttribute('uv', new THREE.Float32BufferAttribute(uvs, 2));
    geo.setIndex(indices);
    geo.computeVertexNormals();

    const mat = new THREE.MeshStandardMaterial({
      map: this.createTrackTexture(),
      roughness: 0.85,
      metalness: 0.05,
      side: THREE.DoubleSide,
    });
    const mesh = new THREE.Mesh(geo, mat);
    mesh.receiveShadow = true;
    this.group.add(mesh);

    // Red/white apex curbing along inner bank edge
    this.buildCurbing(samples);
  }

  private buildCurbing(samples: Array<{ x: number; z: number; nx: number; nz: number }>): void {
    const nLen = samples.length;
    const positions: number[] = [];
    const colors: number[] = [];
    const indices: number[] = [];
    const r0 = BANKED_TRACK.innerBankRadius - 0.8;
    const r1 = BANKED_TRACK.innerBankRadius + 0.35;

    const red = new THREE.Color(0xdc2626);
    const white = new THREE.Color(0xf1f5f9);

    for (let i = 0; i <= nLen; i++) {
      const p = samples[i % nLen];
      const cx = p.x - p.nx * BANKED_TRACK.turnRadius;
      const cz = p.z - p.nz * BANKED_TRACK.turnRadius;
      const col = Math.floor(i / 2) % 2 === 0 ? red : white;

      for (const r of [r0, r1]) {
        const wx = cx + p.nx * r;
        const wz = cz + p.nz * r;
        const wy = sampleBankedTrackSurface(wx, wz).height + 0.035;
        positions.push(wx, wy, wz);
        colors.push(col.r, col.g, col.b);
      }
    }

    for (let i = 0; i < nLen; i++) {
      const a = i * 2;
      const b = a + 1;
      const c = a + 2;
      const d = a + 3;
      indices.push(a, c, b, b, c, d);
    }

    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    geo.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));
    geo.setIndex(indices);
    geo.computeVertexNormals();
    const mat = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.72, side: THREE.DoubleSide });
    this.group.add(new THREE.Mesh(geo, mat));
  }

  private buildOuterWall(): void {
    const samples = buildBankedCenterline(36, 72);
    const nLen = samples.length;
    const wallR = BANKED_TRACK.outerRadius + 0.25;
    const wallH = 1.35;

    const positions: number[] = [];
    const uvs: number[] = [];
    const indices: number[] = [];

    for (let i = 0; i <= nLen; i++) {
      const p = samples[i % nLen];
      const cx = p.x - p.nx * BANKED_TRACK.turnRadius;
      const cz = p.z - p.nz * BANKED_TRACK.turnRadius;
      const wx = cx + p.nx * wallR;
      const wz = cz + p.nz * wallR;
      const baseH = sampleBankedTrackSurface(wx, wz).height - 0.1;

      positions.push(wx, baseH, wz);
      positions.push(wx, baseH + wallH, wz);
      uvs.push(i * 0.25, 0, i * 0.25, 1);
    }

    for (let i = 0; i < nLen; i++) {
      const a = i * 2;
      const b = a + 1;
      const c = a + 2;
      const d = a + 3;
      indices.push(a, b, c, b, d, c);
    }

    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    geo.setAttribute('uv', new THREE.Float32BufferAttribute(uvs, 2));
    geo.setIndex(indices);
    geo.computeVertexNormals();

    const mat = new THREE.MeshStandardMaterial({
      color: 0xcbd5e1,
      roughness: 0.72,
      metalness: 0.08,
      side: THREE.DoubleSide,
    });
    const wall = new THREE.Mesh(geo, mat);
    wall.castShadow = true;
    wall.receiveShadow = true;
    this.group.add(wall);
  }

  private buildStartGantry(): void {
    const gx = -BANKED_TRACK.turnRadius;
    const pillarMat = new THREE.MeshStandardMaterial({ color: 0x334155, metalness: 0.65, roughness: 0.4 });
    const leftPillar = new THREE.Mesh(new THREE.BoxGeometry(0.8, 8.2, 0.8), pillarMat);
    leftPillar.position.set(gx + 11.5, 4.1, 0);
    leftPillar.castShadow = true;
    const rightPillar = new THREE.Mesh(new THREE.BoxGeometry(0.8, 8.2, 0.8), pillarMat);
    rightPillar.position.set(gx - 11.5, 4.1, 0);
    rightPillar.castShadow = true;

    const canvas = document.createElement('canvas');
    canvas.width = 512;
    canvas.height = 96;
    const ctx = canvas.getContext('2d')!;
    // Checkered + banner
    for (let cx = 0; cx < 512; cx += 16) {
      for (let cy = 0; cy < 96; cy += 16) {
        const dark = ((cx / 16 + cy / 16) | 0) % 2 === 0;
        ctx.fillStyle = dark ? '#0f172a' : '#f8fafc';
        ctx.fillRect(cx, cy, 16, 16);
      }
    }
    ctx.fillStyle = 'rgba(15, 23, 42, 0.85)';
    ctx.fillRect(110, 14, 292, 68);
    ctx.fillStyle = '#f8fafc';
    ctx.font = 'bold 34px sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText('START / FINISH', 256, 48);

    const tex = new THREE.CanvasTexture(canvas);
    tex.colorSpace = THREE.SRGBColorSpace;
    const bridge = new THREE.Mesh(
      new THREE.BoxGeometry(23.8, 1.8, 0.9),
      new THREE.MeshStandardMaterial({ map: tex, roughness: 0.45 }),
    );
    bridge.position.set(gx, 7.6, 0);
    bridge.castShadow = true;

    // Ground checkered start line
    const lineCanvas = document.createElement('canvas');
    lineCanvas.width = 256;
    lineCanvas.height = 32;
    const lctx = lineCanvas.getContext('2d')!;
    for (let x = 0; x < 256; x += 16) {
      for (let y = 0; y < 32; y += 16) {
        lctx.fillStyle = ((x / 16 + y / 16) | 0) % 2 === 0 ? '#0f172a' : '#f8fafc';
        lctx.fillRect(x, y, 16, 16);
      }
    }
    const lineTex = new THREE.CanvasTexture(lineCanvas);
    lineTex.colorSpace = THREE.SRGBColorSpace;
    const startLine = new THREE.Mesh(
      new THREE.PlaneGeometry(18.5, 1.8),
      new THREE.MeshStandardMaterial({ map: lineTex, roughness: 0.72 }),
    );
    startLine.rotation.x = -Math.PI / 2;
    startLine.position.set(gx, 0.03, 0);

    this.group.add(leftPillar, rightPillar, bridge, startLine);
  }

  private buildTurnChevrons(): void {
    const signGeo = new THREE.BoxGeometry(0.18, 1.1, 1.6);
    const canvas = document.createElement('canvas');
    canvas.width = 128;
    canvas.height = 64;
    const ctx = canvas.getContext('2d')!;
    ctx.fillStyle = '#facc15';
    ctx.fillRect(0, 0, 128, 64);
    ctx.fillStyle = '#0f172a';
    ctx.beginPath();
    ctx.moveTo(24, 0);
    ctx.lineTo(56, 0);
    ctx.lineTo(88, 32);
    ctx.lineTo(56, 64);
    ctx.lineTo(24, 64);
    ctx.lineTo(56, 32);
    ctx.closePath();
    ctx.fill();
    const tex = new THREE.CanvasTexture(canvas);
    tex.colorSpace = THREE.SRGBColorSpace;
    const mat = new THREE.MeshStandardMaterial({ map: tex, roughness: 0.5 });

    const r = BANKED_TRACK.outerRadius + 0.85;
    for (const zCenter of [BANKED_TRACK.straightHalf, -BANKED_TRACK.straightHalf]) {
      const startAng = zCenter > 0 ? 0.15 : Math.PI + 0.15;
      for (let i = 0; i < 10; i++) {
        const ang = startAng + (i / 10) * (Math.PI - 0.3);
        const wx = Math.cos(ang) * r;
        const wz = zCenter + Math.sin(ang) * r;
        const wy = sampleBankedTrackSurface(wx, wz).height + 1.85;
        const s = new THREE.Mesh(signGeo, mat);
        s.position.set(wx, wy, wz);
        s.lookAt(0, wy, zCenter);
        this.group.add(s);
      }
    }
  }

  private createTrackTexture(): THREE.CanvasTexture {
    const w = 512;
    const h = 512;
    const canvas = document.createElement('canvas');
    canvas.width = w;
    canvas.height = h;
    const ctx = canvas.getContext('2d')!;

    ctx.fillStyle = '#282c32';
    ctx.fillRect(0, 0, w, h);

    // Asphalt grain
    for (let i = 0; i < 6000; i++) {
      const shade = 34 + Math.floor(Math.random() * 24);
      ctx.fillStyle = `rgb(${shade},${shade + 2},${shade + 5})`;
      ctx.fillRect(Math.random() * w, Math.random() * h, 2, 2);
    }

    // Subtle darker rubber racing groove across lanes
    const groove = ctx.createLinearGradient(150, 0, 420, 0);
    groove.addColorStop(0, 'rgba(0,0,0,0)');
    groove.addColorStop(0.5, 'rgba(0,0,0,0.22)');
    groove.addColorStop(1, 'rgba(0,0,0,0)');
    ctx.fillStyle = groove;
    ctx.fillRect(150, 0, 270, h);

    // Inner apron yellow line (~u = 0.21)
    ctx.fillStyle = '#eab308';
    ctx.fillRect(106, 0, 8, h);

    // Outer white edge line
    ctx.fillStyle = '#f1f5f9';
    ctx.fillRect(w - 18, 0, 10, h);

    // Dashed lane dividers
    ctx.fillStyle = 'rgba(241, 245, 249, 0.72)';
    ctx.fillRect(236, 20, 6, 170);
    ctx.fillRect(236, 280, 6, 170);
    ctx.fillRect(366, 20, 6, 170);
    ctx.fillRect(366, 280, 6, 170);

    const tex = new THREE.CanvasTexture(canvas);
    tex.wrapS = THREE.ClampToEdgeWrapping;
    tex.wrapT = THREE.RepeatWrapping;
    tex.anisotropy = 8;
    tex.colorSpace = THREE.SRGBColorSpace;
    return tex;
  }
}
