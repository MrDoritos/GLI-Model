import * as THREE from 'three';
import {
  MOUNTAIN_ROAD,
  generateMountainTrack,
  type MountainPoint,
  type MountainTrackData,
  type TunnelSpan,
} from './MountainTrackMath.ts';
import type { SurfaceQuery, WallConstraint } from '../vehicle/VehicleDynamics.ts';

export interface MountainLiveInfo {
  altitudeM: number;
  gradePct: number;
  inTunnel: boolean;
  tunnelName: string | null;
  progressPct: number;
  nearGapWarning: boolean;
  fellOffCliff: boolean;
}

function seededRand(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

export class MountainTrack {
  public readonly group = new THREE.Group();
  public data: MountainTrackData;
  public getSurface: SurfaceQuery;
  public wallConstraint: WallConstraint;
  public spawnPose: { x: number; y: number; z: number; yaw: number };

  private readonly roadTex: THREE.CanvasTexture;
  private readonly gravelTex: THREE.CanvasTexture;
  private readonly tunnelTex: THREE.CanvasTexture;

  constructor(seed = 2026) {
    this.group.visible = false;
    this.roadTex = this.createMountainRoadTexture();
    this.gravelTex = this.createShoulderTexture();
    this.tunnelTex = this.createTunnelWallTexture();

    this.data = generateMountainTrack(seed);
    this.getSurface = this.data.sampleSurface;
    this.wallConstraint = this.data.wallConstraint;
    this.spawnPose = this.data.spawnPose;

    this.buildAll();
  }

  public regenerate(seed: number): void {
    // Clear previous meshes cleanly
    while (this.group.children.length > 0) {
      const child = this.group.children[0];
      this.group.remove(child);
      child.traverse((obj) => {
        if ((obj as THREE.Mesh).geometry) {
          (obj as THREE.Mesh).geometry.dispose();
        }
      });
    }
    this.data = generateMountainTrack(seed);
    this.getSurface = this.data.sampleSurface;
    this.wallConstraint = this.data.wallConstraint;
    this.spawnPose = this.data.spawnPose;
    this.buildAll();
  }

  public getLiveInfo(x: number, y: number, z: number): MountainLiveInfo {
    const near = this.data.findNearest(x, z);
    const pt = this.data.points[near.idx];
    const tName = pt.tunnelId >= 0 ? this.data.tunnels[pt.tunnelId]?.name ?? null : null;

    // Warn when within 28 m of a missing guardrail gap on the cliff side
    let nearGapWarning = false;
    if (!pt.inTunnel && Math.abs(near.lateral) < MOUNTAIN_ROAD.halfWidth + 4) {
      const sNow = pt.s;
      for (const gap of this.data.missingGuardrails) {
        if (sNow >= gap.startS - 28 && sNow <= gap.endS + 6) {
          nearGapWarning = true;
          break;
        }
      }
    }

    const fellOffCliff = !near.inTunnel && Math.abs(near.lateral) > 14 && near.roadY - y > 22;

    return {
      altitudeM: Math.max(0, y),
      gradePct: near.grade * 100,
      inTunnel: near.inTunnel,
      tunnelName: tName,
      progressPct: (pt.s / Math.max(1, this.data.totalLengthM)) * 100,
      nearGapWarning,
      fellOffCliff,
    };
  }

  /** Nearest safe road pose for automatic cliff-recovery respawn. */
  public getNearestRecoveryPose(x: number, z: number): { x: number; y: number; z: number; yaw: number } {
    const near = this.data.findNearest(x, z);
    return {
      x: near.roadX,
      y: near.roadY,
      z: near.roadZ,
      yaw: Math.atan2(near.tx, near.tz),
    };
  }

  private buildAll(): void {
    this.buildTerrain();
    this.buildRoadMesh();
    this.buildTunnels();
    this.buildGuardrailsAndGaps();
    this.buildHairpinChevrons();
    this.buildTrailheadSign();
    this.buildAlpinePines();
    this.buildBoulders();
  }

  private isInsidePortalCutout(x: number, z: number): boolean {
    const near = this.data.findNearest(x, z);
    if (Math.abs(near.lateral) > MOUNTAIN_ROAD.tunnelHalfWidth + 1.2) return false;
    const pt = this.data.points[near.idx];
    for (const t of this.data.tunnels) {
      const dsStart = Math.abs(pt.s - t.startS);
      const dsEnd = Math.abs(t.endS - pt.s);
      if (dsStart < 10.5 || dsEnd < 10.5) {
        return true;
      }
    }
    return false;
  }

  private buildTerrain(): void {
    const half = MOUNTAIN_ROAD.worldHalfExtent;
    const segs = 196;
    const geo = new THREE.PlaneGeometry(half * 2, half * 2, segs, segs);
    geo.rotateX(-Math.PI / 2);

    const pos = geo.attributes.position as THREE.BufferAttribute;
    const heights = new Float32Array(pos.count);
    for (let i = 0; i < pos.count; i++) {
      const x = pos.getX(i);
      const z = pos.getZ(i);
      const h = this.data.sampleTerrainHeight(x, z);
      heights[i] = h;
      pos.setY(i, h);
    }

    // Filter out triangles covering tunnel doorway mouths so players see right into tunnels
    const rawIdx = geo.index!.array;
    const keepIdx: number[] = [];
    for (let i = 0; i < rawIdx.length; i += 3) {
      const a = rawIdx[i];
      const b = rawIdx[i + 1];
      const c = rawIdx[i + 2];
      const cx = (pos.getX(a) + pos.getX(b) + pos.getX(c)) / 3;
      const cz = (pos.getZ(a) + pos.getZ(b) + pos.getZ(c)) / 3;
      if (!this.isInsidePortalCutout(cx, cz)) {
        keepIdx.push(a, b, c);
      }
    }
    geo.setIndex(keepIdx);
    geo.computeVertexNormals();

    // Realistic alpine geology vertex colors (valley meadow, pine floor, rock strata, scree, snow)
    const norm = geo.attributes.normal as THREE.BufferAttribute;
    const colors = new Float32Array(pos.count * 3);
    const col = new THREE.Color();

    const cMeadow = new THREE.Color(0x3f5830);
    const cForest = new THREE.Color(0x2d4329);
    const cScrub = new THREE.Color(0x5d6243);
    const cGranite = new THREE.Color(0x6d6962);
    const cShale = new THREE.Color(0x4b4743);
    const cSnow = new THREE.Color(0xeef3f8);
    const cRoadDirt = new THREE.Color(0x6f6556);

    for (let i = 0; i < pos.count; i++) {
      const x = pos.getX(i);
      const y = pos.getY(i);
      const z = pos.getZ(i);
      const ny = norm.getY(i);
      const strata = 0.5 + 0.5 * Math.sin(y * 0.36 + Math.sin(x * 0.02 + z * 0.02) * 2.5);

      if (ny < 0.78) {
        // Steep cliff face -> layered granite & dark shale strata
        col.copy(cShale).lerp(cGranite, strata * 0.85);
      } else {
        // Elevation bands
        if (y < 24) {
          col.copy(cMeadow).lerp(cForest, Math.min(1, y / 24));
        } else if (y < 115) {
          const u = (y - 24) / 91;
          col.copy(cForest).lerp(cScrub, u * 0.85);
        } else if (y < 195) {
          const u = (y - 115) / 80;
          col.copy(cScrub).lerp(cGranite, u);
        } else {
          const snowBlend = Math.min(1, (y - 195) / 38) * Math.max(0, (ny - 0.72) / 0.25);
          col.copy(cGranite).lerp(cSnow, snowBlend);
        }

        // Subtle slope grit
        if (ny < 0.9) {
          col.lerp(cGranite, ((0.9 - ny) / 0.12) * 0.55);
        }
      }

      // Slight dusty gravel tint hugging the road corridor bench
      const near = this.data.findNearest(x, z);
      const dLat = Math.abs(near.lateral);
      if (!near.inTunnel && dLat < MOUNTAIN_ROAD.halfWidth + 4.5 && y < near.roadY + 2.5) {
        const w = Math.max(0, 1 - Math.max(0, dLat - MOUNTAIN_ROAD.halfWidth) / 4.5);
        col.lerp(cRoadDirt, w * 0.7);
      }

      // Subtle ambient variation
      const shade = 0.92 + 0.16 * strata;
      colors[i * 3] = Math.min(1, col.r * shade);
      colors[i * 3 + 1] = Math.min(1, col.g * shade);
      colors[i * 3 + 2] = Math.min(1, col.b * shade);
    }

    geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));

    const mat = new THREE.MeshStandardMaterial({
      vertexColors: true,
      roughness: 0.95,
      metalness: 0.0,
      side: THREE.FrontSide,
    });
    const terrain = new THREE.Mesh(geo, mat);
    terrain.receiveShadow = true;
    terrain.castShadow = false;
    this.group.add(terrain);
  }

  private buildRoadMesh(): void {
    const pts = this.data.points;
    const n = pts.length;
    const hw = MOUNTAIN_ROAD.halfWidth;
    const sh = MOUNTAIN_ROAD.shoulderWidth;

    const rPos: number[] = [];
    const rUv: number[] = [];
    const rIdx: number[] = [];

    const sPos: number[] = [];
    const sUv: number[] = [];
    const sIdx: number[] = [];

    for (let i = 0; i <= n; i++) {
      const p = pts[i % n];
      const sVal = i === n ? this.data.totalLengthM : p.s;
      const bankTan = Math.tan(p.bankRad);

      // Paved asphalt deck (left edge -> right edge)
      for (const lat of [hw, -hw]) {
        rPos.push(p.x + p.nx * lat, p.y + lat * bankTan + 0.04, p.z + p.nz * lat);
      }
      rUv.push(0, sVal / 14, 1, sVal / 14);

      // Gravel shoulders + downward skirt so cliffs look solidly engineered from below
      const leftDrop = -(hw + sh) * bankTan;
      const rightDrop = (hw + sh) * bankTan;
      const skirtL = p.inTunnel ? 0.4 : 4.2;
      const skirtR = p.inTunnel ? 0.4 : 4.2;

      // Left shoulder + skirt (3 verts), Right shoulder + skirt (3 verts)
      sPos.push(
        p.x + p.nx * (hw + sh + 0.3), p.y - leftDrop - skirtL, p.z + p.nz * (hw + sh + 0.3),
        p.x + p.nx * (hw + sh), p.y + (hw + sh) * bankTan - 0.01, p.z + p.nz * (hw + sh),
        p.x + p.nx * (hw - 0.1), p.y + (hw - 0.1) * bankTan + 0.02, p.z + p.nz * (hw - 0.1),
        p.x - p.nx * (hw - 0.1), p.y - (hw - 0.1) * bankTan + 0.02, p.z - p.nz * (hw - 0.1),
        p.x - p.nx * (hw + sh), p.y - (hw + sh) * bankTan - 0.01, p.z - p.nz * (hw + sh),
        p.x - p.nx * (hw + sh + 0.3), p.y - rightDrop - skirtR, p.z - p.nz * (hw + sh + 0.3),
      );
      sUv.push(
        0, sVal / 10, 0.4, sVal / 10, 1, sVal / 10,
        0, sVal / 10, 0.6, sVal / 10, 1, sVal / 10,
      );
    }

    for (let i = 0; i < n; i++) {
      const a = i * 2;
      rIdx.push(a, a + 2, a + 1, a + 1, a + 2, a + 3);

      const b = i * 6;
      // Left skirt & shoulder
      sIdx.push(b, b + 6, b + 1, b + 1, b + 6, b + 7);
      sIdx.push(b + 1, b + 7, b + 2, b + 2, b + 7, b + 8);
      // Right shoulder & skirt
      sIdx.push(b + 3, b + 9, b + 4, b + 4, b + 9, b + 10);
      sIdx.push(b + 4, b + 10, b + 5, b + 5, b + 10, b + 11);
    }

    const rGeo = new THREE.BufferGeometry();
    rGeo.setAttribute('position', new THREE.Float32BufferAttribute(rPos, 3));
    rGeo.setAttribute('uv', new THREE.Float32BufferAttribute(rUv, 2));
    rGeo.setIndex(rIdx);
    rGeo.computeVertexNormals();
    const rMat = new THREE.MeshStandardMaterial({
      map: this.roadTex,
      roughness: 0.88,
      metalness: 0.04,
      side: THREE.DoubleSide,
    });
    const roadMesh = new THREE.Mesh(rGeo, rMat);
    roadMesh.receiveShadow = true;
    this.group.add(roadMesh);

    const sGeo = new THREE.BufferGeometry();
    sGeo.setAttribute('position', new THREE.Float32BufferAttribute(sPos, 3));
    sGeo.setAttribute('uv', new THREE.Float32BufferAttribute(sUv, 2));
    sGeo.setIndex(sIdx);
    sGeo.computeVertexNormals();
    const sMat = new THREE.MeshStandardMaterial({
      map: this.gravelTex,
      roughness: 0.96,
      metalness: 0.0,
      side: THREE.DoubleSide,
    });
    const shMesh = new THREE.Mesh(sGeo, sMat);
    shMesh.receiveShadow = true;
    this.group.add(shMesh);
  }

  private buildTunnels(): void {
    const pts = this.data.points;
    const nPts = pts.length;
    const vaultMat = new THREE.MeshStandardMaterial({
      map: this.tunnelTex,
      roughness: 0.92,
      metalness: 0.05,
      side: THREE.DoubleSide,
    });
    const portalMat = new THREE.MeshStandardMaterial({
      color: 0x88847c,
      roughness: 0.9,
      metalness: 0.04,
    });
    const lampMat = new THREE.MeshBasicMaterial({ color: 0xffc873 });
    const eyeMat = new THREE.MeshBasicMaterial({ color: 0xfacc15 });

    for (const tunnel of this.data.tunnels) {
      this.buildSingleTunnel(tunnel, pts, nPts, vaultMat, portalMat, lampMat, eyeMat);
    }
  }

  private buildSingleTunnel(
    tunnel: TunnelSpan,
    pts: MountainPoint[],
    nPts: number,
    vaultMat: THREE.Material,
    portalMat: THREE.Material,
    lampMat: THREE.Material,
    eyeMat: THREE.Material,
  ): void {
    const archSegs = 12;
    const hw = tunnel.halfWidthM;
    const hh = tunnel.heightM;
    const springH = 2.4;

    // Collect indices inclusive from startIdx to endIdx
    const idxs: number[] = [];
    let cur = tunnel.startIdx;
    for (let guard = 0; guard < nPts; guard++) {
      idxs.push(cur);
      if (cur === tunnel.endIdx) break;
      cur = (cur + 1) % nPts;
    }

    const pos: number[] = [];
    const uvs: number[] = [];
    const indices: number[] = [];
    const stride = archSegs + 1;

    for (let r = 0; r < idxs.length; r++) {
      const p = pts[idxs[r]];
      const sVal = p.s;
      for (let a = 0; a <= archSegs; a++) {
        const ang = (a / archSegs) * Math.PI; // 0 = right, PI = left
        const lat = -Math.cos(ang) * hw;
        const hArch = Math.sin(ang) > 0.001 ? springH + Math.sin(ang) * (hh - springH) : -0.35;
        pos.push(p.x + p.nx * lat, p.y + hArch, p.z + p.nz * lat);
        uvs.push(a / archSegs, sVal / 12);
      }
    }

    for (let r = 0; r < idxs.length - 1; r++) {
      for (let a = 0; a < archSegs; a++) {
        const i0 = r * stride + a;
        const i1 = i0 + 1;
        const i2 = (r + 1) * stride + a;
        const i3 = i2 + 1;
        indices.push(i0, i1, i2, i1, i3, i2);
      }
    }

    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(pos, 3));
    geo.setAttribute('uv', new THREE.Float32BufferAttribute(uvs, 2));
    geo.setIndex(indices);
    geo.computeVertexNormals();
    const vault = new THREE.Mesh(geo, vaultMat);
    vault.receiveShadow = true;
    this.group.add(vault);

    // Recessed overhead amber lamps + warm interior lights + centerline cat's eyes
    const lampGeo = new THREE.BoxGeometry(0.42, 0.14, 1.5);
    const eyeGeo = new THREE.BoxGeometry(0.14, 0.06, 0.24);
    let lampCount = 0;
    for (let r = 1; r < idxs.length - 1; r += 2) {
      const p = pts[idxs[r]];
      const yaw = Math.atan2(p.tx, p.tz);
      const lamp = new THREE.Mesh(lampGeo, lampMat);
      lamp.position.set(p.x, p.y + hh - 0.18, p.z);
      lamp.rotation.y = yaw;
      this.group.add(lamp);

      const eye = new THREE.Mesh(eyeGeo, eyeMat);
      eye.position.set(p.x, p.y + 0.06, p.z);
      eye.rotation.y = yaw;
      this.group.add(eye);

      // Subtle amber PointLight every ~4 lamps for atmospheric reflections on paint inside tunnel
      if (lampCount % 3 === 0) {
        const pl = new THREE.PointLight(0xffb55a, 38, 42, 1.4);
        pl.position.set(p.x, p.y + hh - 1.1, p.z);
        this.group.add(pl);
      }
      lampCount++;
    }

    // Concrete portal headwalls & overhead name signs at both ends
    this.buildTunnelPortal(pts[idxs[0]], tunnel.name, hw, hh, portalMat, false);
    this.buildTunnelPortal(pts[idxs[idxs.length - 1]], tunnel.name, hw, hh, portalMat, true);
  }

  private buildTunnelPortal(
    p: MountainPoint,
    name: string,
    hw: number,
    hh: number,
    mat: THREE.Material,
    isExit: boolean,
  ): void {
    const portalGroup = new THREE.Group();
    portalGroup.position.set(p.x, p.y, p.z);
    // Align local +Z along road forward; flip sign face so arriving traffic reads it
    const yaw = Math.atan2(p.tx, p.tz);
    portalGroup.rotation.y = yaw + (isExit ? 0 : Math.PI);

    // Massive concrete cheek pillars & top lintel sealing mountain terrain cleanly around arch
    const leftPillar = new THREE.Mesh(new THREE.BoxGeometry(5.5, hh + 8, 4.2), mat);
    leftPillar.position.set(hw + 2.6, (hh + 8) * 0.5 - 1.2, 0);
    leftPillar.castShadow = true;
    leftPillar.receiveShadow = true;
    portalGroup.add(leftPillar);

    const rightPillar = new THREE.Mesh(new THREE.BoxGeometry(5.5, hh + 8, 4.2), mat);
    rightPillar.position.set(-(hw + 2.6), (hh + 8) * 0.5 - 1.2, 0);
    rightPillar.castShadow = true;
    rightPillar.receiveShadow = true;
    portalGroup.add(rightPillar);

    const header = new THREE.Mesh(new THREE.BoxGeometry((hw + 5.3) * 2, 7.6, 4.2), mat);
    header.position.set(0, hh + 3.0, 0);
    header.castShadow = true;
    header.receiveShadow = true;
    portalGroup.add(header);

    // Tunnel name sign plaque facing approaching traffic
    const signTex = this.createSignTexture(name, `ELEV ${Math.round(p.y)} m · CLEAR 5.6 m`, '#1e3a2f', '#f8fafc');
    const sign = new THREE.Mesh(
      new THREE.PlaneGeometry(7.2, 1.5),
      new THREE.MeshBasicMaterial({ map: signTex }),
    );
    sign.position.set(0, hh + 1.0, 2.18);
    portalGroup.add(sign);

    // Reflective amber/black clearance warning bar
    const barTex = this.createChevronTexture(false);
    const bar = new THREE.Mesh(
      new THREE.PlaneGeometry(hw * 2 - 0.6, 0.55),
      new THREE.MeshBasicMaterial({ map: barTex }),
    );
    bar.position.set(0, hh - 0.45, 2.18);
    portalGroup.add(bar);

    this.group.add(portalGroup);
  }

  private buildGuardrailsAndGaps(): void {
    const pts = this.data.points;
    const n = pts.length;
    const railOffset = MOUNTAIN_ROAD.wallHalfWidth - 0.15;

    const railMat = new THREE.MeshStandardMaterial({
      color: 0xb6bec8,
      metalness: 0.72,
      roughness: 0.38,
      side: THREE.DoubleSide,
    });
    const postMat = new THREE.MeshStandardMaterial({
      color: 0x4b5563,
      metalness: 0.6,
      roughness: 0.55,
    });
    const warnMat = new THREE.MeshBasicMaterial({ color: 0xef4444 });
    const postGeo = new THREE.BoxGeometry(0.14, 1.05, 0.14);
    const endCapGeo = new THREE.BoxGeometry(0.28, 0.34, 0.28);

    const railPos: number[] = [];
    const railIdx: number[] = [];
    const postMatrices: THREE.Matrix4[] = [];
    const dummy = new THREE.Object3D();

    const sides: Array<'left' | 'right'> = ['left', 'right'];
    for (const side of sides) {
      const sign = side === 'left' ? 1 : -1;
      for (let i = 0; i < n; i++) {
        const a = pts[i];
        const b = pts[(i + 1) % n];
        const ha = side === 'left' ? a.hasGuardrailLeft : a.hasGuardrailRight;
        const hb = side === 'left' ? b.hasGuardrailLeft : b.hasGuardrailRight;
        if (!ha) continue;

        const ax = a.x + a.nx * sign * railOffset;
        const az = a.z + a.nz * sign * railOffset;
        const ay = a.y + sign * railOffset * Math.tan(a.bankRad);

        // Steel I-beam post
        dummy.position.set(ax, ay + 0.42, az);
        dummy.rotation.set(0, Math.atan2(a.tx, a.tz), 0);
        dummy.updateMatrix();
        postMatrices.push(dummy.matrix.clone());

        if (hb) {
          const bx = b.x + b.nx * sign * railOffset;
          const bz = b.z + b.nz * sign * railOffset;
          const by = b.y + sign * railOffset * Math.tan(b.bankRad);
          const base = railPos.length / 3;
          // W-beam height band (0.42 m .. 0.84 m)
          railPos.push(
            ax, ay + 0.42, az,
            ax, ay + 0.84, az,
            bx, by + 0.42, bz,
            bx, by + 0.84, bz,
          );
          railIdx.push(base, base + 1, base + 2, base + 1, base + 3, base + 2);
        } else {
          // End terminal marker right before a MISSING guardrail gap!
          const cap = new THREE.Mesh(endCapGeo, warnMat);
          cap.position.set(ax, ay + 0.72, az);
          this.group.add(cap);
        }

        // Start marker exiting a gap
        const prev = pts[(i - 1 + n) % n];
        const hPrev = side === 'left' ? prev.hasGuardrailLeft : prev.hasGuardrailRight;
        if (!hPrev) {
          const cap = new THREE.Mesh(endCapGeo, warnMat);
          cap.position.set(ax, ay + 0.72, az);
          this.group.add(cap);
        }
      }
    }

    if (railIdx.length > 0) {
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.Float32BufferAttribute(railPos, 3));
      geo.setIndex(railIdx);
      geo.computeVertexNormals();
      const mesh = new THREE.Mesh(geo, railMat);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      this.group.add(mesh);
    }

    if (postMatrices.length > 0) {
      const posts = new THREE.InstancedMesh(postGeo, postMat, postMatrices.length);
      for (let i = 0; i < postMatrices.length; i++) posts.setMatrixAt(i, postMatrices[i]);
      posts.instanceMatrix.needsUpdate = true;
      this.group.add(posts);
    }
  }

  private buildHairpinChevrons(): void {
    const pts = this.data.points;
    const chevMat = new THREE.MeshBasicMaterial({ map: this.createChevronTexture(true), side: THREE.DoubleSide });
    const postMat = new THREE.MeshStandardMaterial({ color: 0x334155, metalness: 0.5, roughness: 0.5 });
    const signGeo = new THREE.PlaneGeometry(1.15, 0.95);
    const poleGeo = new THREE.BoxGeometry(0.1, 1.85, 0.1);

    for (let i = 0; i < pts.length; i += 3) {
      const p = pts[i];
      if (p.inTunnel || Math.abs(p.curvature) < 0.017) continue;
      // Place chevron on the OUTER side of sharp switchbacks/hairpins
      const outerSign = p.curvature > 0 ? -1 : 1;
      const dist = MOUNTAIN_ROAD.halfWidth + 1.1;
      const wx = p.x + p.nx * outerSign * dist;
      const wz = p.z + p.nz * outerSign * dist;
      const wy = p.y + outerSign * dist * Math.tan(p.bankRad);

      const g = new THREE.Group();
      g.position.set(wx, wy, wz);
      g.rotation.y = Math.atan2(-p.tx, -p.tz);
      const pole = new THREE.Mesh(poleGeo, postMat);
      pole.position.y = 0.9;
      g.add(pole);
      const sign = new THREE.Mesh(signGeo, chevMat);
      sign.position.set(0, 1.65, 0.06);
      if (p.curvature < 0) sign.rotation.z = Math.PI;
      g.add(sign);
      this.group.add(g);
    }
  }

  private buildTrailheadSign(): void {
    const sp = this.spawnPose;
    const p = this.data.points[8];
    const poleMat = new THREE.MeshStandardMaterial({ color: 0x475569, metalness: 0.6, roughness: 0.4 });
    const signGroup = new THREE.Group();
    signGroup.position.set(p.x, p.y, p.z + 18);
    signGroup.rotation.y = sp.yaw;

    const lp = new THREE.Mesh(new THREE.BoxGeometry(0.32, 6.2, 0.32), poleMat);
    lp.position.set(6.4, 3.1, 0);
    lp.castShadow = true;
    signGroup.add(lp);
    const rp = new THREE.Mesh(new THREE.BoxGeometry(0.32, 6.2, 0.32), poleMat);
    rp.position.set(-6.4, 3.1, 0);
    rp.castShadow = true;
    signGroup.add(rp);

    const beam = new THREE.Mesh(new THREE.BoxGeometry(13.2, 0.32, 0.32), poleMat);
    beam.position.set(0, 5.9, 0);
    signGroup.add(beam);

    const tex = this.createSignTexture(
      `ALPINE PASS LOOP · SEED ${this.data.seed}`,
      `${(this.data.totalLengthM / 1000).toFixed(2)} km · +${Math.round(this.data.maxElevationM)} m · ${this.data.missingGuardrails.length} NO-RAIL GAPS`,
      '#1d4431',
      '#f8fafc',
    );
    const plaque = new THREE.Mesh(
      new THREE.PlaneGeometry(8.8, 1.8),
      new THREE.MeshBasicMaterial({ map: tex, side: THREE.DoubleSide }),
    );
    plaque.position.set(0, 5.1, 0.18);
    signGroup.add(plaque);
    this.group.add(signGroup);
  }

  private buildAlpinePines(): void {
    const rng = seededRand(this.data.seed + 909);
    const half = MOUNTAIN_ROAD.worldHalfExtent - 35;
    const placements: Array<{ x: number; y: number; z: number; s: number; rot: number }> = [];

    for (let attempt = 0; attempt < 2600 && placements.length < 680; attempt++) {
      const x = (rng() * 2 - 1) * half;
      const z = (rng() * 2 - 1) * half;
      const y = this.data.sampleTerrainHeight(x, z);
      // Treeline cutoff & keep off steep vertical granite cliffs
      if (y < -4 || y > 168) continue;
      const near = this.data.findNearest(x, z);
      if (Math.abs(near.lateral) < MOUNTAIN_ROAD.halfWidth + 8.5) continue;
      // Local slope check
      const hx = this.data.sampleTerrainHeight(x + 2.5, z) - y;
      const hz = this.data.sampleTerrainHeight(x, z + 2.5) - y;
      if (Math.hypot(hx, hz) / 2.5 > 0.72) continue;

      placements.push({ x, y, z, s: 0.78 + rng() * 0.95, rot: rng() * Math.PI * 2 });
    }

    if (placements.length === 0) return;

    const trunkGeo = new THREE.CylinderGeometry(0.22, 0.36, 3.2, 6);
    trunkGeo.translate(0, 1.6, 0);
    const trunkMat = new THREE.MeshStandardMaterial({ color: 0x4b3621, roughness: 0.95 });

    const tier1Geo = new THREE.ConeGeometry(2.6, 5.8, 7);
    tier1Geo.translate(0, 4.4, 0);
    const tier2Geo = new THREE.ConeGeometry(1.9, 5.0, 7);
    tier2Geo.translate(0, 7.2, 0);
    const foliageMat = new THREE.MeshStandardMaterial({ color: 0x224026, roughness: 0.9 });

    const trunks = new THREE.InstancedMesh(trunkGeo, trunkMat, placements.length);
    const cones1 = new THREE.InstancedMesh(tier1Geo, foliageMat, placements.length);
    const cones2 = new THREE.InstancedMesh(tier2Geo, foliageMat, placements.length);

    const dummy = new THREE.Object3D();
    for (let i = 0; i < placements.length; i++) {
      const t = placements[i];
      dummy.position.set(t.x, t.y - 0.3, t.z);
      dummy.rotation.set(0, t.rot, 0);
      dummy.scale.set(t.s, t.s * (0.9 + (i % 5) * 0.06), t.s);
      dummy.updateMatrix();
      trunks.setMatrixAt(i, dummy.matrix);
      cones1.setMatrixAt(i, dummy.matrix);
      cones2.setMatrixAt(i, dummy.matrix);
    }
    trunks.instanceMatrix.needsUpdate = true;
    cones1.instanceMatrix.needsUpdate = true;
    cones2.instanceMatrix.needsUpdate = true;

    this.group.add(trunks, cones1, cones2);
  }

  private buildBoulders(): void {
    const rng = seededRand(this.data.seed + 313);
    const rockGeo = new THREE.DodecahedronGeometry(1.25, 0);
    const rockMat = new THREE.MeshStandardMaterial({ color: 0x67635c, roughness: 0.96, metalness: 0.02 });
    const count = 210;
    const rocks = new THREE.InstancedMesh(rockGeo, rockMat, count);
    const dummy = new THREE.Object3D();

    let placed = 0;
    for (let tries = 0; tries < 900 && placed < count; tries++) {
      const p = this.data.points[Math.floor(rng() * this.data.points.length)];
      if (p.inTunnel) continue;
      const side = rng() < 0.5 ? 1 : -1;
      const dist = MOUNTAIN_ROAD.halfWidth + 2.8 + rng() * 14;
      const x = p.x + p.nx * side * dist;
      const z = p.z + p.nz * side * dist;
      const y = this.data.sampleTerrainHeight(x, z);
      const s = 0.55 + rng() * 1.45;
      dummy.position.set(x, y + s * 0.35, z);
      dummy.rotation.set(rng() * Math.PI, rng() * Math.PI, rng() * Math.PI);
      dummy.scale.set(s * (0.9 + rng() * 0.5), s * (0.65 + rng() * 0.45), s * (0.9 + rng() * 0.5));
      dummy.updateMatrix();
      rocks.setMatrixAt(placed, dummy.matrix);
      placed++;
    }
    rocks.count = placed;
    rocks.instanceMatrix.needsUpdate = true;
    this.group.add(rocks);
  }

  private createMountainRoadTexture(): THREE.CanvasTexture {
    const canvas = document.createElement('canvas');
    canvas.width = 512;
    canvas.height = 512;
    const ctx = canvas.getContext('2d')!;
    ctx.fillStyle = '#33363c';
    ctx.fillRect(0, 0, 512, 512);

    // Aggregate asphalt grain
    const rng = seededRand(42);
    for (let i = 0; i < 6500; i++) {
      const x = rng() * 512;
      const y = rng() * 512;
      const v = 38 + Math.floor(rng() * 34);
      ctx.fillStyle = `rgb(${v},${v + 1},${v + 3})`;
      ctx.fillRect(x, y, 2, 2);
    }

    // Subtle darkened tire wear lanes
    ctx.fillStyle = 'rgba(18, 20, 24, 0.28)';
    ctx.fillRect(92, 0, 62, 512);
    ctx.fillRect(358, 0, 62, 512);

    // White edge lines
    ctx.fillStyle = 'rgba(241, 245, 249, 0.88)';
    ctx.fillRect(20, 0, 12, 512);
    ctx.fillRect(480, 0, 12, 512);

    // Double yellow mountain centerline
    ctx.fillStyle = 'rgba(245, 190, 28, 0.92)';
    ctx.fillRect(241, 0, 11, 512);
    ctx.fillRect(260, 0, 11, 512);

    const tex = new THREE.CanvasTexture(canvas);
    tex.wrapS = THREE.RepeatWrapping;
    tex.wrapT = THREE.RepeatWrapping;
    tex.anisotropy = 8;
    tex.colorSpace = THREE.SRGBColorSpace;
    return tex;
  }

  private createShoulderTexture(): THREE.CanvasTexture {
    const canvas = document.createElement('canvas');
    canvas.width = 256;
    canvas.height = 256;
    const ctx = canvas.getContext('2d')!;
    ctx.fillStyle = '#6d6658';
    ctx.fillRect(0, 0, 256, 256);
    const rng = seededRand(99);
    for (let i = 0; i < 4200; i++) {
      const v = 78 + Math.floor(rng() * 58);
      ctx.fillStyle = `rgb(${v},${v - 7},${v - 16})`;
      ctx.fillRect(rng() * 256, rng() * 256, 2, 2);
    }
    const tex = new THREE.CanvasTexture(canvas);
    tex.wrapS = THREE.RepeatWrapping;
    tex.wrapT = THREE.RepeatWrapping;
    tex.colorSpace = THREE.SRGBColorSpace;
    return tex;
  }

  private createTunnelWallTexture(): THREE.CanvasTexture {
    const canvas = document.createElement('canvas');
    canvas.width = 256;
    canvas.height = 256;
    const ctx = canvas.getContext('2d')!;
    ctx.fillStyle = '#2d3035';
    ctx.fillRect(0, 0, 256, 256);
    // Ribbed concrete arch bands
    ctx.fillStyle = '#1f2226';
    ctx.fillRect(0, 0, 256, 18);
    ctx.fillRect(0, 128, 256, 18);
    const rng = seededRand(71);
    for (let i = 0; i < 2400; i++) {
      const v = 32 + Math.floor(rng() * 34);
      ctx.fillStyle = `rgb(${v},${v},${v + 2})`;
      ctx.fillRect(rng() * 256, rng() * 256, 2, 3);
    }
    const tex = new THREE.CanvasTexture(canvas);
    tex.wrapS = THREE.RepeatWrapping;
    tex.wrapT = THREE.RepeatWrapping;
    tex.colorSpace = THREE.SRGBColorSpace;
    return tex;
  }

  private createChevronTexture(arrowOnly: boolean): THREE.CanvasTexture {
    const canvas = document.createElement('canvas');
    canvas.width = 256;
    canvas.height = arrowOnly ? 256 : 64;
    const ctx = canvas.getContext('2d')!;
    ctx.fillStyle = '#facc15';
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    ctx.fillStyle = '#111827';
    if (arrowOnly) {
      ctx.beginPath();
      ctx.moveTo(40, 24);
      ctx.lineTo(130, 24);
      ctx.lineTo(220, 128);
      ctx.lineTo(130, 232);
      ctx.lineTo(40, 232);
      ctx.lineTo(130, 128);
      ctx.closePath();
      ctx.fill();
    } else {
      for (let x = -64; x < 320; x += 48) {
        ctx.beginPath();
        ctx.moveTo(x, 64);
        ctx.lineTo(x + 24, 64);
        ctx.lineTo(x + 56, 0);
        ctx.lineTo(x + 32, 0);
        ctx.closePath();
        ctx.fill();
      }
    }
    const tex = new THREE.CanvasTexture(canvas);
    tex.colorSpace = THREE.SRGBColorSpace;
    return tex;
  }

  private createSignTexture(title: string, subtitle: string, bg: string, fg: string): THREE.CanvasTexture {
    const canvas = document.createElement('canvas');
    canvas.width = 1024;
    canvas.height = 224;
    const ctx = canvas.getContext('2d')!;
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    ctx.strokeStyle = fg;
    ctx.lineWidth = 10;
    ctx.strokeRect(14, 14, canvas.width - 28, canvas.height - 28);
    ctx.fillStyle = fg;
    ctx.font = 'bold 58px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(title, 512, 102);
    ctx.font = 'bold 34px monospace';
    ctx.fillStyle = '#d1fae5';
    ctx.fillText(subtitle, 512, 168);
    const tex = new THREE.CanvasTexture(canvas);
    tex.colorSpace = THREE.SRGBColorSpace;
    return tex;
  }
}
