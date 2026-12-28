import * as THREE from 'three';
import type { SurfaceSample } from '../vehicle/VehicleDynamics.ts';
import {
  INF_CHUNK_SIZE,
  INF_CROSS_HALF_WIDTH,
  INF_CROSS_LENGTH,
  INF_CROSS_SHOULDER_WIDTH,
  INF_ROAD_HALF_WIDTH,
  INF_SHOULDER_HALF_WIDTH,
  INF_WATER_LEVEL_Y,
  InfiniteWorldMath,
  hash2,
  type InfiniteLiveInfo,
  type RoadIntersection,
} from './InfiniteWorldMath.ts';

const CHUNK_SEGMENTS = 32; // 4 m terrain vertex grid per 128 m chunk
const DEFAULT_VIEW_RADIUS_CHUNKS = 3; // 7 x 7 active chunks on desktop (2 = 5 x 5 on mobile)
const MAX_BUILDS_PER_FRAME = 2; // smooth streaming even at 140+ mph
const ROAD_RIBBON_STEP_M = 2.0;

interface LoadedChunk {
  key: string;
  cx: number;
  cz: number;
  group: THREE.Group;
  disposables: THREE.BufferGeometry[];
}

function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * t;
}

function srgbToLinear(c: number): number {
  const v = clamp(c, 0, 1);
  return v <= 0.04045 ? v / 12.92 : Math.pow((v + 0.055) / 1.055, 2.4);
}

function chunkKey(cx: number, cz: number): string {
  return `${cx},${cz}`;
}

export class InfiniteWorld {
  public readonly group = new THREE.Group();
  public math: InfiniteWorldMath;
  public readonly getSurface: (wx: number, wz: number) => SurfaceSample;

  private readonly chunksGroup = new THREE.Group();
  private readonly chunks = new Map<string, LoadedChunk>();
  private viewRadiusChunks = DEFAULT_VIEW_RADIUS_CHUNKS;
  private shadowsEnabled = true;
  private lastCenterCx = Number.NaN;
  private lastCenterCz = Number.NaN;
  private odometerMeters = 0;
  private lastOdoX = 0;
  private lastOdoZ = 0;
  private hasOdoInit = false;

  // Shared materials & reusable geometries (constant GPU footprint regardless of distance driven!)
  private readonly terrainMat: THREE.MeshStandardMaterial;
  private readonly roadSolidMat: THREE.MeshStandardMaterial;
  private readonly roadDashedMat: THREE.MeshStandardMaterial;
  private readonly guardRailMat: THREE.MeshStandardMaterial;
  private readonly guardPostMat: THREE.MeshStandardMaterial;
  private readonly trunkMat: THREE.MeshStandardMaterial;
  private readonly foliageMat: THREE.MeshStandardMaterial;
  private readonly rockMat: THREE.MeshStandardMaterial;
  private readonly postWhiteMat: THREE.MeshStandardMaterial;
  private readonly reflWhiteMat: THREE.MeshStandardMaterial;
  private readonly reflAmberMat: THREE.MeshStandardMaterial;
  private readonly chevronMat: THREE.MeshStandardMaterial;
  private readonly chevronPostMat: THREE.MeshStandardMaterial;
  private readonly poleWoodMat: THREE.MeshStandardMaterial;
  private readonly stopSignMat: THREE.MeshStandardMaterial;
  private readonly apronMat: THREE.MeshStandardMaterial;
  private readonly stopBarMat: THREE.MeshStandardMaterial;
  private readonly waterMat: THREE.MeshPhysicalMaterial;
  private readonly streetSignTexCache = new Map<string, THREE.CanvasTexture>();

  private readonly trunkGeo: THREE.CylinderGeometry;
  private readonly canopyLowGeo: THREE.ConeGeometry;
  private readonly canopyMidGeo: THREE.ConeGeometry;
  private readonly canopyTopGeo: THREE.ConeGeometry;
  private readonly rockGeo: THREE.DodecahedronGeometry;
  private readonly postGeo: THREE.BoxGeometry;
  private readonly reflGeo: THREE.BoxGeometry;
  private readonly chevronBoardGeo: THREE.BoxGeometry;
  private readonly chevronPoleGeo: THREE.CylinderGeometry;
  private readonly poleGeo: THREE.CylinderGeometry;
  private readonly crossArmGeo: THREE.BoxGeometry;
  private readonly guardPostGeo: THREE.BoxGeometry;

  private readonly skyMesh: THREE.Mesh;
  private readonly waterMesh: THREE.Mesh;

  private readonly tmpMatrix = new THREE.Matrix4();
  private readonly tmpQuat = new THREE.Quaternion();
  private readonly tmpEuler = new THREE.Euler();
  private readonly tmpPos = new THREE.Vector3();
  private readonly tmpScale = new THREE.Vector3();
  private readonly tmpColor = new THREE.Color();

  constructor(seed = 2027) {
    this.math = new InfiniteWorldMath(seed);
    this.getSurface = (wx: number, wz: number) => this.math.getSurface(wx, wz);

    this.group.add(this.chunksGroup);

    // Shared procedural PBR textures
    const terrainTex = this.createGroundDetailTexture();
    const roadTexSolid = this.createHighwayTexture(false);
    const roadTexDashed = this.createHighwayTexture(true);
    const chevronTex = this.createChevronTexture();

    this.terrainMat = new THREE.MeshStandardMaterial({
      vertexColors: true,
      map: terrainTex,
      roughness: 0.94,
      metalness: 0.0,
    });

    this.roadSolidMat = new THREE.MeshStandardMaterial({
      map: roadTexSolid,
      roughness: 0.84,
      metalness: 0.02,
      polygonOffset: true,
      polygonOffsetFactor: -1,
      polygonOffsetUnits: -2,
    });
    this.roadDashedMat = new THREE.MeshStandardMaterial({
      map: roadTexDashed,
      roughness: 0.84,
      metalness: 0.02,
      side: THREE.DoubleSide,
      polygonOffset: true,
      polygonOffsetFactor: -1,
      polygonOffsetUnits: -2,
    });

    this.guardRailMat = new THREE.MeshStandardMaterial({
      color: 0xaab2bc,
      roughness: 0.36,
      metalness: 0.82,
      side: THREE.DoubleSide,
    });
    this.guardPostMat = new THREE.MeshStandardMaterial({
      color: 0x5c636c,
      roughness: 0.55,
      metalness: 0.65,
    });

    this.trunkMat = new THREE.MeshStandardMaterial({ color: 0x4f3827, roughness: 0.95, metalness: 0.0 });
    this.foliageMat = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.86, metalness: 0.0 });
    this.rockMat = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.92, metalness: 0.02, flatShading: true });

    this.postWhiteMat = new THREE.MeshStandardMaterial({ color: 0xe6e8ec, roughness: 0.62, metalness: 0.05 });
    this.reflWhiteMat = new THREE.MeshStandardMaterial({
      color: 0xffffff,
      emissive: 0xdceeff,
      emissiveIntensity: 0.65,
      roughness: 0.25,
    });
    this.reflAmberMat = new THREE.MeshStandardMaterial({
      color: 0xffc83b,
      emissive: 0xffaa14,
      emissiveIntensity: 0.72,
      roughness: 0.25,
    });
    this.chevronMat = new THREE.MeshStandardMaterial({
      map: chevronTex,
      roughness: 0.35,
      metalness: 0.05,
    });
    this.chevronPostMat = new THREE.MeshStandardMaterial({ color: 0x6b7280, roughness: 0.55, metalness: 0.6 });
    this.poleWoodMat = new THREE.MeshStandardMaterial({ color: 0x453223, roughness: 0.94, metalness: 0.0 });
    this.stopSignMat = new THREE.MeshStandardMaterial({
      map: this.createStopSignTexture(),
      roughness: 0.36,
      metalness: 0.08,
      side: THREE.DoubleSide,
    });
    this.apronMat = new THREE.MeshStandardMaterial({
      color: 0x22252b,
      roughness: 0.86,
      metalness: 0.02,
      side: THREE.DoubleSide,
      polygonOffset: true,
      polygonOffsetFactor: -2,
      polygonOffsetUnits: -4,
    });
    this.stopBarMat = new THREE.MeshStandardMaterial({
      color: 0xebeff4,
      roughness: 0.68,
      metalness: 0.0,
      side: THREE.DoubleSide,
      polygonOffset: true,
      polygonOffsetFactor: -3,
      polygonOffsetUnits: -6,
    });

    // Reusable prop geometries
    this.trunkGeo = new THREE.CylinderGeometry(0.18, 0.32, 3.2, 6);
    this.trunkGeo.translate(0, 1.6, 0);
    this.canopyLowGeo = new THREE.ConeGeometry(2.65, 5.2, 7);
    this.canopyLowGeo.translate(0, 4.4, 0);
    this.canopyMidGeo = new THREE.ConeGeometry(2.05, 4.6, 7);
    this.canopyMidGeo.translate(0, 6.8, 0);
    this.canopyTopGeo = new THREE.ConeGeometry(1.3, 3.8, 7);
    this.canopyTopGeo.translate(0, 9.0, 0);

    this.rockGeo = new THREE.DodecahedronGeometry(1.0, 1);
    this.postGeo = new THREE.BoxGeometry(0.11, 1.05, 0.05);
    this.postGeo.translate(0, 0.525, 0);
    this.reflGeo = new THREE.BoxGeometry(0.08, 0.16, 0.06);
    this.reflGeo.translate(0, 0.88, 0);

    this.chevronBoardGeo = new THREE.BoxGeometry(0.85, 1.05, 0.06);
    this.chevronBoardGeo.translate(0, 1.65, 0);
    this.chevronPoleGeo = new THREE.CylinderGeometry(0.045, 0.05, 1.85, 6);
    this.chevronPoleGeo.translate(0, 0.925, 0);

    this.poleGeo = new THREE.CylinderGeometry(0.13, 0.18, 9.5, 7);
    this.poleGeo.translate(0, 4.75, 0);
    this.crossArmGeo = new THREE.BoxGeometry(2.6, 0.14, 0.14);
    this.crossArmGeo.translate(0, 8.65, 0);

    this.guardPostGeo = new THREE.BoxGeometry(0.11, 0.82, 0.11);
    this.guardPostGeo.translate(0, 0.41, 0);

    // Tracking Rayleigh-inspired sunlit sky dome
    const skyGeo = new THREE.SphereGeometry(1400, 32, 20);
    const skyMat = new THREE.ShaderMaterial({
      side: THREE.BackSide,
      depthWrite: false,
      fog: false,
      uniforms: {
        uZenith: { value: new THREE.Color(0x2f6cb0) },
        uHorizon: { value: new THREE.Color(0xcadcf0) },
        uGround: { value: new THREE.Color(0x9cb0c4) },
        uSunDir: { value: new THREE.Vector3(0.45, 0.52, 0.72).normalize() },
      },
      vertexShader: `
        varying vec3 vDir;
        void main() {
          vDir = normalize(position);
          gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
        }
      `,
      fragmentShader: `
        varying vec3 vDir;
        uniform vec3 uZenith;
        uniform vec3 uHorizon;
        uniform vec3 uGround;
        uniform vec3 uSunDir;
        void main() {
          float h = clamp(vDir.y, -1.0, 1.0);
          vec3 col = h >= 0.0
            ? mix(uHorizon, uZenith, pow(h, 0.58))
            : mix(uHorizon, uGround, pow(-h, 0.6));
          float sunAmt = max(0.0, dot(normalize(vDir), uSunDir));
          col += vec3(1.0, 0.94, 0.82) * pow(sunAmt, 14.0) * 0.25;
          col += vec3(1.0, 0.98, 0.92) * pow(sunAmt, 380.0) * 1.1;
          gl_FragColor = vec4(col, 1.0);
        }
      `,
    });
    this.skyMesh = new THREE.Mesh(skyGeo, skyMat);
    this.group.add(this.skyMesh);

    // Tracking translucent alpine valley water plane
    this.waterMat = new THREE.MeshPhysicalMaterial({
      color: 0x2c637a,
      roughness: 0.08,
      metalness: 0.15,
      reflectivity: 0.9,
      clearcoat: 0.8,
      transparent: true,
      opacity: 0.82,
    });
    const waterGeo = new THREE.PlaneGeometry(1800, 1800);
    waterGeo.rotateX(-Math.PI / 2);
    this.waterMesh = new THREE.Mesh(waterGeo, this.waterMat);
    this.waterMesh.position.y = INF_WATER_LEVEL_Y;
    this.waterMesh.receiveShadow = true;
    this.group.add(this.waterMesh);

    // Pre-warm immediate valley around spawn synchronously so first frame is lush and full
    const sp = this.math.spawnPose;
    this.update(sp.x, sp.z, true);
  }

  public get spawnPose(): { x: number; y: number; z: number; yaw: number } {
    return this.math.spawnPose;
  }

  public resetOdometer(x: number, z: number): void {
    this.odometerMeters = 0;
    this.lastOdoX = x;
    this.lastOdoZ = z;
    this.hasOdoInit = true;
  }

  public setViewRadius(radius: number): void {
    const next = Math.max(1, Math.min(4, Math.round(radius)));
    if (next === this.viewRadiusChunks) return;
    this.viewRadiusChunks = next;
    this.lastCenterCx = Number.NaN;
    this.lastCenterCz = Number.NaN;
  }

  public getChunkCount(): number {
    return this.chunks.size;
  }

  public setShadowsEnabled(enabled: boolean): void {
    if (this.shadowsEnabled === enabled) return;
    this.shadowsEnabled = enabled;
    this.chunksGroup.traverse((obj) => {
      if (obj.userData?.isTreeCanopy) {
        obj.castShadow = enabled;
      }
    });
  }

  public regenerate(newSeed: number): void {
    this.clearChunks();
    this.math = new InfiniteWorldMath(newSeed);
    this.lastCenterCx = Number.NaN;
    this.lastCenterCz = Number.NaN;
    const sp = this.math.spawnPose;
    this.resetOdometer(sp.x, sp.z);
    this.update(sp.x, sp.z, true);
  }

  private clearChunks(): void {
    for (const chunk of this.chunks.values()) {
      for (const geo of chunk.disposables) geo.dispose();
      this.chunksGroup.remove(chunk.group);
    }
    this.chunks.clear();
  }

  /**
   * Streams terrain, highway ribbon, and roadside props around (carX, carZ).
   * Throttled to MAX_BUILDS_PER_FRAME during normal driving to prevent frame hitches.
   */
  public update(carX: number, carZ: number, forceSync = false): void {
    // Track endless trip odometer
    if (this.hasOdoInit) {
      const ds = Math.hypot(carX - this.lastOdoX, carZ - this.lastOdoZ);
      if (ds < 40) this.odometerMeters += ds;
    }
    this.lastOdoX = carX;
    this.lastOdoZ = carZ;
    this.hasOdoInit = true;

    // Keep atmospheric dome & water basin centered on car so horizon never ends
    this.skyMesh.position.set(carX, 0, carZ);
    this.waterMesh.position.set(carX, INF_WATER_LEVEL_Y, carZ);

    const centerCx = Math.floor(carX / INF_CHUNK_SIZE);
    const centerCz = Math.floor(carZ / INF_CHUNK_SIZE);

    if (!forceSync && centerCx === this.lastCenterCx && centerCz === this.lastCenterCz && this.chunks.size === (this.viewRadiusChunks * 2 + 1) ** 2) {
      return;
    }
    this.lastCenterCx = centerCx;
    this.lastCenterCz = centerCz;

    // 1. Evict chunks outside active window
    for (const [key, ch] of this.chunks.entries()) {
      if (
        Math.abs(ch.cx - centerCx) > this.viewRadiusChunks ||
        Math.abs(ch.cz - centerCz) > this.viewRadiusChunks
      ) {
        for (const geo of ch.disposables) geo.dispose();
        this.chunksGroup.remove(ch.group);
        this.chunks.delete(key);
      }
    }

    // 2. Collect missing chunks sorted closest-first so road ahead always loads first
    const missing: Array<{ cx: number; cz: number; distSq: number }> = [];
    for (let dx = -this.viewRadiusChunks; dx <= this.viewRadiusChunks; dx++) {
      for (let dz = -this.viewRadiusChunks; dz <= this.viewRadiusChunks; dz++) {
        const cx = centerCx + dx;
        const cz = centerCz + dz;
        if (!this.chunks.has(chunkKey(cx, cz))) {
          missing.push({ cx, cz, distSq: dx * dx + dz * dz });
        }
      }
    }
    if (missing.length === 0) return;
    missing.sort((a, b) => a.distSq - b.distSq);

    const limit = forceSync ? Math.min(missing.length, 25) : Math.min(missing.length, MAX_BUILDS_PER_FRAME);
    for (let i = 0; i < limit; i++) {
      const m = missing[i];
      const ch = this.buildChunk(m.cx, m.cz);
      this.chunks.set(ch.key, ch);
      this.chunksGroup.add(ch.group);
    }
    // Keep scanning on subsequent frames until full grid fills
    if (missing.length > limit) {
      this.lastCenterCx = Number.NaN;
    }
  }

  public getLiveInfo(x: number, y: number, z: number, yaw: number): InfiniteLiveInfo {
    return this.math.getLiveInfo(x, y, z, yaw, this.odometerMeters, this.chunks.size);
  }

  private buildChunk(cx: number, cz: number): LoadedChunk {
    const group = new THREE.Group();
    const disposables: THREE.BufferGeometry[] = [];
    const x0 = cx * INF_CHUNK_SIZE;
    const z0 = cz * INF_CHUNK_SIZE;

    // 1. Seamless vertex-colored multi-biome terrain mesh
    const terrainGeo = this.buildTerrainGeometry(x0, z0);
    disposables.push(terrainGeo);
    const terrainMesh = new THREE.Mesh(terrainGeo, this.terrainMat);
    terrainMesh.receiveShadow = true;
    group.add(terrainMesh);

    // 2. Smooth 2 m-stepped highway ribbon mesh if highway passes near this chunk
    const roadRibbon = this.buildRoadRibbonForChunk(x0, z0);
    if (roadRibbon) {
      disposables.push(roadRibbon.geo);
      group.add(roadRibbon.mesh);
    }

    // 2b. 3-way (T-junction) & 4-way intersection aprons, stop bars, and crossroad ribbons
    const crossBuilt = this.buildIntersectionsForChunk(x0, z0);
    for (const item of crossBuilt) {
      disposables.push(item.geo);
      group.add(item.mesh);
    }

    // 3. Deterministic roadside & wilderness instanced props
    const props = this.math.generateChunkProps(cx, cz);

    if (props.trees.length > 0) {
      const n = props.trees.length;
      const trunks = new THREE.InstancedMesh(this.trunkGeo, this.trunkMat, n);
      const low = new THREE.InstancedMesh(this.canopyLowGeo, this.foliageMat, n);
      const mid = new THREE.InstancedMesh(this.canopyMidGeo, this.foliageMat, n);
      const top = new THREE.InstancedMesh(this.canopyTopGeo, this.foliageMat, n);
      low.castShadow = this.shadowsEnabled;
      mid.castShadow = this.shadowsEnabled;
      low.userData.isTreeCanopy = true;
      mid.userData.isTreeCanopy = true;
      low.receiveShadow = true;

      for (let i = 0; i < n; i++) {
        const t = props.trees[i];
        this.tmpEuler.set(t.leanX, t.yaw, t.leanZ);
        this.tmpQuat.setFromEuler(this.tmpEuler);
        this.tmpPos.set(t.x, t.y, t.z);
        this.tmpScale.setScalar(t.scale);
        this.tmpMatrix.compose(this.tmpPos, this.tmpQuat, this.tmpScale);
        trunks.setMatrixAt(i, this.tmpMatrix);
        low.setMatrixAt(i, this.tmpMatrix);
        mid.setMatrixAt(i, this.tmpMatrix);
        top.setMatrixAt(i, this.tmpMatrix);

        // Rich Pacific Northwest evergreen tones (explicitly sRGB so Three.js converts cleanly to linear)
        this.tmpColor.setHSL(
          0.31 + (t.tint - 0.5) * 0.06,
          0.42 + t.tint * 0.14,
          0.16 + t.tint * 0.08,
          THREE.SRGBColorSpace,
        );
        low.setColorAt(i, this.tmpColor);
        this.tmpColor.offsetHSL(0.008, 0.02, 0.03);
        mid.setColorAt(i, this.tmpColor);
        this.tmpColor.offsetHSL(0.008, 0.02, 0.035);
        top.setColorAt(i, this.tmpColor);
      }
      trunks.instanceMatrix.needsUpdate = true;
      low.instanceMatrix.needsUpdate = true;
      mid.instanceMatrix.needsUpdate = true;
      top.instanceMatrix.needsUpdate = true;
      if (low.instanceColor) low.instanceColor.needsUpdate = true;
      if (mid.instanceColor) mid.instanceColor.needsUpdate = true;
      if (top.instanceColor) top.instanceColor.needsUpdate = true;
      group.add(trunks, low, mid, top);
    }

    if (props.rocks.length > 0) {
      const n = props.rocks.length;
      const rocks = new THREE.InstancedMesh(this.rockGeo, this.rockMat, n);
      rocks.castShadow = false;
      rocks.receiveShadow = true;
      for (let i = 0; i < n; i++) {
        const r = props.rocks[i];
        this.tmpEuler.set(r.pitch, r.yaw, 0);
        this.tmpQuat.setFromEuler(this.tmpEuler);
        this.tmpPos.set(r.x, r.y, r.z);
        this.tmpScale.set(r.scaleX, r.scaleY, r.scaleZ);
        this.tmpMatrix.compose(this.tmpPos, this.tmpQuat, this.tmpScale);
        rocks.setMatrixAt(i, this.tmpMatrix);
        const shade = 0.28 + r.tint * 0.20;
        this.tmpColor.setRGB(shade, shade * 0.98, shade * 0.93, THREE.SRGBColorSpace);
        rocks.setColorAt(i, this.tmpColor);
      }
      rocks.instanceMatrix.needsUpdate = true;
      if (rocks.instanceColor) rocks.instanceColor.needsUpdate = true;
      group.add(rocks);
    }

    if (props.posts.length > 0) {
      const n = props.posts.length;
      const postsMesh = new THREE.InstancedMesh(this.postGeo, this.postWhiteMat, n);
      const whiteRefs = props.posts.filter((p) => p.isLeft);
      const amberRefs = props.posts.filter((p) => !p.isLeft);
      for (let i = 0; i < n; i++) {
        const p = props.posts[i];
        this.tmpEuler.set(0, p.yaw, 0);
        this.tmpQuat.setFromEuler(this.tmpEuler);
        this.tmpPos.set(p.x, p.y, p.z);
        this.tmpScale.setScalar(1);
        this.tmpMatrix.compose(this.tmpPos, this.tmpQuat, this.tmpScale);
        postsMesh.setMatrixAt(i, this.tmpMatrix);
      }
      postsMesh.instanceMatrix.needsUpdate = true;
      group.add(postsMesh);

      if (whiteRefs.length > 0) {
        const wm = new THREE.InstancedMesh(this.reflGeo, this.reflWhiteMat, whiteRefs.length);
        whiteRefs.forEach((p, i) => {
          this.tmpEuler.set(0, p.yaw, 0);
          this.tmpQuat.setFromEuler(this.tmpEuler);
          this.tmpPos.set(p.x, p.y, p.z);
          this.tmpMatrix.compose(this.tmpPos, this.tmpQuat, this.tmpScale.setScalar(1));
          wm.setMatrixAt(i, this.tmpMatrix);
        });
        wm.instanceMatrix.needsUpdate = true;
        group.add(wm);
      }
      if (amberRefs.length > 0) {
        const am = new THREE.InstancedMesh(this.reflGeo, this.reflAmberMat, amberRefs.length);
        amberRefs.forEach((p, i) => {
          this.tmpEuler.set(0, p.yaw, 0);
          this.tmpQuat.setFromEuler(this.tmpEuler);
          this.tmpPos.set(p.x, p.y, p.z);
          this.tmpMatrix.compose(this.tmpPos, this.tmpQuat, this.tmpScale.setScalar(1));
          am.setMatrixAt(i, this.tmpMatrix);
        });
        am.instanceMatrix.needsUpdate = true;
        group.add(am);
      }
    }

    if (props.chevrons.length > 0) {
      const n = props.chevrons.length;
      const boards = new THREE.InstancedMesh(this.chevronBoardGeo, this.chevronMat, n);
      const poles = new THREE.InstancedMesh(this.chevronPoleGeo, this.chevronPostMat, n);
      for (let i = 0; i < n; i++) {
        const cv = props.chevrons[i];
        this.tmpEuler.set(0, cv.yaw + (cv.turnLeft ? 0 : Math.PI), 0);
        this.tmpQuat.setFromEuler(this.tmpEuler);
        this.tmpPos.set(cv.x, cv.y, cv.z);
        this.tmpScale.set(1, 1, 1);
        this.tmpMatrix.compose(this.tmpPos, this.tmpQuat, this.tmpScale);
        boards.setMatrixAt(i, this.tmpMatrix);
        poles.setMatrixAt(i, this.tmpMatrix);
      }
      boards.instanceMatrix.needsUpdate = true;
      poles.instanceMatrix.needsUpdate = true;
      group.add(boards, poles);
    }

    if (props.poles.length > 0) {
      const n = props.poles.length;
      const poles = new THREE.InstancedMesh(this.poleGeo, this.poleWoodMat, n);
      const arms = new THREE.InstancedMesh(this.crossArmGeo, this.poleWoodMat, n);
      poles.castShadow = false;
      for (let i = 0; i < n; i++) {
        const pl = props.poles[i];
        this.tmpEuler.set(0, pl.yaw, 0);
        this.tmpQuat.setFromEuler(this.tmpEuler);
        this.tmpPos.set(pl.x, pl.y, pl.z);
        this.tmpScale.setScalar(1);
        this.tmpMatrix.compose(this.tmpPos, this.tmpQuat, this.tmpScale);
        poles.setMatrixAt(i, this.tmpMatrix);
        arms.setMatrixAt(i, this.tmpMatrix);
      }
      poles.instanceMatrix.needsUpdate = true;
      arms.instanceMatrix.needsUpdate = true;
      group.add(poles, arms);
    }

    if (props.guardrails.length > 0) {
      const postPositions: Array<{ x: number; y: number; z: number }> = [];
      for (const run of props.guardrails) {
        const railGeo = this.buildGuardrailGeometry(run.points);
        disposables.push(railGeo);
        const railMesh = new THREE.Mesh(railGeo, this.guardRailMat);
        railMesh.castShadow = false;
        group.add(railMesh);
        for (const p of run.points) postPositions.push(p);
      }
      if (postPositions.length > 0) {
        const gPosts = new THREE.InstancedMesh(this.guardPostGeo, this.guardPostMat, postPositions.length);
        for (let i = 0; i < postPositions.length; i++) {
          const p = postPositions[i];
          this.tmpQuat.identity();
          this.tmpPos.set(p.x, p.y, p.z);
          this.tmpScale.setScalar(1);
          this.tmpMatrix.compose(this.tmpPos, this.tmpQuat, this.tmpScale);
          gPosts.setMatrixAt(i, this.tmpMatrix);
        }
        gPosts.instanceMatrix.needsUpdate = true;
        group.add(gPosts);
      }
    }

    // 4. Intersection STOP signs & green street-name signposts
    if (props.signs.length > 0) {
      const stopGeo = this.createOctagonSignGeometry(0.42);
      const signPoleGeo = new THREE.CylinderGeometry(0.04, 0.045, 2.5, 6);
      signPoleGeo.translate(0, 1.25, 0);
      const streetBoardGeo = new THREE.BoxGeometry(1.75, 0.38, 0.04);
      disposables.push(stopGeo, signPoleGeo, streetBoardGeo);

      for (const sgn of props.signs) {
        const sg = new THREE.Group();
        sg.position.set(sgn.x, sgn.y, sgn.z);
        sg.rotation.y = sgn.yaw;
        const p = new THREE.Mesh(signPoleGeo, this.chevronPostMat);
        sg.add(p);
        if (sgn.kind === 'stop') {
          const oct = new THREE.Mesh(stopGeo, this.stopSignMat);
          oct.position.y = 2.25;
          sg.add(oct);
        } else {
          const tex = this.getStreetSignTexture(sgn.label ?? 'CROSSROAD');
          const mat = new THREE.MeshStandardMaterial({ map: tex, roughness: 0.38, metalness: 0.05 });
          const board = new THREE.Mesh(streetBoardGeo, mat);
          board.position.y = 2.58;
          sg.add(board);
        }
        group.add(sg);
      }
    }

    return { key: chunkKey(cx, cz), cx, cz, group, disposables };
  }

  private buildTerrainGeometry(x0: number, z0: number): THREE.BufferGeometry {
    const seg = CHUNK_SEGMENTS;
    const stride = seg + 1;
    const vertCount = stride * stride;
    const positions = new Float32Array(vertCount * 3);
    const normals = new Float32Array(vertCount * 3);
    const colors = new Float32Array(vertCount * 3);
    const uvs = new Float32Array(vertCount * 2);

    const step = INF_CHUNK_SIZE / seg;
    const eps = 1.5;

    for (let iz = 0; iz <= seg; iz++) {
      const wz = z0 + iz * step;
      for (let ix = 0; ix <= seg; ix++) {
        const wx = x0 + ix * step;
        const idx = iz * stride + ix;

        const wy = this.math.terrainMeshHeight(wx, wz);
        const s = this.math.sampleHeight(wx, wz);

        positions[idx * 3] = wx;
        positions[idx * 3 + 1] = wy;
        positions[idx * 3 + 2] = wz;

        // Exact cross-chunk normal via continuous heightfield central differences (zero chunk seams!)
        const hL = this.math.sampleHeight(wx - eps, wz).height;
        const hR = this.math.sampleHeight(wx + eps, wz).height;
        const hD = this.math.sampleHeight(wx, wz - eps).height;
        const hU = this.math.sampleHeight(wx, wz + eps).height;
        const nx = hL - hR;
        const ny = 2 * eps;
        const nz = hD - hU;
        const invLen = 1 / Math.hypot(nx, ny, nz);
        normals[idx * 3] = nx * invLen;
        normals[idx * 3 + 1] = ny * invLen;
        normals[idx * 3 + 2] = nz * invLen;

        uvs[idx * 2] = wx * 0.08;
        uvs[idx * 2 + 1] = wz * 0.08;

        // Multi-biome vertex shading authored in sRGB then converted cleanly to linear space
        const slope = Math.hypot((hR - hL) / (2 * eps), (hU - hD) / (2 * eps));
        const biomeF = this.math.getBiomeFactor(wx, wz);
        const micro = (hash2(Math.round(wx), Math.round(wz), this.math.seed + 55) - 0.5) * 0.06;

        // Lush olive valley meadow vs deep mossy pine forest floor
        let r = lerp(0.30, 0.16, biomeF) + micro;
        let g = lerp(0.42, 0.26, biomeF) + micro * 0.85;
        let b = lerp(0.16, 0.11, biomeF) + micro * 0.5;

        // Warm golden dry meadow grass patches
        if (biomeF < 0.45 && s.height < 20) {
          const dryT = clamp((0.45 - biomeF) * 1.65, 0, 0.55);
          r = lerp(r, 0.48, dryT);
          g = lerp(g, 0.42, dryT);
          b = lerp(b, 0.19, dryT);
        }

        // Earthy pebble/mud shoreline near water basins
        if (s.height < INF_WATER_LEVEL_Y + 2.4) {
          const shoreT = clamp((INF_WATER_LEVEL_Y + 2.4 - s.height) / 2.4, 0, 1);
          r = lerp(r, 0.38, shoreT);
          g = lerp(g, 0.33, shoreT);
          b = lerp(b, 0.24, shoreT);
        }

        // Crushed gravel verge blending shoulder smoothly into grass
        if (s.absDist < INF_SHOULDER_HALF_WIDTH + 6.5) {
          const vergeT = clamp(1 - (s.absDist - INF_SHOULDER_HALF_WIDTH) / 6.5, 0, 1);
          r = lerp(r, 0.35, vergeT * 0.88);
          g = lerp(g, 0.33, vergeT * 0.88);
          b = lerp(b, 0.29, vergeT * 0.88);
        }

        // Exposed granite cliff rock on steeper slopes
        const rockT = clamp((slope - 0.28) / 0.30, 0, 1);
        r = lerp(r, 0.34 + micro, rockT);
        g = lerp(g, 0.33 + micro, rockT);
        b = lerp(b, 0.31 + micro, rockT);

        // High-altitude alpine scree & crisp sunlit snow peaks
        if (s.height > 44) {
          const screeT = clamp((s.height - 44) / 22, 0, 0.88);
          r = lerp(r, 0.42, screeT);
          g = lerp(g, 0.41, screeT);
          b = lerp(b, 0.40, screeT);
        }
        if (s.height > 68 && slope < 0.65) {
          const snowT = clamp((s.height - 68) / 22, 0, 0.94);
          r = lerp(r, 0.86, snowT);
          g = lerp(g, 0.89, snowT);
          b = lerp(b, 0.94, snowT);
        }

        colors[idx * 3] = srgbToLinear(r);
        colors[idx * 3 + 1] = srgbToLinear(g);
        colors[idx * 3 + 2] = srgbToLinear(b);
      }
    }

    const indices: number[] = [];
    for (let iz = 0; iz < seg; iz++) {
      for (let ix = 0; ix < seg; ix++) {
        const a = iz * stride + ix;
        const b = a + 1;
        const c = a + stride;
        const d = c + 1;
        indices.push(a, c, b, b, c, d);
      }
    }

    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geo.setAttribute('normal', new THREE.BufferAttribute(normals, 3));
    geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));
    geo.setAttribute('uv', new THREE.BufferAttribute(uvs, 2));
    geo.setIndex(indices);
    return geo;
  }

  private buildRoadRibbonForChunk(x0: number, z0: number): { geo: THREE.BufferGeometry; mesh: THREE.Mesh } | null {
    const z1 = z0 + INF_CHUNK_SIZE;
    const x1 = x0 + INF_CHUNK_SIZE;

    // Quick reject if highway never approaches this chunk's X span
    let near = false;
    for (let z = z0 - 8; z <= z1 + 8; z += 16) {
      const rx = this.math.roadCenterX(z);
      if (rx >= x0 - 24 && rx <= x1 + 24) {
        near = true;
        break;
      }
    }
    if (!near) return null;

    // Sample cross-section [shoulderL, laneL, center, laneR, shoulderR] at 2.0 m steps
    const offsets = [
      -INF_SHOULDER_HALF_WIDTH,
      -INF_ROAD_HALF_WIDTH,
      0,
      INF_ROAD_HALF_WIDTH,
      INF_SHOULDER_HALF_WIDTH,
    ];
    const uCoords = [0.0, 0.17, 0.5, 0.83, 1.0];

    const zStart = z0 - 0.15;
    const zEnd = z1 + 0.15;
    const rows = Math.ceil((zEnd - zStart) / ROAD_RIBBON_STEP_M) + 1;
    const cols = offsets.length;

    const positions = new Float32Array(rows * cols * 3);
    const uvs = new Float32Array(rows * cols * 2);
    const indices: number[] = [];

    let doubleCount = 0;
    for (let r = 0; r < rows; r++) {
      const z = r === rows - 1 ? zEnd : zStart + r * ROAD_RIBBON_STEP_M;
      const sl = this.math.getRoadSlice(z);
      if (sl.isDoubleYellow) doubleCount++;
      const vCoord = z / 28.0;

      for (let c = 0; c < cols; c++) {
        const d = offsets[c];
        const wx = sl.cx + sl.nx * d;
        const wz = z + sl.nz * d;
        const crown = -0.014 * Math.min(Math.abs(d), INF_ROAD_HALF_WIDTH);
        const wy = sl.elevation + crown + d * sl.bankSlope + 0.025; // crisp flush offset above recessed mesh
        const vi = r * cols + c;
        positions[vi * 3] = wx;
        positions[vi * 3 + 1] = wy;
        positions[vi * 3 + 2] = wz;
        uvs[vi * 2] = uCoords[c];
        uvs[vi * 2 + 1] = vCoord;
      }

      if (r < rows - 1) {
        for (let c = 0; c < cols - 1; c++) {
          const a = r * cols + c;
          const b = a + 1;
          const cc = a + cols;
          const dd = cc + 1;
          indices.push(a, cc, b, b, cc, dd);
        }
      }
    }

    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geo.setAttribute('uv', new THREE.BufferAttribute(uvs, 2));
    geo.setIndex(indices);
    geo.computeVertexNormals();

    const useSolid = doubleCount > rows * 0.45;
    const mesh = new THREE.Mesh(geo, useSolid ? this.roadSolidMat : this.roadDashedMat);
    mesh.receiveShadow = true;
    return { geo, mesh };
  }

  private buildGuardrailGeometry(points: Array<{ x: number; y: number; z: number }>): THREE.BufferGeometry {
    const verts: number[] = [];
    const idxs: number[] = [];
    const hLow = 0.44;
    const hHigh = 0.78;
    for (let i = 0; i < points.length; i++) {
      const p = points[i];
      verts.push(p.x, p.y + hLow, p.z, p.x, p.y + hHigh, p.z);
      if (i < points.length - 1) {
        const a = i * 2;
        idxs.push(a, a + 1, a + 2, a + 2, a + 1, a + 3);
      }
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(verts, 3));
    geo.setIndex(idxs);
    geo.computeVertexNormals();
    return geo;
  }

  private createHighwayTexture(dashedCenter: boolean): THREE.CanvasTexture {
    const size = 512;
    const canvas = document.createElement('canvas');
    canvas.width = size;
    canvas.height = size;
    const ctx = canvas.getContext('2d')!;

    // Gravel shoulders (0..17% and 83..100%)
    ctx.fillStyle = '#5c574f';
    ctx.fillRect(0, 0, size, size);

    // Dark weathered asphalt lanes (17%..83%)
    const laneX = Math.round(size * 0.17);
    const laneW = Math.round(size * 0.66);
    ctx.fillStyle = '#26292f';
    ctx.fillRect(laneX, 0, laneW, size);

    // Subtle polished wheel-track darkening in both lanes
    const trackCols = [0.27, 0.40, 0.60, 0.73];
    for (const tx of trackCols) {
      const g = ctx.createLinearGradient(size * (tx - 0.045), 0, size * (tx + 0.045), 0);
      g.addColorStop(0, 'rgba(0,0,0,0)');
      g.addColorStop(0.5, 'rgba(12,14,18,0.34)');
      g.addColorStop(1, 'rgba(0,0,0,0)');
      ctx.fillStyle = g;
      ctx.fillRect(size * (tx - 0.05), 0, size * 0.10, size);
    }

    // Aggregate speckle noise for crisp speed perception
    for (let i = 0; i < 16000; i++) {
      const x = Math.random() * size;
      const y = Math.random() * size;
      const inRoad = x >= laneX && x <= laneX + laneW;
      const v = inRoad ? 28 + Math.floor(Math.random() * 48) : 65 + Math.floor(Math.random() * 55);
      ctx.fillStyle = `rgba(${v},${v},${v},0.22)`;
      ctx.fillRect(x, y, 2, 2);
    }

    // Subtle tar cracks
    ctx.strokeStyle = 'rgba(14,15,18,0.45)';
    ctx.lineWidth = 1.5;
    for (let c = 0; c < 4; c++) {
      ctx.beginPath();
      let x = laneX + 30 + Math.random() * (laneW - 60);
      let y = Math.random() * size;
      ctx.moveTo(x, y);
      for (let s = 0; s < 6; s++) {
        x += (Math.random() - 0.5) * 26;
        y += 18 + Math.random() * 24;
        ctx.lineTo(x, y);
      }
      ctx.stroke();
    }

    // Solid white fog lines at lane edges
    ctx.fillStyle = 'rgba(232,236,240,0.92)';
    ctx.fillRect(laneX + 6, 0, 7, size);
    ctx.fillRect(laneX + laneW - 13, 0, 7, size);

    // Rumble-strip shoulder ticks
    ctx.fillStyle = 'rgba(28,30,34,0.45)';
    for (let y = 0; y < size; y += 16) {
      ctx.fillRect(laneX - 8, y, 10, 6);
      ctx.fillRect(laneX + laneW - 2, y, 10, 6);
    }

    // Centerline: crisp double-yellow (no passing curves) or dashed passing zone (straights)
    ctx.fillStyle = '#e5b822';
    const mid = size * 0.5;
    if (dashedCenter) {
      for (let y = 0; y < size; y += 128) {
        ctx.fillRect(mid - 3.5, y + 20, 7, 68);
      }
    } else {
      ctx.fillRect(mid - 9, 0, 6, size);
      ctx.fillRect(mid + 3, 0, 6, size);
    }

    const tex = new THREE.CanvasTexture(canvas);
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.wrapS = THREE.ClampToEdgeWrapping;
    tex.wrapT = THREE.RepeatWrapping;
    tex.anisotropy = 8;
    return tex;
  }

  private createGroundDetailTexture(): THREE.CanvasTexture {
    const size = 256;
    const canvas = document.createElement('canvas');
    canvas.width = size;
    canvas.height = size;
    const ctx = canvas.getContext('2d')!;
    ctx.fillStyle = '#e0e0e0';
    ctx.fillRect(0, 0, size, size);
    for (let i = 0; i < 8500; i++) {
      const x = Math.random() * size;
      const y = Math.random() * size;
      const v = 168 + Math.floor(Math.random() * 82);
      ctx.fillStyle = `rgb(${v},${v},${v})`;
      ctx.fillRect(x, y, 2, 2);
    }
    const tex = new THREE.CanvasTexture(canvas);
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.wrapS = THREE.RepeatWrapping;
    tex.wrapT = THREE.RepeatWrapping;
    tex.anisotropy = 4;
    return tex;
  }

  private createChevronTexture(): THREE.CanvasTexture {
    const size = 256;
    const canvas = document.createElement('canvas');
    canvas.width = size;
    canvas.height = size;
    const ctx = canvas.getContext('2d')!;
    ctx.fillStyle = '#eab308';
    ctx.fillRect(0, 0, size, size);
    ctx.strokeStyle = '#111827';
    ctx.lineWidth = 10;
    ctx.strokeRect(5, 5, size - 10, size - 10);

    // Bold black left-pointing chevron arrow (flipped by yaw for right turns)
    ctx.fillStyle = '#111827';
    ctx.beginPath();
    ctx.moveTo(190, 26);
    ctx.lineTo(126, 26);
    ctx.lineTo(44, 128);
    ctx.lineTo(126, 230);
    ctx.lineTo(190, 230);
    ctx.lineTo(108, 128);
    ctx.closePath();
    ctx.fill();

    const tex = new THREE.CanvasTexture(canvas);
    tex.colorSpace = THREE.SRGBColorSpace;
    tex.anisotropy = 4;
    return tex;
  }

  private createOctagonSignGeometry(radius: number): THREE.BufferGeometry {
    const shape = new THREE.Shape();
    for (let i = 0; i < 8; i++) {
      const a = (i / 8) * Math.PI * 2 + Math.PI / 8;
      const x = Math.cos(a) * radius;
      const y = Math.sin(a) * radius;
      if (i === 0) shape.moveTo(x, y);
      else shape.lineTo(x, y);
    }
    shape.closePath();
    const geo = new THREE.ShapeGeometry(shape);
    // Normalize UVs cleanly to [0..1] upright so STOP text reads straight and crisp
    const pos = geo.getAttribute('position');
    const uvs = new Float32Array(pos.count * 2);
    for (let i = 0; i < pos.count; i++) {
      uvs[i * 2] = pos.getX(i) / (radius * 2) + 0.5;
      uvs[i * 2 + 1] = pos.getY(i) / (radius * 2) + 0.5;
    }
    geo.setAttribute('uv', new THREE.BufferAttribute(uvs, 2));
    return geo;
  }

  private createStopSignTexture(): THREE.CanvasTexture {
    const size = 256;
    const canvas = document.createElement('canvas');
    canvas.width = size;
    canvas.height = size;
    const ctx = canvas.getContext('2d')!;
    ctx.fillStyle = '#dc2626';
    ctx.fillRect(0, 0, size, size);
    ctx.strokeStyle = '#f8fafc';
    ctx.lineWidth = 12;
    ctx.beginPath();
    ctx.arc(size / 2, size / 2, size / 2 - 14, 0, Math.PI * 2);
    ctx.stroke();
    ctx.fillStyle = '#ffffff';
    ctx.font = 'bold 64px Inter, sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText('STOP', size / 2, size / 2 + 4);
    const tex = new THREE.CanvasTexture(canvas);
    tex.colorSpace = THREE.SRGBColorSpace;
    return tex;
  }

  private getStreetSignTexture(label: string): THREE.CanvasTexture {
    const existing = this.streetSignTexCache.get(label);
    if (existing) return existing;
    const canvas = document.createElement('canvas');
    canvas.width = 512;
    canvas.height = 112;
    const ctx = canvas.getContext('2d')!;
    ctx.fillStyle = '#146b3a';
    ctx.fillRect(0, 0, canvas.width, canvas.height);
    ctx.strokeStyle = '#e5f5ec';
    ctx.lineWidth = 8;
    ctx.strokeRect(8, 8, canvas.width - 16, canvas.height - 16);
    ctx.fillStyle = '#f8fafc';
    ctx.font = 'bold 46px Inter, sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText(label, canvas.width / 2, canvas.height / 2 + 2);
    const tex = new THREE.CanvasTexture(canvas);
    tex.colorSpace = THREE.SRGBColorSpace;
    this.streetSignTexCache.set(label, tex);
    return tex;
  }

  /** Build crossroad spur ribbons, flush asphalt junction aprons, and white STOP bars intersecting this chunk. */
  private buildIntersectionsForChunk(
    x0: number,
    z0: number,
  ): Array<{ geo: THREE.BufferGeometry; mesh: THREE.Mesh }> {
    const x1 = x0 + INF_CHUNK_SIZE;
    const z1 = z0 + INF_CHUNK_SIZE;
    const out: Array<{ geo: THREE.BufferGeometry; mesh: THREE.Mesh }> = [];

    const junctions = this.math.getIntersectionsInRange(z0 - 80, z1 + 80);
    for (const j of junctions) {
      // 1. Owned junction apron + painted white STOP bars
      if (j.cx >= x0 && j.cx < x1 && j.z >= z0 && j.z < z1) {
        const apron = this.buildJunctionApron(j);
        out.push(apron);
        for (const bar of this.buildJunctionStopBars(j)) {
          out.push(bar);
        }
      }

      // 2. Crossroad asphalt ribbons clipped to this chunk's X span (smoothly streamed across chunks!)
      if (j.hasLeft) {
        const leftRibbon = this.buildCrossroadArm(j, 1, x0, x1);
        if (leftRibbon) out.push(leftRibbon);
      }
      if (j.hasRight) {
        const rightRibbon = this.buildCrossroadArm(j, -1, x0, x1);
        if (rightRibbon) out.push(rightRibbon);
      }
    }
    return out;
  }

  private buildJunctionApron(j: RoadIntersection): { geo: THREE.BufferGeometry; mesh: THREE.Mesh } {
    const lExt = j.hasLeft ? INF_SHOULDER_HALF_WIDTH + 6.0 : INF_SHOULDER_HALF_WIDTH;
    const rExt = j.hasRight ? INF_SHOULDER_HALF_WIDTH + 6.0 : INF_SHOULDER_HALF_WIDTH;
    const fExt = 11.5;

    const corners = [
      [-rExt, -fExt],
      [lExt, -fExt],
      [-rExt, fExt],
      [lExt, fExt],
    ];
    const verts = new Float32Array(corners.length * 3);
    for (let i = 0; i < corners.length; i++) {
      const [s, t] = corners[i];
      const wx = j.cx + j.dirX * s + j.fwdX * t;
      const wz = j.z + j.dirZ * s + j.fwdZ * t;
      const wy = this.math.sampleHeight(wx, wz).height + 0.032;
      verts[i * 3] = wx;
      verts[i * 3 + 1] = wy;
      verts[i * 3 + 2] = wz;
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(verts, 3));
    geo.setIndex([0, 2, 1, 1, 2, 3]);
    geo.computeVertexNormals();
    const mesh = new THREE.Mesh(geo, this.apronMat);
    mesh.receiveShadow = true;
    return { geo, mesh };
  }

  private buildJunctionStopBars(j: RoadIntersection): Array<{ geo: THREE.BufferGeometry; mesh: THREE.Mesh }> {
    const out: Array<{ geo: THREE.BufferGeometry; mesh: THREE.Mesh }> = [];
    const barHalfW = 0.28;
    const laneStopDist = INF_SHOULDER_HALF_WIDTH + 1.8;
    const makeBar = (side: -1 | 1) => {
      const s = side * laneStopDist;
      const t0 = side === 1 ? -INF_CROSS_HALF_WIDTH + 0.3 : 0.25;
      const t1 = side === 1 ? -0.25 : INF_CROSS_HALF_WIDTH - 0.3;
      const pts = [
        [s - barHalfW, t0],
        [s + barHalfW, t0],
        [s - barHalfW, t1],
        [s + barHalfW, t1],
      ];
      const verts = new Float32Array(12);
      for (let i = 0; i < 4; i++) {
        const wx = j.cx + j.dirX * pts[i][0] + j.fwdX * pts[i][1];
        const wz = j.z + j.dirZ * pts[i][0] + j.fwdZ * pts[i][1];
        verts[i * 3] = wx;
        verts[i * 3 + 1] = this.math.sampleHeight(wx, wz).height + 0.048;
        verts[i * 3 + 2] = wz;
      }
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(verts, 3));
      geo.setIndex([0, 2, 1, 1, 2, 3]);
      geo.computeVertexNormals();
      return { geo, mesh: new THREE.Mesh(geo, this.stopBarMat) };
    };
    if (j.hasLeft) out.push(makeBar(1));
    if (j.hasRight) out.push(makeBar(-1));
    return out;
  }

  private buildCrossroadArm(
    j: RoadIntersection,
    side: -1 | 1,
    chunkX0: number,
    chunkX1: number,
  ): { geo: THREE.BufferGeometry; mesh: THREE.Mesh } | null {
    const step = 4.0;
    const sList: number[] = [];
    const sStart = INF_SHOULDER_HALF_WIDTH + 1.5;
    for (let absS = sStart; absS <= INF_CROSS_LENGTH; absS += step) {
      const s = side * absS;
      const p = this.math.crossroadPoint(j, s);
      if (p.x >= chunkX0 - 12 && p.x <= chunkX1 + 12) {
        sList.push(s);
      }
    }
    if (sList.length < 2) return null;

    const offsets = [
      -INF_CROSS_SHOULDER_WIDTH,
      -INF_CROSS_HALF_WIDTH,
      0,
      INF_CROSS_HALF_WIDTH,
      INF_CROSS_SHOULDER_WIDTH,
    ];
    const uCoords = [0.0, 0.17, 0.5, 0.83, 1.0];
    const cols = offsets.length;
    const positions = new Float32Array(sList.length * cols * 3);
    const uvs = new Float32Array(sList.length * cols * 2);
    const indices: number[] = [];

    for (let r = 0; r < sList.length; r++) {
      const s = sList[r];
      const p0 = this.math.crossroadPoint(j, s);
      const p1 = this.math.crossroadPoint(j, s + side * 1.0);
      const tx = p1.x - p0.x;
      const tz = p1.z - p0.z;
      const tLen = Math.hypot(tx, tz) || 1;
      const nx = -tz / tLen;
      const nz = tx / tLen;
      const vCoord = Math.abs(s) / 28.0;

      for (let c = 0; c < cols; c++) {
        const d = offsets[c];
        const wx = p0.x + nx * d;
        const wz = p0.z + nz * d;
        const crown = -0.012 * Math.min(Math.abs(d), INF_CROSS_HALF_WIDTH);
        const wy = p0.y + crown + 0.022;
        const vi = r * cols + c;
        positions[vi * 3] = wx;
        positions[vi * 3 + 1] = wy;
        positions[vi * 3 + 2] = wz;
        uvs[vi * 2] = uCoords[c];
        uvs[vi * 2 + 1] = vCoord;
      }

      if (r < sList.length - 1) {
        for (let c = 0; c < cols - 1; c++) {
          const a = r * cols + c;
          const b = a + 1;
          const cc = a + cols;
          const dd = cc + 1;
          indices.push(a, cc, b, b, cc, dd);
        }
      }
    }

    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geo.setAttribute('uv', new THREE.BufferAttribute(uvs, 2));
    geo.setIndex(indices);
    geo.computeVertexNormals();
    const mesh = new THREE.Mesh(geo, this.roadDashedMat);
    mesh.receiveShadow = true;
    return { geo, mesh };
  }
}
