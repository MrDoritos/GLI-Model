/**
 * Pure deterministic math core for the Infinite Open-World Driving Region
 * (Cascadia / Alpine Valley endless highway + explorable multi-biome terrain).
 * Zero Three.js dependencies so Node headless verification tests run directly.
 */

export const INF_CHUNK_SIZE = 128; // meters per square streaming chunk
export const INF_ROAD_HALF_WIDTH = 4.8; // 9.6 m wide 2-lane asphalt highway
export const INF_SHOULDER_HALF_WIDTH = 7.4; // paved/gravel shoulder outer edge
export const INF_CORRIDOR_HALF_WIDTH = 28.0; // smooth engineered cut/fill blend to natural terrain
export const INF_CROSS_HALF_WIDTH = 4.2; // 8.4 m wide country crossroad asphalt
export const INF_CROSS_SHOULDER_WIDTH = 6.4; // shoulder outer edge on side roads
export const INF_CROSS_CORRIDOR_WIDTH = 30.0; // wide smooth embankment blend to natural terrain
export const INF_CROSS_LENGTH = 440; // how far each spur extends from the highway centerline
export const INF_JUNCTION_SPACING = 440; // ~440 m between 3-way & 4-way intersections
export const INF_WATER_LEVEL_Y = -5.5; // alpine valley stream/lake floor level

export type IntersectionKind = '4way' | '3way-left' | '3way-right';

export interface RoadIntersection {
  id: number;
  kind: IntersectionKind;
  name: string;
  z: number;
  cx: number;
  elevation: number;
  dirX: number; // unit vector pointing left (+X side) of main highway
  dirZ: number;
  fwdX: number; // unit main highway tangent (+Z travel)
  fwdZ: number;
  hasLeft: boolean; // +dir side
  hasRight: boolean; // -dir side
  curveAmp: number;
  curvePhase: number;
  gradeSlope: number; // gentle country road slope away from junction
}

const CROSSROAD_NAMES = [
  'PINE RIDGE RD',
  'CEDAR CREEK',
  'ELK PASS RD',
  'TIMBERLINE WAY',
  'MAPLE HOLLOW',
  'ALDER GROVE',
  'SUMMIT VIEW',
  'FERN VALLEY RD',
];

export type InfiniteBiome = 'MEADOW' | 'FOREST' | 'ALPINE';
export type InfiniteSurfaceKind = 'ASPHALT' | 'SHOULDER' | 'OFF-ROAD' | 'ROCK' | 'WATER';

export interface InfiniteSurfaceSample {
  height: number;
  gripMultiplier: number;
}

export interface InfiniteLiveInfo {
  altitudeM: number;
  gradePct: number;
  biome: InfiniteBiome;
  surface: InfiniteSurfaceKind;
  distanceMiles: number;
  headingDeg: number;
  compass: string;
  activeChunks: number;
  seed: number;
}

export interface RoadSlice {
  z: number;
  cx: number;
  dxDz: number;
  d2xDz2: number;
  elevation: number;
  grade: number;
  bankSlope: number; // dy per meter of +X (left/right superelevation)
  curvature: number; // signed 1/R
  tangentLen: number; // sqrt(1 + dxDz^2)
  nx: number; // unit left/right normal X pointing +X side
  nz: number; // unit normal Z
  needsGuardLeft: boolean;
  needsGuardRight: boolean;
  isDoubleYellow: boolean;
}

export interface ChunkTreeProp {
  x: number;
  y: number;
  z: number;
  scale: number;
  yaw: number;
  leanX: number;
  leanZ: number;
  tint: number; // 0..1 shade variation
}

export interface ChunkRockProp {
  x: number;
  y: number;
  z: number;
  scaleX: number;
  scaleY: number;
  scaleZ: number;
  yaw: number;
  pitch: number;
  tint: number;
}

export interface ChunkPostProp {
  x: number;
  y: number;
  z: number;
  yaw: number;
  isLeft: boolean; // +X side (white) vs -X side (amber)
}

export interface ChunkChevronProp {
  x: number;
  y: number;
  z: number;
  yaw: number;
  turnLeft: boolean;
}

export interface ChunkPoleProp {
  x: number;
  y: number;
  z: number;
  yaw: number;
}

export interface ChunkGuardrailRun {
  side: -1 | 1; // +1 left (+X), -1 right (-X)
  points: Array<{ x: number; y: number; z: number }>;
}

export interface ChunkIntersectionSign {
  x: number;
  y: number;
  z: number;
  yaw: number;
  kind: 'stop' | 'street';
  label?: string;
}

export interface ChunkPropsData {
  trees: ChunkTreeProp[];
  rocks: ChunkRockProp[];
  posts: ChunkPostProp[];
  chevrons: ChunkChevronProp[];
  poles: ChunkPoleProp[];
  guardrails: ChunkGuardrailRun[];
  signs: ChunkIntersectionSign[];
}

function clamp(v: number, lo: number, hi: number): number {
  return v < lo ? lo : v > hi ? hi : v;
}

function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * t;
}

function quintic(t: number): number {
  const c = clamp(t, 0, 1);
  return c * c * c * (c * (c * 6 - 15) + 10);
}

/** Fast deterministic integer hash -> [0, 1). */
export function hash2(ix: number, iz: number, seed: number): number {
  let h = Math.imul(ix, 374761393) + Math.imul(iz, 668265263) + Math.imul(seed, 1442695041);
  h = (h ^ (h >>> 13)) | 0;
  h = Math.imul(h, 1274126177);
  h = (h ^ (h >>> 16)) >>> 0;
  return h / 4294967296;
}

/** C2-continuous 2D value noise in [-1, 1] using quintic fade. */
export function valueNoise2D(x: number, z: number, seed: number): number {
  const ix = Math.floor(x);
  const iz = Math.floor(z);
  const fx = x - ix;
  const fz = z - iz;
  const ux = fx * fx * fx * (fx * (fx * 6 - 15) + 10);
  const uz = fz * fz * fz * (fz * (fz * 6 - 15) + 10);

  const a = hash2(ix, iz, seed) * 2 - 1;
  const b = hash2(ix + 1, iz, seed) * 2 - 1;
  const c = hash2(ix, iz + 1, seed) * 2 - 1;
  const d = hash2(ix + 1, iz + 1, seed) * 2 - 1;

  return lerp(lerp(a, b, ux), lerp(c, d, ux), uz);
}

/** Smooth multi-octave FBM noise in roughly [-1, 1]. */
export function fbm2D(x: number, z: number, seed: number, octaves = 4): number {
  let sum = 0;
  let amp = 0.5;
  let freq = 1;
  let norm = 0;
  for (let i = 0; i < octaves; i++) {
    sum += amp * valueNoise2D(x * freq, z * freq, seed + i * 97);
    norm += amp;
    amp *= 0.5;
    freq *= 2.03;
  }
  return sum / Math.max(1e-6, norm);
}

/** Smooth ridged noise for dramatic distant mountain peaks in [0, 1]. */
export function ridged2D(x: number, z: number, seed: number, octaves = 3): number {
  let sum = 0;
  let amp = 0.55;
  let freq = 1;
  let norm = 0;
  for (let i = 0; i < octaves; i++) {
    const n = 1 - Math.abs(valueNoise2D(x * freq, z * freq, seed + 511 + i * 131));
    sum += amp * n * n;
    norm += amp;
    amp *= 0.48;
    freq *= 2.08;
  }
  return sum / Math.max(1e-6, norm);
}

function seededPhase(seed: number, idx: number): number {
  return hash2(idx, seed, seed + 17) * Math.PI * 2;
}

export class InfiniteWorldMath {
  public readonly seed: number;
  private readonly ph1: number;
  private readonly ph2: number;
  private readonly ph3: number;
  private readonly ph4: number;
  private readonly ep1: number;
  private readonly ep2: number;
  private readonly ep3: number;
  private readonly spawnOffsetX: number;
  private readonly spawnOffsetY: number;

  // Per-call harmonic parameters for smooth, natural scenic highway curves
  private readonly w1 = 0.0029;
  private readonly a1 = 155;
  private readonly w2 = 0.0071;
  private readonly a2 = 58;
  private readonly w3 = 0.0155;
  private readonly a3 = 18;
  private readonly w4 = 0.00125;
  private readonly a4 = 240;

  private readonly ew1 = 0.0018;
  private readonly ea1 = 22;
  private readonly ew2 = 0.0046;
  private readonly ea2 = 7.5;
  private readonly ew3 = 0.0095;
  private readonly ea3 = 2.2;

  constructor(seed = 2027) {
    this.seed = seed | 0;
    this.ph1 = seededPhase(this.seed, 1);
    this.ph2 = seededPhase(this.seed, 2);
    this.ph3 = seededPhase(this.seed, 3);
    this.ph4 = seededPhase(this.seed, 4);
    this.ep1 = seededPhase(this.seed, 11);
    this.ep2 = seededPhase(this.seed, 12);
    this.ep3 = seededPhase(this.seed, 13);

    // Anchor spawn (0, 0) nicely at world origin (0, 0, 0) with gentle zeroed offset
    this.spawnOffsetX =
      this.a1 * Math.sin(this.ph1) +
      this.a2 * Math.sin(this.ph2) +
      this.a3 * Math.sin(this.ph3) +
      this.a4 * Math.sin(this.ph4);
    this.spawnOffsetY =
      this.ea1 * Math.sin(this.ep1) +
      this.ea2 * Math.sin(this.ep2) +
      this.ea3 * Math.sin(this.ep3);
  }

  /** Highway centerline world X as a C-infinity smooth function of world Z. */
  public roadCenterX(z: number): number {
    return (
      this.a1 * Math.sin(this.w1 * z + this.ph1) +
      this.a2 * Math.sin(this.w2 * z + this.ph2) +
      this.a3 * Math.sin(this.w3 * z + this.ph3) +
      this.a4 * Math.sin(this.w4 * z + this.ph4) -
      this.spawnOffsetX
    );
  }

  public roadDxDz(z: number): number {
    return (
      this.a1 * this.w1 * Math.cos(this.w1 * z + this.ph1) +
      this.a2 * this.w2 * Math.cos(this.w2 * z + this.ph2) +
      this.a3 * this.w3 * Math.cos(this.w3 * z + this.ph3) +
      this.a4 * this.w4 * Math.cos(this.w4 * z + this.ph4)
    );
  }

  public roadD2xDz2(z: number): number {
    return (
      -this.a1 * this.w1 * this.w1 * Math.sin(this.w1 * z + this.ph1) -
      this.a2 * this.w2 * this.w2 * Math.sin(this.w2 * z + this.ph2) -
      this.a3 * this.w3 * this.w3 * Math.sin(this.w3 * z + this.ph3) -
      this.a4 * this.w4 * this.w4 * Math.sin(this.w4 * z + this.ph4)
    );
  }

  /** Smooth rolling highway centerline elevation (keeps >= +0.8 m above water basin). */
  public roadElevation(z: number): number {
    const raw =
      this.ea1 * Math.sin(this.ew1 * z + this.ep1) +
      this.ea2 * Math.sin(this.ew2 * z + this.ep2) +
      this.ea3 * Math.sin(this.ew3 * z + this.ep3) -
      this.spawnOffsetY;
    // C-infinity smooth soft-floor keeps highway gracefully above alpine valley water basins
    const floorY = INF_WATER_LEVEL_Y + 4.0;
    const k = 4.0;
    const diff = raw - floorY;
    return floorY + 0.5 * (diff + Math.sqrt(diff * diff + k * k));
  }

  public roadGrade(z: number): number {
    const h0 = this.roadElevation(z - 1.0);
    const h1 = this.roadElevation(z + 1.0);
    const ds = 2.0 * Math.hypot(1, this.roadDxDz(z));
    return (h1 - h0) / ds;
  }

  /** Natural un-graded terrain height before highway corridor carving/filling. */
  public naturalHeight(x: number, z: number): number {
    const macro = fbm2D(x * 0.0014, z * 0.0014, this.seed + 101, 4);
    const rolling = fbm2D(x * 0.0046, z * 0.0046, this.seed + 223, 3);
    const detail = fbm2D(x * 0.017, z * 0.017, this.seed + 347, 2);
    const ridge = ridged2D(x * 0.0019, z * 0.0019, this.seed + 709, 3);

    // Distance from highway valley lets majestic alpine peaks rise dramatically on either flank
    const roadDist = Math.abs(x - this.roadCenterX(z));
    const mountainEnvelope = quintic(clamp((roadDist - 52) / 240, 0, 1));
    const valleyBase = this.roadElevation(z) - 2.0;
    const baseTerrain =
      macro * 22.0 + rolling * 8.5 + detail * 1.4 + mountainEnvelope * (ridge * ridge * 135.0 + 14.0);

    // Smooth blend from highway-valley datum into boundless rolling wilderness
    const valleyBlend = quintic(clamp((roadDist - 26) / 110, 0, 1));
    const nearValley = valleyBase + rolling * 6.5 + detail * 1.1;
    return lerp(nearValley, baseTerrain + 4.0, valleyBlend);
  }

  /** Broad smoothed terrain elevation sampled for roadbeds so crossroads climb hills instead of cutting canyons. */
  private crossroadHillHeight(x: number, z: number, dirX: number, dirZ: number): number {
    const h0 = this.naturalHeight(x, z);
    const h1 = this.naturalHeight(x + dirX * 26, z + dirZ * 26);
    const h2 = this.naturalHeight(x - dirX * 26, z - dirZ * 26);
    const h3 = this.naturalHeight(x + dirX * 52, z + dirZ * 52);
    const h4 = this.naturalHeight(x - dirX * 52, z - dirZ * 52);
    const smooth = (h0 * 2 + h1 + h2 + h3 * 0.5 + h4 * 0.5) / 5.0;
    return Math.max(INF_WATER_LEVEL_Y + 2.4, smooth + 0.35);
  }

  /** Macro climate factor in [0, 1] steering meadows -> pine forests -> alpine ridges. */
  public getBiomeFactor(x: number, z: number): number {
    const n = fbm2D(x * 0.00075, z * 0.00075, this.seed + 919, 3);
    return clamp(n * 0.65 + 0.5, 0, 1);
  }

  public getBiomeAt(x: number, z: number, height: number): InfiniteBiome {
    if (height > 46) return 'ALPINE';
    const b = this.getBiomeFactor(x, z);
    if (height > 20 || b > 0.44) return 'FOREST';
    return 'MEADOW';
  }

  /**
   * Approximate perpendicular signed distance from world point (x, z) to the highway centerline.
   * Positive = +X side (left when traveling +Z), negative = -X side.
   */
  public signedRoadOffset(x: number, z: number): { dPerp: number; zClosest: number; dxDz: number } {
    // 4 Newton-like projection steps converge to sub-millimeter accuracy along all curves
    let zc = z;
    for (let i = 0; i < 4; i++) {
      const rx = this.roadCenterX(zc);
      const slope = this.roadDxDz(zc);
      const num = (x - rx) * slope + (z - zc);
      const den = slope * slope + 1;
      zc += clamp(num / den, -40, 40);
    }
    const rx = this.roadCenterX(zc);
    const slope = this.roadDxDz(zc);
    const dx = x - rx;
    const dz = z - zc;
    const dist = Math.hypot(dx, dz);
    const cross = dx - slope * dz;
    const dPerp = cross >= 0 ? dist : -dist;
    return { dPerp, zClosest: zc, dxDz: slope };
  }

  /** Full geometric road slice at centerline Z for ribbon mesh, guardrails, and chevrons. */
  public getRoadSlice(z: number): RoadSlice {
    const cx = this.roadCenterX(z);
    const dxDz = this.roadDxDz(z);
    const d2xDz2 = this.roadD2xDz2(z);
    const tangentLen = Math.hypot(1, dxDz);
    const curvature = d2xDz2 / (tangentLen * tangentLen * tangentLen);
    const elevation = this.roadElevation(z);
    const grade = this.roadGrade(z);

    // Subtle realistic superelevation banking into curves (capped at ~5.5 deg)
    const bankSlope = clamp(-curvature * 14.5, -0.096, 0.096);

    const nx = 1 / tangentLen;
    const nz = -dxDz / tangentLen;

    const nearJunc = this.isNearJunction(z, 26);
    const offDist = 14.0;
    const natL = this.naturalHeight(cx + nx * offDist, z + nz * offDist);
    const natR = this.naturalHeight(cx - nx * offDist, z - nz * offDist);
    const needsGuardLeft =
      !nearJunc &&
      (elevation - natL > 3.6 || (Math.abs(curvature) > 0.0042 && curvature < 0 && elevation - natL > 1.8));
    const needsGuardRight =
      !nearJunc &&
      (elevation - natR > 3.6 || (Math.abs(curvature) > 0.0042 && curvature > 0 && elevation - natR > 1.8));
    const isDoubleYellow = !nearJunc && (Math.abs(curvature) > 0.0028 || Math.abs(grade) > 0.048);

    return {
      z,
      cx,
      dxDz,
      d2xDz2,
      elevation,
      grade,
      bankSlope,
      curvature,
      tangentLen,
      nx,
      nz,
      needsGuardLeft,
      needsGuardRight,
      isDoubleYellow,
    };
  }

  /** Deterministic 3-way (T-junction) or 4-way intersection indexed by integer slot id. */
  public getIntersectionById(id: number): RoadIntersection | null {
    // Keep spawn zone (id === 0) wide open straightaway so launch view is clean
    if (id === 0) return null;
    const jitter = (hash2(id, 401, this.seed) - 0.5) * 90;
    const z = id * INF_JUNCTION_SPACING + jitter;
    const cx = this.roadCenterX(z);
    const dxDz = this.roadDxDz(z);
    const tLen = Math.hypot(1, dxDz);
    const fwdX = dxDz / tLen;
    const fwdZ = 1 / tLen;
    const dirX = 1 / tLen;
    const dirZ = -dxDz / tLen;
    const elevation = this.roadElevation(z);

    const kHash = hash2(id, 409, this.seed);
    const kind: IntersectionKind =
      kHash < 0.42 ? '4way' : kHash < 0.71 ? '3way-left' : '3way-right';
    const nameIdx = Math.floor(hash2(id, 419, this.seed) * CROSSROAD_NAMES.length) % CROSSROAD_NAMES.length;
    return {
      id,
      kind,
      name: CROSSROAD_NAMES[nameIdx],
      z,
      cx,
      elevation,
      dirX,
      dirZ,
      fwdX,
      fwdZ,
      hasLeft: kind === '4way' || kind === '3way-left',
      hasRight: kind === '4way' || kind === '3way-right',
      curveAmp: (hash2(id, 421, this.seed) - 0.5) * 34,
      curvePhase: hash2(id, 431, this.seed) * Math.PI * 2,
      gradeSlope: (hash2(id, 433, this.seed) - 0.5) * 0.036,
    };
  }

  /** Return all intersections whose Z lies within [zMin, zMax]. */
  public getIntersectionsInRange(zMin: number, zMax: number): RoadIntersection[] {
    const out: RoadIntersection[] = [];
    const id0 = Math.floor((zMin - 60) / INF_JUNCTION_SPACING);
    const id1 = Math.ceil((zMax + 60) / INF_JUNCTION_SPACING);
    for (let id = id0; id <= id1; id++) {
      const j = this.getIntersectionById(id);
      if (j && j.z >= zMin - 60 && j.z <= zMax + 60) out.push(j);
    }
    return out;
  }

  public isNearJunction(z: number, padM: number): boolean {
    const id = Math.round(z / INF_JUNCTION_SPACING);
    for (let d = -1; d <= 1; d++) {
      const j = this.getIntersectionById(id + d);
      if (j && Math.abs(z - j.z) < padM) return true;
    }
    return false;
  }

  /** Crossroad centerline point at signed distance s — hugs the real hillside elevation with zero canyon cuts. */
  public crossroadPoint(j: RoadIntersection, s: number): { x: number; y: number; z: number; perpOff: number } {
    const absS = Math.abs(s);
    const blend = quintic(clamp((absS - 28) / 70, 0, 1));
    const perpOff = j.curveAmp * Math.sin(s * 0.0085 + j.curvePhase) * blend;
    const x = j.cx + j.dirX * s + j.fwdX * perpOff;
    const z = j.z + j.dirZ * s + j.fwdZ * perpOff;
    // Follow actual smoothed terrain height so side roads climb over ridges & hills naturally
    const elevBlend = quintic(clamp((absS - 18) / 75, 0, 1));
    const hillY = this.crossroadHillHeight(x, z, j.dirX, j.dirZ);
    const y = lerp(j.elevation, hillY, elevBlend);
    return { x, y, z, perpOff };
  }

  /** Distance & profile to the closest active crossroad arm (null if none within corridor). */
  private sampleCrossroad(
    x: number,
    z: number,
  ): { absDist: number; roadY: number; junction: RoadIntersection } | null {
    const baseId = Math.round(z / INF_JUNCTION_SPACING);
    let best: { absDist: number; roadY: number; junction: RoadIntersection } | null = null;
    for (let d = -1; d <= 1; d++) {
      const j = this.getIntersectionById(baseId + d);
      if (!j) continue;
      const rx = x - j.cx;
      const rz = z - j.z;
      const s = rx * j.dirX + rz * j.dirZ;
      if (s > INF_CROSS_LENGTH + INF_CROSS_CORRIDOR_WIDTH || s < -(INF_CROSS_LENGTH + INF_CROSS_CORRIDOR_WIDTH)) {
        continue;
      }
      if (s > 10 && !j.hasLeft) continue;
      if (s < -10 && !j.hasRight) continue;
      // Fast reject outside Z band
      const tRaw = rx * j.fwdX + rz * j.fwdZ;
      if (Math.abs(tRaw) > Math.abs(j.curveAmp) + INF_CROSS_CORRIDOR_WIDTH + 6) continue;

      const cp = this.crossroadPoint(j, clamp(s, j.hasRight ? -INF_CROSS_LENGTH : 0, j.hasLeft ? INF_CROSS_LENGTH : 0));
      const dx = x - cp.x;
      const dz = z - cp.z;
      const absDist = Math.hypot(dx, dz);
      // Add smooth tip cap beyond end of spur road
      if (absDist < INF_CROSS_CORRIDOR_WIDTH && (best === null || absDist < best.absDist)) {
        const crown = -0.012 * Math.min(absDist, INF_CROSS_HALF_WIDTH);
        best = { absDist, roadY: cp.y + crown, junction: j };
      }
    }
    return best;
  }

  /** Exact physical & visual ground height at any world (x, z), seamlessly joining highway & intersections. */
  public sampleHeight(
    x: number,
    z: number,
  ): {
    height: number;
    absDist: number;
    dPerp: number;
    zClosest: number;
    roadElev: number;
    surfaceType: 'asphalt' | 'shoulder' | 'terrain';
  } {
    const { dPerp, zClosest, dxDz } = this.signedRoadOffset(x, z);
    const absDist = Math.abs(dPerp);
    const roadElev = this.roadElevation(zClosest);

    const d2 = this.roadD2xDz2(zClosest);
    const tLen = Math.hypot(1, dxDz);
    const curvature = d2 / (tLen * tLen * tLen);
    const bankSlope = clamp(-curvature * 14.5, -0.096, 0.096);
    const nearJunc = this.isNearJunction(zClosest, 26);
    const effBank = nearJunc ? 0 : bankSlope;
    const crown = nearJunc ? 0 : -0.014 * Math.min(absDist, INF_ROAD_HALF_WIDTH);
    const mainRoadY =
      roadElev + crown + clamp(dPerp, -INF_SHOULDER_HALF_WIDTH, INF_SHOULDER_HALF_WIDTH) * effBank;

    const cross = this.sampleCrossroad(x, z);

    // Combine main highway and crossroad surface flags
    let surfaceType: 'asphalt' | 'shoulder' | 'terrain' = 'terrain';
    if (absDist <= INF_ROAD_HALF_WIDTH || (cross && cross.absDist <= INF_CROSS_HALF_WIDTH)) {
      surfaceType = 'asphalt';
    } else if (
      absDist <= INF_SHOULDER_HALF_WIDTH ||
      (cross && cross.absDist <= INF_CROSS_SHOULDER_WIDTH)
    ) {
      surfaceType = 'shoulder';
    }

    // Fast path outside both corridors
    if (absDist >= INF_CORRIDOR_HALF_WIDTH && !cross) {
      return { height: this.naturalHeight(x, z), absDist, dPerp, zClosest, roadElev, surfaceType };
    }

    const natY = this.naturalHeight(x, z);

    // Main highway blended height
    let mainH = natY;
    if (absDist <= INF_SHOULDER_HALF_WIDTH) {
      mainH = mainRoadY;
    } else if (absDist < INF_CORRIDOR_HALF_WIDTH) {
      const t = quintic((absDist - INF_SHOULDER_HALF_WIDTH) / (INF_CORRIDOR_HALF_WIDTH - INF_SHOULDER_HALF_WIDTH));
      mainH = lerp(mainRoadY, natY, t);
    }

    if (!cross) {
      return { height: mainH, absDist, dPerp, zClosest, roadElev, surfaceType };
    }

    // Crossroad blended height
    let crossH = natY;
    if (cross.absDist <= INF_CROSS_SHOULDER_WIDTH) {
      crossH = cross.roadY;
    } else {
      const ct = quintic(
        (cross.absDist - INF_CROSS_SHOULDER_WIDTH) / (INF_CROSS_CORRIDOR_WIDTH - INF_CROSS_SHOULDER_WIDTH),
      );
      crossH = lerp(cross.roadY, natY, ct);
    }

    // Smoothly favor whichever roadbed is closer inside the junction overlap
    let height: number;
    if (absDist <= INF_SHOULDER_HALF_WIDTH && cross.absDist <= INF_CROSS_SHOULDER_WIDTH) {
      const blend = quintic(clamp(absDist / INF_SHOULDER_HALF_WIDTH, 0, 1));
      height = lerp(mainRoadY, cross.roadY, blend * 0.25);
    } else if (absDist <= INF_SHOULDER_HALF_WIDTH) {
      height = mainRoadY;
    } else if (cross.absDist <= INF_CROSS_SHOULDER_WIDTH) {
      height = cross.roadY;
    } else {
      const wMain = 1 - clamp((absDist - INF_SHOULDER_HALF_WIDTH) / (INF_CORRIDOR_HALF_WIDTH - INF_SHOULDER_HALF_WIDTH), 0, 1);
      const wCross = 1 - clamp((cross.absDist - INF_CROSS_SHOULDER_WIDTH) / (INF_CROSS_CORRIDOR_WIDTH - INF_CROSS_SHOULDER_WIDTH), 0, 1);
      height = wMain >= wCross ? mainH : crossH;
    }

    return { height, absDist: Math.min(absDist, cross.absDist), dPerp, zClosest, roadElev, surfaceType };
  }

  /** Terrain mesh height slightly recessed under BOTH highway and crossroad ribbons to prevent z-fighting. */
  public terrainMeshHeight(x: number, z: number): number {
    const s = this.sampleHeight(x, z);
    if (s.surfaceType === 'asphalt') return s.height - 0.16;
    if (s.surfaceType === 'shoulder') return s.height - 0.12;
    if (s.absDist < INF_SHOULDER_HALF_WIDTH + 4.5) {
      const f = quintic((s.absDist - INF_SHOULDER_HALF_WIDTH) / 4.5);
      return s.height - 0.12 * (1 - f);
    }
    return s.height;
  }

  /** Terrain slope magnitude (dh/ds) for rock coloring and tree placement filtering. */
  public terrainSlope(x: number, z: number): number {
    const hL = this.sampleHeight(x - 1.5, z).height;
    const hR = this.sampleHeight(x + 1.5, z).height;
    const hD = this.sampleHeight(x, z - 1.5).height;
    const hU = this.sampleHeight(x, z + 1.5).height;
    return Math.hypot((hR - hL) / 3.0, (hU - hD) / 3.0);
  }

  public getSurfaceKind(x: number, z: number): InfiniteSurfaceKind {
    const s = this.sampleHeight(x, z);
    if (s.surfaceType === 'asphalt') return 'ASPHALT';
    if (s.surfaceType === 'shoulder') return 'SHOULDER';
    if (s.height < INF_WATER_LEVEL_Y + 0.15) return 'WATER';
    if (this.terrainSlope(x, z) > 0.42 || s.height > 48) return 'ROCK';
    return 'OFF-ROAD';
  }

  /** Physics SurfaceQuery compatible directly with VehicleDynamics.step(). */
  public readonly getSurface = (worldX: number, worldZ: number): InfiniteSurfaceSample => {
    const s = this.sampleHeight(worldX, worldZ);
    if (s.surfaceType === 'asphalt') {
      return { height: s.height, gripMultiplier: 1.0 };
    }
    if (s.surfaceType === 'shoulder') {
      return { height: s.height, gripMultiplier: 0.78 };
    }
    if (s.height < INF_WATER_LEVEL_Y + 0.15) {
      return { height: Math.max(s.height, INF_WATER_LEVEL_Y - 0.65), gripMultiplier: 0.4 };
    }
    const slope = this.terrainSlope(worldX, worldZ);
    const grip = slope > 0.42 ? 0.48 : 0.62;
    return { height: s.height, gripMultiplier: grip };
  };

  /** Spawn pose on the highway facing +Z (smooth straightaway near origin). */
  public get spawnPose(): { x: number; y: number; z: number; yaw: number } {
    const x = this.roadCenterX(0);
    const dxDz = this.roadDxDz(0);
    const yaw = Math.atan2(dxDz, 1);
    const y = this.sampleHeight(x, 0).height;
    return { x, y, z: 0, yaw };
  }

  /** Heading & telemetry metadata for the sleek Infinite Open World HUD banner. */
  public getLiveInfo(
    x: number,
    y: number,
    z: number,
    yaw: number,
    distanceMeters: number,
    activeChunks: number,
  ): InfiniteLiveInfo {
    const hF = this.sampleHeight(x + Math.sin(yaw) * 1.5, z + Math.cos(yaw) * 1.5).height;
    const hB = this.sampleHeight(x - Math.sin(yaw) * 1.5, z - Math.cos(yaw) * 1.5).height;
    const gradePct = ((hF - hB) / 3.0) * 100;
    const headingDeg = ((yaw * (180 / Math.PI)) % 360 + 360) % 360;
    const dirs = ['N', 'NE', 'E', 'SE', 'S', 'SW', 'W', 'NW'];
    const compass = dirs[Math.round(headingDeg / 45) % 8];

    return {
      altitudeM: y,
      gradePct,
      biome: this.getBiomeAt(x, z, y),
      surface: this.getSurfaceKind(x, z),
      distanceMiles: distanceMeters / 1609.344,
      headingDeg,
      compass,
      activeChunks,
      seed: this.seed,
    };
  }

  /** Deterministic props generated strictly inside chunk (cx, cz). */
  public generateChunkProps(cx: number, cz: number): ChunkPropsData {
    const x0 = cx * INF_CHUNK_SIZE;
    const z0 = cz * INF_CHUNK_SIZE;
    const x1 = x0 + INF_CHUNK_SIZE;
    const z1 = z0 + INF_CHUNK_SIZE;

    const trees: ChunkTreeProp[] = [];
    const rocks: ChunkRockProp[] = [];
    const posts: ChunkPostProp[] = [];
    const chevrons: ChunkChevronProp[] = [];
    const poles: ChunkPoleProp[] = [];
    const guardrails: ChunkGuardrailRun[] = [];
    const signs: ChunkIntersectionSign[] = [];

    const chunkSeed = this.seed + Math.imul(cx, 73856093) ^ Math.imul(cz, 19349663);

    // 1. Conifer / Pine Trees (denser in forest biome, sparse in meadows, absent above treeline/water)
    const treeCandidates = 34;
    for (let i = 0; i < treeCandidates; i++) {
      const rx = hash2(i, 1, chunkSeed);
      const rz = hash2(i, 2, chunkSeed);
      const wx = x0 + rx * INF_CHUNK_SIZE;
      const wz = z0 + rz * INF_CHUNK_SIZE;
      const s = this.sampleHeight(wx, wz);
      if (s.absDist < INF_SHOULDER_HALF_WIDTH + 6.5) continue;
      if (s.height < INF_WATER_LEVEL_Y + 0.6 || s.height > 62) continue;

      const slope = this.terrainSlope(wx, wz);
      if (slope > 0.56) continue;

      const biome = this.getBiomeAt(wx, wz, s.height);
      const density = biome === 'FOREST' ? 0.92 : biome === 'MEADOW' ? 0.30 : 0.22;
      if (hash2(i, 3, chunkSeed) > density) continue;

      const scaleBase = biome === 'ALPINE' ? 0.65 : 0.85;
      const scale = scaleBase + hash2(i, 4, chunkSeed) * 1.15;
      trees.push({
        x: wx,
        y: s.height - 0.18,
        z: wz,
        scale,
        yaw: hash2(i, 5, chunkSeed) * Math.PI * 2,
        leanX: (hash2(i, 6, chunkSeed) - 0.5) * 0.08,
        leanZ: (hash2(i, 7, chunkSeed) - 0.5) * 0.08,
        tint: hash2(i, 8, chunkSeed),
      });
    }

    // 2. Granite Boulders / Outcrops (natural scatter on hillsides, road cuts, and alpine ridges)
    const rockCandidates = 14;
    for (let i = 0; i < rockCandidates; i++) {
      const wx = x0 + hash2(i, 21, chunkSeed) * INF_CHUNK_SIZE;
      const wz = z0 + hash2(i, 22, chunkSeed) * INF_CHUNK_SIZE;
      const s = this.sampleHeight(wx, wz);
      if (s.absDist < INF_SHOULDER_HALF_WIDTH + 3.2) continue;
      const slope = this.terrainSlope(wx, wz);
      const nearCut = s.absDist < INF_CORRIDOR_HALF_WIDTH;
      if (!nearCut && slope < 0.22 && s.height < 28 && hash2(i, 23, chunkSeed) > 0.28) continue;

      const sz = 0.65 + hash2(i, 24, chunkSeed) * 2.4;
      rocks.push({
        x: wx,
        y: s.height - sz * 0.28,
        z: wz,
        scaleX: sz * (0.85 + hash2(i, 25, chunkSeed) * 0.6),
        scaleY: sz * (0.55 + hash2(i, 26, chunkSeed) * 0.5),
        scaleZ: sz * (0.85 + hash2(i, 27, chunkSeed) * 0.6),
        yaw: hash2(i, 28, chunkSeed) * Math.PI * 2,
        pitch: (hash2(i, 29, chunkSeed) - 0.5) * 0.35,
        tint: hash2(i, 30, chunkSeed),
      });
    }

    // 3. Highway-anchored props (delineator posts, chevron curve signs, utility poles, guardrails)
    const zStartIdx = Math.floor(z0 / 8) * 8;
    const zEndIdx = Math.ceil(z1 / 8) * 8;
    let guardLeftRun: Array<{ x: number; y: number; z: number }> = [];
    let guardRightRun: Array<{ x: number; y: number; z: number }> = [];

    const flushRun = (side: -1 | 1, run: Array<{ x: number; y: number; z: number }>) => {
      if (run.length >= 2) guardrails.push({ side, points: run });
    };

    for (let z = zStartIdx; z <= zEndIdx; z += 8) {
      const sl = this.getRoadSlice(z);
      const inChunkX = sl.cx >= x0 - 10 && sl.cx <= x1 + 10;
      const inChunkZ = z >= z0 && z < z1;
      const roadYaw = Math.atan2(sl.dxDz, 1);

      // Guardrail runs (span across chunk boundaries cleanly by checking x0..x1 + margin)
      if (inChunkX) {
        if (sl.needsGuardLeft) {
          const lx = sl.cx + sl.nx * (INF_SHOULDER_HALF_WIDTH - 0.75);
          const lz = z + sl.nz * (INF_SHOULDER_HALF_WIDTH - 0.75);
          const ly = this.sampleHeight(lx, lz).height;
          guardLeftRun.push({ x: lx, y: ly, z: lz });
        } else if (guardLeftRun.length > 0) {
          flushRun(1, guardLeftRun);
          guardLeftRun = [];
        }

        if (sl.needsGuardRight) {
          const rx = sl.cx - sl.nx * (INF_SHOULDER_HALF_WIDTH - 0.75);
          const rz = z - sl.nz * (INF_SHOULDER_HALF_WIDTH - 0.75);
          const ry = this.sampleHeight(rx, rz).height;
          guardRightRun.push({ x: rx, y: ry, z: rz });
        } else if (guardRightRun.length > 0) {
          flushRun(-1, guardRightRun);
          guardRightRun = [];
        }
      }

      if (!inChunkX || !inChunkZ) continue;

      // Delineator reflector posts every 48 m along both shoulders (skip inside junctions)
      if (((z % 48) + 48) % 48 === 0 && !this.isNearJunction(z, 18)) {
        for (const side of [1, -1] as const) {
          const px = sl.cx + sl.nx * side * (INF_SHOULDER_HALF_WIDTH - 0.35);
          const pz = z + sl.nz * side * (INF_SHOULDER_HALF_WIDTH - 0.35);
          const py = this.sampleHeight(px, pz).height;
          posts.push({ x: px, y: py, z: pz, yaw: roadYaw, isLeft: side === 1 });
        }
      }

      // Curve warning chevron signs on outer edge of sharper sweepers every 40 m
      if (((z % 40) + 40) % 40 === 0 && Math.abs(sl.curvature) > 0.0044 && !this.isNearJunction(z, 22)) {
        const turnLeft = sl.curvature > 0;
        const outerSide = turnLeft ? -1 : 1;
        const sx = sl.cx + sl.nx * outerSide * (INF_SHOULDER_HALF_WIDTH + 0.9);
        const sz = z + sl.nz * outerSide * (INF_SHOULDER_HALF_WIDTH + 0.9);
        const sy = this.sampleHeight(sx, sz).height;
        chevrons.push({ x: sx, y: sy, z: sz, yaw: roadYaw, turnLeft });
      }

      // Rural highway timber utility poles marching along the right verge every 88 m
      if (((z % 88) + 88) % 88 === 0 && !this.isNearJunction(z, 20)) {
        const side = -1;
        const ux = sl.cx + sl.nx * side * (INF_SHOULDER_HALF_WIDTH + 6.8);
        const uz = z + sl.nz * side * (INF_SHOULDER_HALF_WIDTH + 6.8);
        const uy = this.sampleHeight(ux, uz).height;
        if (uy > INF_WATER_LEVEL_Y + 0.8) {
          poles.push({ x: ux, y: uy, z: uz, yaw: roadYaw });
        }
      }
    }
    flushRun(1, guardLeftRun);
    flushRun(-1, guardRightRun);

    // 4. Intersection STOP signs & green street-name signposts for junctions owned by this chunk
    for (const j of this.getIntersectionsInRange(z0, z1)) {
      if (j.cx < x0 || j.cx >= x1 || j.z < z0 || j.z >= z1) continue;
      const roadYaw = Math.atan2(j.fwdX, j.fwdZ);
      if (j.hasLeft) {
        const sx = j.cx + j.dirX * (INF_SHOULDER_HALF_WIDTH + 2.4) + j.fwdX * (INF_CROSS_HALF_WIDTH + 1.8);
        const sz = j.z + j.dirZ * (INF_SHOULDER_HALF_WIDTH + 2.4) + j.fwdZ * (INF_CROSS_HALF_WIDTH + 1.8);
        signs.push({
          x: sx,
          y: this.sampleHeight(sx, sz).height,
          z: sz,
          yaw: Math.atan2(j.dirX, j.dirZ),
          kind: 'stop',
        });
      }
      if (j.hasRight) {
        const sx = j.cx - j.dirX * (INF_SHOULDER_HALF_WIDTH + 2.4) - j.fwdX * (INF_CROSS_HALF_WIDTH + 1.8);
        const sz = j.z - j.dirZ * (INF_SHOULDER_HALF_WIDTH + 2.4) - j.fwdZ * (INF_CROSS_HALF_WIDTH + 1.8);
        signs.push({
          x: sx,
          y: this.sampleHeight(sx, sz).height,
          z: sz,
          yaw: Math.atan2(-j.dirX, -j.dirZ),
          kind: 'stop',
        });
      }
      // Green crossroad street-name signpost facing approaching +Z highway drivers
      const gx = j.cx - j.dirX * (INF_SHOULDER_HALF_WIDTH + 1.6) + j.fwdX * (INF_CROSS_HALF_WIDTH + 2.6);
      const gz = j.z - j.dirZ * (INF_SHOULDER_HALF_WIDTH + 1.6) + j.fwdZ * (INF_CROSS_HALF_WIDTH + 2.6);
      signs.push({
        x: gx,
        y: this.sampleHeight(gx, gz).height,
        z: gz,
        yaw: roadYaw + Math.PI,
        kind: 'street',
        label: j.name,
      });
    }

    return { trees, rocks, posts, chevrons, poles, guardrails, signs };
  }
}
