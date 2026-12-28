import type { SurfaceSample, WallConstraint } from '../vehicle/VehicleDynamics.ts';

export interface MountainPoint {
  x: number;
  y: number;
  z: number;
  s: number; // cumulative arc length (m)
  tx: number; // unit tangent (forward along loop)
  tz: number;
  nx: number; // unit horizontal LEFT normal (+X when heading +Z)
  nz: number;
  grade: number; // dy / ds
  bankRad: number; // +left side higher (matches VehicleDynamics roadRoll sign convention!)
  curvature: number; // signed rad/m (+left turn, -right turn)
  inTunnel: boolean;
  tunnelId: number; // -1 if open air
  /** Which horizontal side faces downhill/valley: +1 = left, -1 = right, 0 = neither/flat */
  cliffSide: -1 | 0 | 1;
  /** True if outer cliffside guardrail exists at this sample */
  hasGuardrailLeft: boolean;
  hasGuardrailRight: boolean;
  /** True if uphill rock cut wall hugs this side */
  hasRockWallLeft: boolean;
  hasRockWallRight: boolean;
}

export interface TunnelSpan {
  id: number;
  name: string;
  startS: number;
  endS: number;
  startIdx: number;
  endIdx: number;
  lengthM: number;
  halfWidthM: number;
  heightM: number;
}

export interface MissingGuardrailGap {
  side: 'left' | 'right';
  startS: number;
  endS: number;
  startIdx: number;
  endIdx: number;
}

export interface MountainTrackData {
  seed: number;
  points: MountainPoint[];
  totalLengthM: number;
  minElevationM: number;
  maxElevationM: number;
  maxAbsGrade: number;
  tunnels: TunnelSpan[];
  missingGuardrails: MissingGuardrailGap[];
  spawnPose: { x: number; y: number; z: number; yaw: number };
  bounds: { minX: number; maxX: number; minZ: number; maxZ: number };
  sampleTerrainHeight: (x: number, z: number) => number;
  sampleSurface: (x: number, z: number) => SurfaceSample;
  wallConstraint: WallConstraint;
  findNearest: (x: number, z: number) => {
    idx: number;
    t: number;
    distSq: number;
    lateral: number; // +left, -right
    roadX: number;
    roadY: number;
    roadZ: number;
    tx: number;
    tz: number;
    nx: number;
    nz: number;
    bankRad: number;
    grade: number;
    inTunnel: boolean;
    hasGuardrailLeft: boolean;
    hasGuardrailRight: boolean;
    hasRockWallLeft: boolean;
    hasRockWallRight: boolean;
  };
}

export const MOUNTAIN_ROAD = {
  halfWidth: 4.8, // 9.6 m two-lane mountain touge
  shoulderWidth: 1.5, // gravel runoff / drainage shoulder
  wallHalfWidth: 5.55, // guardrail & tunnel interior collision half-width
  tunnelHalfWidth: 5.6,
  tunnelHeight: 6.2,
  maxBankRad: (5.5 * Math.PI) / 180,
  worldHalfExtent: 560, // 1.12 km x 1.12 km alpine terrain
} as const;

function clamp(v: number, min: number, max: number): number {
  return v < min ? min : v > max ? max : v;
}

function smoothstep(edge0: number, edge1: number, x: number): number {
  const t = clamp((x - edge0) / (edge1 - edge0), 0, 1);
  return t * t * (3 - 2 * t);
}

function mulberry32(seed: number): () => number {
  let a = seed >>> 0;
  return () => {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function hash2D(ix: number, iz: number, seed: number): number {
  let n = Math.imul(ix, 374761393) + Math.imul(iz, 668265263) + Math.imul(seed, 1442695041);
  n = (n ^ (n >>> 13)) | 0;
  n = Math.imul(n, 1274126177);
  return ((n ^ (n >>> 16)) >>> 0) / 4294967296;
}

function valueNoise2D(x: number, z: number, seed: number): number {
  const ix = Math.floor(x);
  const iz = Math.floor(z);
  const fx = x - ix;
  const fz = z - iz;
  const ux = fx * fx * (3 - 2 * fx);
  const uz = fz * fz * (3 - 2 * fz);
  const a = hash2D(ix, iz, seed);
  const b = hash2D(ix + 1, iz, seed);
  const c = hash2D(ix, iz + 1, seed);
  const d = hash2D(ix + 1, iz + 1, seed);
  return a + (b - a) * ux + (c - a) * uz + (a - b - c + d) * ux * uz;
}

function fbm2D(x: number, z: number, seed: number, octaves = 4): number {
  let sum = 0;
  let amp = 0.5;
  let freq = 1;
  let norm = 0;
  for (let i = 0; i < octaves; i++) {
    sum += amp * (valueNoise2D(x * freq, z * freq, seed + i * 101) * 2 - 1);
    norm += amp;
    amp *= 0.5;
    freq *= 2.03;
  }
  return sum / norm;
}

function ridgedNoise2D(x: number, z: number, seed: number, octaves = 4): number {
  let sum = 0;
  let amp = 0.5;
  let freq = 1;
  let norm = 0;
  for (let i = 0; i < octaves; i++) {
    const n = valueNoise2D(x * freq, z * freq, seed + i * 197) * 2 - 1;
    const r = 1 - Math.abs(n);
    sum += amp * r * r;
    norm += amp;
    amp *= 0.5;
    freq *= 2.08;
  }
  return sum / norm;
}

function catmullRom(p0: number, p1: number, p2: number, p3: number, t: number): number {
  const t2 = t * t;
  const t3 = t2 * t;
  return (
    0.5 *
    (2 * p1 +
      (-p0 + p2) * t +
      (2 * p0 - 5 * p1 + 4 * p2 - p3) * t2 +
      (-p0 + 3 * p1 - 3 * p2 + p3) * t3)
  );
}

interface ControlPt {
  x: number;
  y: number;
  z: number;
}

/**
 * Hand-crafted + seed-perturbed Alpine mountain pass spine with:
 *   - Valley approach pullout (spawn heading +Z)
 *   - 5 stacked switchback hairpins climbing up the south mountain face (+118 m)
 *   - Ridge Summit Tunnel #1 bored through the central granite spur
 *   - High exposed cliffside traverse with sweeping bends & missing-guardrail gaps
 *   - Lower spur Tunnel #2 & flowing canyon descent back to the valley trailhead
 *
 * All stacked tiers maintain >= 48 m horizontal separation so nearest-segment (x, z)
 * lookups are 100% unambiguous with zero vertical self-overlap.
 */
function buildControlPoints(seed: number): ControlPt[] {
  const rng = mulberry32(seed);
  const j = (amp: number) => (rng() * 2 - 1) * amp;

  return [
    // Valley trailhead straight (flat, spawn at (0, 0, -240) heading +Z)
    { x: 0, y: 0, z: -260 },
    { x: 0, y: 0, z: -185 },
    { x: 24 + j(6), y: 5, z: -120 + j(6) },

    // Switchback Tier 1 (heading East -> Hairpin 1 left)
    { x: 108 + j(8), y: 15, z: -102 + j(6) },
    { x: 185 + j(8), y: 23, z: -92 + j(6) },
    { x: 218 + j(6), y: 28, z: -68 + j(5) }, // Hairpin 1 apex (tight left)
    { x: 182 + j(8), y: 34, z: -42 + j(5) },

    // Switchback Tier 2 (heading West -> Hairpin 2 right)
    { x: 88 + j(8), y: 42, z: -34 + j(6) },
    { x: -16 + j(8), y: 50, z: -22 + j(6) },
    { x: -102 + j(6), y: 56, z: -2 + j(5) }, // Hairpin 2 apex (tight right)
    { x: -72 + j(6), y: 63, z: 26 + j(5) },

    // Switchback Tier 3 (heading East -> Hairpin 3 left)
    { x: 32 + j(8), y: 71, z: 34 + j(6) },
    { x: 132 + j(8), y: 79, z: 42 + j(6) },
    { x: 168 + j(6), y: 85, z: 68 + j(5) }, // Hairpin 3 apex (tight left)
    { x: 132 + j(6), y: 92, z: 98 + j(5) },

    // Switchback Tier 4 (heading West -> Hairpin 4 right)
    { x: 34 + j(8), y: 101, z: 106 + j(6) },
    { x: -66 + j(8), y: 109, z: 118 + j(6) },
    { x: -112 + j(6), y: 115, z: 146 + j(5) }, // Hairpin 4 apex (tight right)
    { x: -78 + j(6), y: 121, z: 178 + j(5) },

    // Summit Ridge Approach & Tunnel #1 (bores straight through central granite ridge)
    { x: -10 + j(4), y: 125, z: 196 + j(4) },
    { x: 58 + j(4), y: 127, z: 204 + j(4) },
    { x: 128 + j(4), y: 124, z: 196 + j(4) },

    // East Cliffside Hairpin 5 & Sweeping Ridge Descent (dramatic drop-off east/south)
    { x: 215 + j(8), y: 114, z: 172 + j(6) },
    { x: 282 + j(8), y: 102, z: 112 + j(6) },
    { x: 298 + j(6), y: 88, z: 24 + j(6) },
    { x: 286 + j(8), y: 74, z: -64 + j(6) },

    // Lower Spur & Tunnel #2 heading West back toward valley
    { x: 256 + j(6), y: 60, z: -158 + j(6) },
    { x: 194 + j(6), y: 46, z: -222 + j(6) },
    { x: 114 + j(6), y: 31, z: -252 + j(6) },

    // West Approach sweeping S-bend back to valley start straight
    { x: -18 + j(8), y: 14, z: -292 + j(6) }, // wait keep behind start straight nicely
    { x: -120 + j(8), y: 6, z: -290 + j(6) },
    { x: -162 + j(6), y: 2, z: -242 + j(6) },
    { x: -108 + j(6), y: 0, z: -204 + j(5) },
  ];
}

/**
 * Hand-crafted + seed-perturbed Alpine mountain pass spine (~3.2 km loop):
 *   - Valley approach pullout (spawn heading +Z)
 *   - 4 sweeping stacked switchback hairpins climbing the mountain face (+116 m)
 *   - Summit Ridge Tunnel #1 bored through the central granite spur
 *   - Exposed East Rim cliff traverse with sweeping bends & missing-guardrail gaps
 *   - Lower Granite Spur Tunnel #2 & canyon descent back to the valley trailhead
 *
 * Every tier maintains >= 44 m horizontal separation and >= 17 m hairpin radius.
 */
function buildAlpineControlPoints(seed: number): ControlPt[] {
  const rng = mulberry32(seed);
  const j = (amp: number) => (rng() * 2 - 1) * amp;

  return [
    // 0..2: Valley trailhead straight (flat, spawn heading +Z)
    { x: -245, y: 0, z: -265 },
    { x: -245, y: 0, z: -175 },
    { x: -220 + j(4), y: 4, z: -90 + j(4) },

    // 3..6: Wide South foothill climb toward East Hairpin 1
    { x: -135 + j(5), y: 12, z: -125 + j(4) },
    { x: -25 + j(5), y: 20, z: -145 + j(4) },
    { x: 92 + j(5), y: 28, z: -140 + j(4) },
    { x: 162 + j(4), y: 34, z: -108 + j(4) }, // Hairpin 1 entry (left)

    // 7..10: Switchback Tier 1 climbing West
    { x: 158 + j(4), y: 40, z: -60 + j(4) },
    { x: 85 + j(5), y: 47, z: -42 + j(4) },
    { x: -28 + j(5), y: 55, z: -30 + j(4) },
    { x: -125 + j(4), y: 62, z: -2 + j(4) }, // Hairpin 2 entry (right)

    // 11..14: Switchback Tier 2 climbing East
    { x: -128 + j(4), y: 68, z: 46 + j(4) },
    { x: -50 + j(5), y: 75, z: 62 + j(4) },
    { x: 68 + j(5), y: 83, z: 72 + j(4) },
    { x: 165 + j(4), y: 90, z: 98 + j(4) }, // Hairpin 3 entry (left)

    // 15..18: Switchback Tier 3 climbing West to Summit
    { x: 168 + j(4), y: 96, z: 146 + j(4) },
    { x: 86 + j(5), y: 103, z: 162 + j(4) },
    { x: -32 + j(5), y: 110, z: 172 + j(4) },
    { x: -145 + j(4), y: 115, z: 202 + j(4) }, // Hairpin 4 entry (right)

    // 19..22: Summit Crest & Tunnel #1 (straight bore through high central granite ridge)
    { x: -102 + j(3), y: 119, z: 254 + j(3) },
    { x: -2 + j(3), y: 121, z: 262 + j(3) },
    { x: 98 + j(3), y: 118, z: 256 + j(3) },
    { x: 204 + j(4), y: 109, z: 228 + j(4) },

    // 23..26: Dramatic East Rim Cliff Traverse (exposed drop-off on outer left side)
    { x: 286 + j(5), y: 95, z: 158 + j(4) },
    { x: 326 + j(5), y: 79, z: 58 + j(5) },
    { x: 322 + j(5), y: 63, z: -48 + j(5) },
    { x: 288 + j(5), y: 47, z: -148 + j(4) },

    // 27..31: South Canyon Descent & Tunnel #2 through lower granite shoulder
    { x: 224 + j(4), y: 33, z: -228 + j(4) },
    { x: 122 + j(4), y: 22, z: -268 + j(4) },
    { x: 8 + j(4), y: 12, z: -288 + j(4) },
    { x: -116 + j(4), y: 4, z: -298 + j(4) },
    { x: -206 + j(4), y: 0, z: -294 + j(4) },
  ];
}

export function generateMountainTrack(seed = 2026): MountainTrackData {
  // Keep unused builder suppressed cleanly
  void buildControlPoints;
  const ctrl = buildAlpineControlPoints(seed);
  const nCtrl = ctrl.length;
  const subdivPerSeg = 14;
  const rawPts: ControlPt[] = [];

  // Define the natural alpine mountain face FIRST so every open-air road point
  // CONFORMS to the mountain's actual elevation (shelf road, NOT a canyon trench!).
  const baseAlpineFace = (x: number, z: number): number => {
    // Broad drivable mountain face rising steadily from South valley (z=-305) up to Summit pass (z=+265, ~76 m)
    // Linear-blended ramp keeps the steepest descent along the East Rim <= 14% while staying a real shelf road!
    const uZ = clamp((z + 305) / 585, 0, 1);
    const faceSlope = (0.85 * uZ + 0.15 * (uZ * uZ * (3 - 2 * uZ))) * 68;
    const xShape = smoothstep(880, 260, Math.abs(x));
    let h = faceSlope * (0.82 + 0.18 * xShape);

    // Subtle organic ridge & gully detail (kept smooth enough for authentic contour-following roads)
    const ridge = ridgedNoise2D(x * 0.0042, z * 0.0042, seed + 17, 3);
    const detail = fbm2D(x * 0.012, z * 0.012, seed + 53, 3);
    h += (ridge - 0.35) * 8 * smoothstep(12, 60, h) + detail * 2 * smoothstep(8, 40, h);

    // Keep valley trailhead pullout flat & open around (-245, -220)
    const dValley = Math.hypot((x + 235) * 0.9, (z + 215) * 0.78);
    h *= 1 - 0.85 * Math.exp(-(dValley * dValley) / (2 * 85 * 85));

    // Towering snow-capped peaks rising STRICTLY BEHIND the summit pass (z > +305)
    const backWall = smoothstep(300, 520, z) * 215;
    const peakShape = smoothstep(620, 60, Math.abs(x - 10));
    h += backWall * peakShape;
    const dNW = Math.hypot((x + 290) * 1.0, (z - 520) * 1.05);
    h += 145 * Math.exp(-(dNW * dNW) / (2 * 115 * 115));
    const dNE = Math.hypot((x - 320) * 1.0, (z - 515) * 1.05);
    h += 160 * Math.exp(-(dNE * dNE) / (2 * 115 * 115));

    return Math.max(0, h);
  };

  for (let i = 0; i < nCtrl; i++) {
    const p0 = ctrl[(i - 1 + nCtrl) % nCtrl];
    const p1 = ctrl[i];
    const p2 = ctrl[(i + 1) % nCtrl];
    const p3 = ctrl[(i + 2) % nCtrl];
    for (let k = 0; k < subdivPerSeg; k++) {
      const t = k / subdivPerSeg;
      const x = catmullRom(p0.x, p1.x, p2.x, p3.x, t);
      const z = catmullRom(p0.z, p1.z, p2.z, p3.z, t);
      rawPts.push({
        x,
        y: baseAlpineFace(x, z), // Road hugs the real mountain surface!
        z,
      });
    }
  }

  // Smooth elevation slightly so highway grades transition naturally (keeping contour hugging)
  let smoothedY = rawPts.map((p) => p.y);
  for (let pass = 0; pass < 5; pass++) {
    smoothedY = smoothedY.map((_, i) => {
      let acc = 0;
      let w = 0;
      for (let d = -6; d <= 6; d++) {
        const wt = 7 - Math.abs(d);
        acc += smoothedY[(i + d + smoothedY.length) % smoothedY.length] * wt;
        w += wt;
      }
      return acc / w;
    });
  }
  const minY = Math.min(...smoothedY);
  for (let i = 0; i < rawPts.length; i++) rawPts[i].y = Math.max(0, smoothedY[i] - minY);

  const nPts = rawPts.length;
  const points: MountainPoint[] = [];
  let sAccum = 0;
  let minElev = Infinity;
  let maxElev = -Infinity;
  let maxAbsGrade = 0;
  let minX = Infinity;
  let maxX = -Infinity;
  let minZ = Infinity;
  let maxZ = -Infinity;

  for (let i = 0; i < nPts; i++) {
    const prev = rawPts[(i - 1 + nPts) % nPts];
    const curr = rawPts[i];
    const next = rawPts[(i + 1) % nPts];
    if (i > 0) {
      sAccum += Math.hypot(curr.x - prev.x, curr.z - prev.z);
    }

    const dx = next.x - prev.x;
    const dz = next.z - prev.z;
    const horizLen = Math.hypot(dx, dz) || 1;
    const tx = dx / horizLen;
    const tz = dz / horizLen;
    // Left horizontal normal in (+X left, +Y up, +Z forward) frame: (tz, -tx)
    const nx = tz;
    const nz = -tx;

    const segDist = Math.hypot(next.x - prev.x, next.z - prev.z) || 1;
    const grade = (next.y - prev.y) / segDist;
    maxAbsGrade = Math.max(maxAbsGrade, Math.abs(grade));

    // Signed curvature (+left turn, -right turn)
    const a1 = Math.atan2(curr.x - prev.x, curr.z - prev.z);
    const a2 = Math.atan2(next.x - curr.x, next.z - curr.z);
    let da = a2 - a1;
    while (da > Math.PI) da -= Math.PI * 2;
    while (da < -Math.PI) da += Math.PI * 2;
    const dsLocal = Math.hypot(curr.x - prev.x, curr.z - prev.z) || 1;
    const curvature = da / dsLocal;

    // Gentle real-world hairpin superelevation (inside lower, outside higher)
    // roadRoll sign convention: +left side UP. On a left turn (curvature > 0), right/outer is higher -> negative bankRad.
    const bankRad = clamp(-curvature * 1.45, -MOUNTAIN_ROAD.maxBankRad, MOUNTAIN_ROAD.maxBankRad);

    minElev = Math.min(minElev, curr.y);
    maxElev = Math.max(maxElev, curr.y);
    minX = Math.min(minX, curr.x);
    maxX = Math.max(maxX, curr.x);
    minZ = Math.min(minZ, curr.z);
    maxZ = Math.max(maxZ, curr.z);

    points.push({
      x: curr.x,
      y: curr.y,
      z: curr.z,
      s: sAccum,
      tx,
      tz,
      nx,
      nz,
      grade,
      bankRad,
      curvature,
      inTunnel: false,
      tunnelId: -1,
      cliffSide: 0,
      hasGuardrailLeft: false,
      hasGuardrailRight: false,
      hasRockWallLeft: false,
      hasRockWallRight: false,
    });
  }

  const last = rawPts[nPts - 1];
  const first = rawPts[0];
  const totalLengthM = sAccum + Math.hypot(first.x - last.x, first.z - last.z);

  // Place 2 dramatic tunnels:
  //   Tunnel 1: Summit Ridge crest (near max elevation around control pts 19..21)
  //   Tunnel 2: Lower South Canyon spur (around control pts 27..29)
  const findIdxByControl = (ctrlIdx: number) => (ctrlIdx * subdivPerSeg) % nPts;
  const tunnelDefs = [
    { id: 0, name: 'SUMMIT RIDGE TUNNEL', startIdx: findIdxByControl(19) + 5, endIdx: findIdxByControl(20) + 10 },
    { id: 1, name: 'GRANITE SPUR TUNNEL', startIdx: findIdxByControl(27) + 4, endIdx: findIdxByControl(28) + 7 },
  ];

  const tunnels: TunnelSpan[] = tunnelDefs.map((def) => {
    for (let i = def.startIdx; i <= def.endIdx; i++) {
      const idx = i % nPts;
      points[idx].inTunnel = true;
      points[idx].tunnelId = def.id;
      points[idx].hasRockWallLeft = true;
      points[idx].hasRockWallRight = true;
    }
    const s0 = points[def.startIdx % nPts].s;
    const s1 = points[def.endIdx % nPts].s;
    return {
      id: def.id,
      name: def.name,
      startS: s0,
      endS: s1,
      startIdx: def.startIdx % nPts,
      endIdx: def.endIdx % nPts,
      lengthM: s1 >= s0 ? s1 - s0 : totalLengthM - s0 + s1,
      halfWidthM: MOUNTAIN_ROAD.tunnelHalfWidth,
      heightM: MOUNTAIN_ROAD.tunnelHeight,
    };
  });

  // Base mountain heightfield matches the contour road (plus two protruding granite spurs
  // ONLY over the two tunnels so they pierce real rock ridges instead of cutting canyons!).
  const tunnel1Mid = points[Math.floor((tunnels[0].startIdx + tunnels[0].endIdx) / 2)];
  const tunnel2Mid = points[Math.floor((tunnels[1].startIdx + tunnels[1].endIdx) / 2)];

  const rawMountainHeight = (x: number, z: number): number => {
    let h = Math.max(0, baseAlpineFace(x, z) - minY);
    const ridge = ridgedNoise2D(x * 0.006, z * 0.006, seed + 41, 3);

    // Protruding granite ridge spur crossing OVER Tunnel #1
    const dT1 = Math.hypot((x - tunnel1Mid.x) * 1.15, (z - tunnel1Mid.z) * 1.65);
    const spur1 = (44 + ridge * 14) * Math.exp(-(dT1 * dT1) / (2 * 48 * 48));
    h += spur1;

    // Protruding granite ridge spur crossing OVER Tunnel #2
    const dT2 = Math.hypot((x - tunnel2Mid.x) * 1.2, (z - tunnel2Mid.z) * 1.5);
    const spur2 = (38 + ridge * 12) * Math.exp(-(dT2 * dT2) / (2 * 44 * 44));
    h += spur2;

    return Math.max(-18, h);
  };

  // Build spatial hash grid for fast O(1) nearest road segment lookup (critical for 120 Hz × 4 wheels)
  const cellSize = 24;
  const grid = new Map<string, number[]>();
  const addToCell = (gx: number, gz: number, segIdx: number) => {
    const key = `${gx},${gz}`;
    const list = grid.get(key);
    if (list) list.push(segIdx);
    else grid.set(key, [segIdx]);
  };

  for (let i = 0; i < nPts; i++) {
    const a = points[i];
    const b = points[(i + 1) % nPts];
    const minGx = Math.floor((Math.min(a.x, b.x) - 42) / cellSize);
    const maxGx = Math.floor((Math.max(a.x, b.x) + 42) / cellSize);
    const minGz = Math.floor((Math.min(a.z, b.z) - 42) / cellSize);
    const maxGz = Math.floor((Math.max(a.z, b.z) + 42) / cellSize);
    for (let gx = minGx; gx <= maxGx; gx++) {
      for (let gz = minGz; gz <= maxGz; gz++) {
        addToCell(gx, gz, i);
      }
    }
  }

  const findNearest = (x: number, z: number) => {
    const gx = Math.floor(x / cellSize);
    const gz = Math.floor(z / cellSize);
    const candidates = grid.get(`${gx},${gz}`);

    let bestIdx = 0;
    let bestT = 0;
    let bestDistSq = Infinity;

    const searchIndices = candidates && candidates.length > 0 ? candidates : null;
    if (searchIndices) {
      for (let c = 0; c < searchIndices.length; c++) {
        const i = searchIndices[c];
        const a = points[i];
        const b = points[(i + 1) % nPts];
        const abx = b.x - a.x;
        const abz = b.z - a.z;
        const lenSq = abx * abx + abz * abz || 1;
        const t = clamp(((x - a.x) * abx + (z - a.z) * abz) / lenSq, 0, 1);
        const px = a.x + abx * t;
        const pz = a.z + abz * t;
        const dSq = (x - px) * (x - px) + (z - pz) * (z - pz);
        if (dSq < bestDistSq) {
          bestDistSq = dSq;
          bestIdx = i;
          bestT = t;
        }
      }
    } else {
      // Fallback full scan only when very far off-road
      for (let i = 0; i < nPts; i += 2) {
        const a = points[i];
        const dSq = (x - a.x) * (x - a.x) + (z - a.z) * (z - a.z);
        if (dSq < bestDistSq) {
          bestDistSq = dSq;
          bestIdx = i;
          bestT = 0;
        }
      }
    }

    const a = points[bestIdx];
    const b = points[(bestIdx + 1) % nPts];
    const roadX = a.x + (b.x - a.x) * bestT;
    const roadY = a.y + (b.y - a.y) * bestT;
    const roadZ = a.z + (b.z - a.z) * bestT;

    const tx = a.tx + (b.tx - a.tx) * bestT;
    const tz = a.tz + (b.tz - a.tz) * bestT;
    const tLen = Math.hypot(tx, tz) || 1;
    const utx = tx / tLen;
    const utz = tz / tLen;
    const unx = utz;
    const unz = -utx;

    const lateral = (x - roadX) * unx + (z - roadZ) * unz; // +left, -right
    const bankRad = a.bankRad + (b.bankRad - a.bankRad) * bestT;
    const grade = a.grade + (b.grade - a.grade) * bestT;
    const inTunnel = bestT < 0.5 ? a.inTunnel : b.inTunnel;

    return {
      idx: bestIdx,
      t: bestT,
      distSq: bestDistSq,
      lateral,
      roadX,
      roadY,
      roadZ,
      tx: utx,
      tz: utz,
      nx: unx,
      nz: unz,
      bankRad,
      grade,
      inTunnel,
      hasGuardrailLeft: bestT < 0.5 ? a.hasGuardrailLeft : b.hasGuardrailLeft,
      hasGuardrailRight: bestT < 0.5 ? a.hasGuardrailRight : b.hasGuardrailRight,
      hasRockWallLeft: bestT < 0.5 ? a.hasRockWallLeft : b.hasRockWallLeft,
      hasRockWallRight: bestT < 0.5 ? a.hasRockWallRight : b.hasRockWallRight,
    };
  };

    // Determine cliffside (downhill drop-off) vs uphill cut-wall on every road sample,
    // then place continuous steel guardrails WITH realistic exposed missing-guardrail gaps!
    for (let i = 0; i < nPts; i++) {
      const p = points[i];
      if (p.inTunnel) continue;
      const hLeft = rawMountainHeight(p.x + p.nx * 32, p.z + p.nz * 32);
      const hRight = rawMountainHeight(p.x - p.nx * 32, p.z - p.nz * 32);

      // Uphill rock cut wall if terrain climbs higher than road
      if (hLeft - p.y > 4.0) p.hasRockWallLeft = true;
      if (hRight - p.y > 4.0) p.hasRockWallRight = true;

      // Cliffside guardrail candidate: any elevated bend or downhill drop-off side
      const leftDrop = p.y - hLeft;
      const rightDrop = p.y - hRight;
      if (leftDrop > 3.0 || (p.y > 14 && leftDrop >= rightDrop)) {
        p.cliffSide = 1;
        p.hasGuardrailLeft = true;
      } else if (rightDrop > 3.0 || p.y > 14) {
        p.cliffSide = -1;
        p.hasGuardrailRight = true;
      }

      // Outer edge of switchback bends gets guardrail protection (unless in a deliberate gap)
      if (p.y > 8 && Math.abs(p.curvature) > 0.009) {
        if (p.curvature > 0 && !p.hasRockWallRight) p.hasGuardrailRight = true;
        if (p.curvature < 0 && !p.hasRockWallLeft) p.hasGuardrailLeft = true;
      }
      // East Rim scenic cliff traverse (outer left edge faces huge open canyon drop-off)
      if (i >= findIdxByControl(22) && i <= findIdxByControl(26)) {
        p.cliffSide = 1;
        p.hasGuardrailLeft = true;
      }
    }

    // Deliberately carve 4–5 realistic missing-guardrail gaps across the pass
    // (marked by hazard chevrons and battered steel end-terminals in 3D!)
    const missingGuardrails: MissingGuardrailGap[] = [];
    const rngGap = mulberry32(seed + 777);
    const preferredStarts = [
      findIdxByControl(6) + 2, // Hairpin 1 exit cliff
      findIdxByControl(11) - 1, // Switchback Tier 2 outer bend
      findIdxByControl(15) + 1, // Hairpin 3 high drop
      findIdxByControl(23) + 4, // East Rim scenic cliffside gap #1
      findIdxByControl(25) + 3, // East Rim scenic cliffside gap #2
    ];
    for (const startIdx of preferredStarts) {
      const i = startIdx % nPts;
      const p = points[i];
      if (p.inTunnel) continue;
      const side: 'left' | 'right' =
        p.hasGuardrailLeft ? 'left' : p.hasGuardrailRight ? 'right' : p.cliffSide === -1 ? 'right' : 'left';
      const gapLen = 7 + Math.floor(rngGap() * 6); // ~45–85 m exposed gap
      const endIdx = Math.min(nPts - 1, i + gapLen);
      let hitsTunnel = false;
      for (let k = i; k <= endIdx; k++) {
        if (points[k].inTunnel) {
          hitsTunnel = true;
          break;
        }
      }
      if (hitsTunnel) continue;
      for (let k = i; k <= endIdx; k++) {
        if (side === 'left') points[k].hasGuardrailLeft = false;
        else points[k].hasGuardrailRight = false;
      }
      missingGuardrails.push({
        side,
        startS: points[i].s,
        endS: points[endIdx].s,
        startIdx: i,
        endIdx,
      });
    }

  // Exact contour-hugging shelf heightfield:
  //   - Road deck sits RIGHT on the natural mountain contour
  //   - Uphill side blends smoothly UP into the natural mountain cut slope
  //   - Downhill side drops cleanly BELOW the road into an open valley vista (NO canyon walls!)
  //   - Tunnels keep their solid rock ridge spur intact overhead!
  const sampleTerrainHeight = (x: number, z: number): number => {
    const baseH = rawMountainHeight(x, z);
    const near = findNearest(x, z);
    const absLat = Math.abs(near.lateral);

    if (absLat > 34) {
      return baseH;
    }

    const roadPt = points[near.idx];
    if (near.inTunnel || roadPt.inTunnel) {
      const tSpan = tunnels[roadPt.tunnelId];
      if (tSpan) {
        const dsStart = Math.abs(roadPt.s - tSpan.startS);
        const dsEnd = Math.abs(tSpan.endS - roadPt.s);
        const portalMargin = Math.min(dsStart, dsEnd);
        if (portalMargin > 7) {
          return Math.max(baseH, near.roadY + 14);
        }
        const portalBlend = smoothstep(0, 7, portalMargin);
        const roadDeckH = near.roadY + near.lateral * Math.tan(near.bankRad) - 0.14;
        const cutH = Math.min(baseH, roadDeckH);
        const overH = Math.max(baseH, near.roadY + 14);
        return cutH * (1 - portalBlend) + overH * portalBlend;
      }
    }

    const roadDeckH = near.roadY + near.lateral * Math.tan(near.bankRad) - 0.14;
    const flatBenchHalf = MOUNTAIN_ROAD.halfWidth + MOUNTAIN_ROAD.shoulderWidth + 0.5;
    if (absLat <= flatBenchHalf) {
      return roadDeckH;
    }

    const distOut = absLat - flatBenchHalf;
    const u = smoothstep(flatBenchHalf, flatBenchHalf + 22, absLat);
    const isDownhillSide = roadPt.cliffSide !== 0 && Math.sign(near.lateral) === roadPt.cliffSide;

    if (isDownhillSide) {
      // Open panoramic cliffside drop-off below the road edge (NEVER a canyon wall blocking the view!)
      const naturalDrop = roadDeckH - distOut * 0.38;
      const targetDownhill = Math.min(baseH, naturalDrop);
      return roadDeckH * (1 - u) + targetDownhill * u;
    }

    // Uphill side smoothly blends directly back into the natural mountain face
    return roadDeckH * (1 - u) + baseH * u;
  };

  // Unified physics surface query (smooth road deck inside tunnels & on pavement,
  // realistic gravel shoulders, natural terrain height if you drive off a missing guardrail!)
  const sampleSurface = (x: number, z: number): SurfaceSample => {
    const near = findNearest(x, z);
    const absLat = Math.abs(near.lateral);
    const roadSurfaceY = near.roadY + clamp(near.lateral, -MOUNTAIN_ROAD.halfWidth - 2, MOUNTAIN_ROAD.halfWidth + 2) * Math.tan(near.bankRad);

    // Inside tunnel or on road pavement + shoulders
    if (near.inTunnel || absLat <= MOUNTAIN_ROAD.halfWidth + MOUNTAIN_ROAD.shoulderWidth) {
      const onAsphalt = absLat <= MOUNTAIN_ROAD.halfWidth + 0.15;
      return {
        height: roadSurfaceY,
        gripMultiplier: onAsphalt ? 1.0 : 0.78,
      };
    }

    // Off-road: follow sculpted mountain terrain height (allows real plunges off missing guardrails!)
    const terrainH = sampleTerrainHeight(x, z);
    return {
      height: terrainH,
      gripMultiplier: 0.56,
    };
  };

  // Physics collision wall constraint:
  //   - Tunnel interior walls: ALWAYS solid both sides
  //   - Uphill rock cut walls: solid when steep mountain rock hugs road shoulder
  //   - Protected outer cliff edges: W-beam steel guardrail catches & slides the car
  //   - MISSING GUARDRAIL GAPS: intentionally NO wall -> real cliff drop-off!
  const wallConstraint: WallConstraint = (x, z, vx, vz) => {
    const near = findNearest(x, z);
    const limit = near.inTunnel ? MOUNTAIN_ROAD.tunnelHalfWidth - 0.8 : MOUNTAIN_ROAD.wallHalfWidth;

    const bounceOut = (targetLat: number, wallNormalX: number, wallNormalZ: number) => {
      const newX = near.roadX + near.nx * targetLat;
      const newZ = near.roadZ + near.nz * targetLat;
      const vDotN = vx * wallNormalX + vz * wallNormalZ;
      if (vDotN > 0) {
        const vxOut = vx - 1.18 * vDotN * wallNormalX;
        const vzOut = vz - 1.18 * vDotN * wallNormalZ;
        return { x: newX, z: newZ, vx: vxOut * 0.9, vz: vzOut * 0.9 };
      }
      return { x: newX, z: newZ, vx, vz };
    };

    // Only engage walls while roughly within road corridor (so a car already fallen off cliff doesn't teleport back onto road!)
    if (Math.abs(near.lateral) > limit + 3.2) {
      return null;
    }

    // Left edge (+lateral)
    if (near.lateral > limit) {
      const blocked = near.inTunnel || near.hasGuardrailLeft;
      if (blocked) {
        return bounceOut(limit, near.nx, near.nz);
      }
    }
    // Right edge (-lateral)
    if (near.lateral < -limit) {
      const blocked = near.inTunnel || near.hasGuardrailRight;
      if (blocked) {
        return bounceOut(-limit, -near.nx, -near.nz);
      }
    }

    return null;
  };

  // Spawn cleanly on flat valley trailhead straight (index 0..10) heading +Z
  const spawnIdx = 6;
  const sp = points[spawnIdx];
  const spawnPose = {
    x: sp.x,
    y: sp.y,
    z: sp.z,
    yaw: Math.atan2(sp.tx, sp.tz),
  };

  return {
    seed,
    points,
    totalLengthM,
    minElevationM: minElev,
    maxElevationM: maxElev,
    maxAbsGrade,
    tunnels,
    missingGuardrails,
    spawnPose,
    bounds: { minX, maxX, minZ, maxZ },
    sampleTerrainHeight,
    sampleSurface,
    wallConstraint,
    findNearest,
  };
}
