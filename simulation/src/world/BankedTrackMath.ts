import type { SurfaceSample, WallConstraint } from '../vehicle/VehicleDynamics.ts';

export const BANKED_TRACK = {
  straightHalf: 160, // 320 m straights
  turnRadius: 90, // centerline radius of 180° turns (lap ≈ 1,205.5 m)
  innerApronRadius: 76, // inner paved edge
  innerBankRadius: 81, // banking starts rising here
  outerRadius: 99, // outer racing surface edge (18 m banked width)
  barrierRadius: 98.2, // soft SAFER barrier contact radius
  maxBankRad: (18 * Math.PI) / 180, // 18° progressive banking
  transitionStartZ: 90, // completely flat inside |z| <= 90 m
  spawnPose: { x: -90, z: 0, yaw: 0 }, // front straight heading +Z counter-clockwise
} as const;

export const BANKED_TRACK_LAP_LENGTH_M =
  4 * BANKED_TRACK.straightHalf + 2 * Math.PI * BANKED_TRACK.turnRadius;

function clamp(v: number, min: number, max: number): number {
  return v < min ? min : v > max ? max : v;
}

/** Smooth banking factor in [0, 1]: 0 on flat middle straight, 1 throughout turns. */
export function bankedTrackFactor(wz: number): number {
  const az = Math.abs(wz);
  const { transitionStartZ, straightHalf } = BANKED_TRACK;
  if (az <= transitionStartZ) return 0;
  if (az >= straightHalf) return 1;
  const u = (az - transitionStartZ) / (straightHalf - transitionStartZ);
  return 0.5 * (1 - Math.cos(Math.PI * u));
}

export function sampleBankedTrackSurface(wx: number, wz: number): SurfaceSample {
  const { straightHalf, innerApronRadius, innerBankRadius, outerRadius, maxBankRad } = BANKED_TRACK;
  const zc = clamp(wz, -straightHalf, straightHalf);
  const dist = Math.hypot(wx, wz - zc);

  const bank = bankedTrackFactor(wz);
  const riseSpan = Math.min(Math.max(0, dist - innerBankRadius), outerRadius - innerBankRadius + 1.0);
  const height = riseSpan * Math.tan(maxBankRad) * bank;

  // Paved racing surface + inner apron = 1.0, infield/runoff grass = 0.72
  const onPavement = dist >= innerApronRadius && dist <= outerRadius + 0.6;
  return {
    height,
    gripMultiplier: onPavement ? 1.0 : 0.72,
  };
}

export const constrainToBankedTrack: WallConstraint = (x, z, vx, vz) => {
  const { straightHalf, barrierRadius } = BANKED_TRACK;
  const zc = clamp(z, -straightHalf, straightHalf);
  const dx = x;
  const dz = z - zc;
  const dist = Math.hypot(dx, dz);

  if (dist <= barrierRadius || dist < 1e-5) {
    return null;
  }

  // Project back onto outer barrier & absorb outward normal velocity (smooth wall slide)
  const nx = dx / dist;
  const nz = dz / dist;
  const newX = nx * barrierRadius;
  const newZ = zc + nz * barrierRadius;

  const vDotN = vx * nx + vz * nz;
  if (vDotN > 0) {
    // Bounce slightly & scrub a tiny bit of tangential speed
    const vxOut = vx - 1.15 * vDotN * nx;
    const vzOut = vz - 1.15 * vDotN * nz;
    return { x: newX, z: newZ, vx: vxOut * 0.96, vz: vzOut * 0.96 };
  }
  return { x: newX, z: newZ, vx, vz };
};

/** Generate closed centerline samples (x, z, nx, nz) around the stadium oval counter-clockwise. */
export function buildBankedCenterline(
  straightSegs = 28,
  turnSegs = 56,
): Array<{ x: number; z: number; nx: number; nz: number; s: number }> {
  const { straightHalf, turnRadius } = BANKED_TRACK;
  const pts: Array<{ x: number; z: number; nx: number; nz: number; s: number }> = [];
  let s = 0;

  const push = (x: number, z: number, nx: number, nz: number) => {
    if (pts.length > 0) {
      const prev = pts[pts.length - 1];
      s += Math.hypot(x - prev.x, z - prev.z);
    }
    pts.push({ x, z, nx, nz, s });
  };

  // Front straight (x = -R, z: -L -> +L, outward normal = (-1, 0))
  for (let i = 0; i < straightSegs; i++) {
    const f = i / straightSegs;
    push(-turnRadius, -straightHalf + 2 * straightHalf * f, -1, 0);
  }
  // North turn (center (0, +L), angle pi -> 0, outward normal = (cos, sin))
  for (let i = 0; i < turnSegs; i++) {
    const ang = Math.PI - (Math.PI * i) / turnSegs;
    const nx = Math.cos(ang);
    const nz = Math.sin(ang);
    push(nx * turnRadius, straightHalf + nz * turnRadius, nx, nz);
  }
  // Back straight (x = +R, z: +L -> -L, outward normal = (+1, 0))
  for (let i = 0; i < straightSegs; i++) {
    const f = i / straightSegs;
    push(turnRadius, straightHalf - 2 * straightHalf * f, 1, 0);
  }
  // South turn (center (0, -L), angle 0 -> -pi, outward normal = (cos, sin))
  for (let i = 0; i < turnSegs; i++) {
    const ang = -(Math.PI * i) / turnSegs;
    const nx = Math.cos(ang);
    const nz = Math.sin(ang);
    push(nx * turnRadius, -straightHalf + nz * turnRadius, nx, nz);
  }

  return pts;
}
