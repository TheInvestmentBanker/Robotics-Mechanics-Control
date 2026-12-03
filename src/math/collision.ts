/**
 * Educational Geometric Collision Detection & Path Validation Foundation
 * Pure TypeScript, zero Three.js/React/Zustand dependencies.
 *
 * Scope & Honesty Note:
 * - Robot link collision proxies use conservative capsules fitted to Standard DH link spans
 *   plus base pedestal bounds. They do NOT perfectly trace sculpted 3D CAD details and are
 *   intended strictly for educational collision geometry studies, not certified safety interlocks.
 */

import { computeForwardKinematics, DHRow, effectiveDHValues } from './dh';
import {
  clamp,
  Mat3,
  Vec3,
  vec3Add,
  vec3Dot,
  vec3Norm,
  vec3Scale,
  vec3Sub,
} from './matrix';
import type { RobotId } from './robots';

export interface SpherePrimitive {
  kind: 'sphere';
  center: Vec3;
  radius: number;
}

export interface CapsulePrimitive {
  kind: 'capsule';
  a: Vec3;
  b: Vec3;
  radius: number;
}

export interface AABBPrimitive {
  kind: 'aabb';
  min: Vec3;
  max: Vec3;
}

export interface OBBPrimitive {
  kind: 'obb';
  center: Vec3;
  /** Columns represent orthonormal local X, Y, Z axes in World {0} */
  axes: Mat3;
  halfExtents: Vec3;
}

export type CollisionPrimitive =
  | SpherePrimitive
  | CapsulePrimitive
  | AABBPrimitive
  | OBBPrimitive;

export interface CollisionQueryResult {
  colliding: boolean;
  distance: number; // >= 0 when separated; 0 when intersecting
  penetrationDepth: number; // > 0 when intersecting; 0 when separated
  closestPointA: Vec3;
  closestPointB: Vec3;
}

function closestPointOnSegment(p: Vec3, a: Vec3, b: Vec3): Vec3 {
  const ab = vec3Sub(b, a);
  const lenSq = vec3Dot(ab, ab);
  if (lenSq < 1e-14) return [...a] as Vec3;
  const t = clamp(vec3Dot(vec3Sub(p, a), ab) / lenSq, 0, 1);
  return vec3Add(a, vec3Scale(ab, t));
}

/**
 * Computes exact closest pair of points between line segments AB and CD
 * (Christer Ericson, Real-Time Collision Detection Ch. 5.1.9).
 */
export function closestPointsSegmentSegment(
  p1: Vec3,
  q1: Vec3,
  p2: Vec3,
  q2: Vec3
): { pointA: Vec3; pointB: Vec3; distance: number } {
  const d1 = vec3Sub(q1, p1);
  const d2 = vec3Sub(q2, p2);
  const r = vec3Sub(p1, p2);
  const a = vec3Dot(d1, d1);
  const e = vec3Dot(d2, d2);
  const f = vec3Dot(d2, r);
  const EPS = 1e-12;

  let s = 0;
  let t = 0;

  if (a <= EPS && e <= EPS) {
    return { pointA: [...p1] as Vec3, pointB: [...p2] as Vec3, distance: vec3Norm(r) };
  }
  if (a <= EPS) {
    t = clamp(f / e, 0, 1);
  } else {
    const c = vec3Dot(d1, r);
    if (e <= EPS) {
      s = clamp(-c / a, 0, 1);
    } else {
      const b = vec3Dot(d1, d2);
      const denom = a * e - b * b;
      s = denom !== 0 ? clamp((b * f - c * e) / denom, 0, 1) : 0;
      t = (b * s + f) / e;
      if (t < 0) {
        t = 0;
        s = clamp(-c / a, 0, 1);
      } else if (t > 1) {
        t = 1;
        s = clamp((b - c) / a, 0, 1);
      }
    }
  }

  const pointA = vec3Add(p1, vec3Scale(d1, s));
  const pointB = vec3Add(p2, vec3Scale(d2, t));
  return { pointA, pointB, distance: vec3Norm(vec3Sub(pointA, pointB)) };
}

export function intersectSphereSphere(a: SpherePrimitive, b: SpherePrimitive): CollisionQueryResult {
  const diff = vec3Sub(b.center, a.center);
  const d = vec3Norm(diff);
  const sumR = a.radius + b.radius;
  const dir: Vec3 = d > 1e-10 ? vec3Scale(diff, 1 / d) : [1, 0, 0];
  const closestPointA = vec3Add(a.center, vec3Scale(dir, a.radius));
  const closestPointB = vec3Add(b.center, vec3Scale(dir, -b.radius));
  const signedDist = d - sumR;
  return {
    colliding: signedDist <= 0,
    distance: Math.max(0, signedDist),
    penetrationDepth: Math.max(0, -signedDist),
    closestPointA,
    closestPointB,
  };
}

export function intersectSphereCapsule(s: SpherePrimitive, c: CapsulePrimitive): CollisionQueryResult {
  const segPt = closestPointOnSegment(s.center, c.a, c.b);
  const diff = vec3Sub(segPt, s.center);
  const d = vec3Norm(diff);
  const sumR = s.radius + c.radius;
  const dir: Vec3 = d > 1e-10 ? vec3Scale(diff, 1 / d) : [1, 0, 0];
  const signedDist = d - sumR;
  return {
    colliding: signedDist <= 0,
    distance: Math.max(0, signedDist),
    penetrationDepth: Math.max(0, -signedDist),
    closestPointA: vec3Add(s.center, vec3Scale(dir, s.radius)),
    closestPointB: vec3Add(segPt, vec3Scale(dir, -c.radius)),
  };
}

export function intersectCapsuleCapsule(c1: CapsulePrimitive, c2: CapsulePrimitive): CollisionQueryResult {
  const cp = closestPointsSegmentSegment(c1.a, c1.b, c2.a, c2.b);
  const sumR = c1.radius + c2.radius;
  const signedDist = cp.distance - sumR;
  const diff = vec3Sub(cp.pointB, cp.pointA);
  const dir: Vec3 = cp.distance > 1e-10 ? vec3Scale(diff, 1 / cp.distance) : [0, 0, 1];
  return {
    colliding: signedDist <= 0,
    distance: Math.max(0, signedDist),
    penetrationDepth: Math.max(0, -signedDist),
    closestPointA: vec3Add(cp.pointA, vec3Scale(dir, c1.radius)),
    closestPointB: vec3Add(cp.pointB, vec3Scale(dir, -c2.radius)),
  };
}

export function intersectSphereAABB(s: SpherePrimitive, box: AABBPrimitive): CollisionQueryResult {
  const clampedPt: Vec3 = [
    clamp(s.center[0], box.min[0], box.max[0]),
    clamp(s.center[1], box.min[1], box.max[1]),
    clamp(s.center[2], box.min[2], box.max[2]),
  ];
  const diff = vec3Sub(clampedPt, s.center);
  const d = vec3Norm(diff);

  // Check if center is strictly inside the box
  if (d < 1e-12) {
    const gaps = [
      s.center[0] - box.min[0],
      box.max[0] - s.center[0],
      s.center[1] - box.min[1],
      box.max[1] - s.center[1],
      s.center[2] - box.min[2],
      box.max[2] - s.center[2],
    ];
    const minFaceDist = Math.min(...gaps);
    return {
      colliding: true,
      distance: 0,
      penetrationDepth: s.radius + Math.max(0, minFaceDist),
      closestPointA: [...s.center] as Vec3,
      closestPointB: clampedPt,
    };
  }

  const dir = vec3Scale(diff, 1 / d);
  const signedDist = d - s.radius;
  return {
    colliding: signedDist <= 0,
    distance: Math.max(0, signedDist),
    penetrationDepth: Math.max(0, -signedDist),
    closestPointA: vec3Add(s.center, vec3Scale(dir, s.radius)),
    closestPointB: clampedPt,
  };
}

function getOBBAxis(obb: OBBPrimitive, idx: number): Vec3 {
  return [obb.axes[0][idx], obb.axes[1][idx], obb.axes[2][idx]];
}

export function closestPointOnOBB(p: Vec3, obb: OBBPrimitive): Vec3 {
  const d = vec3Sub(p, obb.center);
  let q: Vec3 = [...obb.center] as Vec3;
  for (let i = 0; i < 3; i++) {
    const axis = getOBBAxis(obb, i);
    const dist = clamp(vec3Dot(d, axis), -obb.halfExtents[i], obb.halfExtents[i]);
    q = vec3Add(q, vec3Scale(axis, dist));
  }
  return q;
}

export function intersectSphereOBB(s: SpherePrimitive, obb: OBBPrimitive): CollisionQueryResult {
  const qPt = closestPointOnOBB(s.center, obb);
  const diff = vec3Sub(qPt, s.center);
  const d = vec3Norm(diff);
  if (d < 1e-12) {
    const localRel = vec3Sub(s.center, obb.center);
    let minFace = Infinity;
    for (let i = 0; i < 3; i++) {
      const proj = Math.abs(vec3Dot(localRel, getOBBAxis(obb, i)));
      minFace = Math.min(minFace, obb.halfExtents[i] - proj);
    }
    return {
      colliding: true,
      distance: 0,
      penetrationDepth: s.radius + Math.max(0, minFace),
      closestPointA: [...s.center] as Vec3,
      closestPointB: qPt,
    };
  }
  const dir = vec3Scale(diff, 1 / d);
  const signedDist = d - s.radius;
  return {
    colliding: signedDist <= 0,
    distance: Math.max(0, signedDist),
    penetrationDepth: Math.max(0, -signedDist),
    closestPointA: vec3Add(s.center, vec3Scale(dir, s.radius)),
    closestPointB: qPt,
  };
}

function closestSegmentToOBB(
  a: Vec3,
  b: Vec3,
  obb: OBBPrimitive
): { segPt: Vec3; boxPt: Vec3; dist: number } {
  // Golden-section / coarse+refine minimization along convex distance f(t) = ||seg(t) - closest(seg(t), OBB)||
  let bestT = 0;
  let bestDist = Infinity;
  let bestBoxPt: Vec3 = [...a] as Vec3;
  const N = 12;
  for (let k = 0; k <= N; k++) {
    const t = k / N;
    const p = vec3Add(a, vec3Scale(vec3Sub(b, a), t));
    const bp = closestPointOnOBB(p, obb);
    const d = vec3Norm(vec3Sub(p, bp));
    if (d < bestDist) {
      bestDist = d;
      bestT = t;
      bestBoxPt = bp;
    }
  }
  let lo = Math.max(0, bestT - 1 / N);
  let hi = Math.min(1, bestT + 1 / N);
  const phi = 0.6180339887498949;
  for (let iter = 0; iter < 14; iter++) {
    const t1 = hi - phi * (hi - lo);
    const t2 = lo + phi * (hi - lo);
    const p1 = vec3Add(a, vec3Scale(vec3Sub(b, a), t1));
    const p2 = vec3Add(a, vec3Scale(vec3Sub(b, a), t2));
    const bp1 = closestPointOnOBB(p1, obb);
    const bp2 = closestPointOnOBB(p2, obb);
    const d1 = vec3Norm(vec3Sub(p1, bp1));
    const d2 = vec3Norm(vec3Sub(p2, bp2));
    if (d1 < d2) {
      hi = t2;
      if (d1 < bestDist) {
        bestDist = d1;
        bestT = t1;
        bestBoxPt = bp1;
      }
    } else {
      lo = t1;
      if (d2 < bestDist) {
        bestDist = d2;
        bestT = t2;
        bestBoxPt = bp2;
      }
    }
  }
  const segPt = vec3Add(a, vec3Scale(vec3Sub(b, a), bestT));
  const boxPt = closestPointOnOBB(segPt, obb);
  return { segPt, boxPt, dist: vec3Norm(vec3Sub(segPt, boxPt)) };
}

function aabbToOBB(box: AABBPrimitive): OBBPrimitive {
  return {
    kind: 'obb',
    center: [
      0.5 * (box.min[0] + box.max[0]),
      0.5 * (box.min[1] + box.max[1]),
      0.5 * (box.min[2] + box.max[2]),
    ],
    axes: [
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ],
    halfExtents: [
      0.5 * (box.max[0] - box.min[0]),
      0.5 * (box.max[1] - box.min[1]),
      0.5 * (box.max[2] - box.min[2]),
    ],
  };
}

export function intersectCapsuleOBB(c: CapsulePrimitive, obb: OBBPrimitive): CollisionQueryResult {
  const { segPt, boxPt, dist } = closestSegmentToOBB(c.a, c.b, obb);
  if (dist < 1e-12) {
    const inside = intersectSphereOBB({ kind: 'sphere', center: segPt, radius: c.radius }, obb);
    return inside;
  }
  const dir = vec3Scale(vec3Sub(boxPt, segPt), 1 / dist);
  const signedDist = dist - c.radius;
  return {
    colliding: signedDist <= 0,
    distance: Math.max(0, signedDist),
    penetrationDepth: Math.max(0, -signedDist),
    closestPointA: vec3Add(segPt, vec3Scale(dir, c.radius)),
    closestPointB: boxPt,
  };
}

export function intersectCapsuleAABB(c: CapsulePrimitive, box: AABBPrimitive): CollisionQueryResult {
  return intersectCapsuleOBB(c, aabbToOBB(box));
}

export function intersectAABBAABB(a: AABBPrimitive, b: AABBPrimitive): CollisionQueryResult {
  const overlapX = Math.min(a.max[0], b.max[0]) - Math.max(a.min[0], b.min[0]);
  const overlapY = Math.min(a.max[1], b.max[1]) - Math.max(a.min[1], b.min[1]);
  const overlapZ = Math.min(a.max[2], b.max[2]) - Math.max(a.min[2], b.min[2]);

  if (overlapX >= 0 && overlapY >= 0 && overlapZ >= 0) {
    const depth = Math.min(overlapX, overlapY, overlapZ);
    const mid: Vec3 = [
      0.5 * (Math.max(a.min[0], b.min[0]) + Math.min(a.max[0], b.max[0])),
      0.5 * (Math.max(a.min[1], b.min[1]) + Math.min(a.max[1], b.max[1])),
      0.5 * (Math.max(a.min[2], b.min[2]) + Math.min(a.max[2], b.max[2])),
    ];
    return {
      colliding: true,
      distance: 0,
      penetrationDepth: depth,
      closestPointA: mid,
      closestPointB: mid,
    };
  }

  const dx = Math.max(0, Math.max(a.min[0] - b.max[0], b.min[0] - a.max[0]));
  const dy = Math.max(0, Math.max(a.min[1] - b.max[1], b.min[1] - a.max[1]));
  const dz = Math.max(0, Math.max(a.min[2] - b.max[2], b.min[2] - a.max[2]));
  return {
    colliding: false,
    distance: Math.hypot(dx, dy, dz),
    penetrationDepth: 0,
    closestPointA: [
      clamp(0.5 * (b.min[0] + b.max[0]), a.min[0], a.max[0]),
      clamp(0.5 * (b.min[1] + b.max[1]), a.min[1], a.max[1]),
      clamp(0.5 * (b.min[2] + b.max[2]), a.min[2], a.max[2]),
    ],
    closestPointB: [
      clamp(0.5 * (a.min[0] + a.max[0]), b.min[0], b.max[0]),
      clamp(0.5 * (a.min[1] + a.max[1]), b.min[1], b.max[1]),
      clamp(0.5 * (a.min[2] + a.max[2]), b.min[2], b.max[2]),
    ],
  };
}

/**
 * 15-axis Separating Axis Theorem (SAT) test between two Oriented Bounding Boxes.
 */
export function intersectOBBOBB(a: OBBPrimitive, b: OBBPrimitive): CollisionQueryResult {
  const axesA = [getOBBAxis(a, 0), getOBBAxis(a, 1), getOBBAxis(a, 2)];
  const axesB = [getOBBAxis(b, 0), getOBBAxis(b, 1), getOBBAxis(b, 2)];
  const tVec = vec3Sub(b.center, a.center);

  const candidateAxes: Vec3[] = [...axesA, ...axesB];
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      const c: Vec3 = [
        axesA[i][1] * axesB[j][2] - axesA[i][2] * axesB[j][1],
        axesA[i][2] * axesB[j][0] - axesA[i][0] * axesB[j][2],
        axesA[i][0] * axesB[j][1] - axesA[i][1] * axesB[j][0],
      ];
      const norm = vec3Norm(c);
      if (norm > 1e-8) {
        candidateAxes.push(vec3Scale(c, 1 / norm));
      }
    }
  }

  let minPenetration = Infinity;
  let maxSeparation = 0;

  for (const L of candidateAxes) {
    const rA =
      a.halfExtents[0] * Math.abs(vec3Dot(axesA[0], L)) +
      a.halfExtents[1] * Math.abs(vec3Dot(axesA[1], L)) +
      a.halfExtents[2] * Math.abs(vec3Dot(axesA[2], L));
    const rB =
      b.halfExtents[0] * Math.abs(vec3Dot(axesB[0], L)) +
      b.halfExtents[1] * Math.abs(vec3Dot(axesB[1], L)) +
      b.halfExtents[2] * Math.abs(vec3Dot(axesB[2], L));
    const centerDist = Math.abs(vec3Dot(tVec, L));
    const overlap = rA + rB - centerDist;
    if (overlap < 0) {
      maxSeparation = Math.max(maxSeparation, -overlap);
    } else {
      minPenetration = Math.min(minPenetration, overlap);
    }
  }

  if (maxSeparation > 0) {
    return {
      colliding: false,
      distance: maxSeparation,
      penetrationDepth: 0,
      closestPointA: closestPointOnOBB(b.center, a),
      closestPointB: closestPointOnOBB(a.center, b),
    };
  }

  const mid = vec3Add(a.center, vec3Scale(tVec, 0.5));
  return {
    colliding: true,
    distance: 0,
    penetrationDepth: Number.isFinite(minPenetration) ? minPenetration : 0,
    closestPointA: mid,
    closestPointB: mid,
  };
}

export function intersectPrimitives(a: CollisionPrimitive, b: CollisionPrimitive): CollisionQueryResult {
  if (a.kind === 'sphere' && b.kind === 'sphere') return intersectSphereSphere(a, b);
  if (a.kind === 'sphere' && b.kind === 'capsule') return intersectSphereCapsule(a, b);
  if (a.kind === 'capsule' && b.kind === 'sphere') {
    const res = intersectSphereCapsule(b, a);
    return { ...res, closestPointA: res.closestPointB, closestPointB: res.closestPointA };
  }
  if (a.kind === 'capsule' && b.kind === 'capsule') return intersectCapsuleCapsule(a, b);

  if (a.kind === 'sphere' && b.kind === 'aabb') return intersectSphereAABB(a, b);
  if (a.kind === 'aabb' && b.kind === 'sphere') {
    const res = intersectSphereAABB(b, a);
    return { ...res, closestPointA: res.closestPointB, closestPointB: res.closestPointA };
  }
  if (a.kind === 'sphere' && b.kind === 'obb') return intersectSphereOBB(a, b);
  if (a.kind === 'obb' && b.kind === 'sphere') {
    const res = intersectSphereOBB(b, a);
    return { ...res, closestPointA: res.closestPointB, closestPointB: res.closestPointA };
  }

  if (a.kind === 'capsule' && b.kind === 'aabb') return intersectCapsuleAABB(a, b);
  if (a.kind === 'aabb' && b.kind === 'capsule') {
    const res = intersectCapsuleAABB(b, a);
    return { ...res, closestPointA: res.closestPointB, closestPointB: res.closestPointA };
  }
  if (a.kind === 'capsule' && b.kind === 'obb') return intersectCapsuleOBB(a, b);
  if (a.kind === 'obb' && b.kind === 'capsule') {
    const res = intersectCapsuleOBB(b, a);
    return { ...res, closestPointA: res.closestPointB, closestPointB: res.closestPointA };
  }

  if (a.kind === 'aabb' && b.kind === 'aabb') return intersectAABBAABB(a, b);
  const obbA = a.kind === 'aabb' ? aabbToOBB(a) : (a as OBBPrimitive);
  const obbB = b.kind === 'aabb' ? aabbToOBB(b) : (b as OBBPrimitive);
  return intersectOBBOBB(obbA, obbB);
}

// =========================================================================
// Robot Link Collision Proxies, Self-Collision, Obstacles & Path Validation
// =========================================================================

export interface RobotCollisionProxy {
  id: string;
  label: string;
  /** -1 = Base pedestal below Frame {0}; 0..n-1 = Kinematic links */
  linkIndex: number;
  primitive: CapsulePrimitive;
  isApproximation: true;
  note: string;
}

export interface CollisionObstacle {
  id: string;
  label: string;
  shape: 'sphere' | 'box' | 'capsule';
  enabled: boolean;
  visible: boolean;
  center: Vec3;
  radius: number; // used by sphere & capsule
  halfExtents: Vec3; // used by box (AABB)
  capsuleEndB: Vec3; // secondary endpoint offset or world endpoint; stored cleanly via segment endpoints
  capsuleAxis: 'x' | 'y' | 'z';
  capsuleLength: number;
}

export function obstacleToPrimitive(obs: CollisionObstacle): CollisionPrimitive {
  if (obs.shape === 'sphere') {
    return { kind: 'sphere', center: obs.center, radius: Math.max(0.02, obs.radius) };
  }
  if (obs.shape === 'box') {
    const hx = Math.max(0.02, obs.halfExtents[0]);
    const hy = Math.max(0.02, obs.halfExtents[1]);
    const hz = Math.max(0.02, obs.halfExtents[2]);
    return {
      kind: 'aabb',
      min: [obs.center[0] - hx, obs.center[1] - hy, obs.center[2] - hz],
      max: [obs.center[0] + hx, obs.center[1] + hy, obs.center[2] + hz],
    };
  }
  const half = Math.max(0.02, obs.capsuleLength * 0.5);
  const dir: Vec3 =
    obs.capsuleAxis === 'x' ? [1, 0, 0] : obs.capsuleAxis === 'y' ? [0, 1, 0] : [0, 0, 1];
  return {
    kind: 'capsule',
    a: vec3Sub(obs.center, vec3Scale(dir, half)),
    b: vec3Add(obs.center, vec3Scale(dir, half)),
    radius: Math.max(0.02, obs.radius),
  };
}

/**
 * Constructs conservative capsule collision proxies in World {0} from Standard DH kinematics.
 * Proxies are conservative educational approximations aligned to DH joint origins and offsets.
 */
export function buildRobotCollisionProxies(
  dhRows: DHRow[],
  q: number[],
  robotId?: RobotId,
  baseHeight = 0.18
): RobotCollisionProxy[] {
  const fk = computeForwardKinematics(dhRows, q);
  const proxies: RobotCollisionProxy[] = [];

  // Pedestal base capsule strictly beneath Frame {0} (top cap clearance <= -0.025 m)
  if (baseHeight > 0.04) {
    const baseR = Math.min(0.065, Math.max(0.03, baseHeight * 0.28));
    const topZ = -baseR - 0.025;
    const botZ = Math.min(topZ - 0.01, -baseHeight + baseR);
    proxies.push({
      id: 'proxy-base',
      label: 'Base Pedestal',
      linkIndex: -1,
      primitive: {
        kind: 'capsule',
        a: [0, 0, botZ],
        b: [0, 0, topZ],
        radius: baseR,
      },
      isApproximation: true,
      note: 'Conservative cylinder-capsule approximation beneath World {0}.',
    });
  }

  for (let i = 0; i < dhRows.length; i++) {
    const row = dhRows[i];
    const eff = effectiveDHValues(row, q[i] ?? row.home);
    const oPrev = fk.origins[i];
    const zPrev = fk.zAxes[i];
    const pMid: Vec3 = [
      oPrev[0] + eff.d * zPrev[0],
      oPrev[1] + eff.d * zPrev[1],
      oPrev[2] + eff.d * zPrev[2],
    ];
    const oCurr = fk.origins[i + 1];

    const linkSpan = vec3Norm(vec3Sub(oCurr, oPrev));
    // Wrist distal links (e.g. PUMA J4..J6) have small radii; proximal links slightly thicker
    const radius =
      robotId === 'puma-560'
        ? i >= 3
          ? 0.036
          : i === 2
          ? 0.046
          : 0.058
        : i === dhRows.length - 1
        ? 0.034
        : 0.044;

    // Represent primary span cleanly (prefer pMid->oCurr when a != 0, or oPrev->oCurr)
    const segStart = linkSpan < 1e-4 ? oPrev : Math.abs(eff.d) > 0.01 && Math.abs(eff.a) > 0.01 ? oPrev : pMid.every(Number.isFinite) && vec3Norm(vec3Sub(oCurr, pMid)) > 0.02 ? pMid : oPrev;
    const segEnd = oCurr;

    // Trim endpoints slightly inside joint bearings so zero-clearance contacts aren't falsely flagged
    const spanVec = vec3Sub(segEnd, segStart);
    const dist = vec3Norm(spanVec);
    let a = segStart;
    let b = segEnd;
    if (dist > 0.06) {
      const trim = Math.min(0.02, dist * 0.12);
      const u = vec3Scale(spanVec, 1 / dist);
      a = vec3Add(segStart, vec3Scale(u, trim));
      b = vec3Sub(segEnd, vec3Scale(u, trim));
    }

    proxies.push({
      id: `proxy-link-${i}`,
      label: `Link ${i + 1}`,
      linkIndex: i,
      primitive: { kind: 'capsule', a, b, radius },
      isApproximation: true,
      note: 'Conservative capsule approximation along DH link segment.',
    });
  }

  return proxies;
}

export interface SelfCollisionContact {
  proxyAId: string;
  proxyBId: string;
  labelA: string;
  labelB: string;
  linkIndexA: number;
  linkIndexB: number;
  distance: number;
  penetrationDepth: number;
}

export interface ObstacleCollisionContact {
  proxyId: string;
  linkLabel: string;
  linkIndex: number;
  obstacleId: string;
  obstacleLabel: string;
  distance: number;
  penetrationDepth: number;
}

export interface RobotCollisionReport {
  colliding: boolean;
  selfCollisions: SelfCollisionContact[];
  obstacleCollisions: ObstacleCollisionContact[];
  minClearance: number;
  proxies: RobotCollisionProxy[];
}

function isLinkSpanZero(p: RobotCollisionProxy): boolean {
  return vec3Norm(vec3Sub(p.primitive.b, p.primitive.a)) < 1e-4;
}

function areMechanicallyAdjacent(
  proxiesByLink: Map<number, RobotCollisionProxy>,
  linkA: number,
  linkB: number
): boolean {
  const lo = Math.min(linkA, linkB);
  const hi = Math.max(linkA, linkB);
  if (hi - lo <= 1) return true;
  // If every intermediate DH link between lo and hi has zero physical length (virtual twist frame),
  // these two proxies meet directly at the same shared physical joint bearing.
  for (let k = lo + 1; k < hi; k++) {
    const mid = proxiesByLink.get(k);
    if (mid && !isLinkSpanZero(mid)) return false;
  }
  return true;
}

/**
 * Checks non-adjacent robot links for self-collision, excluding shared joint bearings
 * and zero-length spherical wrist coordinate frames (such as PUMA 560 J4-J6 coincidences).
 */
export function evaluateRobotCollisions(
  dhRows: DHRow[],
  q: number[],
  obstacles: CollisionObstacle[],
  robotId?: RobotId,
  baseHeight = 0.18
): RobotCollisionReport {
  const proxies = buildRobotCollisionProxies(dhRows, q, robotId, baseHeight);
  const proxiesByLink = new Map<number, RobotCollisionProxy>();
  for (const p of proxies) proxiesByLink.set(p.linkIndex, p);
  const selfCollisions: SelfCollisionContact[] = [];
  const obstacleCollisions: ObstacleCollisionContact[] = [];
  let minClearance = Infinity;

  // 1. Self-collision checks between non-adjacent links
  for (let i = 0; i < proxies.length; i++) {
    for (let j = i + 1; j < proxies.length; j++) {
      const pa = proxies[i];
      const pb = proxies[j];

      // Exclude adjacent links and links separated only by zero-length virtual DH frames
      if (areMechanicallyAdjacent(proxiesByLink, pa.linkIndex, pb.linkIndex)) continue;

      // Exclude degenerate zero-length coordinate frames
      if (isLinkSpanZero(pa) || isLinkSpanZero(pb)) continue;

      // Skip coincident spherical wrist axes (PUMA 560 J4-J6)
      if (pa.linkIndex >= 3 && pb.linkIndex >= 3 && robotId === 'puma-560') {
        continue;
      }

      const res = intersectCapsuleCapsule(pa.primitive, pb.primitive);
      minClearance = Math.min(minClearance, res.colliding ? -res.penetrationDepth : res.distance);
      if (res.colliding) {
        selfCollisions.push({
          proxyAId: pa.id,
          proxyBId: pb.id,
          labelA: pa.label,
          labelB: pb.label,
          linkIndexA: pa.linkIndex,
          linkIndexB: pb.linkIndex,
          distance: res.distance,
          penetrationDepth: res.penetrationDepth,
        });
      }
    }
  }

  // 2. Environment obstacle checks
  const activeObstacles = obstacles.filter((o) => o.enabled);
  for (const obs of activeObstacles) {
    const obsPrim = obstacleToPrimitive(obs);
    for (const proxy of proxies) {
      if (isLinkSpanZero(proxy)) continue;
      // Pedestal is static relative to floor obstacles unless obstacle overlaps it; check kinematic links + pedestal
      const res = intersectPrimitives(proxy.primitive, obsPrim);
      minClearance = Math.min(minClearance, res.colliding ? -res.penetrationDepth : res.distance);
      if (res.colliding) {
        obstacleCollisions.push({
          proxyId: proxy.id,
          linkLabel: proxy.label,
          linkIndex: proxy.linkIndex,
          obstacleId: obs.id,
          obstacleLabel: obs.label,
          distance: res.distance,
          penetrationDepth: res.penetrationDepth,
        });
      }
    }
  }

  if (!Number.isFinite(minClearance)) {
    minClearance = 0;
  }

  return {
    colliding: selfCollisions.length > 0 || obstacleCollisions.length > 0,
    selfCollisions,
    obstacleCollisions,
    minClearance,
    proxies,
  };
}

export interface PathCollisionSampleReport {
  sampleIndex: number;
  t: number;
  colliding: boolean;
  minClearance: number;
  collidingLinks: string[];
  collidingObstacles: string[];
  selfCollisionPairs: string[];
}

export interface PathCollisionValidation {
  totalSamples: number;
  collisionFreeSamples: number;
  collisionFreePct: number;
  hasCollision: boolean;
  firstCollisionSample: number | null;
  firstCollisionTime: number | null;
  collidingLinks: string[];
  collidingObstacles: string[];
  minClearance: number;
  sampleReports: PathCollisionSampleReport[];
}

/**
 * Validates every joint configuration sample along a planned path against
 * non-adjacent self-collisions and enabled environment obstacles.
 * Reports exact first collision sample, involved links/obstacles, and min clearance.
 */
export function validatePathCollisions(
  dhRows: DHRow[],
  samples: Array<{ t: number; q: number[] }>,
  obstacles: CollisionObstacle[],
  robotId?: RobotId,
  baseHeight = 0.18
): PathCollisionValidation {
  if (samples.length === 0) {
    return {
      totalSamples: 0,
      collisionFreeSamples: 0,
      collisionFreePct: 100,
      hasCollision: false,
      firstCollisionSample: null,
      firstCollisionTime: null,
      collidingLinks: [],
      collidingObstacles: [],
      minClearance: 0,
      sampleReports: [],
    };
  }

  let collisionFreeSamples = 0;
  let firstCollisionSample: number | null = null;
  let firstCollisionTime: number | null = null;
  let globalMinClearance = Infinity;
  const linkSet = new Set<string>();
  const obsSet = new Set<string>();
  const sampleReports: PathCollisionSampleReport[] = [];

  for (let i = 0; i < samples.length; i++) {
    const smp = samples[i];
    const report = evaluateRobotCollisions(dhRows, smp.q, obstacles, robotId, baseHeight);
    globalMinClearance = Math.min(globalMinClearance, report.minClearance);

    const sampleLinks = new Set<string>();
    const sampleObs = new Set<string>();
    const selfPairs: string[] = [];

    for (const sc of report.selfCollisions) {
      sampleLinks.add(sc.labelA);
      sampleLinks.add(sc.labelB);
      linkSet.add(sc.labelA);
      linkSet.add(sc.labelB);
      selfPairs.push(`${sc.labelA} ↔ ${sc.labelB}`);
    }
    for (const oc of report.obstacleCollisions) {
      sampleLinks.add(oc.linkLabel);
      sampleObs.add(oc.obstacleLabel);
      linkSet.add(oc.linkLabel);
      obsSet.add(oc.obstacleLabel);
    }

    if (!report.colliding) {
      collisionFreeSamples++;
    } else if (firstCollisionSample === null) {
      firstCollisionSample = i;
      firstCollisionTime = smp.t;
    }

    sampleReports.push({
      sampleIndex: i,
      t: smp.t,
      colliding: report.colliding,
      minClearance: report.minClearance,
      collidingLinks: Array.from(sampleLinks),
      collidingObstacles: Array.from(sampleObs),
      selfCollisionPairs: selfPairs,
    });
  }

  return {
    totalSamples: samples.length,
    collisionFreeSamples,
    collisionFreePct: (collisionFreeSamples / samples.length) * 100,
    hasCollision: firstCollisionSample !== null,
    firstCollisionSample,
    firstCollisionTime,
    collidingLinks: Array.from(linkSet),
    collidingObstacles: Array.from(obsSet),
    minClearance: Number.isFinite(globalMinClearance) ? globalMinClearance : 0,
    sampleReports,
  };
}
