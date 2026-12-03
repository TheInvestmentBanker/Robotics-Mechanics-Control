/**
 * Pure Trajectory Planning Engine (SI Units: rad, rad/s, rad/s^2 for R; m, m/s, m/s^2 for P; s for time)
 * - Cubic polynomial trajectories (4 boundary conditions: q0, qf, v0, vf)
 * - Quintic polynomial trajectories (6 boundary conditions: q0, qf, v0, vf, a0, af)
 * - Trapezoidal / LSPB velocity profiles (acceleration, constant cruise, deceleration, triangular fallback)
 * - Time-synchronized multi-joint trajectory planning
 * - Straight-line Cartesian path generation with waypoint IK & FK verification
 */

import { computeForwardKinematics, DHRow } from './dh';
import { solveInverseKinematics } from './kinematics';
import {
  clamp,
  Mat3,
  mat3Multiply,
  mat3Transpose,
  mat4ExtractR,
  rotationToAxisAngle,
  Vec3,
  vec3Norm,
  vec3Sub,
} from './matrix';
import type { RobotId } from './robots';

export type TrajectoryMethod = 'cubic' | 'quintic' | 'trapezoidal';

export interface TrajectorySample1D {
  t: number;
  position: number;
  velocity: number;
  acceleration: number;
}

function finiteOr(val: number, fallback: number): number {
  return Number.isFinite(val) ? val : fallback;
}

export function cubicTrajectory(
  q0: number,
  qf: number,
  v0: number,
  vf: number,
  T: number,
  t: number
): TrajectorySample1D {
  const sQ0 = finiteOr(q0, 0);
  const sQf = finiteOr(qf, sQ0);
  const sV0 = finiteOr(v0, 0);
  const sVf = finiteOr(vf, 0);
  const dur = Math.max(1e-4, finiteOr(T, 1));
  const tau = clamp(finiteOr(t, 0), 0, dur);
  const T2 = dur * dur;
  const T3 = T2 * dur;
  const dq = sQf - sQ0;

  const a0 = sQ0;
  const a1 = sV0;
  const a2 = (3 * dq - (2 * sV0 + sVf) * dur) / T2;
  const a3 = (-2 * dq + (sV0 + sVf) * dur) / T3;

  return {
    t: tau,
    position: a0 + a1 * tau + a2 * tau * tau + a3 * tau * tau * tau,
    velocity: a1 + 2 * a2 * tau + 3 * a3 * tau * tau,
    acceleration: 2 * a2 + 6 * a3 * tau,
  };
}

export function quinticTrajectory(
  q0: number,
  qf: number,
  v0: number,
  vf: number,
  a0: number,
  af: number,
  T: number,
  t: number
): TrajectorySample1D {
  const sQ0 = finiteOr(q0, 0);
  const sQf = finiteOr(qf, sQ0);
  const sV0 = finiteOr(v0, 0);
  const sVf = finiteOr(vf, 0);
  const sA0 = finiteOr(a0, 0);
  const sAf = finiteOr(af, 0);
  const dur = Math.max(1e-4, finiteOr(T, 1));
  const tau = clamp(finiteOr(t, 0), 0, dur);
  const T2 = dur * dur;
  const T3 = T2 * dur;
  const T4 = T3 * dur;
  const T5 = T4 * dur;
  const dq = sQf - sQ0;

  const c0 = sQ0;
  const c1 = sV0;
  const c2 = 0.5 * sA0;
  const c3 = (20 * dq - (8 * sVf + 12 * sV0) * dur - (3 * sA0 - sAf) * T2) / (2 * T3);
  const c4 = (-30 * dq + (14 * sVf + 16 * sV0) * dur + (3 * sA0 - 2 * sAf) * T2) / (2 * T4);
  const c5 = (12 * dq - 6 * (sVf + sV0) * dur + (sAf - sA0) * T2) / (2 * T5);

  const t2 = tau * tau;
  const t3 = t2 * tau;
  const t4 = t3 * tau;
  const t5 = t4 * tau;

  return {
    t: tau,
    position: c0 + c1 * tau + c2 * t2 + c3 * t3 + c4 * t4 + c5 * t5,
    velocity: c1 + 2 * c2 * tau + 3 * c3 * t2 + 4 * c4 * t3 + 5 * c5 * t4,
    acceleration: 2 * c2 + 6 * c3 * tau + 12 * c4 * t2 + 20 * c5 * t3,
  };
}

export interface TrapezoidalProfileMeta {
  duration: number;
  blendTime: number;
  cruiseVelocity: number;
  acceleration: number;
  isTriangular: boolean;
  durationExtended: boolean;
}

export function computeTrapezoidalMinDuration(
  q0: number,
  qf: number,
  vMax: number,
  aMax: number
): number {
  const sQ0 = finiteOr(q0, 0);
  const sQf = finiteOr(qf, sQ0);
  const dist = Math.abs(sQf - sQ0);
  if (dist < 1e-12) return 0;
  const vm = Math.max(1e-4, Math.abs(finiteOr(vMax, 1)));
  const am = Math.max(1e-4, Math.abs(finiteOr(aMax, 2)));
  if (dist <= (vm * vm) / am) {
    return 2 * Math.sqrt(dist / am);
  }
  return dist / vm + vm / am;
}

export function computeTrapezoidalMeta(
  q0: number,
  qf: number,
  vMax: number,
  aMax: number,
  T: number
): TrapezoidalProfileMeta {
  const sQ0 = finiteOr(q0, 0);
  const sQf = finiteOr(qf, sQ0);
  const dq = sQf - sQ0;
  const dist = Math.abs(dq);
  const sgn = dq >= 0 ? 1 : -1;
  const vm = Math.max(1e-4, Math.abs(finiteOr(vMax, 1)));
  const am = Math.max(1e-4, Math.abs(finiteOr(aMax, 2)));
  const reqT = Math.max(1e-4, finiteOr(T, 1));

  if (dist < 1e-12) {
    return {
      duration: reqT,
      blendTime: 0,
      cruiseVelocity: 0,
      acceleration: 0,
      isTriangular: false,
      durationExtended: false,
    };
  }

  const tMin = computeTrapezoidalMinDuration(q0, qf, vm, am);
  const dur = Math.max(reqT, tMin);
  const durationExtended = dur > reqT + 1e-9;

  // Solve tb * (dur - tb) = dist / am for blend time tb in (0, dur/2]
  const disc = Math.max(0, dur * dur - (4 * dist) / am);
  let tb = 0.5 * (dur - Math.sqrt(disc));
  let vc = am * tb;
  let aUsed = am;

  if (vc > vm + 1e-9) {
    // Cap cruise velocity at vm and widen blend duration within aMax
    vc = vm;
    tb = dur - dist / vm;
    aUsed = tb > 1e-9 ? vc / tb : am;
  }

  const isTriangular = Math.abs(dur - 2 * tb) < 1e-6;
  return {
    duration: dur,
    blendTime: tb,
    cruiseVelocity: sgn * vc,
    acceleration: sgn * aUsed,
    isTriangular,
    durationExtended,
  };
}

export function trapezoidalTrajectory(
  q0: number,
  qf: number,
  vMax: number,
  aMax: number,
  T: number,
  t: number
): TrajectorySample1D & { meta: TrapezoidalProfileMeta } {
  const sQ0 = finiteOr(q0, 0);
  const sQf = finiteOr(qf, sQ0);
  const meta = computeTrapezoidalMeta(sQ0, sQf, vMax, aMax, T);
  const { duration: dur, blendTime: tb, cruiseVelocity: vc, acceleration: a } = meta;
  const tau = clamp(finiteOr(t, 0), 0, dur);

  if (Math.abs(sQf - sQ0) < 1e-12) {
    return { t: tau, position: sQ0, velocity: 0, acceleration: 0, meta };
  }

  if (tau < tb) {
    return {
      t: tau,
      position: sQ0 + 0.5 * a * tau * tau,
      velocity: a * tau,
      acceleration: a,
      meta,
    };
  }

  if (tau <= dur - tb) {
    const qBlend = sQ0 + 0.5 * a * tb * tb;
    return {
      t: tau,
      position: qBlend + vc * (tau - tb),
      velocity: vc,
      acceleration: 0,
      meta,
    };
  }

  const rem = dur - tau;
  return {
    t: tau,
    position: sQf - 0.5 * a * rem * rem,
    velocity: a * rem,
    acceleration: -a,
    meta,
  };
}

export interface MultiJointTrajectoryParams {
  method: TrajectoryMethod;
  startQ: number[];
  targetQ: number[];
  initialVel?: number[];
  finalVel?: number[];
  initialAcc?: number[];
  finalAcc?: number[];
  vMax: number[];
  aMax: number[];
  duration: number;
  sampleCount?: number;
}

export interface MultiJointTrajectorySample {
  t: number;
  q: number[];
  qDot: number[];
  qDDot: number[];
}

export interface MultiJointTrajectoryResult {
  method: TrajectoryMethod;
  duration: number;
  durationExtended: boolean;
  samples: MultiJointTrajectorySample[];
  evaluateAt: (t: number) => MultiJointTrajectorySample;
}

function minDurationForMethod(
  method: TrajectoryMethod,
  q0: number,
  qf: number,
  vMax: number,
  aMax: number
): number {
  const dist = Math.abs(qf - q0);
  if (dist < 1e-12) return 0;
  const vm = Math.max(1e-4, Math.abs(vMax));
  const am = Math.max(1e-4, Math.abs(aMax));
  if (method === 'trapezoidal') {
    return computeTrapezoidalMinDuration(q0, qf, vm, am);
  }
  if (method === 'cubic') {
    // Peak |v| = 1.5 * |dq| / T, peak |a| = 6 * |dq| / T^2 (for v0=vf=0)
    return Math.max((1.5 * dist) / vm, Math.sqrt((6 * dist) / am));
  }
  // Quintic (v0=vf=a0=af=0): peak |v| = 1.875 * |dq| / T, peak |a| = 5.7735 * |dq| / T^2
  return Math.max((1.875 * dist) / vm, Math.sqrt((5.77350269 * dist) / am));
}

export function planMultiJointTrajectory(
  params: MultiJointTrajectoryParams
): MultiJointTrajectoryResult {
  const n = params.startQ.length;
  const reqT = Math.max(0.1, params.duration);
  let syncedT = reqT;

  for (let i = 0; i < n; i++) {
    const tMin = minDurationForMethod(
      params.method,
      params.startQ[i],
      params.targetQ[i] ?? params.startQ[i],
      params.vMax[i] ?? 2,
      params.aMax[i] ?? 4
    );
    if (tMin > syncedT) syncedT = tMin;
  }

  const durationExtended = syncedT > reqT + 1e-9;

  const evaluateAt = (t: number): MultiJointTrajectorySample => {
    const tau = clamp(t, 0, syncedT);
    const q: number[] = new Array<number>(n);
    const qDot: number[] = new Array<number>(n);
    const qDDot: number[] = new Array<number>(n);

    for (let i = 0; i < n; i++) {
      const q0 = params.startQ[i];
      const qf = params.targetQ[i] ?? q0;
      const v0 = params.initialVel?.[i] ?? 0;
      const vf = params.finalVel?.[i] ?? 0;
      const a0 = params.initialAcc?.[i] ?? 0;
      const af = params.finalAcc?.[i] ?? 0;
      const vm = params.vMax[i] ?? 2;
      const am = params.aMax[i] ?? 4;

      const s =
        params.method === 'cubic'
          ? cubicTrajectory(q0, qf, v0, vf, syncedT, tau)
          : params.method === 'quintic'
          ? quinticTrajectory(q0, qf, v0, vf, a0, af, syncedT, tau)
          : trapezoidalTrajectory(q0, qf, vm, am, syncedT, tau);

      q[i] = s.position;
      qDot[i] = s.velocity;
      qDDot[i] = s.acceleration;
    }

    return { t: tau, q, qDot, qDDot };
  };

  const count = Math.max(20, Math.min(400, params.sampleCount ?? 150));
  const samples: MultiJointTrajectorySample[] = [];
  for (let k = 0; k <= count; k++) {
    samples.push(evaluateAt((k / count) * syncedT));
  }

  return {
    method: params.method,
    duration: syncedT,
    durationExtended,
    samples,
    evaluateAt,
  };
}

function axisAngleToMat3(axis: Vec3, angle: number): Mat3 {
  const c = Math.cos(angle);
  const s = Math.sin(angle);
  const v = 1 - c;
  const [kx, ky, kz] = axis;
  return [
    [kx * kx * v + c, kx * ky * v - kz * s, kx * kz * v + ky * s],
    [kx * ky * v + kz * s, ky * ky * v + c, ky * kz * v - kx * s],
    [kx * kz * v - ky * s, ky * kz * v + kx * s, kz * kz * v + c],
  ];
}

export interface CartesianPathResult {
  success: boolean;
  waypointsQ: number[][];
  positions: Vec3[];
  failedStepIndex: number | null;
  maxPositionError: number;
  message: string;
}

/**
 * Generates a straight-line Cartesian path in World {0} from FK(startQ) to targetPos,
 * solving IK sequentially along intermediate points and verifying every waypoint with FK.
 * Rejects unreachable intermediate poses instead of silently teleporting.
 */
export function planCartesianPath(
  robotId: RobotId,
  dhRows: DHRow[],
  startQ: number[],
  targetPos: Vec3,
  targetOrientation?: Mat3,
  steps = 20,
  isCustomDH = false
): CartesianPathResult {
  const nSteps = Math.max(2, Math.min(60, Math.round(steps)));
  const startFK = computeForwardKinematics(dhRows, startQ);
  const p0 = startFK.position;
  const R0 = mat4ExtractR(startFK.endEffector);

  let relAxis: Vec3 = [0, 0, 1];
  let relAngle = 0;
  if (targetOrientation) {
    const Rrel = mat3Multiply(mat3Transpose(R0), targetOrientation);
    const aa = rotationToAxisAngle([
      [Rrel[0][0], Rrel[0][1], Rrel[0][2], 0],
      [Rrel[1][0], Rrel[1][1], Rrel[1][2], 0],
      [Rrel[2][0], Rrel[2][1], Rrel[2][2], 0],
      [0, 0, 0, 1],
    ]);
    relAxis = aa.axis;
    relAngle = aa.angle;
  }

  const waypointsQ: number[][] = [[...startQ]];
  const positions: Vec3[] = [p0];
  let prevQ = [...startQ];
  let maxPositionError = 0;

  for (let k = 1; k <= nSteps; k++) {
    const s = k / nSteps;
    const p: Vec3 = [
      p0[0] + s * (targetPos[0] - p0[0]),
      p0[1] + s * (targetPos[1] - p0[1]),
      p0[2] + s * (targetPos[2] - p0[2]),
    ];
    const Rk = targetOrientation
      ? mat3Multiply(R0, axisAngleToMat3(relAxis, s * relAngle))
      : undefined;

    const ik = solveInverseKinematics(
      robotId,
      dhRows,
      { position: p, orientation: Rk },
      prevQ,
      isCustomDH
    );

    if (!ik.success) {
      return {
        success: false,
        waypointsQ,
        positions,
        failedStepIndex: k,
        maxPositionError: Math.max(maxPositionError, ik.positionError),
        message: `Cartesian path blocked at waypoint ${k}/${nSteps}: ${ik.message}`,
      };
    }

    const fkCheck = computeForwardKinematics(dhRows, ik.q);
    const posErr = vec3Norm(vec3Sub(fkCheck.position, p));
    maxPositionError = Math.max(maxPositionError, posErr);
    if (posErr > 2e-3) {
      return {
        success: false,
        waypointsQ,
        positions,
        failedStepIndex: k,
        maxPositionError,
        message: `Cartesian waypoint ${k}/${nSteps} failed FK verification (err ${(posErr * 1000).toFixed(2)} mm).`,
      };
    }

    waypointsQ.push(ik.q);
    positions.push(fkCheck.position);
    prevQ = ik.q;
  }

  return {
    success: true,
    waypointsQ,
    positions,
    failedStepIndex: null,
    maxPositionError,
    message: `Verified ${nSteps}-segment Cartesian path (max FK error ${(maxPositionError * 1000).toFixed(3)} mm).`,
  };
}
