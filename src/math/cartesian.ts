/**
 * Cartesian Motion Planning Engine (Task Space -> Joint Space)
 * Pure TypeScript, zero Three.js/React/Zustand dependencies.
 *
 * Conventions:
 * - Position vectors are in World/Base Frame {0} in meters.
 * - Orientation boundaries use the lab's established intrinsic ZYX Roll-Pitch-Yaw convention
 *   R = Rz(yaw) * Ry(pitch) * Rx(roll).
 * - Internal orientation interpolation executes strictly on SO(3) via shortest-arc unit
 *   quaternion SLERP (never naive Euler angle linear interpolation).
 */

import { computeForwardKinematics, DHRow } from './dh';
import {
  analyzeJacobian,
  JacobianAnalysis,
  solveAllInverseKinematics,
} from './kinematics';
import {
  clamp,
  extractRPY,
  Mat3,
  mat3Multiply,
  mat3Transpose,
  mat4ExtractR,
  RAD2DEG,
  rpyToMat3,
  Vec3,
  vec3Norm,
  vec3Sub,
} from './matrix';
import type { RobotId } from './robots';

export interface CartesianWaypoint {
  id: string;
  label: string;
  position: Vec3;
  rpy: { roll: number; pitch: number; yaw: number }; // radians
}

export type CartesianInterpMethod = 'linear' | 'cubic' | 'quintic';

export interface UnitQuat {
  w: number;
  x: number;
  y: number;
  z: number;
}

/**
 * Converts a 3x3 proper rotation matrix R in SO(3) to a unit quaternion [w, x, y, z].
 */
export function mat3ToQuat(R: Mat3): UnitQuat {
  const tr = R[0][0] + R[1][1] + R[2][2];
  let w = 1, x = 0, y = 0, z = 0;

  if (tr > 0) {
    const s = Math.sqrt(tr + 1.0) * 2;
    w = 0.25 * s;
    x = (R[2][1] - R[1][2]) / s;
    y = (R[0][2] - R[2][0]) / s;
    z = (R[1][0] - R[0][1]) / s;
  } else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) {
    const s = Math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2;
    w = (R[2][1] - R[1][2]) / s;
    x = 0.25 * s;
    y = (R[0][1] + R[1][0]) / s;
    z = (R[0][2] + R[2][0]) / s;
  } else if (R[1][1] > R[2][2]) {
    const s = Math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2;
    w = (R[0][2] - R[2][0]) / s;
    x = (R[0][1] + R[1][0]) / s;
    y = 0.25 * s;
    z = (R[1][2] + R[2][1]) / s;
  } else {
    const s = Math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2;
    w = (R[1][0] - R[0][1]) / s;
    x = (R[0][2] + R[2][0]) / s;
    y = (R[1][2] + R[2][1]) / s;
    z = 0.25 * s;
  }

  const norm = Math.hypot(w, x, y, z) || 1;
  return { w: w / norm, x: x / norm, y: y / norm, z: z / norm };
}

/**
 * Converts a unit quaternion back to a 3x3 SO(3) rotation matrix.
 */
export function quatToMat3(qIn: UnitQuat): Mat3 {
  const norm = Math.hypot(qIn.w, qIn.x, qIn.y, qIn.z) || 1;
  const w = qIn.w / norm;
  const x = qIn.x / norm;
  const y = qIn.y / norm;
  const z = qIn.z / norm;

  const xx = x * x, yy = y * y, zz = z * z;
  const xy = x * y, xz = x * z, yz = y * z;
  const wx = w * x, wy = w * y, wz = w * z;

  return [
    [1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy)],
    [2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx)],
    [2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy)],
  ];
}

/**
 * Shortest-arc Spherical Linear Interpolation (SLERP) on SO(3).
 * Never exhibits gimbal-lock spin or Euler 2*pi wrap jumps.
 */
export function slerpMat3(R0: Mat3, R1: Mat3, u: number): Mat3 {
  const s = clamp(u, 0, 1);
  const q0 = mat3ToQuat(R0);
  let q1 = mat3ToQuat(R1);

  let dot = q0.w * q1.w + q0.x * q1.x + q0.y * q1.y + q0.z * q1.z;
  // Shortest-arc sign alignment
  if (dot < 0) {
    dot = -dot;
    q1 = { w: -q1.w, x: -q1.x, y: -q1.y, z: -q1.z };
  }

  if (dot > 0.9995) {
    return quatToMat3({
      w: q0.w + s * (q1.w - q0.w),
      x: q0.x + s * (q1.x - q0.x),
      y: q0.y + s * (q1.y - q0.y),
      z: q0.z + s * (q1.z - q0.z),
    });
  }

  const theta0 = Math.acos(clamp(dot, -1, 1));
  const sinTheta0 = Math.sin(theta0);
  const theta = theta0 * s;
  const sinTheta = Math.sin(theta);

  const w0 = Math.cos(theta) - (dot * sinTheta) / sinTheta0;
  const w1 = sinTheta / sinTheta0;

  return quatToQuatMat3(q0, q1, w0, w1);
}

function quatToQuatMat3(q0: UnitQuat, q1: UnitQuat, w0: number, w1: number): Mat3 {
  return quatToMat3({
    w: w0 * q0.w + w1 * q1.w,
    x: w0 * q0.x + w1 * q1.x,
    y: w0 * q0.y + w1 * q1.y,
    z: w0 * q0.z + w1 * q1.z,
  });
}

function evalTimeScaling(method: CartesianInterpMethod, uRaw: number): number {
  const u = clamp(uRaw, 0, 1);
  if (method === 'linear') return u;
  if (method === 'cubic') {
    const u2 = u * u;
    return 3 * u2 - 2 * u2 * u;
  }
  const u3 = u * u * u;
  return u3 * (10 + u * (-15 + 6 * u));
}

function mat3GeodesicError(Rcurr: Mat3, Rtarget: Mat3): number {
  const Rrel = mat3Multiply(mat3Transpose(Rcurr), Rtarget);
  const trace = Rrel[0][0] + Rrel[1][1] + Rrel[2][2];
  return Math.acos(clamp((trace - 1) / 2, -1, 1));
}

function jointDistanceWeighted(dhRows: DHRow[], a: number[], b: number[]): number {
  let sq = 0;
  for (let i = 0; i < dhRows.length; i++) {
    const diff = (a[i] ?? 0) - (b[i] ?? 0);
    // Scale prismatic meters roughly comparably to ~0.35 rad so mixed joints compare meaningfully
    const w = dhRows[i]?.jointType === 'P' ? 2.5 : 1.0;
    sq += (w * diff) * (w * diff);
  }
  return Math.sqrt(sq);
}

export interface CartesianSample {
  index: number;
  t: number;
  segmentIndex: number;
  desiredPosition: Vec3;
  desiredOrientation: Mat3;
  desiredRpy: { roll: number; pitch: number; yaw: number };
  q: number[];
  fkPosition: Vec3;
  fkRpy: { roll: number; pitch: number; yaw: number };
  posError: number;
  oriError: number;
  jointStep: number;
  withinLimits: boolean;
  reachable: boolean;
  branchLabel: string;
  branchChanged: boolean;
  jacobianStatus: JacobianAnalysis['status'];
  conditionNumber: number;
  minSingularValue: number;
  failureReason: string | null;
}

export interface CartesianPlanOptions {
  robotId: RobotId;
  dhRows: DHRow[];
  waypoints: CartesianWaypoint[];
  initialQ: number[];
  method?: CartesianInterpMethod;
  duration?: number;
  samplesPerSegment?: number;
  isCustomDH?: boolean;
  enforceOrientation?: boolean;
  discontinuityThresholdRad?: number;
}

export interface CartesianPlanResult {
  samples: CartesianSample[];
  method: CartesianInterpMethod;
  interpolationConvention: string;
  duration: number;
  totalWaypoints: number;
  totalSamples: number;
  reachableCount: number;
  unreachableSamples: number[];
  limitViolations: number[];
  singularSamples: number[];
  nearSingularSamples: number[];
  branchChanges: number[];
  discontinuitySamples: number[];
  completionPct: number;
  maxPosError: number;
  maxOriError: number;
  maxJointStep: number;
  failures: string[];
  warnings: string[];
}

/**
 * Generates an SO(3)-consistent Cartesian trajectory across waypoints and maps every
 * pose sample sequentially into joint space using the existing IK + FK verification engines.
 * Never silently skips unreachable samples or limit violations.
 */
export function planCartesianTrajectory(options: CartesianPlanOptions): CartesianPlanResult {
  const {
    robotId,
    dhRows,
    waypoints,
    initialQ,
    method = 'quintic',
    duration = 3.0,
    samplesPerSegment = 24,
    isCustomDH = false,
    discontinuityThresholdRad = 0.45,
  } = options;

  const enforceOrientation =
    options.enforceOrientation ?? (robotId === 'puma-560' || robotId === 'scara');

  const n = dhRows.length;
  const clampedDuration = clamp(duration, 0.2, 30);
  const segSamples = Math.max(4, Math.min(80, Math.round(samplesPerSegment)));

  if (waypoints.length < 2) {
    return {
      samples: [],
      method,
      interpolationConvention: 'World {0} linear/cubic/quintic position + SO(3) unit-quaternion SLERP (boundary ZYX RPY)',
      duration: clampedDuration,
      totalWaypoints: waypoints.length,
      totalSamples: 0,
      reachableCount: 0,
      unreachableSamples: [],
      limitViolations: [],
      singularSamples: [],
      nearSingularSamples: [],
      branchChanges: [],
      discontinuitySamples: [],
      completionPct: 0,
      maxPosError: 0,
      maxOriError: 0,
      maxJointStep: 0,
      failures: ['At least 2 Cartesian waypoints (Start and End) are required.'],
      warnings: [],
    };
  }

  const numSegments = waypoints.length - 1;
  const segDur = clampedDuration / numSegments;
  const rawTargets: Array<{
    t: number;
    segmentIndex: number;
    pos: Vec3;
    R: Mat3;
    rpy: { roll: number; pitch: number; yaw: number };
  }> = [];

  for (let seg = 0; seg < numSegments; seg++) {
    const wpA = waypoints[seg];
    const wpB = waypoints[seg + 1];
    const Ra = rpyToMat3(wpA.rpy.roll, wpA.rpy.pitch, wpA.rpy.yaw);
    const Rb = rpyToMat3(wpB.rpy.roll, wpB.rpy.pitch, wpB.rpy.yaw);
    const startK = seg === 0 ? 0 : 1;

    for (let k = startK; k <= segSamples; k++) {
      const u = k / segSamples;
      const s = evalTimeScaling(method, u);
      const pos: Vec3 = [
        wpA.position[0] + s * (wpB.position[0] - wpA.position[0]),
        wpA.position[1] + s * (wpB.position[1] - wpA.position[1]),
        wpA.position[2] + s * (wpB.position[2] - wpA.position[2]),
      ];
      const R = slerpMat3(Ra, Rb, s);
      const rpy = extractRPY([
        [R[0][0], R[0][1], R[0][2], 0],
        [R[1][0], R[1][1], R[1][2], 0],
        [R[2][0], R[2][1], R[2][2], 0],
        [0, 0, 0, 1],
      ]);
      rawTargets.push({
        t: seg * segDur + u * segDur,
        segmentIndex: seg,
        pos,
        R,
        rpy,
      });
    }
  }

  let seedQ = dhRows.map((r, i) => (Number.isFinite(initialQ[i]) ? initialQ[i] : r.home));
  let prevValidQ: number[] | null = null;
  let prevBranchLabel: string | null = null;

  const samples: CartesianSample[] = [];
  const unreachableSamples: number[] = [];
  const limitViolations: number[] = [];
  const singularSamples: number[] = [];
  const nearSingularSamples: number[] = [];
  const branchChanges: number[] = [];
  const discontinuitySamples: number[] = [];
  const failures: string[] = [];
  const warnings: string[] = [];

  let reachableCount = 0;
  let maxPosError = 0;
  let maxOriError = 0;
  let maxJointStep = 0;

  for (let idx = 0; idx < rawTargets.length; idx++) {
    const tgt = rawTargets[idx];
    const ikTarget =
      robotId === 'scara' && !isCustomDH && enforceOrientation
        ? { position: tgt.pos, yaw: tgt.rpy.yaw }
        : enforceOrientation
        ? { position: tgt.pos, orientation: tgt.R }
        : { position: tgt.pos };

    const report = solveAllInverseKinematics(robotId, dhRows, ikTarget, seedQ, isCustomDH);
    const validSols = report.solutions.filter((sol) => sol.success && sol.withinLimits && sol.fkVerified);

    let chosen = report.solutions[0];
    let reachable = false;
    let failureReason: string | null = null;

    if (validSols.length > 0) {
      reachable = true;
      // Pick verified in-limit branch closest to previous valid configuration for continuity
      chosen = validSols.reduce((best, cand) => {
        const dBest = jointDistanceWeighted(dhRows, best.q, seedQ);
        const dCand = jointDistanceWeighted(dhRows, cand.q, seedQ);
        return dCand < dBest ? cand : best;
      });
    } else {
      reachable = false;
      failureReason = chosen?.message ?? 'Cartesian sample is unreachable or violates joint limits.';
      unreachableSamples.push(idx);
      if (chosen && !chosen.withinLimits) {
        limitViolations.push(idx);
      }
    }

    const qSample = chosen ? [...chosen.q] : [...seedQ];
    const fk = computeForwardKinematics(dhRows, qSample);
    const posError = vec3Norm(vec3Sub(fk.position, tgt.pos));
    const oriError = mat3GeodesicError(mat4ExtractR(fk.endEffector), tgt.R);
    const withinLimits = chosen ? chosen.withinLimits : false;
    if (reachable && !withinLimits && !limitViolations.includes(idx)) {
      limitViolations.push(idx);
    }

    const jac = analyzeJacobian(dhRows, qSample, isCustomDH ? undefined : robotId);
    const minSv = jac.singularValues[jac.singularValues.length - 1] ?? 0;
    if (jac.status === 'Singular') {
      singularSamples.push(idx);
    } else if (jac.status === 'Near Singularity') {
      nearSingularSamples.push(idx);
    }

    const jointStep = prevValidQ ? jointDistanceWeighted(dhRows, qSample, prevValidQ) : 0;
    if (reachable && prevValidQ && jointStep > discontinuityThresholdRad) {
      discontinuitySamples.push(idx);
    }

    const branchLabel = chosen?.branchLabel ?? 'Unreachable';
    const branchChanged =
      reachable && prevBranchLabel !== null && branchLabel !== prevBranchLabel && prevBranchLabel !== 'Unreachable';
    if (branchChanged) {
      branchChanges.push(idx);
    }

    if (reachable) {
      reachableCount++;
      seedQ = [...qSample];
      prevValidQ = [...qSample];
      prevBranchLabel = branchLabel;
      maxPosError = Math.max(maxPosError, posError);
      maxOriError = Math.max(maxOriError, oriError);
      maxJointStep = Math.max(maxJointStep, jointStep);
    } else {
      // Do not advance prevBranchLabel if unreachable, keep seedQ anchored at last valid pose
      if (!prevValidQ) prevValidQ = [...seedQ];
    }

    samples.push({
      index: idx,
      t: tgt.t,
      segmentIndex: tgt.segmentIndex,
      desiredPosition: tgt.pos,
      desiredOrientation: tgt.R,
      desiredRpy: tgt.rpy,
      q: qSample.slice(0, n),
      fkPosition: fk.position,
      fkRpy: fk.rpy,
      posError,
      oriError,
      jointStep,
      withinLimits,
      reachable,
      branchLabel,
      branchChanged,
      jacobianStatus: jac.status,
      conditionNumber: jac.conditionNumber,
      minSingularValue: minSv,
      failureReason,
    });
  }

  if (unreachableSamples.length > 0) {
    failures.push(
      `${unreachableSamples.length} of ${rawTargets.length} Cartesian sample(s) are unreachable or out of workspace (first at sample #${unreachableSamples[0]}, t = ${rawTargets[unreachableSamples[0]].t.toFixed(2)} s).`
    );
  }
  if (limitViolations.length > 0) {
    failures.push(
      `Joint limit violations occurred at ${limitViolations.length} sample(s).`
    );
  }
  if (singularSamples.length > 0) {
    warnings.push(
      `Kinematic singularity encountered at ${singularSamples.length} sample(s) (rank deficiency or κ > 200).`
    );
  } else if (nearSingularSamples.length > 0) {
    warnings.push(
      `Path passes near a kinematic singularity at ${nearSingularSamples.length} sample(s).`
    );
  }
  if (branchChanges.length > 0) {
    warnings.push(
      `IK solution branch switched ${branchChanges.length} time(s) along the path; inspect joint plots for continuity.`
    );
  }
  if (discontinuitySamples.length > 0) {
    warnings.push(
      `Large joint-space step (> ${discontinuityThresholdRad.toFixed(2)} rad-eq, max ${maxJointStep.toFixed(2)}, ~${(maxJointStep * RAD2DEG).toFixed(1)}°) at ${discontinuitySamples.length} sample(s).`
    );
  }

  return {
    samples,
    method,
    interpolationConvention:
      method === 'linear'
        ? 'Linear Cartesian position + SO(3) unit-quaternion SLERP (boundary ZYX RPY)'
        : `${method === 'cubic' ? 'Cubic Hermite (zero boundary speed)' : 'Quintic (zero boundary speed & accel)'} path-parameterized position + SO(3) SLERP`,
    duration: clampedDuration,
    totalWaypoints: waypoints.length,
    totalSamples: rawTargets.length,
    reachableCount,
    unreachableSamples,
    limitViolations,
    singularSamples,
    nearSingularSamples,
    branchChanges,
    discontinuitySamples,
    completionPct: rawTargets.length > 0 ? (reachableCount / rawTargets.length) * 100 : 0,
    maxPosError,
    maxOriError,
    maxJointStep,
    failures,
    warnings,
  };
}

/**
 * Generates clean, guaranteed-reachable default waypoints for the active robot configuration.
 */
export function buildDefaultCartesianWaypoints(
  dhRows: DHRow[],
  q: number[]
): CartesianWaypoint[] {
  const fkStart = computeForwardKinematics(dhRows, q);

  // Perturb joints within limits so end waypoint is guaranteed reachable by construction
  const endQ = dhRows.map((row, i) => {
    const base = q[i] ?? row.home;
    const span = row.max - row.min;
    const delta = row.jointType === 'R' ? (i === 0 ? 0.35 : i === 1 ? -0.25 : 0.2) : 0.08;
    const candidate = base + (base + delta <= row.max - 0.05 ? delta : -Math.min(delta, span * 0.25));
    return clamp(candidate, row.min + 0.02, row.max - 0.02);
  });
  const fkEnd = computeForwardKinematics(dhRows, endQ);

  return [
    {
      id: 'wp-start',
      label: 'Start Pose',
      position: [...fkStart.position] as Vec3,
      rpy: { ...fkStart.rpy },
    },
    {
      id: 'wp-end',
      label: 'End Pose',
      position: [...fkEnd.position] as Vec3,
      rpy: { ...fkEnd.rpy },
    },
  ];
}
