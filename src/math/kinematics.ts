/**
 * Inverse Kinematics (Analytical & Damped Least-Squares Numerical),
 * Geometric Jacobian, Singular Values, Manipulability & Workspace Sampling
 */

import { computeForwardKinematics, DHRow } from './dh';
import {
  clamp,
  Mat3,
  Mat4,
  mat3Multiply,
  mat3Transpose,
  mat4ExtractP,
  mat4ExtractR,
  matMul,
  matT,
  matVecMul,
  orientationError,
  solveLinearSystem,
  symmetricEigenvaluesJacobi,
  Vec3,
  vec3Cross,
  vec3Norm,
  vec3Sub,
  wrapAngle,
} from './matrix';
import { RobotId } from './robots';

export interface JacobianAnalysis {
  /** Full 6 x n geometric Jacobian [J_v; J_w] */
  J: number[][];
  /** 3 x n linear velocity Jacobian */
  Jv: number[][];
  /** 3 x n angular velocity Jacobian */
  Jw: number[][];
  /** Task-relevant sub-Jacobian used for rank & manipulability */
  taskRowsLabel: string;
  singularValues: number[];
  manipulability: number;
  conditionNumber: number;
  rank: number;
  maxRank: number;
  status: 'Nominal' | 'Near Singularity' | 'Singular';
}

export function computeGeometricJacobian(dhRows: DHRow[], q: number[]): number[][] {
  const fk = computeForwardKinematics(dhRows, q);
  const n = dhRows.length;
  const oN = fk.origins[n];
  const J: number[][] = Array.from({ length: 6 }, () => new Array<number>(n).fill(0));

  for (let i = 0; i < n; i++) {
    const zPrev = fk.zAxes[i];
    const oPrev = fk.origins[i];
    if (dhRows[i].jointType === 'R') {
      const diff = vec3Sub(oN, oPrev);
      const jv = vec3Cross(zPrev, diff);
      J[0][i] = jv[0];
      J[1][i] = jv[1];
      J[2][i] = jv[2];
      J[3][i] = zPrev[0];
      J[4][i] = zPrev[1];
      J[5][i] = zPrev[2];
    } else {
      J[0][i] = zPrev[0];
      J[1][i] = zPrev[1];
      J[2][i] = zPrev[2];
      J[3][i] = 0;
      J[4][i] = 0;
      J[5][i] = 0;
    }
  }
  return J;
}

export function analyzeJacobian(dhRows: DHRow[], q: number[], robotId?: RobotId): JacobianAnalysis {
  const J = computeGeometricJacobian(dhRows, q);
  const Jv = J.slice(0, 3);
  const Jw = J.slice(3, 6);
  const n = dhRows.length;

  let Jtask: number[][];
  let taskRowsLabel: string;

  if (n === 2 && robotId === 'planar-2r') {
    Jtask = [J[0], J[1]];
    taskRowsLabel = 'Planar XY (2×2)';
  } else if (n === 4 && robotId === 'scara') {
    Jtask = [J[0], J[1], J[2], J[5]];
    taskRowsLabel = 'SCARA XYZ + ωz (4×4)';
  } else if (n < 6) {
    Jtask = Jv;
    taskRowsLabel = `Translational XYZ (3×${n})`;
  } else {
    Jtask = J;
    taskRowsLabel = `Full 6-DOF Spatial (6×${n})`;
  }

  const m = Jtask.length;
  const maxRank = Math.min(m, n);
  // Compute eigenvalues of smaller Gram matrix (Jtask * Jtask^T or Jtask^T * Jtask)
  const gram = m <= n ? matMul(Jtask, matT(Jtask)) : matMul(matT(Jtask), Jtask);
  const eigs = symmetricEigenvaluesJacobi(gram);
  const singularValues = eigs.slice(0, maxRank).map((e) => Math.sqrt(Math.max(0, e)));

  const sigmaMax = singularValues[0] ?? 0;
  const sigmaMin = singularValues[singularValues.length - 1] ?? 0;
  const manipulability = singularValues.reduce((acc, s) => acc * s, 1);
  const conditionNumber = sigmaMin > 1e-9 ? sigmaMax / sigmaMin : Infinity;

  const rankTol = Math.max(1e-4, sigmaMax * 1e-3);
  const rank = singularValues.filter((s) => s > rankTol).length;

  let status: JacobianAnalysis['status'] = 'Nominal';
  if (rank < maxRank || sigmaMin < 1e-3 || conditionNumber > 200) {
    status = 'Singular';
  } else if (conditionNumber > 35 || sigmaMin < 0.03) {
    status = 'Near Singularity';
  }

  return {
    J,
    Jv,
    Jw,
    taskRowsLabel,
    singularValues,
    manipulability,
    conditionNumber,
    rank,
    maxRank,
    status,
  };
}

export function mapJointVelocities(J: number[][], qDot: number[]): { linear: Vec3; angular: Vec3 } {
  const twist = matVecMul(J, qDot);
  return {
    linear: [twist[0], twist[1], twist[2]],
    angular: [twist[3], twist[4], twist[5]],
  };
}

export interface IKTarget {
  position: Vec3;
  /** Optional desired rotation matrix (used for 6-DOF PUMA 560 or SCARA yaw). */
  orientation?: Mat3;
  /** Desired yaw angle for SCARA tool roll (rad). */
  yaw?: number;
  branchIndex?: number;
}

export interface IKResult {
  success: boolean;
  method: 'Analytical' | 'Analytical Decoupled (6-DOF)' | 'Damped Least-Squares (Numerical)';
  q: number[];
  branchLabel: string;
  positionError: number;
  orientationError: number;
  withinLimits: boolean;
  message: string;
}

function checkLimits(dhRows: DHRow[], q: number[]): boolean {
  for (let i = 0; i < dhRows.length; i++) {
    if (q[i] < dhRows[i].min - 1e-4 || q[i] > dhRows[i].max + 1e-4) return false;
  }
  return true;
}

function clampToLimits(dhRows: DHRow[], q: number[]): number[] {
  return q.map((v, i) => clamp(v, dhRows[i].min, dhRows[i].max));
}

function evaluatePoseError(
  dhRows: DHRow[],
  q: number[],
  targetPos: Vec3,
  targetR?: Mat3
): { posErr: number; rotErr: number } {
  const fk = computeForwardKinematics(dhRows, q);
  const posErr = vec3Norm(vec3Sub(fk.position, targetPos));
  let rotErr = 0;
  if (targetR) {
    const eO = orientationError(mat4ExtractR(fk.endEffector), targetR);
    rotErr = vec3Norm(eO);
  }
  return { posErr, rotErr };
}

/**
 * Damped Least-Squares (Levenberg-Marquardt) numerical IK solver.
 * Works for arbitrary user-modified DH tables and serves as verification/fallback.
 */
export function solveNumericalIK(
  dhRows: DHRow[],
  targetPos: Vec3,
  initialQ: number[],
  targetR?: Mat3,
  options: { maxIter?: number; lambda?: number; tolPos?: number; tolRot?: number } = {}
): IKResult {
  const maxIter = options.maxIter ?? 120;
  const lambda = options.lambda ?? 0.04;
  const tolPos = options.tolPos ?? 1e-4;
  const tolRot = options.tolRot ?? 1e-3;

  const n = dhRows.length;
  const useOri = Boolean(targetR && n >= 6);
  const q = [...initialQ];

  for (let iter = 0; iter < maxIter; iter++) {
    const fk = computeForwardKinematics(dhRows, q);
    const eP = vec3Sub(targetPos, fk.position);
    const posErr = vec3Norm(eP);

    let errVec: number[];
    let Jsub: number[][];
    let rotErr = 0;

    const J = computeGeometricJacobian(dhRows, q);
    if (useOri && targetR) {
      const eO = orientationError(mat4ExtractR(fk.endEffector), targetR);
      rotErr = vec3Norm(eO);
      errVec = [eP[0], eP[1], eP[2], eO[0], eO[1], eO[2]];
      Jsub = J;
    } else {
      errVec = [eP[0], eP[1], eP[2]];
      Jsub = J.slice(0, 3);
    }

    if (posErr < tolPos && (!useOri || rotErr < tolRot)) {
      const withinLimits = checkLimits(dhRows, q);
      return {
        success: true,
        method: 'Damped Least-Squares (Numerical)',
        q: q.map((v, i) => (dhRows[i].jointType === 'R' ? wrapAngle(v) : v)),
        branchLabel: 'Iterative DLS',
        positionError: posErr,
        orientationError: rotErr,
        withinLimits,
        message: withinLimits
          ? `Converged in ${iter} iterations (pos err ${(posErr * 1000).toFixed(2)} mm).`
          : `Converged to pose, but at least one joint exceeded nominal range.`,
      };
    }

    // Solve (J * J^T + lambda^2 I) y = e, then dq = J^T y
    const JT = matT(Jsub);
    const JJT = matMul(Jsub, JT);
    for (let i = 0; i < JJT.length; i++) {
      JJT[i][i] += lambda * lambda;
    }
    const y = solveLinearSystem(JJT, errVec);
    if (!y) break;
    const dq = matVecMul(JT, y);

    for (let i = 0; i < n; i++) {
      const step = clamp(dq[i], -0.25, 0.25);
      q[i] = clamp(q[i] + step, dhRows[i].min, dhRows[i].max);
    }
  }

  const finalErr = evaluatePoseError(dhRows, q, targetPos, useOri ? targetR : undefined);
  const ok = finalErr.posErr < 0.005 && (!useOri || finalErr.rotErr < 0.05);
  return {
    success: ok,
    method: 'Damped Least-Squares (Numerical)',
    q,
    branchLabel: 'Iterative DLS',
    positionError: finalErr.posErr,
    orientationError: finalErr.rotErr,
    withinLimits: checkLimits(dhRows, q),
    message: ok
      ? `Converged within tolerance (pos err ${(finalErr.posErr * 1000).toFixed(2)} mm).`
      : `Target outside reachable workspace or blocked by joint limits (residual ${(finalErr.posErr * 1000).toFixed(1)} mm).`,
  };
}

/**
 * Analytical Inverse Kinematics dispatcher for all 6 documented robot presets.
 * Automatically verifies FK(q) against target and falls back to DLS if DH table was structurally altered.
 */
export function solveInverseKinematics(
  robotId: RobotId,
  dhRows: DHRow[],
  target: IKTarget,
  currentQ: number[],
  isCustomDH = false
): IKResult {
  if (isCustomDH) {
    return solveNumericalIK(dhRows, target.position, currentQ, target.orientation);
  }

  const [px, py, pz] = target.position;
  const branch = target.branchIndex ?? 0;

  if (robotId === 'planar-2r') {
    const a1 = dhRows[0].a;
    const a2 = dhRows[1].a;
    const r2 = px * px + py * py;
    const r = Math.sqrt(r2);
    if (Math.abs(pz) > 0.02) {
      return {
        success: false,
        method: 'Analytical',
        q: currentQ,
        branchLabel: branch === 0 ? 'Elbow Down' : 'Elbow Up',
        positionError: Math.abs(pz),
        orientationError: 0,
        withinLimits: true,
        message: `Planar 2R is constrained to z = 0 (target z = ${pz.toFixed(3)} m).`,
      };
    }
    const c2 = (r2 - a1 * a1 - a2 * a2) / (2 * a1 * a2);
    if (c2 < -1 - 1e-6 || c2 > 1 + 1e-6 || r < 1e-9) {
      return {
        success: false,
        method: 'Analytical',
        q: currentQ,
        branchLabel: branch === 0 ? 'Elbow Down' : 'Elbow Up',
        positionError: Math.max(0, r - (a1 + a2), Math.abs(a1 - a2) - r),
        orientationError: 0,
        withinLimits: false,
        message: `Unreachable: radial distance ${r.toFixed(3)} m outside [${Math.abs(a1 - a2).toFixed(2)}, ${(a1 + a2).toFixed(2)}] m.`,
      };
    }
    const c2Clamped = clamp(c2, -1, 1);
    const s2 = (branch === 0 ? 1 : -1) * Math.sqrt(Math.max(0, 1 - c2Clamped * c2Clamped));
    const q2 = Math.atan2(s2, c2Clamped) - dhRows[1].thetaOffset;
    const q1 = Math.atan2(py, px) - Math.atan2(a2 * s2, a1 + a2 * c2Clamped) - dhRows[0].thetaOffset;
    const sol = [wrapAngle(q1), wrapAngle(q2)];
    const within = checkLimits(dhRows, sol);
    const err = evaluatePoseError(dhRows, sol, [px, py, 0]);
    return {
      success: within && err.posErr < 1e-4,
      method: 'Analytical',
      q: within ? sol : clampToLimits(dhRows, sol),
      branchLabel: branch === 0 ? 'Elbow Down' : 'Elbow Up',
      positionError: err.posErr,
      orientationError: 0,
      withinLimits: within,
      message: within
        ? `Exact analytical 2R solution (${branch === 0 ? 'Elbow Down' : 'Elbow Up'}).`
        : `Analytical solution exceeds joint limits.`,
    };
  }

  if (robotId === 'rrp-spherical') {
    const d1 = dhRows[0].dOffset;
    const d2 = dhRows[1].dOffset;
    const rXY2 = px * px + py * py;
    if (rXY2 < d2 * d2 - 1e-6) {
      return {
        success: false,
        method: 'Analytical',
        q: currentQ,
        branchLabel: branch === 0 ? 'Right Shoulder' : 'Left Shoulder',
        positionError: Math.max(0, d2 - Math.sqrt(rXY2)),
        orientationError: 0,
        withinLimits: false,
        message: `Target inside shoulder-offset dead cylinder (r_xy < d₂ = ${d2.toFixed(3)} m).`,
      };
    }
    const root = Math.sqrt(Math.max(0, rXY2 - d2 * d2));
    const sgn = branch === 0 ? 1 : -1;
    // x = c1*s2*d3 - s1*d2, y = s1*s2*d3 + c1*d2 => -s1*x + c1*y = d2
    const q1 = wrapAngle(Math.atan2(py, px) - Math.atan2(d2, sgn * root));
    const radial = Math.cos(q1) * px + Math.sin(q1) * py; // = s2 * d3
    const dz = pz - d1; // = c2 * d3
    const d3 = Math.hypot(radial, dz);
    const q2 = wrapAngle(Math.atan2(radial, dz));
    const sol = [q1, q2, d3 - dhRows[2].dOffset];
    const within = checkLimits(dhRows, sol);
    const err = evaluatePoseError(dhRows, sol, target.position);
    return {
      success: within && err.posErr < 1e-4,
      method: 'Analytical',
      q: within ? sol : clampToLimits(dhRows, sol),
      branchLabel: branch === 0 ? 'Right Shoulder' : 'Left Shoulder',
      positionError: err.posErr,
      orientationError: 0,
      withinLimits: within,
      message: within
        ? `Exact analytical RRP spherical solution (d₃ = ${d3.toFixed(3)} m).`
        : `Solution violates joint limits (d₃ = ${d3.toFixed(3)} m, allowed [${dhRows[2].min}, ${dhRows[2].max}] m).`,
    };
  }

  if (robotId === 'rpp-cylindrical') {
    const d1 = dhRows[0].dOffset;
    const d3 = Math.hypot(px, py);
    const q1 = d3 > 1e-7 ? wrapAngle(Math.atan2(py, px)) : currentQ[0];
    const d2 = pz - d1;
    const sol = [q1, d2 - dhRows[1].dOffset, d3 - dhRows[2].dOffset];
    const within = checkLimits(dhRows, sol);
    const err = evaluatePoseError(dhRows, sol, target.position);
    return {
      success: within && err.posErr < 1e-4,
      method: 'Analytical',
      q: within ? sol : clampToLimits(dhRows, sol),
      branchLabel: 'Direct Cylindrical',
      positionError: err.posErr,
      orientationError: 0,
      withinLimits: within,
      message: within
        ? `Exact cylindrical IK (θ₁ = ${((q1 * 180) / Math.PI).toFixed(1)}°, d₂ = ${d2.toFixed(3)} m, d₃ = ${d3.toFixed(3)} m).`
        : `Target exceeds prismatic stroke limits.`,
    };
  }

  if (robotId === 'prp-gantry') {
    const d1Offset = dhRows[0].dOffset;
    const d2 = dhRows[1].dOffset;
    const d3 = Math.hypot(px, py);
    const q2 = d3 > 1e-7 ? wrapAngle(Math.atan2(py, px)) : currentQ[1];
    const q1 = pz - d2 - d1Offset;
    const sol = [q1, q2, d3 - dhRows[2].dOffset];
    const within = checkLimits(dhRows, sol);
    const err = evaluatePoseError(dhRows, sol, target.position);
    return {
      success: within && err.posErr < 1e-4,
      method: 'Analytical',
      q: within ? sol : clampToLimits(dhRows, sol),
      branchLabel: 'Direct Turret',
      positionError: err.posErr,
      orientationError: 0,
      withinLimits: within,
      message: within
        ? `Exact PRP IK (d₁ = ${(q1 + d1Offset).toFixed(3)} m, θ₂ = ${((q2 * 180) / Math.PI).toFixed(1)}°, d₃ = ${d3.toFixed(3)} m).`
        : `Target exceeds vertical or radial stroke limits.`,
    };
  }

  if (robotId === 'scara') {
    const a1 = dhRows[0].a;
    const a2 = dhRows[1].a;
    const d1 = dhRows[0].dOffset;
    const d4 = dhRows[3].dOffset;
    const r2 = px * px + py * py;
    const r = Math.sqrt(r2);
    const c2 = (r2 - a1 * a1 - a2 * a2) / (2 * a1 * a2);
    if (c2 < -1 - 1e-6 || c2 > 1 + 1e-6) {
      return {
        success: false,
        method: 'Analytical',
        q: currentQ,
        branchLabel: branch === 0 ? 'Elbow Down' : 'Elbow Up',
        positionError: Math.max(0, r - (a1 + a2), Math.abs(a1 - a2) - r),
        orientationError: 0,
        withinLimits: false,
        message: `Target XY radius ${r.toFixed(3)} m outside SCARA reach [${Math.abs(a1 - a2).toFixed(2)}, ${(a1 + a2).toFixed(2)}] m.`,
      };
    }
    const c2Clamped = clamp(c2, -1, 1);
    const s2 = (branch === 0 ? 1 : -1) * Math.sqrt(Math.max(0, 1 - c2Clamped * c2Clamped));
    const q2 = wrapAngle(Math.atan2(s2, c2Clamped));
    const q1 = wrapAngle(Math.atan2(py, px) - Math.atan2(a2 * s2, a1 + a2 * c2Clamped));
    const d3 = d1 - d4 - pz;
    // In SCARA, tool x-axis angle in XY plane is q1 + q2 - q4
    const desiredYaw = target.yaw ?? (target.orientation ? Math.atan2(target.orientation[1][0], target.orientation[0][0]) : currentQ[0] + currentQ[1] - currentQ[3]);
    const q4 = wrapAngle(q1 + q2 - desiredYaw);
    const sol = [q1, q2, d3, q4];
    const within = checkLimits(dhRows, sol);
    const err = evaluatePoseError(dhRows, sol, target.position);
    return {
      success: within && err.posErr < 1e-4,
      method: 'Analytical',
      q: within ? sol : clampToLimits(dhRows, sol),
      branchLabel: branch === 0 ? 'Elbow Down' : 'Elbow Up',
      positionError: err.posErr,
      orientationError: 0,
      withinLimits: within,
      message: within
        ? `Exact SCARA 4-DOF solution (${branch === 0 ? 'Elbow Down' : 'Elbow Up'}).`
        : `Solution violates quill Z or joint angular limits (d₃ = ${d3.toFixed(3)} m).`,
    };
  }

  // PUMA 560: Exact Kinematic Decoupling (Corke / Armstrong-Khatib-Burdick Standard DH)
  const a2 = dhRows[1].a;
  const a3 = dhRows[2].a;
  const d3 = dhRows[2].dOffset;
  const d4 = dhRows[3].dOffset;
  const d6 = dhRows[5].dOffset;

  const fkCurr = computeForwardKinematics(dhRows, currentQ);
  const Rtarget: Mat3 = target.orientation ?? mat4ExtractR(fkCurr.endEffector);

  // Wrist center p_w = p_target - d6 * R_target * e3
  const pw: Vec3 = [
    px - d6 * Rtarget[0][2],
    py - d6 * Rtarget[1][2],
    pz - d6 * Rtarget[2][2],
  ];

  const elbowSign = branch % 2 === 0 ? 1 : -1;
  const wristFlip = branch >= 2;
  const branchLabels = [
    'Elbow Up · Non-Flip',
    'Elbow Down · Non-Flip',
    'Elbow Up · Wrist Flip',
    'Elbow Down · Wrist Flip',
  ];
  const branchLabel = branchLabels[branch] ?? branchLabels[0];

  const rXY2 = pw[0] * pw[0] + pw[1] * pw[1];
  if (rXY2 < d3 * d3 - 1e-6) {
    return {
      success: false,
      method: 'Analytical Decoupled (6-DOF)',
      q: currentQ,
      branchLabel,
      positionError: Math.max(0, Math.abs(d3) - Math.sqrt(rXY2)),
      orientationError: 0,
      withinLimits: false,
      message: `Wrist center inside PUMA shoulder-offset cylinder (r_xy < d₃ = ${d3.toFixed(4)} m).`,
    };
  }

  // Right shoulder solution: sin(q1)*px - cos(q1)*py = d3
  const phi1 = Math.atan2(pw[1], pw[0]);
  const q1 = wrapAngle(phi1 + Math.atan2(d3, Math.sqrt(Math.max(0, rXY2 - d3 * d3))));

  const u = Math.cos(q1) * pw[0] + Math.sin(q1) * pw[1];
  const v = pw[2];

  const R34 = Math.hypot(a3, d4);
  const K = (u * u + v * v - a2 * a2 - a3 * a3 - d4 * d4) / (2 * a2);
  if (Math.abs(K) > R34 + 1e-6) {
    return {
      success: false,
      method: 'Analytical Decoupled (6-DOF)',
      q: currentQ,
      branchLabel,
      positionError: Math.abs(Math.hypot(u, v) - (a2 + R34)),
      orientationError: 0,
      withinLimits: false,
      message: `Wrist center outside PUMA 560 reach envelope (dist = ${Math.hypot(u, v).toFixed(3)} m, max ≈ ${(a2 + R34).toFixed(3)} m).`,
    };
  }

  const gamma = Math.atan2(d4, a3);
  const cosArg = clamp(K / R34, -1, 1);
  const q3 = wrapAngle(elbowSign * Math.acos(cosArg) - gamma);

  const A = a2 + a3 * Math.cos(q3) - d4 * Math.sin(q3);
  const B = a3 * Math.sin(q3) + d4 * Math.cos(q3);
  const q2 = wrapAngle(Math.atan2(A * v - B * u, A * u + B * v));

  // Compute R_0^3 from first 3 links
  const fk3 = computeForwardKinematics(dhRows.slice(0, 3), [q1, q2, q3]);
  const R03 = mat4ExtractR(fk3.endEffector);
  const R36 = mat3Multiply(mat3Transpose(R03), Rtarget);

  const s5Mag = Math.hypot(R36[0][2], R36[1][2]);
  const c5 = clamp(R36[2][2], -1, 1);

  let q4: number;
  let q5: number;
  let q6: number;

  if (s5Mag < 1e-6) {
    // Wrist singularity: only q4 + q6 is determined
    q5 = c5 >= 0 ? 0 : Math.PI;
    q4 = currentQ[3] ?? 0;
    q6 = wrapAngle(Math.atan2(R36[1][0], R36[0][0]) - q4);
  } else if (!wristFlip) {
    q5 = Math.atan2(s5Mag, c5);
    q4 = wrapAngle(Math.atan2(-R36[1][2], -R36[0][2]));
    q6 = wrapAngle(Math.atan2(-R36[2][1], R36[2][0]));
  } else {
    q5 = Math.atan2(-s5Mag, c5);
    q4 = wrapAngle(Math.atan2(R36[1][2], R36[0][2]));
    q6 = wrapAngle(Math.atan2(R36[2][1], -R36[2][0]));
  }

  const sol = [q1, q2, q3, q4, q5, q6];
  const within = checkLimits(dhRows, sol);
  const err = evaluatePoseError(dhRows, sol, target.position, Rtarget);
  return {
    success: within && err.posErr < 1e-4 && err.rotErr < 1e-3,
    method: 'Analytical Decoupled (6-DOF)',
    q: within ? sol : clampToLimits(dhRows, sol),
    branchLabel,
    positionError: err.posErr,
    orientationError: err.rotErr,
    withinLimits: within,
    message: within
      ? `Decoupled 6-DOF analytical IK solved (${branchLabel}, pos err ${(err.posErr * 1000).toFixed(3)} mm).`
      : `Decoupled solution hits joint limits; try switching branch or reducing reach.`,
  };
}

/**
 * Deterministic low-discrepancy workspace envelope sampler (Halton-like sequences)
 * so the 3D reachable cloud is reproducible and fast.
 */
export function sampleWorkspacePoints(dhRows: DHRow[], count = 700): Vec3[] {
  const primes = [2, 3, 5, 7, 11, 13];
  const halton = (idx: number, base: number): number => {
    let f = 1;
    let r = 0;
    let i = idx;
    while (i > 0) {
      f /= base;
      r += f * (i % base);
      i = Math.floor(i / base);
    }
    return r;
  };

  const pts: Vec3[] = [];
  for (let k = 1; k <= count; k++) {
    const q = dhRows.map((row, j) => {
      const u = halton(k, primes[j % primes.length]);
      return row.min + u * (row.max - row.min);
    });
    const fk = computeForwardKinematics(dhRows, q);
    pts.push(fk.position);
  }
  return pts;
}

export function extractTargetFromMat4(T: Mat4): { position: Vec3; orientation: Mat3 } {
  return {
    position: mat4ExtractP(T),
    orientation: mat4ExtractR(T),
  };
}
