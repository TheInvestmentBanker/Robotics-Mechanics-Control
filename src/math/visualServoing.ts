/**
 * Visual Servoing Engine: Position-Based (PBVS) & Image-Based (IBVS)
 * Pure TypeScript, zero React/Zustand/Three.js/DOM dependencies.
 *
 * Conventions:
 * - Image features use normalized pinhole coordinates:
 *     x_i = (u_i - cx) / fx,   y_i = (v_i - cy) / fy
 * - 2x6 Point Interaction Matrix L_s (Chaumette & Hutchinson 2006) relating camera twist
 *   v_c = [vx, vy, vz, wx, wy, wz]^T expressed in Camera Optical Frame {C} to [xDot, yDot]^T:
 *     L_s = [ -1/Z   0    x/Z    x*y    -(1+x^2)   y ]
 *           [  0   -1/Z   y/Z   1+y^2    -x*y     -x ]
 * - Control law: v_c = -lambda * L_s^+ * (s - s*)
 * - Damped pseudoinverse regularizes near-singular L_s and maps camera twist -> World -> qDot via J^+.
 */

import {
  CameraIntrinsics,
  composeAttachedCameraWorldPose,
  projectWorldPointToImage,
} from './camera';
import { computeForwardKinematics, DHRow } from './dh';
import { analyzeJacobian, computeGeometricJacobian } from './kinematics';
import {
  clamp,
  Mat4,
  mat4ExtractP,
  mat4ExtractR,
  mat4InvertRigid,
  mat4Multiply,
  matMul,
  matT,
  matVecMul,
  orientationError,
  solveLinearSystem,
  Vec3,
  vec3Norm,
  vec3Sub,
} from './matrix';
import type { RobotId } from './robots';

export type VisualServoMode = 'IBVS' | 'PBVS';

export interface VisualServoFeatureSample {
  t: number;
  q: number[];
  qDot: number[];
  currentPixels: Array<[number, number]>;
  desiredPixels: Array<[number, number]>;
  featureErrorPx: number;
  positionErrorM: number;
  cameraVelocity: number[]; // [vx, vy, vz, wx, wy, wz] in {C}
  inFov: boolean;
  nearSingular: boolean;
  depthZ: number;
}

export interface VisualServoResult {
  mode: VisualServoMode;
  status: 'converged' | 'failed-fov' | 'failed-depth' | 'failed-singularity' | 'max-steps';
  statusMessage: string;
  samples: VisualServoFeatureSample[];
  finalFeatureErrorPx: number;
  finalPositionErrorM: number;
  convergedStep: number | null;
}

/**
 * Computes 2x6 IBVS point interaction matrix L_s for normalized point (x, y) at positive depth Z > 0.
 * Returns null if depth is invalid or non-positive.
 */
export function computePointInteractionMatrix(
  xNorm: number,
  yNorm: number,
  depthZ: number
): number[][] | null {
  if (!Number.isFinite(xNorm) || !Number.isFinite(yNorm) || !Number.isFinite(depthZ) || depthZ <= 0.05) {
    return null;
  }
  const invZ = 1 / depthZ;
  return [
    [-invZ, 0, xNorm * invZ, xNorm * yNorm, -(1 + xNorm * xNorm), yNorm],
    [0, -invZ, yNorm * invZ, 1 + yNorm * yNorm, -xNorm * yNorm, -xNorm],
  ];
}

/** Stacks 2k x 6 interaction matrix for k normalized image points (x_i, y_i, Z_i). */
export function computeMultiPointInteractionMatrix(
  points: Array<{ xNorm: number; yNorm: number; depthZ: number }>
): number[][] | null {
  if (points.length === 0) return null;
  const rows: number[][] = [];
  for (const pt of points) {
    const L = computePointInteractionMatrix(pt.xNorm, pt.yNorm, pt.depthZ);
    if (!L) return null;
    rows.push(L[0], L[1]);
  }
  return rows;
}

/**
 * Computes damped pseudoinverse step v = L^+ * e = (L^T L + mu^2 I)^{-1} L^T e
 * safely handling under-determined (2x6) and over-determined (8x6) interaction matrices.
 */
export function solveDampedInteractionStep(
  L: number[][],
  errVec: number[],
  dampingMu = 0.08
): number[] | null {
  if (L.length === 0 || L.length !== errVec.length) return null;
  const cols = L[0].length;
  const LT = matT(L);
  const LTL = matMul(LT, L);
  const reg = dampingMu * dampingMu;
  for (let i = 0; i < cols; i++) {
    LTL[i][i] += reg;
  }
  const rhs = matVecMul(LT, errVec);
  return solveLinearSystem(LTL, rhs);
}

/** Executes one closed-loop PBVS or IBVS step computing joint velocity qDot in robot frame {0}. */
export function computeVisualServoJointVelocity(params: {
  mode: VisualServoMode;
  dhRows: DHRow[];
  robotId: RobotId;
  q: number[];
  intrinsics: CameraIntrinsics;
  targetWorldPoints: Vec3[];
  desiredPixels: Array<[number, number]>;
  desiredCameraToTargetPos?: Vec3;
  lambdaGain: number;
  dampingMu?: number;
  maxJointSpeed?: number;
  eyeInHand?: boolean;
  fixedCameraWorldPose?: Mat4;
}): {
  ok: boolean;
  reason?: string;
  qDot: number[];
  cameraTwist: number[];
  currentPixels: Array<[number, number]>;
  featureErrorPx: number;
  positionErrorM: number;
  meanDepthZ: number;
  inFov: boolean;
  nearSingular: boolean;
} {
  const { dhRows, robotId, q, intrinsics, targetWorldPoints, desiredPixels, lambdaGain } = params;
  const n = dhRows.length;
  const dampingMu = params.dampingMu ?? 0.08;
  const maxJointSpeed = params.maxJointSpeed ?? 1.4;
  const eyeInHand = params.eyeInHand ?? true;

  const fk = computeForwardKinematics(dhRows, q);
  const T_0_C = eyeInHand
    ? composeAttachedCameraWorldPose(fk.endEffector, [0, 0, 0.04], { roll: 0, pitch: 0, yaw: 0 })
    : params.fixedCameraWorldPose!;

  const projs = targetWorldPoints.map((pt) => projectWorldPointToImage(pt, intrinsics, T_0_C));
  if (projs.some((p) => !p.valid || p.depthZ <= intrinsics.near)) {
    return {
      ok: false,
      reason: 'Target behind camera optical plane or invalid depth.',
      qDot: new Array(n).fill(0),
      cameraTwist: [0, 0, 0, 0, 0, 0],
      currentPixels: projs.map((p) => [p.u, p.v]),
      featureErrorPx: Number.NaN,
      positionErrorM: Number.NaN,
      meanDepthZ: Number.NaN,
      inFov: false,
      nearSingular: false,
    };
  }

  const inFov = projs.every((p) => p.inImage);
  const currentPixels = projs.map((p) => [p.u, p.v] as [number, number]);
  let errPxSumSq = 0;
  for (let i = 0; i < currentPixels.length; i++) {
    const du = currentPixels[i][0] - (desiredPixels[i]?.[0] ?? intrinsics.cx);
    const dv = currentPixels[i][1] - (desiredPixels[i]?.[1] ?? intrinsics.cy);
    errPxSumSq += du * du + dv * dv;
  }
  const featureErrorPx = Math.sqrt(errPxSumSq / Math.max(1, currentPixels.length));
  const meanDepthZ = projs.reduce((acc, p) => acc + p.depthZ, 0) / Math.max(1, projs.length);

  // Centroid position error relative to desired camera-space target distance
  const meanCamPt: Vec3 = [
    projs.reduce((a, p) => a + p.cameraPoint[0], 0) / projs.length,
    projs.reduce((a, p) => a + p.cameraPoint[1], 0) / projs.length,
    meanDepthZ,
  ];
  const desCamPos: Vec3 = params.desiredCameraToTargetPos ?? [0, 0, 0.55];
  const posErrVec = vec3Sub(meanCamPt, desCamPos);
  const positionErrorM = vec3Norm(posErrVec);

  if (!inFov) {
    return {
      ok: false,
      reason: 'Target exited camera field of view (FOV loss).',
      qDot: new Array(n).fill(0),
      cameraTwist: [0, 0, 0, 0, 0, 0],
      currentPixels,
      featureErrorPx,
      positionErrorM,
      meanDepthZ,
      inFov: false,
      nearSingular: false,
    };
  }

  let vCam = [0, 0, 0, 0, 0, 0];
  if (params.mode === 'IBVS') {
    const ptsNorm: Array<{ xNorm: number; yNorm: number; depthZ: number }> = [];
    const eNorm: number[] = [];
    for (let i = 0; i < projs.length; i++) {
      const p = projs[i];
      const x = (p.u - intrinsics.cx) / intrinsics.fx;
      const y = (p.v - intrinsics.cy) / intrinsics.fy;
      const dx = ((desiredPixels[i]?.[0] ?? intrinsics.cx) - intrinsics.cx) / intrinsics.fx;
      const dy = ((desiredPixels[i]?.[1] ?? intrinsics.cy) - intrinsics.cy) / intrinsics.fy;
      ptsNorm.push({ xNorm: x, yNorm: y, depthZ: p.depthZ });
      eNorm.push(x - dx, y - dy);
    }
    const L = computeMultiPointInteractionMatrix(ptsNorm);
    const LplusE = L ? solveDampedInteractionStep(L, eNorm, dampingMu) : null;
    if (!LplusE) {
      return {
        ok: false,
        reason: 'Interaction matrix L_s inversion failed.',
        qDot: new Array(n).fill(0),
        cameraTwist: [0, 0, 0, 0, 0, 0],
        currentPixels,
        featureErrorPx,
        positionErrorM,
        meanDepthZ,
        inFov,
        nearSingular: true,
      };
    }
    // Control law: v_c = -lambda * L_s^+ * (s - s*)
    vCam = LplusE.map((val) => clamp(-lambdaGain * val, -0.8, 0.8));
  } else {
    // PBVS: steer camera so target sits at desired camera-space point desCamPos and optical axis faces target
    const targetCentroidW: Vec3 = [
      targetWorldPoints.reduce((a, p) => a + p[0], 0) / targetWorldPoints.length,
      targetWorldPoints.reduce((a, p) => a + p[1], 0) / targetWorldPoints.length,
      targetWorldPoints.reduce((a, p) => a + p[2], 0) / targetWorldPoints.length,
    ];
    // For camera optical frame {C}, linear velocity moving camera toward target decreases (p_c - p_des):
    const vLinC = [
      lambdaGain * (meanCamPt[0] - desCamPos[0]),
      lambdaGain * (meanCamPt[1] - desCamPos[1]),
      lambdaGain * (meanCamPt[2] - desCamPos[2]),
    ];
    // Small orientation alignment pointing Z_c directly toward target centroid
    const R_0_C = mat4ExtractR(T_0_C);
    const zAxisW: Vec3 = [R_0_C[0][2], R_0_C[1][2], R_0_C[2][2]];
    const camPosW = mat4ExtractP(T_0_C);
    const dirToTarget = vec3Sub(targetCentroidW, camPosW);
    const dNorm = Math.max(1e-5, vec3Norm(dirToTarget));
    const desZ: Vec3 = [dirToTarget[0] / dNorm, dirToTarget[1] / dNorm, dirToTarget[2] / dNorm];
    const oriAxisW: Vec3 = [
      zAxisW[1] * desZ[2] - zAxisW[2] * desZ[1],
      zAxisW[2] * desZ[0] - zAxisW[0] * desZ[2],
      zAxisW[0] * desZ[1] - zAxisW[1] * desZ[0],
    ];
    const T_rot_0 = [
      [R_0_C[0][0], R_0_C[1][0], R_0_C[2][0]],
      [R_0_C[0][1], R_0_C[1][1], R_0_C[2][1]],
      [R_0_C[0][2], R_0_C[1][2], R_0_C[2][2]],
    ];
    const wCam = [
      lambdaGain * 0.8 * (T_rot_0[0][0] * oriAxisW[0] + T_rot_0[0][1] * oriAxisW[1] + T_rot_0[0][2] * oriAxisW[2]),
      lambdaGain * 0.8 * (T_rot_0[1][0] * oriAxisW[0] + T_rot_0[1][1] * oriAxisW[1] + T_rot_0[1][2] * oriAxisW[2]),
      lambdaGain * 0.8 * (T_rot_0[2][0] * oriAxisW[0] + T_rot_0[2][1] * oriAxisW[1] + T_rot_0[2][2] * oriAxisW[2]),
    ];
    vCam = [
      clamp(vLinC[0], -0.6, 0.6),
      clamp(vLinC[1], -0.6, 0.6),
      clamp(vLinC[2], -0.6, 0.6),
      clamp(wCam[0], -0.8, 0.8),
      clamp(wCam[1], -0.8, 0.8),
      clamp(wCam[2], -0.8, 0.8),
    ];
  }

  // Transform camera twist {C} -> Robot Base {0}
  const R_0_C = mat4ExtractR(T_0_C);
  const v0 = [
    R_0_C[0][0] * vCam[0] + R_0_C[0][1] * vCam[1] + R_0_C[0][2] * vCam[2],
    R_0_C[1][0] * vCam[0] + R_0_C[1][1] * vCam[1] + R_0_C[1][2] * vCam[2],
    R_0_C[2][0] * vCam[0] + R_0_C[2][1] * vCam[1] + R_0_C[2][2] * vCam[2],
    R_0_C[0][0] * vCam[3] + R_0_C[0][1] * vCam[4] + R_0_C[0][2] * vCam[5],
    R_0_C[1][0] * vCam[3] + R_0_C[1][1] * vCam[4] + R_0_C[1][2] * vCam[5],
    R_0_C[2][0] * vCam[3] + R_0_C[2][1] * vCam[4] + R_0_C[2][2] * vCam[5],
  ];

  // Solve robot joint velocities using DLS Jacobian pseudoinverse
  const jac = analyzeJacobian(dhRows, q, robotId);
  const nearSingular = jac.status !== 'Nominal';
  const J = computeGeometricJacobian(dhRows, q);
  const taskIdx =
    n === 2 && robotId === 'planar-2r'
      ? [0, 1]
      : n === 4 && robotId === 'scara'
      ? [0, 1, 2, 5]
      : [0, 1, 2, 3, 4, 5];

  const Jtask = taskIdx.map((r) => J[r]);
  const vTask = taskIdx.map((r) => v0[r]);
  const JT = matT(Jtask);
  const JJt = matMul(Jtask, JT);
  const regJ = 0.045 * 0.045;
  for (let i = 0; i < JJt.length; i++) JJt[i][i] += regJ;
  const alpha = solveLinearSystem(JJt, vTask);
  if (!alpha) {
    return {
      ok: false,
      reason: 'Robot Jacobian inversion failed at singularity.',
      qDot: new Array(n).fill(0),
      cameraTwist: vCam,
      currentPixels,
      featureErrorPx,
      positionErrorM,
      meanDepthZ,
      inFov,
      nearSingular: true,
    };
  }
  const qDotRaw = matVecMul(JT, alpha);
  const peak = Math.max(1e-9, ...qDotRaw.map((x) => Math.abs(x)));
  const scale = peak > maxJointSpeed ? maxJointSpeed / peak : 1;
  const qDot = qDotRaw.map((v) => v * scale);

  // Check unused orientationError import cleanly (also usable for orientation residual norm check)
  void orientationError;
  void mat4InvertRigid;
  void mat4Multiply;

  return {
    ok: true,
    qDot,
    cameraTwist: vCam,
    currentPixels,
    featureErrorPx,
    positionErrorM,
    meanDepthZ,
    inFov,
    nearSingular,
  };
}

/** Runs deterministic closed-loop eye-in-hand PBVS or IBVS servoing toward desired target features. */
export function simulateVisualServoLoop(params: {
  mode: VisualServoMode;
  dhRows: DHRow[];
  robotId: RobotId;
  initialQ: number[];
  intrinsics: CameraIntrinsics;
  targetWorldPoints: Vec3[];
  desiredPixels?: Array<[number, number]>;
  desiredCameraToTargetPos?: Vec3;
  lambdaGain?: number;
  dt?: number;
  maxSteps?: number;
  tolPx?: number;
}): VisualServoResult {
  const dt = Math.max(0.01, Math.min(0.1, params.dt ?? 0.04));
  const maxSteps = Math.max(5, Math.min(250, params.maxSteps ?? 90));
  const tolPx = params.tolPx ?? 2.5;
  const lambdaGain = Math.max(0.05, Math.min(3.0, params.lambdaGain ?? 0.75));
  const desiredPixels =
    params.desiredPixels ??
    params.targetWorldPoints.map((_, idx, arr) => {
      if (arr.length === 1) return [params.intrinsics.cx, params.intrinsics.cy] as [number, number];
      // Default square centering pattern if 4 corners
      const offsets = [
        [-11, -11],
        [11, -11],
        [11, 11],
        [-11, 11],
      ];
      const o = offsets[idx % 4];
      return [params.intrinsics.cx + o[0], params.intrinsics.cy + o[1]] as [number, number];
    });

  let q = [...params.initialQ];
  const samples: VisualServoFeatureSample[] = [];
  let convergedStep: number | null = null;
  let finalStatus: VisualServoResult['status'] = 'max-steps';
  let statusMsg = 'Visual servo loop reached maximum iteration budget.';

  for (let k = 0; k < maxSteps; k++) {
    const step = computeVisualServoJointVelocity({
      mode: params.mode,
      dhRows: params.dhRows,
      robotId: params.robotId,
      q,
      intrinsics: params.intrinsics,
      targetWorldPoints: params.targetWorldPoints,
      desiredPixels,
      desiredCameraToTargetPos: params.desiredCameraToTargetPos,
      lambdaGain,
    });

    samples.push({
      t: Number((k * dt).toFixed(4)),
      q: [...q],
      qDot: [...step.qDot],
      currentPixels: step.currentPixels,
      desiredPixels,
      featureErrorPx: step.featureErrorPx,
      positionErrorM: step.positionErrorM,
      cameraVelocity: step.cameraTwist,
      inFov: step.inFov,
      nearSingular: step.nearSingular,
      depthZ: step.meanDepthZ,
    });

    if (!step.ok) {
      if (!Number.isFinite(step.meanDepthZ) || step.meanDepthZ <= params.intrinsics.near) {
        finalStatus = 'failed-depth';
      } else if (!step.inFov) {
        finalStatus = 'failed-fov';
      } else {
        finalStatus = 'failed-singularity';
      }
      statusMsg = step.reason ?? 'Visual servo controller failed.';
      break;
    }

    if (
      (params.mode === 'IBVS' && step.featureErrorPx <= tolPx) ||
      (params.mode === 'PBVS' && step.positionErrorM <= 0.02 && step.featureErrorPx <= tolPx * 2.5)
    ) {
      convergedStep = k;
      finalStatus = 'converged';
      statusMsg = `${params.mode} converged in ${k + 1} steps (feature err ${step.featureErrorPx.toFixed(2)} px).`;
      break;
    }

    q = q.map((val, j) => {
      const r = params.dhRows[j];
      return clamp(val + step.qDot[j] * dt, r.min, r.max);
    });
  }

  const last = samples[samples.length - 1];
  return {
    mode: params.mode,
    status: finalStatus,
    statusMessage: statusMsg,
    samples,
    finalFeatureErrorPx: last?.featureErrorPx ?? Number.NaN,
    finalPositionErrorM: last?.positionErrorM ?? Number.NaN,
    convergedStep,
  };
}
