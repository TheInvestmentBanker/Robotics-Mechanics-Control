/**
 * Synthetic Pinhole Camera Model, Projection, Back-Projection & Mount Composition
 * Pure TypeScript, zero React/Zustand/Three.js/DOM dependencies.
 *
 * Coordinate Convention:
 * - World Frame {W}: right-handed Z_W upward, X_W right, Y_W forward-back (meters).
 * - Camera Optical Frame {C} (standard robotics/OpenCV convention):
 *     +X_c: image right
 *     +Y_c: image down
 *     +Z_c: optical axis forward into the scene (depth Z_c > 0)
 * - Pixel Frame (u, v): u horizontal [0, width) right, v vertical [0, height) down.
 * - Extrinsic Pose: T_W^C in SE(3) (camera-to-world), T_C^W = (T_W^C)^{-1} (world-to-camera).
 */

import {
  extractRPY,
  Mat3,
  Mat4,
  mat3Determinant,
  mat3Transpose,
  mat4ExtractP,
  mat4ExtractR,
  mat4FromRAndP,
  mat4InvertRigid,
  mat4Multiply,
  rpyToMat3,
  Vec3,
  vec3Cross,
  vec3Norm,
  vec3Sub,
} from './matrix';

export interface CameraIntrinsics {
  width: number; // pixels > 0
  height: number; // pixels > 0
  fx: number; // focal length X (pixels) > 0
  fy: number; // focal length Y (pixels) > 0
  cx: number; // principal point u (pixels)
  cy: number; // principal point v (pixels)
  near: number; // m > 0
  far: number; // m > near
}

export type CameraMountMode = 'overhead' | 'front' | 'wrist-ee' | 'mobile-mast' | 'custom';

export interface CameraProjectionResult {
  u: number;
  v: number;
  depthZ: number;
  cameraPoint: Vec3;
  inFrustum: boolean;
  inImage: boolean;
  valid: boolean;
  reason?: string;
}

export interface CameraBackProjectionResult {
  valid: boolean;
  cameraPoint: Vec3;
  worldPoint: Vec3;
  reason?: string;
}

export interface CameraCalibrationSample {
  worldPoint: Vec3;
  observedPixel: [number, number];
  projectedPixel: [number, number];
  reprojectionErrorPx: number;
  valid: boolean;
}

export interface CameraCalibrationSummary {
  rmsReprojectionErrorPx: number;
  maxReprojectionErrorPx: number;
  validSamples: number;
  totalSamples: number;
  samples: CameraCalibrationSample[];
  intrinsicMatrix: Mat3;
}

export function createIntrinsicsFromFov(
  width: number,
  height: number,
  fovYDeg: number,
  near = 0.05,
  far = 15.0
): CameraIntrinsics {
  const w = Math.max(16, Math.round(width));
  const h = Math.max(16, Math.round(height));
  const clampedFov = Math.max(15, Math.min(140, fovYDeg));
  const fy = (0.5 * h) / Math.tan((0.5 * clampedFov * Math.PI) / 180);
  return {
    width: w,
    height: h,
    fx: fy,
    fy,
    cx: w * 0.5,
    cy: h * 0.5,
    near,
    far,
  };
}

export const DEFAULT_CAMERA_INTRINSICS: CameraIntrinsics = createIntrinsicsFromFov(160, 120, 58, 0.05, 14.0);

export function validateIntrinsics(K: CameraIntrinsics): string | null {
  if (!Number.isFinite(K.width) || K.width <= 0 || !Number.isFinite(K.height) || K.height <= 0) {
    return 'Image width and height must be positive finite values.';
  }
  if (!Number.isFinite(K.fx) || K.fx <= 0 || !Number.isFinite(K.fy) || K.fy <= 0) {
    return 'Focal lengths fx and fy must be strictly positive.';
  }
  if (!Number.isFinite(K.cx) || !Number.isFinite(K.cy)) {
    return 'Principal point (cx, cy) must be finite.';
  }
  if (!Number.isFinite(K.near) || K.near <= 0 || !Number.isFinite(K.far) || K.far <= K.near) {
    return 'Clipping planes must satisfy 0 < near < far.';
  }
  return null;
}

/** Constructs standard 3x3 pinhole intrinsic matrix K. */
export function buildIntrinsicMatrix(K: CameraIntrinsics): Mat3 {
  return [
    [K.fx, 0, K.cx],
    [0, K.fy, K.cy],
    [0, 0, 1],
  ];
}

function normalizeVec3(v: Vec3): Vec3 | null {
  const n = vec3Norm(v);
  if (!Number.isFinite(n) || n < 1e-10) return null;
  return [v[0] / n, v[1] / n, v[2] / n];
}

/**
 * Builds camera-to-world transform T_W^C (optical convention: +Z_c toward target, +Y_c image down, +X_c image right)
 * inside World Z-up frame {W}.
 */
export function computeCameraLookAtWorld(
  eyeW: Vec3,
  targetW: Vec3,
  worldUpHint: Vec3 = [0, 0, 1]
): Mat4 {
  const zAxis = normalizeVec3(vec3Sub(targetW, eyeW)) ?? [0, 0, -1];
  // Image right = Z_c x worldUpHint (so forward Z_c with Z_W up gives +X_c right)
  let xAxis = normalizeVec3(vec3Cross(zAxis, worldUpHint));
  if (!xAxis) {
    // Overhead nadir view along -Z_W -> pick World +X as image right (+X_c), -Y_W as image down (+Y_c)
    xAxis = normalizeVec3(vec3Cross(zAxis, [0, 1, 0])) ?? [1, 0, 0];
  }
  const yAxis = normalizeVec3(vec3Cross(zAxis, xAxis)) ?? [0, -1, 0];

  const R: Mat3 = [
    [xAxis[0], yAxis[0], zAxis[0]],
    [xAxis[1], yAxis[1], zAxis[1]],
    [xAxis[2], yAxis[2], zAxis[2]],
  ];
  return mat4FromRAndP(R, eyeW);
}

/** Computes world-to-camera transform T_C^W = (T_W^C)^{-1}. */
export function computeWorldToCamera(T_W_C: Mat4): Mat4 {
  return mat4InvertRigid(T_W_C);
}

/** Transforms a 3D point from World {W} into Camera Optical Frame {C}. */
export function transformWorldToCameraPoint(pW: Vec3, T_W_C: Mat4): Vec3 {
  const T_C_W = mat4InvertRigid(T_W_C);
  return [
    T_C_W[0][0] * pW[0] + T_C_W[0][1] * pW[1] + T_C_W[0][2] * pW[2] + T_C_W[0][3],
    T_C_W[1][0] * pW[0] + T_C_W[1][1] * pW[1] + T_C_W[1][2] * pW[2] + T_C_W[1][3],
    T_C_W[2][0] * pW[0] + T_C_W[2][1] * pW[1] + T_C_W[2][2] * pW[2] + T_C_W[2][3],
  ];
}

/** Transforms a 3D point from Camera Optical Frame {C} back into World {W}. */
export function transformCameraToWorldPoint(pC: Vec3, T_W_C: Mat4): Vec3 {
  return [
    T_W_C[0][0] * pC[0] + T_W_C[0][1] * pC[1] + T_W_C[0][2] * pC[2] + T_W_C[0][3],
    T_W_C[1][0] * pC[0] + T_W_C[1][1] * pC[1] + T_W_C[1][2] * pC[2] + T_W_C[1][3],
    T_W_C[2][0] * pC[0] + T_W_C[2][1] * pC[1] + T_W_C[2][2] * pC[2] + T_W_C[2][3],
  ];
}

/** Projects a 3D World point p_W through pinhole intrinsics K and pose T_W^C. */
export function projectWorldPointToImage(
  pW: Vec3,
  intrinsics: CameraIntrinsics,
  T_W_C: Mat4
): CameraProjectionResult {
  const kErr = validateIntrinsics(intrinsics);
  if (kErr) {
    return {
      u: Number.NaN,
      v: Number.NaN,
      depthZ: Number.NaN,
      cameraPoint: [Number.NaN, Number.NaN, Number.NaN],
      inFrustum: false,
      inImage: false,
      valid: false,
      reason: kErr,
    };
  }
  if (!pW.every(Number.isFinite)) {
    return {
      u: Number.NaN,
      v: Number.NaN,
      depthZ: Number.NaN,
      cameraPoint: [Number.NaN, Number.NaN, Number.NaN],
      inFrustum: false,
      inImage: false,
      valid: false,
      reason: 'World point contains non-finite values.',
    };
  }

  const pC = transformWorldToCameraPoint(pW, T_W_C);
  const Z = pC[2];
  if (Z <= intrinsics.near) {
    return {
      u: Number.NaN,
      v: Number.NaN,
      depthZ: Z,
      cameraPoint: pC,
      inFrustum: false,
      inImage: false,
      valid: false,
      reason: Z <= 0 ? 'Point lies behind the camera optical plane.' : 'Point is closer than near clipping distance.',
    };
  }
  const inFrustum = Z <= intrinsics.far;
  const u = intrinsics.fx * (pC[0] / Z) + intrinsics.cx;
  const v = intrinsics.fy * (pC[1] / Z) + intrinsics.cy;
  const inImage = u >= 0 && u < intrinsics.width && v >= 0 && v < intrinsics.height;

  return {
    u,
    v,
    depthZ: Z,
    cameraPoint: pC,
    inFrustum,
    inImage,
    valid: inFrustum,
    reason: inFrustum ? undefined : 'Point exceeds camera far clipping distance.',
  };
}

/** Back-projects image pixel (u, v) at positive optical depth Z_c into Camera {C} and World {W}. */
export function backProjectPixelToWorld(
  u: number,
  v: number,
  depthZ: number,
  intrinsics: CameraIntrinsics,
  T_W_C: Mat4
): CameraBackProjectionResult {
  const kErr = validateIntrinsics(intrinsics);
  if (kErr) {
    return { valid: false, cameraPoint: [0, 0, 0], worldPoint: [0, 0, 0], reason: kErr };
  }
  if (!Number.isFinite(u) || !Number.isFinite(v)) {
    return { valid: false, cameraPoint: [0, 0, 0], worldPoint: [0, 0, 0], reason: 'Pixel coordinates must be finite.' };
  }
  if (!Number.isFinite(depthZ) || depthZ <= 0) {
    return { valid: false, cameraPoint: [0, 0, 0], worldPoint: [0, 0, 0], reason: 'Optical depth Z_c must be strictly positive.' };
  }

  const xC = ((u - intrinsics.cx) / intrinsics.fx) * depthZ;
  const yC = ((v - intrinsics.cy) / intrinsics.fy) * depthZ;
  const cameraPoint: Vec3 = [xC, yC, depthZ];
  const worldPoint = transformCameraToWorldPoint(cameraPoint, T_W_C);
  return { valid: true, cameraPoint, worldPoint };
}

/** Builds 3x4 projection matrix P = K * [R_C^W | t_C^W]. */
export function buildProjectionMatrix3x4(intrinsics: CameraIntrinsics, T_W_C: Mat4): number[][] {
  const T_C_W = mat4InvertRigid(T_W_C);
  const K = buildIntrinsicMatrix(intrinsics);
  const P: number[][] = Array.from({ length: 3 }, () => [0, 0, 0, 0]);
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 4; j++) {
      P[i][j] = K[i][0] * T_C_W[0][j] + K[i][1] * T_C_W[1][j] + K[i][2] * T_C_W[2][j];
    }
  }
  return P;
}

/** Composes attached camera pose T_W^C = T_W^{parent} * T_{parent}^C for robot-mounted or wrist-mounted cameras. */
export function composeAttachedCameraWorldPose(
  parentWorldPose: Mat4,
  mountOffsetPos: Vec3 = [0, 0, 0.08],
  mountOffsetRpy: { roll: number; pitch: number; yaw: number } = { roll: 0, pitch: 0, yaw: 0 }
): Mat4 {
  const T_mount = mat4FromRAndP(
    rpyToMat3(mountOffsetRpy.roll, mountOffsetRpy.pitch, mountOffsetRpy.yaw),
    mountOffsetPos
  );
  return mat4Multiply(parentWorldPose, T_mount);
}

/** Returns camera pose T_W^C for preset mounting strategies. */
export function getCameraPresetWorldPose(
  mode: CameraMountMode,
  customPose?: { pos: Vec3; rpy: { roll: number; pitch: number; yaw: number } },
  armEeWorldPose?: Mat4,
  mobileBaseWorldPose?: Mat4
): Mat4 {
  if (mode === 'overhead') {
    return computeCameraLookAtWorld([0.2, 1.25, 3.05], [0.2, 1.25, 0.16], [0, 1, 0]);
  }
  if (mode === 'front') {
    return computeCameraLookAtWorld([0.25, -1.8, 1.35], [0.25, 0.65, 0.25], [0, 0, 1]);
  }
  if (mode === 'wrist-ee' && armEeWorldPose) {
    // End-effector Z_ee points along tool approach axis -> aligned cleanly with optical Z_c
    return composeAttachedCameraWorldPose(armEeWorldPose, [0, 0, 0.04], { roll: 0, pitch: 0, yaw: 0 });
  }
  if (mode === 'mobile-mast' && mobileBaseWorldPose) {
    // Looks forward-downward ahead of the mobile robot mast toward workspace at 1.4m ahead
    const pBase = mat4ExtractP(mobileBaseWorldPose);
    const RBase = mat4ExtractR(mobileBaseWorldPose);
    const fwd: Vec3 = [RBase[0][0], RBase[1][0], RBase[2][0]];
    const eye: Vec3 = [pBase[0] + 0.12 * fwd[0], pBase[1] + 0.12 * fwd[1], pBase[2] + 0.62];
    const target: Vec3 = [pBase[0] + 1.35 * fwd[0], pBase[1] + 1.35 * fwd[1], 0.16];
    return computeCameraLookAtWorld(eye, target, [0, 0, 1]);
  }
  const c = customPose ?? { pos: [0.6, -1.5, 1.2], rpy: { roll: -2.0, pitch: 0, yaw: 0 } };
  return mat4FromRAndP(rpyToMat3(c.rpy.roll, c.rpy.pitch, c.rpy.yaw), c.pos);
}

/**
 * Educational Intrinsic/Extrinsic Calibration Reprojection Evaluation:
 * Compares observed pixel projections from a reference truth camera against candidate perturbed K / T_W^C.
 * Note: Does NOT claim full multi-plane Zhang homography solver; exposes exact reprojection error sensitivity.
 */
export function evaluateCalibrationReprojection(params: {
  truthIntrinsics: CameraIntrinsics;
  truthWorldPose: Mat4;
  candidateIntrinsics: CameraIntrinsics;
  candidateWorldPose: Mat4;
  boardPointsWorld?: Vec3[];
}): CameraCalibrationSummary {
  const boardPts: Vec3[] = params.boardPointsWorld ?? [];
  if (boardPts.length === 0) {
    for (let ix = -1; ix <= 1; ix++) {
      for (let iy = -1; iy <= 1; iy++) {
        boardPts.push([0.2 + ix * 0.25, 0.4 + iy * 0.25, 0.16 + (ix + iy) * 0.04]);
      }
    }
  }

  const samples: CameraCalibrationSample[] = [];
  let sumSq = 0;
  let maxErr = 0;
  let validCount = 0;

  for (const pt of boardPts) {
    const obs = projectWorldPointToImage(pt, params.truthIntrinsics, params.truthWorldPose);
    const est = projectWorldPointToImage(pt, params.candidateIntrinsics, params.candidateWorldPose);
    const ok = obs.valid && est.valid;
    const err = ok ? Math.hypot(est.u - obs.u, est.v - obs.v) : Number.NaN;
    if (ok) {
      validCount++;
      sumSq += err * err;
      maxErr = Math.max(maxErr, err);
    }
    samples.push({
      worldPoint: pt,
      observedPixel: [obs.u, obs.v],
      projectedPixel: [est.u, est.v],
      reprojectionErrorPx: err,
      valid: ok,
    });
  }

  return {
    rmsReprojectionErrorPx: validCount > 0 ? Math.sqrt(sumSq / validCount) : Number.NaN,
    maxReprojectionErrorPx: maxErr,
    validSamples: validCount,
    totalSamples: boardPts.length,
    samples,
    intrinsicMatrix: buildIntrinsicMatrix(params.candidateIntrinsics),
  };
}

/** Validates camera pose orthogonality cleanly. */
export function isValidCameraWorldPose(T: Mat4): boolean {
  const R = mat4ExtractR(T);
  const det = mat3Determinant(R);
  if (!Number.isFinite(det) || Math.abs(det - 1) > 1e-3) return false;
  const RT = mat3Transpose(R);
  let maxErr = 0;
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      const s = RT[i][0] * R[0][j] + RT[i][1] * R[1][j] + RT[i][2] * R[2][j];
      maxErr = Math.max(maxErr, Math.abs(s - (i === j ? 1 : 0)));
    }
  }
  const rpy = extractRPY(T);
  return maxErr < 1e-3 && Number.isFinite(rpy.roll);
}
