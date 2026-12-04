/**
 * 3D Object Localization, Noise Sensitivity & Nearest-Neighbor Centroid Tracking
 * Pure TypeScript, zero DOM/Three.js/React/Zustand imports.
 *
 * Educational Scope Note:
 * - Estimates 3D center coordinates from segmented pixel centroids + optical depth Z_c.
 * - Explicitly distinguishes 3D center localization (p_W) from full 6-DOF orientation fitting.
 * - Tracking performs nearest-neighbor centroid association with exponentially smoothed velocity;
 *   not a general-purpose multi-hypothesis visual SLAM tracker.
 */

import { backProjectPixelToWorld, CameraIntrinsics } from './camera';
import { Mat4, Vec3, vec3Norm, vec3Sub } from './matrix';
import type { VisionComponent } from './vision';

export interface ObjectLocalizationResult {
  valid: boolean;
  pixelCentroid: [number, number];
  noisyPixelCentroid: [number, number];
  usedDepthM: number;
  cameraPosition: Vec3;
  worldPosition: Vec3;
  shapeClass: VisionComponent['shapeClass'];
  areaPx: number;
  positionErrorM?: number;
  pixelErrorPx: number;
  reason?: string;
}

export interface ObjectTrackEntry {
  trackId: string;
  worldPosition: Vec3;
  velocityW: Vec3;
  pixelCentroid: [number, number];
  historyWorld: Vec3[];
  lostFrames: number;
  status: 'active' | 'lost';
}

function mulberry32(seed: number): () => number {
  let a = (seed >>> 0) || 1;
  return () => {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function randn(rng: () => number): number {
  const u1 = Math.max(1e-12, rng());
  const u2 = rng();
  return Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
}

/**
 * Estimates 3D World position from a VisionComponent centroid and available optical depth Z_c,
 * with optional deterministic pixel & depth measurement noise.
 */
export function localizeDetectionToWorld(params: {
  component: VisionComponent | null;
  depthM: number;
  intrinsics: CameraIntrinsics;
  cameraWorldPose: Mat4;
  trueWorldPos?: Vec3;
  pixelNoiseStd?: number;
  depthNoiseStdM?: number;
  noiseSeed?: number;
}): ObjectLocalizationResult {
  if (!params.component) {
    return {
      valid: false,
      pixelCentroid: [Number.NaN, Number.NaN],
      noisyPixelCentroid: [Number.NaN, Number.NaN],
      usedDepthM: Number.NaN,
      cameraPosition: [0, 0, 0],
      worldPosition: [0, 0, 0],
      shapeClass: 'irregular',
      areaPx: 0,
      pixelErrorPx: Number.NaN,
      reason: 'No segmented component detected matching filter criteria.',
    };
  }

  if (!Number.isFinite(params.depthM) || params.depthM <= 0) {
    return {
      valid: false,
      pixelCentroid: [...params.component.centroid],
      noisyPixelCentroid: [...params.component.centroid],
      usedDepthM: params.depthM,
      cameraPosition: [0, 0, 0],
      worldPosition: [0, 0, 0],
      shapeClass: params.component.shapeClass,
      areaPx: params.component.area,
      pixelErrorPx: 0,
      reason: 'Missing or non-positive optical depth measurement.',
    };
  }

  const rng = mulberry32(params.noiseSeed ?? 1337);
  const pxStd = Math.max(0, params.pixelNoiseStd ?? 0);
  const dStd = Math.max(0, params.depthNoiseStdM ?? 0);
  const du = pxStd * randn(rng);
  const dv = pxStd * randn(rng);
  const uMeas = params.component.centroid[0] + du;
  const vMeas = params.component.centroid[1] + dv;
  const dMeas = Math.max(0.05, params.depthM + dStd * randn(rng));

  const bp = backProjectPixelToWorld(uMeas, vMeas, dMeas, params.intrinsics, params.cameraWorldPose);
  if (!bp.valid) {
    return {
      valid: false,
      pixelCentroid: [...params.component.centroid],
      noisyPixelCentroid: [uMeas, vMeas],
      usedDepthM: dMeas,
      cameraPosition: [0, 0, 0],
      worldPosition: [0, 0, 0],
      shapeClass: params.component.shapeClass,
      areaPx: params.component.area,
      pixelErrorPx: Math.hypot(du, dv),
      reason: bp.reason,
    };
  }

  const posErr = params.trueWorldPos ? vec3Norm(vec3Sub(bp.worldPoint, params.trueWorldPos)) : undefined;

  return {
    valid: true,
    pixelCentroid: [...params.component.centroid],
    noisyPixelCentroid: [uMeas, vMeas],
    usedDepthM: dMeas,
    cameraPosition: bp.cameraPoint,
    worldPosition: bp.worldPoint,
    shapeClass: params.component.shapeClass,
    areaPx: params.component.area,
    positionErrorM: posErr,
    pixelErrorPx: Math.hypot(du, dv),
  };
}

/** Updates a geometric nearest-neighbor centroid track, computing smoothed velocity and handling track loss. */
export function updateObjectTrack(
  prev: ObjectTrackEntry | null,
  observation: ObjectLocalizationResult | null,
  dt: number,
  maxJumpDistM = 0.65
): ObjectTrackEntry | null {
  const safeDt = Math.max(1e-3, dt);
  if (!observation || !observation.valid) {
    if (!prev) return null;
    const lostFrames = prev.lostFrames + 1;
    return {
      ...prev,
      lostFrames,
      velocityW: [0, 0, 0],
      status: lostFrames >= 3 ? 'lost' : 'active',
    };
  }

  if (!prev) {
    return {
      trackId: 'track-1',
      worldPosition: [...observation.worldPosition],
      velocityW: [0, 0, 0],
      pixelCentroid: [...observation.noisyPixelCentroid],
      historyWorld: [[...observation.worldPosition]],
      lostFrames: 0,
      status: 'active',
    };
  }

  const jump = vec3Norm(vec3Sub(observation.worldPosition, prev.worldPosition));
  if (jump > maxJumpDistM && prev.status === 'active') {
    // Reacquire new track cleanly if jump exceeds single-step association gate
    return {
      trackId: 'track-2',
      worldPosition: [...observation.worldPosition],
      velocityW: [0, 0, 0],
      pixelCentroid: [...observation.noisyPixelCentroid],
      historyWorld: [[...observation.worldPosition]],
      lostFrames: 0,
      status: 'active',
    };
  }

  const rawVel: Vec3 = [
    (observation.worldPosition[0] - prev.worldPosition[0]) / safeDt,
    (observation.worldPosition[1] - prev.worldPosition[1]) / safeDt,
    (observation.worldPosition[2] - prev.worldPosition[2]) / safeDt,
  ];
  const alpha = 0.45;
  const vel: Vec3 = [
    alpha * rawVel[0] + (1 - alpha) * prev.velocityW[0],
    alpha * rawVel[1] + (1 - alpha) * prev.velocityW[1],
    alpha * rawVel[2] + (1 - alpha) * prev.velocityW[2],
  ];

  return {
    trackId: prev.trackId,
    worldPosition: [...observation.worldPosition],
    velocityW: vel,
    pixelCentroid: [...observation.noisyPixelCentroid],
    historyWorld: [...prev.historyWorld.slice(-39), [...observation.worldPosition] as Vec3],
    lostFrames: 0,
    status: 'active',
  };
}
