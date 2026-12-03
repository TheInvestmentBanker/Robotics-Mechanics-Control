/**
 * Mobile Robot Odometry & Extended Kalman Filter (EKF) Localization Foundations
 * Pure TypeScript, zero React/Zustand/Three.js/DOM dependencies.
 *
 * Educational Honesty Note:
 * - Implements wheel-encoder dead-reckoning odometry and a 3-state EKF [x, y, theta]^T
 *   using known arena landmark range-bearing observations.
 * - Localization on a known landmark map + Occupancy Mapping from known poses are
 *   foundational SLAM building blocks, NOT a complete simultaneous EKF/Graph-SLAM solver.
 */

import { Mat3, mat3Invert, mat3Multiply, mat3Transpose } from './matrix';

function addMat3(A: Mat3, B: Mat3): Mat3 {
  return [
    [A[0][0] + B[0][0], A[0][1] + B[0][1], A[0][2] + B[0][2]],
    [A[1][0] + B[1][0], A[1][1] + B[1][1], A[1][2] + B[1][2]],
    [A[2][0] + B[2][0], A[2][1] + B[2][1], A[2][2] + B[2][2]],
  ];
}
import {
  DEFAULT_DIFF_DRIVE_PARAMS,
  DiffDriveParams,
  MobilePose2D,
  stepDiffDriveRK4,
  wrapAngle,
} from './mobileRobot';

export interface LocalizationLandmark {
  id: string;
  label: string;
  x: number;
  y: number;
}

export const DEFAULT_LOCALIZATION_LANDMARKS: LocalizationLandmark[] = [
  { id: 'lm-nw', label: 'Beacon NW', x: -3.25, y: 3.25 },
  { id: 'lm-ne', label: 'Beacon NE', x: 3.25, y: 3.25 },
  { id: 'lm-se', label: 'Beacon SE', x: 3.25, y: -3.25 },
  { id: 'lm-sw', label: 'Beacon SW', x: -3.25, y: -3.25 },
];

export interface RangeBearingObservation {
  landmarkId: string;
  range: number; // m
  bearing: number; // rad (relative to robot heading)
  valid: boolean;
}

export interface EKFState {
  pose: MobilePose2D;
  covariance: Mat3; // 3x3 symmetric PSD matrix for [x, y, theta]
}

export interface LocalizationConfig {
  wheelBiasLeftPct: number; // e.g. -0.04 (-4% systematic slip/radius mismatch)
  wheelBiasRightPct: number; // e.g. +0.03
  encoderNoiseStd: number; // rad/s per-wheel encoder noise
  landmarkRangeNoiseStd: number; // m
  landmarkBearingNoiseStd: number; // rad
  maxLandmarkRange: number; // m
  processNoisePos: number; // Q diagonal translation (m^2)
  processNoiseTheta: number; // Q diagonal heading (rad^2)
  seed: number;
}

export const DEFAULT_LOCALIZATION_CONFIG: LocalizationConfig = {
  wheelBiasLeftPct: -0.035,
  wheelBiasRightPct: 0.025,
  encoderNoiseStd: 0.18,
  landmarkRangeNoiseStd: 0.06,
  landmarkBearingNoiseStd: 0.035,
  maxLandmarkRange: 6.2,
  processNoisePos: 1.5e-4,
  processNoiseTheta: 1.2e-4,
  seed: 4202,
};

export interface LocalizationStepSample {
  t: number;
  truePose: MobilePose2D;
  odomPose: MobilePose2D;
  ekfPose: MobilePose2D;
  odomPosErrorM: number;
  ekfPosErrorM: number;
  odomHeadingErrorRad: number;
  ekfHeadingErrorRad: number;
  sigmaX: number;
  sigmaY: number;
  sigmaTheta: number;
  visibleLandmarks: number;
}

export interface LocalizationSimResult {
  samples: LocalizationStepSample[];
  finalOdomPosErrorM: number;
  finalEkfPosErrorM: number;
  rmsOdomPosErrorM: number;
  rmsEkfPosErrorM: number;
  finalCovarianceValid: boolean;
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

/** Verifies symmetry and positive semi-definiteness of 3x3 EKF covariance matrix. */
export function isValidCovariance3x3(P: Mat3): boolean {
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      if (!Number.isFinite(P[i][j])) return false;
      if (Math.abs(P[i][j] - P[j][i]) > 1e-6) return false;
    }
    if (P[i][i] < 0) return false;
  }
  return true;
}

/** Integrates differential-drive wheel encoder velocities into a dead-reckoning pose step. */
export function stepWheelOdometry(
  odomPose: MobilePose2D,
  omegaLMeas: number,
  omegaRMeas: number,
  dt: number,
  params: DiffDriveParams = DEFAULT_DIFF_DRIVE_PARAMS
): MobilePose2D {
  const r = params.wheelRadius;
  const L = params.wheelSeparation;
  const v = 0.5 * r * (omegaRMeas + omegaLMeas);
  const omega = (r / L) * (omegaRMeas - omegaLMeas);
  const thMid = odomPose.theta + 0.5 * omega * dt;
  return {
    x: odomPose.x + v * dt * Math.cos(thMid),
    y: odomPose.y + v * dt * Math.sin(thMid),
    theta: wrapAngle(odomPose.theta + omega * dt),
  };
}

/** EKF Prediction step using noisy odometry twist over dt. */
export function ekfPredictStep(
  state: EKFState,
  omegaLMeas: number,
  omegaRMeas: number,
  dt: number,
  cfg: LocalizationConfig,
  params: DiffDriveParams = DEFAULT_DIFF_DRIVE_PARAMS
): EKFState {
  const r = params.wheelRadius;
  const L = params.wheelSeparation;
  const v = 0.5 * r * (omegaRMeas + omegaLMeas);
  const omega = (r / L) * (omegaRMeas - omegaLMeas);
  const dS = v * dt;
  const dTh = omega * dt;
  const thMid = state.pose.theta + 0.5 * dTh;

  const predPose: MobilePose2D = {
    x: state.pose.x + dS * Math.cos(thMid),
    y: state.pose.y + dS * Math.sin(thMid),
    theta: wrapAngle(state.pose.theta + dTh),
  };

  // Jacobian F = d f / d x
  const F: Mat3 = [
    [1, 0, -dS * Math.sin(thMid)],
    [0, 1, dS * Math.cos(thMid)],
    [0, 0, 1],
  ];

  // Motion-scaled process noise covariance Q
  const qPos = cfg.processNoisePos + 0.015 * dS * dS + 1e-6;
  const qTh = cfg.processNoiseTheta + 0.02 * dTh * dTh + 1e-6;
  const Q: Mat3 = [
    [qPos, 0, 0],
    [0, qPos, 0],
    [0, 0, qTh],
  ];

  const Ft = mat3Transpose(F);
  const FPFt = mat3Multiply(mat3Multiply(F, state.covariance), Ft);
  const rawP = addMat3(FPFt, Q);
  // Enforce exact symmetry
  const P: Mat3 = [
    [rawP[0][0], 0.5 * (rawP[0][1] + rawP[1][0]), 0.5 * (rawP[0][2] + rawP[2][0])],
    [0.5 * (rawP[0][1] + rawP[1][0]), rawP[1][1], 0.5 * (rawP[1][2] + rawP[2][1])],
    [0.5 * (rawP[0][2] + rawP[2][0]), 0.5 * (rawP[1][2] + rawP[2][1]), rawP[2][2]],
  ];

  return { pose: predPose, covariance: P };
}

/** EKF Measurement update for one range-bearing landmark observation using Joseph covariance form. */
export function ekfUpdateLandmark(
  state: EKFState,
  landmark: LocalizationLandmark,
  obs: RangeBearingObservation,
  rangeStd: number,
  bearingStd: number
): { state: EKFState; accepted: boolean } {
  if (
    !obs.valid ||
    !Number.isFinite(obs.range) ||
    !Number.isFinite(obs.bearing) ||
    obs.range <= 0.05 ||
    rangeStd <= 0 ||
    bearingStd <= 0
  ) {
    return { state, accepted: false };
  }

  const dx = landmark.x - state.pose.x;
  const dy = landmark.y - state.pose.y;
  const q = dx * dx + dy * dy;
  const rHat = Math.sqrt(q);
  if (rHat < 1e-4) {
    return { state, accepted: false };
  }
  const bHat = wrapAngle(Math.atan2(dy, dx) - state.pose.theta);

  // Innovation nu = [r_meas - r_hat, wrap(b_meas - b_hat)]
  const nu0 = obs.range - rHat;
  const nu1 = wrapAngle(obs.bearing - bHat);
  // Reject extreme unphysical outlier innovations (> 2.5 m) cleanly
  if (Math.abs(nu0) > 2.5) {
    return { state, accepted: false };
  }

  // Measurement Jacobian H (2 x 3)
  const H00 = -dx / rHat;
  const H01 = -dy / rHat;
  const H02 = 0;
  const H10 = dy / q;
  const H11 = -dx / q;
  const H12 = -1;

  const P = state.covariance;
  // PHt (3 x 2)
  const PHt = [
    [P[0][0] * H00 + P[0][1] * H01 + P[0][2] * H02, P[0][0] * H10 + P[0][1] * H11 + P[0][2] * H12],
    [P[1][0] * H00 + P[1][1] * H01 + P[1][2] * H02, P[1][0] * H10 + P[1][1] * H11 + P[1][2] * H12],
    [P[2][0] * H00 + P[2][1] * H01 + P[2][2] * H02, P[2][0] * H10 + P[2][1] * H11 + P[2][2] * H12],
  ];

  // S (2 x 2) = H P H^T + R
  const S00 = H00 * PHt[0][0] + H01 * PHt[1][0] + H02 * PHt[2][0] + rangeStd * rangeStd;
  const S01 = H00 * PHt[0][1] + H01 * PHt[1][1] + H02 * PHt[2][1];
  const S11 = H10 * PHt[0][1] + H11 * PHt[1][1] + H12 * PHt[2][1] + bearingStd * bearingStd;
  const detS = S00 * S11 - S01 * S01;
  if (!Number.isFinite(detS) || detS < 1e-12) {
    return { state, accepted: false };
  }
  const invS00 = S11 / detS;
  const invS01 = -S01 / detS;
  const invS11 = S00 / detS;

  // Kalman gain K = P H^T S^{-1} (3 x 2)
  const K = [
    [PHt[0][0] * invS00 + PHt[0][1] * invS01, PHt[0][0] * invS01 + PHt[0][1] * invS11],
    [PHt[1][0] * invS00 + PHt[1][1] * invS01, PHt[1][0] * invS01 + PHt[1][1] * invS11],
    [PHt[2][0] * invS00 + PHt[2][1] * invS01, PHt[2][0] * invS01 + PHt[2][1] * invS11],
  ];

  const nextPose: MobilePose2D = {
    x: state.pose.x + K[0][0] * nu0 + K[0][1] * nu1,
    y: state.pose.y + K[1][0] * nu0 + K[1][1] * nu1,
    theta: wrapAngle(state.pose.theta + K[2][0] * nu0 + K[2][1] * nu1),
  };

  // Joseph form: P_next = (I - K H) P (I - K H)^T + K R K^T to keep PSD stability
  const IKH: Mat3 = [
    [1 - (K[0][0] * H00 + K[0][1] * H10), -(K[0][0] * H01 + K[0][1] * H11), -(K[0][0] * H02 + K[0][1] * H12)],
    [-(K[1][0] * H00 + K[1][1] * H10), 1 - (K[1][0] * H01 + K[1][1] * H11), -(K[1][0] * H02 + K[1][1] * H12)],
    [-(K[2][0] * H00 + K[2][1] * H10), -(K[2][0] * H01 + K[2][1] * H11), 1 - (K[2][0] * H02 + K[2][1] * H12)],
  ];
  const r00 = rangeStd * rangeStd;
  const r11 = bearingStd * bearingStd;
  const KRKt: Mat3 = [
    [K[0][0] * K[0][0] * r00 + K[0][1] * K[0][1] * r11, K[0][0] * K[1][0] * r00 + K[0][1] * K[1][1] * r11, K[0][0] * K[2][0] * r00 + K[0][1] * K[2][1] * r11],
    [K[1][0] * K[0][0] * r00 + K[1][1] * K[0][1] * r11, K[1][0] * K[1][0] * r00 + K[1][1] * K[1][1] * r11, K[1][0] * K[2][0] * r00 + K[1][1] * K[2][1] * r11],
    [K[2][0] * K[0][0] * r00 + K[2][1] * K[0][1] * r11, K[2][0] * K[1][0] * r00 + K[2][1] * K[1][1] * r11, K[2][0] * K[2][0] * r00 + K[2][1] * K[2][1] * r11],
  ];
  const joseph = addMat3(mat3Multiply(mat3Multiply(IKH, P), mat3Transpose(IKH)), KRKt);
  const symP: Mat3 = [
    [Math.max(1e-8, joseph[0][0]), 0.5 * (joseph[0][1] + joseph[1][0]), 0.5 * (joseph[0][2] + joseph[2][0])],
    [0.5 * (joseph[0][1] + joseph[1][0]), Math.max(1e-8, joseph[1][1]), 0.5 * (joseph[1][2] + joseph[2][1])],
    [0.5 * (joseph[0][2] + joseph[2][0]), 0.5 * (joseph[1][2] + joseph[2][1]), Math.max(1e-8, joseph[2][2])],
  ];
  // Sanity fallback invertibility check
  if (!isValidCovariance3x3(symP) || !mat3Invert(symP)) {
    return { state, accepted: false };
  }

  return {
    state: { pose: nextPose, covariance: symP },
    accepted: true,
  };
}

/**
 * Generates an entire ground-truth figure/patrol trajectory with wheel bias + seeded encoder noise
 * comparing raw odometry drift against EKF landmark localization.
 */
export function simulateLocalizationExperiment(params?: {
  initialPose?: MobilePose2D;
  durationSec?: number;
  dt?: number;
  config?: Partial<LocalizationConfig>;
  landmarks?: LocalizationLandmark[];
  robotParams?: DiffDriveParams;
  useLandmarkUpdates?: boolean;
}): LocalizationSimResult {
  const cfg: LocalizationConfig = { ...DEFAULT_LOCALIZATION_CONFIG, ...params?.config };
  const robotParams = params?.robotParams ?? DEFAULT_DIFF_DRIVE_PARAMS;
  const landmarks = params?.landmarks ?? DEFAULT_LOCALIZATION_LANDMARKS;
  const useUpdates = params?.useLandmarkUpdates ?? true;
  const dt = Math.max(0.01, Math.min(0.1, params?.dt ?? 0.04));
  const durationSec = Math.max(1, Math.min(40, params?.durationSec ?? 14));
  const steps = Math.round(durationSec / dt);
  const rng = mulberry32(cfg.seed);

  let truePose: MobilePose2D = params?.initialPose
    ? { ...params.initialPose, theta: wrapAngle(params.initialPose.theta) }
    : { x: -1.4, y: -1.0, theta: 0.2 };
  let odomPose: MobilePose2D = { ...truePose };
  let ekfState: EKFState = {
    pose: { ...truePose },
    covariance: [
      [0.01, 0, 0],
      [0, 0.01, 0],
      [0, 0, 0.01],
    ],
  };

  const samples: LocalizationStepSample[] = [];
  let sumOdomSq = 0;
  let sumEkfSq = 0;

  for (let k = 0; k <= steps; k++) {
    const t = Number((k * dt).toFixed(4));
    const vCmd = 0.52;
    const omegaCmd = 0.36 + 0.28 * Math.sin(0.55 * t);

    // True wheel speeds
    const r = robotParams.wheelRadius;
    const L = robotParams.wheelSeparation;
    const omegaLTrue = (vCmd - 0.5 * L * omegaCmd) / r;
    const omegaRTrue = (vCmd + 0.5 * L * omegaCmd) / r;

    // Corrupted encoder readings (bias + Gaussian noise)
    const omegaLMeas = omegaLTrue * (1 + cfg.wheelBiasLeftPct) + cfg.encoderNoiseStd * randn(rng);
    const omegaRMeas = omegaRTrue * (1 + cfg.wheelBiasRightPct) + cfg.encoderNoiseStd * randn(rng);

    let visibleCount = 0;
    if (k > 0) {
      truePose = stepDiffDriveRK4(truePose, vCmd, omegaCmd, dt);
      odomPose = stepWheelOdometry(odomPose, omegaLMeas, omegaRMeas, dt, robotParams);
      ekfState = ekfPredictStep(ekfState, omegaLMeas, omegaRMeas, dt, cfg, robotParams);

      if (useUpdates && k % 3 === 0) {
        for (const lm of landmarks) {
          const dx = lm.x - truePose.x;
          const dy = lm.y - truePose.y;
          const trueDist = Math.hypot(dx, dy);
          if (trueDist <= cfg.maxLandmarkRange) {
            visibleCount++;
            const trueBear = wrapAngle(Math.atan2(dy, dx) - truePose.theta);
            const obs: RangeBearingObservation = {
              landmarkId: lm.id,
              range: Math.max(0.1, trueDist + cfg.landmarkRangeNoiseStd * randn(rng)),
              bearing: wrapAngle(trueBear + cfg.landmarkBearingNoiseStd * randn(rng)),
              valid: true,
            };
            const upd = ekfUpdateLandmark(
              ekfState,
              lm,
              obs,
              cfg.landmarkRangeNoiseStd,
              cfg.landmarkBearingNoiseStd
            );
            ekfState = upd.state;
          }
        }
      }
    }

    const oErr = Math.hypot(odomPose.x - truePose.x, odomPose.y - truePose.y);
    const eErr = Math.hypot(ekfState.pose.x - truePose.x, ekfState.pose.y - truePose.y);
    sumOdomSq += oErr * oErr;
    sumEkfSq += eErr * eErr;

    samples.push({
      t,
      truePose,
      odomPose,
      ekfPose: ekfState.pose,
      odomPosErrorM: oErr,
      ekfPosErrorM: eErr,
      odomHeadingErrorRad: wrapAngle(odomPose.theta - truePose.theta),
      ekfHeadingErrorRad: wrapAngle(ekfState.pose.theta - truePose.theta),
      sigmaX: Math.sqrt(Math.max(0, ekfState.covariance[0][0])),
      sigmaY: Math.sqrt(Math.max(0, ekfState.covariance[1][1])),
      sigmaTheta: Math.sqrt(Math.max(0, ekfState.covariance[2][2])),
      visibleLandmarks: visibleCount,
    });
  }

  const last = samples[samples.length - 1];
  return {
    samples,
    finalOdomPosErrorM: last?.odomPosErrorM ?? 0,
    finalEkfPosErrorM: last?.ekfPosErrorM ?? 0,
    rmsOdomPosErrorM: Math.sqrt(sumOdomSq / Math.max(1, samples.length)),
    rmsEkfPosErrorM: Math.sqrt(sumEkfSq / Math.max(1, samples.length)),
    finalCovarianceValid: isValidCovariance3x3(ekfState.covariance),
  };
}
