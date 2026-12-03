/**
 * Synthetic Sensor Simulation & State Estimation Engine
 * Pure TypeScript, zero React/Zustand/Three.js/DOM dependencies.
 *
 * Implements:
 * - Deterministic seeded PRNG + Gaussian measurement noise, bias, quantization, ZOH sample rate & delay.
 * - Finite-difference velocity differentiation, moving-average FIR filter, 1st-order causal low-pass IIR,
 *   offset calibration correction, and documented Constant-Velocity 2-state linear Kalman Filter:
 *     State x_k = [theta_k, thetaDot_k]^T
 *     Process: x_{k+1} = F x_k + w_k,  F = [[1, dt], [0, 1]],  Q = q_acc * [[dt^4/4, dt^3/2], [dt^3/2, dt^2]]
 *     Measurement: z_k = H x_k + v_k,  H = [1, 0],  R = sigma_meas^2
 */

import { clamp } from './matrix';

function createSeededRng(seed: number): () => number {
  let state = (seed >>> 0) || 1;
  return () => {
    state = (state + 0x6d2b79f5) | 0;
    let t = Math.imul(state ^ (state >>> 15), 1 | state);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function sampleGaussian(rng: () => number, std: number): number {
  if (std <= 0) return 0;
  const u1 = Math.max(1e-12, rng());
  const u2 = rng();
  return std * Math.sqrt(-2.0 * Math.log(u1)) * Math.cos(2.0 * Math.PI * u2);
}

export interface SensorNoiseConfig {
  bias: number; // Constant offset error (rad or m or N)
  noiseStd: number; // Gaussian sigma
  quantizationStep: number; // Resolution (e.g. 0.0015 rad for 12-bit encoder; 0 disables)
  sampleRateHz: number; // Sampling rate (Hz) -> ZOH between sample ticks
  delaySamples: number; // Integer delay steps >= 0
  seed: number;
}

export interface SensorEstimationParams {
  duration: number;
  baseRateHz?: number;
  motionFreqHz: number;
  motionAmplitude: number;
  encoderCfg: SensorNoiseConfig;
  movingAvgWindow: number; // >= 1
  lowPassAlpha: number; // in (0, 1]
  kalmanProcessAccelVar: number; // q_acc (rad^2/s^4)
  kalmanMeasVar: number; // R = sigma^2
  estimatedEncoderBiasCorrection?: number;
}

export interface SensorEstimationSample {
  t: number;
  truePos: number;
  trueVel: number;
  measuredPos: number; // noisy, biased, quantized, delayed encoder reading
  biasCorrectedPos: number;
  rawFiniteDiffVel: number;
  movingAvgVel: number;
  lowPassVel: number;
  kalmanPos: number;
  kalmanVel: number;
  posMeasurementError: number;
}

export interface SensorEstimationReport {
  samples: SensorEstimationSample[];
  sampleIntervalS: number;
  encoderRmsError: number;
  biasCorrectedPosRms: number;
  kalmanPosRms: number;
  rawFiniteDiffVelRms: number;
  movingAvgVelRms: number;
  lowPassVelRms: number;
  kalmanVelRms: number;
  estimatedLagMs: number;
  kalmanModelDescription: string;
  disclaimer: string;
}

/**
 * Generates deterministic synthetic joint motion and simulates encoder imperfections + 4 state estimators.
 */
export function runSensorSimulationAndEstimation(
  params: SensorEstimationParams
): SensorEstimationReport {
  const rateHz = clamp(params.encoderCfg.sampleRateHz, 10, 1000);
  const dt = 1 / rateHz;
  const duration = clamp(params.duration, 0.5, 10);
  const N = Math.max(10, Math.round(duration * rateHz));
  const w = 2 * Math.PI * clamp(params.motionFreqHz, 0.1, 10);
  const A = params.motionAmplitude;
  const rng = createSeededRng(params.encoderCfg.seed);

  const truePosArr: number[] = [];
  const trueVelArr: number[] = [];
  const rawPosNoDelay: number[] = [];

  for (let k = 0; k <= N; k++) {
    const t = k * dt;
    // Smooth cosine-blend start from rest: q(t) = A * (1 - cos(w t)) / 2
    const tp = A * 0.5 * (1 - Math.cos(w * t));
    const tv = A * 0.5 * w * Math.sin(w * t);
    truePosArr.push(tp);
    trueVelArr.push(tv);

    const noisy =
      tp +
      params.encoderCfg.bias +
      sampleGaussian(rng, params.encoderCfg.noiseStd);
    const qStep = params.encoderCfg.quantizationStep;
    const quantized = qStep > 1e-9 ? Math.round(noisy / qStep) * qStep : noisy;
    rawPosNoDelay.push(quantized);
  }

  const delay = clamp(Math.round(params.encoderCfg.delaySamples), 0, 20);
  const biasCorr = params.estimatedEncoderBiasCorrection ?? 0;
  const maWin = clamp(Math.round(params.movingAvgWindow), 1, 25);
  const alpha = clamp(params.lowPassAlpha, 0.02, 1.0);

  // Kalman Filter initialization: state x = [theta, thetaDot]^T
  let x0 = rawPosNoDelay[0] - biasCorr;
  let x1 = 0;
  let P00 = 0.05;
  let P01 = 0;
  let P10 = 0;
  let P11 = 1.0;

  const qAcc = Math.max(1e-6, params.kalmanProcessAccelVar);
  const Q00 = 0.25 * Math.pow(dt, 4) * qAcc;
  const Q01 = 0.5 * Math.pow(dt, 3) * qAcc;
  const Q11 = dt * dt * qAcc;
  const R = Math.max(1e-10, params.kalmanMeasVar);

  const rawVelHistory: number[] = [];
  let lpfVel = 0;

  let encSq = 0;
  let corrSq = 0;
  let kfPosSq = 0;
  let fdVelSq = 0;
  let maVelSq = 0;
  let lpVelSq = 0;
  let kfVelSq = 0;

  const samples: SensorEstimationSample[] = [];

  for (let k = 0; k <= N; k++) {
    const t = k * dt;
    const srcIdx = Math.max(0, k - delay);
    const measPos = rawPosNoDelay[srcIdx];
    const correctedPos = measPos - biasCorr;

    const prevCorr = k === 0 ? correctedPos : rawPosNoDelay[Math.max(0, k - 1 - delay)] - biasCorr;
    const rawFD = k === 0 ? 0 : (correctedPos - prevCorr) / dt;
    rawVelHistory.push(rawFD);

    // Moving-average FIR
    const startW = Math.max(0, rawVelHistory.length - maWin);
    let maSum = 0;
    for (let j = startW; j < rawVelHistory.length; j++) maSum += rawVelHistory[j];
    const maVel = maSum / (rawVelHistory.length - startW);

    // Causal 1st-order low-pass IIR
    lpfVel = k === 0 ? rawFD : alpha * rawFD + (1 - alpha) * lpfVel;

    // Constant-Velocity Linear Kalman Filter (predict + update)
    if (k > 0) {
      // x = F x; P = F P F^T + Q
      const xPred0 = x0 + dt * x1;
      const xPred1 = x1;
      const p00 = P00 + dt * (P10 + P01) + dt * dt * P11 + Q00;
      const p01 = P01 + dt * P11 + Q01;
      const p10 = P10 + dt * P11 + Q01;
      const p11 = P11 + Q11;

      const innov = correctedPos - xPred0;
      const S = p00 + R;
      const K0 = p00 / S;
      const K1 = p10 / S;

      x0 = xPred0 + K0 * innov;
      x1 = xPred1 + K1 * innov;
      P00 = (1 - K0) * p00;
      P01 = (1 - K0) * p01;
      P10 = p10 - K1 * p00;
      P11 = p11 - K1 * p01;
    }

    const tp = truePosArr[k];
    const tv = trueVelArr[k];
    encSq += (measPos - tp) * (measPos - tp);
    corrSq += (correctedPos - tp) * (correctedPos - tp);
    kfPosSq += (x0 - tp) * (x0 - tp);
    fdVelSq += (rawFD - tv) * (rawFD - tv);
    maVelSq += (maVel - tv) * (maVel - tv);
    lpVelSq += (lpfVel - tv) * (lpfVel - tv);
    kfVelSq += (x1 - tv) * (x1 - tv);

    samples.push({
      t,
      truePos: tp,
      trueVel: tv,
      measuredPos: measPos,
      biasCorrectedPos: correctedPos,
      rawFiniteDiffVel: rawFD,
      movingAvgVel: maVel,
      lowPassVel: lpfVel,
      kalmanPos: x0,
      kalmanVel: x1,
      posMeasurementError: measPos - tp,
    });
  }

  const invCount = 1 / (N + 1);
  // Group delay approximation: delay + filter half-window / LPF tau
  const lpfLagS = dt * ((1 - alpha) / alpha);
  const maLagS = 0.5 * (maWin - 1) * dt;
  const estimatedLagMs = (delay * dt + Math.max(lpfLagS, maLagS)) * 1000;

  return {
    samples,
    sampleIntervalS: dt,
    encoderRmsError: Math.sqrt(encSq * invCount),
    biasCorrectedPosRms: Math.sqrt(corrSq * invCount),
    kalmanPosRms: Math.sqrt(kfPosSq * invCount),
    rawFiniteDiffVelRms: Math.sqrt(fdVelSq * invCount),
    movingAvgVelRms: Math.sqrt(maVelSq * invCount),
    lowPassVelRms: Math.sqrt(lpVelSq * invCount),
    kalmanVelRms: Math.sqrt(kfVelSq * invCount),
    estimatedLagMs,
    kalmanModelDescription:
      'Linear Constant-Velocity Kalman Filter: state x=[θ, θ̇]ᵀ, transition F=[[1,Δt],[0,1]], measurement H=[1,0], Q piecewise-white acceleration PSD.',
    disclaimer:
      'Synthetic seeded noise model for educational comparison—does not replicate physical encoder optical disk harmonics or backlash.',
  };
}
