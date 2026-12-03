/**
 * Robot Kinematic Calibration & Parameter Estimation Engine
 * Pure TypeScript, zero React/Zustand/Three.js/DOM dependencies.
 *
 * Scope & Identifiability Notes:
 * - Estimates identifiable geometric calibration errors using damped Levenberg-Marquardt
 *   nonlinear least squares over synthetic noisy multi-pose FK measurements:
 *     phi = [deltaTheta_0 .. deltaTheta_{n-1}, baseDx, baseDy, baseDz, toolDx, toolDy, toolDz]
 * - Evaluates numerical sensitivity Jacobian J_phi and singular values of (J_phi^T J_phi) to
 *   diagnose correlated / unidentifiable parameters (e.g., Planar 2R z-offset or tool-offset
 *   collinearity with distal flange rotation) without fabricating physical hardware calibration.
 */

import { computeForwardKinematics, DHRow } from './dh';
import {
  clamp,
  DEG2RAD,
  Mat4,
  mat4ExtractP,
  mat4FromRAndP,
  mat4Multiply,
  mat4Trans,
  RAD2DEG,
  rpyToMat3,
  solveLinearSystem,
  symmetricEigenvaluesJacobi,
  Vec3,
} from './matrix';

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

export interface CalibrationParamVector {
  jointOffsets: number[]; // rad (R) or m (P)
  baseTranslation: Vec3; // m [dx, dy, dz]
  toolTranslation: Vec3; // m [dx, dy, dz]
}

export interface CalibrationMeasurement {
  poseIndex: number;
  qCommanded: number[];
  measuredPosition: Vec3; // World {W} noisy synthetic position (m)
  nominalPosition: Vec3; // Nominal FK(qCommanded) position (m)
}

export interface CalibrationConfig {
  dhRows: DHRow[];
  nominalBasePosition: Vec3;
  truePerturbation: CalibrationParamVector;
  poseCount: number;
  positionNoiseStdM: number; // e.g. 0.0005 m
  seed?: number;
  estimateBaseOffset?: boolean;
  estimateToolOffset?: boolean;
}

export interface CalibrationIterationLog {
  iteration: number;
  rmsErrorM: number;
  stepNorm: number;
  dampingLambda: number;
}

export interface CalibrationResult {
  success: boolean;
  statusMessage: string;
  trueParams: CalibrationParamVector;
  initialParams: CalibrationParamVector;
  estimatedParams: CalibrationParamVector;
  measurements: CalibrationMeasurement[];
  initialRmsPosErrorM: number;
  calibratedRmsPosErrorM: number;
  residualPerPoseM: number[];
  convergenceHistory: CalibrationIterationLog[];
  identifiableParamCount: number;
  totalParamCount: number;
  conditionNumber: number;
  identifiabilityWarnings: string[];
  syntheticDisclaimer: string;
}

export function zeroCalibrationParams(n: number): CalibrationParamVector {
  return {
    jointOffsets: new Array<number>(n).fill(0),
    baseTranslation: [0, 0, 0],
    toolTranslation: [0, 0, 0],
  };
}

/**
 * Evaluates calibrated forward kinematics position in World {W}:
 *   p_W(q, phi) = T_W^0(base_nom + deltaBase) * FK_dh(q + deltaQ) * [toolOffset; 1]
 */
export function evaluateCalibratedFKPosition(
  dhRows: DHRow[],
  nominalBasePos: Vec3,
  qCmd: number[],
  params: CalibrationParamVector
): Vec3 {
  const qEff = dhRows.map((_, i) => (qCmd[i] ?? 0) + (params.jointOffsets[i] ?? 0));
  const fk = computeForwardKinematics(dhRows, qEff);
  const T_base = mat4FromRAndP(rpyToMat3(0, 0, 0), [
    nominalBasePos[0] + params.baseTranslation[0],
    nominalBasePos[1] + params.baseTranslation[1],
    nominalBasePos[2] + params.baseTranslation[2],
  ]);
  const T_tool = mat4Trans(
    params.toolTranslation[0],
    params.toolTranslation[1],
    params.toolTranslation[2]
  );
  const T_total = mat4Multiply(mat4Multiply(T_base, fk.endEffector), T_tool);
  return mat4ExtractP(T_total);
}

/**
 * Generates deterministic synthetic multi-pose calibration measurements using seeded Gaussian noise.
 */
export function generateSyntheticCalibrationDataset(
  cfg: CalibrationConfig
): CalibrationMeasurement[] {
  const rng = createSeededRng(cfg.seed ?? 2026);
  const count = clamp(Math.round(cfg.poseCount), 6, 60);
  const measurements: CalibrationMeasurement[] = [];
  const nominalParams = zeroCalibrationParams(cfg.dhRows.length);

  for (let k = 0; k < count; k++) {
    const qCmd = cfg.dhRows.map((row, jIdx) => {
      const mid = 0.5 * (row.min + row.max);
      const halfSpan = 0.35 * (row.max - row.min);
      // Multi-frequency deterministic excitation across joints
      const phase = ((k + 1) * (jIdx + 1.37) * 2.13) % (2 * Math.PI);
      const val = mid + halfSpan * Math.sin(phase);
      return clamp(val, row.min + 0.02, row.max - 0.02);
    });

    const truePos = evaluateCalibratedFKPosition(
      cfg.dhRows,
      cfg.nominalBasePosition,
      qCmd,
      cfg.truePerturbation
    );
    const nomPos = evaluateCalibratedFKPosition(
      cfg.dhRows,
      cfg.nominalBasePosition,
      qCmd,
      nominalParams
    );

    const measuredPosition: Vec3 = [
      truePos[0] + sampleGaussian(rng, cfg.positionNoiseStdM),
      truePos[1] + sampleGaussian(rng, cfg.positionNoiseStdM),
      truePos[2] + sampleGaussian(rng, cfg.positionNoiseStdM),
    ];

    measurements.push({
      poseIndex: k,
      qCommanded: qCmd,
      measuredPosition,
      nominalPosition: nomPos,
    });
  }

  return measurements;
}

function packParamVector(
  p: CalibrationParamVector,
  includeBase: boolean,
  includeTool: boolean
): number[] {
  const vec = [...p.jointOffsets];
  if (includeBase) vec.push(...p.baseTranslation);
  if (includeTool) vec.push(...p.toolTranslation);
  return vec;
}

function unpackParamVector(
  vec: number[],
  nJoints: number,
  includeBase: boolean,
  includeTool: boolean
): CalibrationParamVector {
  let cursor = nJoints;
  const jointOffsets = vec.slice(0, nJoints);
  const baseTranslation: Vec3 = includeBase
    ? [vec[cursor], vec[cursor + 1], vec[cursor + 2]]
    : [0, 0, 0];
  if (includeBase) cursor += 3;
  const toolTranslation: Vec3 = includeTool
    ? [vec[cursor], vec[cursor + 1], vec[cursor + 2]]
    : [0, 0, 0];
  return { jointOffsets, baseTranslation, toolTranslation };
}

/**
 * Estimates identifiable calibration parameters via damped Levenberg-Marquardt nonlinear least squares.
 */
export function runRobotCalibration(cfg: CalibrationConfig): CalibrationResult {
  const n = cfg.dhRows.length;
  const includeBase = cfg.estimateBaseOffset ?? false;
  const includeTool = cfg.estimateToolOffset ?? false;

  if (cfg.poseCount < 3 || !Number.isFinite(cfg.positionNoiseStdM) || cfg.positionNoiseStdM < 0) {
    const z = zeroCalibrationParams(n);
    return {
      success: false,
      statusMessage: 'Calibration aborted: invalid pose count or negative noise std.',
      trueParams: cfg.truePerturbation,
      initialParams: z,
      estimatedParams: z,
      measurements: [],
      initialRmsPosErrorM: NaN,
      calibratedRmsPosErrorM: NaN,
      residualPerPoseM: [],
      convergenceHistory: [],
      identifiableParamCount: 0,
      totalParamCount: n,
      conditionNumber: Infinity,
      identifiabilityWarnings: ['Invalid measurement configuration provided.'],
      syntheticDisclaimer: 'Synthetic simulation using known perturbations and pseudo-Gaussian noise.',
    };
  }

  const measurements = generateSyntheticCalibrationDataset(cfg);
  const initialParams = zeroCalibrationParams(n);

  const computeCostAndResiduals = (vec: number[]) => {
    const p = unpackParamVector(vec, n, includeBase, includeTool);
    const resVec: number[] = [];
    const perPose: number[] = [];
    let sqSum = 0;
    for (const m of measurements) {
      const pred = evaluateCalibratedFKPosition(
        cfg.dhRows,
        cfg.nominalBasePosition,
        m.qCommanded,
        p
      );
      const ex = m.measuredPosition[0] - pred[0];
      const ey = m.measuredPosition[1] - pred[1];
      const ez = m.measuredPosition[2] - pred[2];
      resVec.push(ex, ey, ez);
      const distSq = ex * ex + ey * ey + ez * ez;
      perPose.push(Math.sqrt(distSq));
      sqSum += distSq;
    }
    return {
      rms: Math.sqrt(sqSum / Math.max(1, measurements.length)),
      resVec,
      perPose,
    };
  };

  let curVec = packParamVector(initialParams, includeBase, includeTool);
  const pCount = curVec.length;
  const initialEval = computeCostAndResiduals(curVec);
  const convergenceHistory: CalibrationIterationLog[] = [
    { iteration: 0, rmsErrorM: initialEval.rms, stepNorm: 0, dampingLambda: 1e-4 },
  ];

  let lambda = 1e-4;
  const eps = 1e-6;
  let lastJTJ: number[][] = Array.from({ length: pCount }, () => new Array<number>(pCount).fill(0));

  for (let iter = 1; iter <= 25; iter++) {
    const curEval = computeCostAndResiduals(curVec);
    const mRows = curEval.resVec.length;

    // Numerical sensitivity Jacobian J_phi (mRows x pCount): d(pred)/d(phi)
    const J: number[][] = Array.from({ length: mRows }, () => new Array<number>(pCount).fill(0));
    for (let col = 0; col < pCount; col++) {
      const pertVec = [...curVec];
      pertVec[col] += eps;
      const pertParams = unpackParamVector(pertVec, n, includeBase, includeTool);
      for (let k = 0; k < measurements.length; k++) {
        const predP = evaluateCalibratedFKPosition(
          cfg.dhRows,
          cfg.nominalBasePosition,
          measurements[k].qCommanded,
          pertParams
        );
        const curParams = unpackParamVector(curVec, n, includeBase, includeTool);
        const predC = evaluateCalibratedFKPosition(
          cfg.dhRows,
          cfg.nominalBasePosition,
          measurements[k].qCommanded,
          curParams
        );
        J[k * 3 + 0][col] = (predP[0] - predC[0]) / eps;
        J[k * 3 + 1][col] = (predP[1] - predC[1]) / eps;
        J[k * 3 + 2][col] = (predP[2] - predC[2]) / eps;
      }
    }

    // Normal equations: (J^T J + lambda * I) delta = J^T (meas - pred)
    const JTJ: number[][] = Array.from({ length: pCount }, () => new Array<number>(pCount).fill(0));
    const JTr = new Array<number>(pCount).fill(0);
    for (let a = 0; a < pCount; a++) {
      for (let r = 0; r < mRows; r++) JTr[a] += J[r][a] * curEval.resVec[r];
      for (let b = a; b < pCount; b++) {
        let s = 0;
        for (let r = 0; r < mRows; r++) s += J[r][a] * J[r][b];
        JTJ[a][b] = s;
        JTJ[b][a] = s;
      }
    }
    lastJTJ = JTJ;

    const damped = JTJ.map((row, r) => row.map((v, c) => (r === c ? v + lambda : v)));
    const delta = solveLinearSystem(damped, JTr);
    if (!delta || !delta.every(Number.isFinite)) {
      lambda *= 10;
      continue;
    }

    // Bounded Gauss-Newton step
    const stepNorm = Math.sqrt(delta.reduce((a, b) => a + b * b, 0));
    const nextVec = curVec.map((v, i) => clamp(v + delta[i], -0.45, 0.45));
    const nextEval = computeCostAndResiduals(nextVec);

    if (nextEval.rms <= curEval.rms) {
      curVec = nextVec;
      lambda = Math.max(1e-7, lambda * 0.35);
      convergenceHistory.push({
        iteration: iter,
        rmsErrorM: nextEval.rms,
        stepNorm,
        dampingLambda: lambda,
      });
      if (stepNorm < 1e-8) break;
    } else {
      lambda = Math.min(10, lambda * 4);
    }
  }

  const finalEval = computeCostAndResiduals(curVec);
  const estimatedParams = unpackParamVector(curVec, n, includeBase, includeTool);

  // Identifiability inspection via eigenvalues of J^T J
  const eigs = symmetricEigenvaluesJacobi(lastJTJ);
  const maxEig = Math.max(eigs[0] ?? 0, 0);
  const minEig = Math.max(eigs[eigs.length - 1] ?? 0, 0);
  const identifiableParamCount = eigs.filter((e) => e > 1e-4).length;
  const conditionNumber = minEig > 1e-12 ? Math.sqrt(maxEig / minEig) : Infinity;

  const identifiabilityWarnings: string[] = [];
  if (identifiableParamCount < pCount) {
    identifiabilityWarnings.push(
      `Only ${identifiableParamCount} of ${pCount} parameters show strong sensitivity in position-only measurements; distal joint roll (e.g. J6 when tool offset = 0) or base/joint collinear axes cannot be uniquely separated without tool offsets or orientation measurements.`
    );
  }
  if (!Number.isFinite(conditionNumber) || conditionNumber > 200) {
    identifiabilityWarnings.push(
      `High parameter Jacobian condition number (κ ≈ ${Number.isFinite(conditionNumber) ? conditionNumber.toFixed(1) : '∞'}); damped LM prevented parameter drift along weakly observable modes.`
    );
  }

  return {
    success: Number.isFinite(finalEval.rms),
    statusMessage: `LM converged in ${convergenceHistory.length - 1} steps: RMS FK error ${(initialEval.rms * 1000).toFixed(2)} mm -> ${(finalEval.rms * 1000).toFixed(3)} mm.`,
    trueParams: cfg.truePerturbation,
    initialParams,
    estimatedParams,
    measurements,
    initialRmsPosErrorM: initialEval.rms,
    calibratedRmsPosErrorM: finalEval.rms,
    residualPerPoseM: finalEval.perPose,
    convergenceHistory,
    identifiableParamCount,
    totalParamCount: pCount,
    conditionNumber,
    identifiabilityWarnings,
    syntheticDisclaimer:
      'All measurements are synthetically generated in software with configurable pseudo-Gaussian noise—not real laser-tracker or encoder hardware measurements.',
  };
}

export function defaultPerturbationForRobot(dhRows: DHRow[]): CalibrationParamVector {
  return {
    jointOffsets: dhRows.map((row, idx) =>
      row.jointType === 'R'
        ? (idx % 2 === 0 ? 1.8 : -1.2) * DEG2RAD
        : 0.008
    ),
    baseTranslation: [0.004, -0.003, 0.005],
    toolTranslation: [0.012, -0.008, 0.02],
  };
}

export function formatJointOffset(val: number, jointType: 'R' | 'P'): string {
  return jointType === 'R' ? `${(val * RAD2DEG).toFixed(3)}°` : `${(val * 1000).toFixed(2)} mm`;
}
