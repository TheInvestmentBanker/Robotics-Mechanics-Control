/**
 * Pure TypeScript System Identification, Regression & Identifiability Engine
 * Reuses matrix operations & Jacobi eigenvalue decomposition from `src/math/matrix.ts`.
 * Distinguishes training residual quality from physical model validity & parameter identifiability.
 */

import {
  clamp,
  matMul,
  matT,
  matVecMul,
  solveLinearSystem,
  symmetricEigenvaluesJacobi,
} from '../matrix';

export type SysIdModelKind =
  | 'first-order'
  | 'second-order-msd'
  | 'dc-motor'
  | 'rotational-damping';

export type EstimationMethodKind = 'ols' | 'wls' | 'dls' | 'iterative-lm';

export interface LinearRegressionResult {
  valid: boolean;
  error?: string;
  coefficients: number[];
  predictions: number[];
  residuals: number[];
  rmse: number;
  mae: number;
  r2: number;
  fitPercent: number;
}

export interface IdentifiabilityReport {
  rank: number;
  parameterCount: number;
  singularValues: number[];
  conditionNumber: number;
  correlationMatrix: number[][];
  warnings: string[];
}

export interface ModelValidationMetrics {
  valid: boolean;
  error?: string;
  sampleCount: number;
  residuals: number[];
  rmse: number;
  mae: number;
  maxAbsError: number;
  r2: number;
  fitPercent: number;
  caveatNote: string;
}

export interface SysIdEstimateReport {
  modelKind: SysIdModelKind;
  method: EstimationMethodKind;
  parameterNames: string[];
  estimatedParams: number[];
  referenceParams?: number[];
  parameterErrors?: number[];
  validation: ModelValidationMetrics;
  identifiability: IdentifiabilityReport;
  converged: boolean;
  iterations: number;
  predictedOutput: number[];
}

/** Validates predicted vs measured arrays and computes RMSE, MAE, R^2, Fit % & residuals. */
export function computeValidationMetrics(
  measured: number[],
  predicted: number[]
): ModelValidationMetrics {
  if (!measured.length || measured.length !== predicted.length) {
    return {
      valid: false,
      error: `Length mismatch between measured (${measured.length}) and predicted (${predicted.length}).`,
      sampleCount: 0,
      residuals: [],
      rmse: Infinity,
      mae: Infinity,
      maxAbsError: Infinity,
      r2: 0,
      fitPercent: 0,
      caveatNote: '',
    };
  }
  const n = measured.length;
  const residuals = new Array<number>(n);
  let sumSq = 0;
  let sumAbs = 0;
  let maxAbs = 0;
  let meanY = 0;

  for (let i = 0; i < n; i++) {
    if (!Number.isFinite(measured[i]) || !Number.isFinite(predicted[i])) {
      return {
        valid: false,
        error: `Non-finite value at sample index ${i}.`,
        sampleCount: n,
        residuals: [],
        rmse: Infinity,
        mae: Infinity,
        maxAbsError: Infinity,
        r2: 0,
        fitPercent: 0,
        caveatNote: '',
      };
    }
    meanY += measured[i];
    const r = measured[i] - predicted[i];
    residuals[i] = r;
    sumSq += r * r;
    const absR = Math.abs(r);
    sumAbs += absR;
    if (absR > maxAbs) maxAbs = absR;
  }
  meanY /= n;

  let ssTot = 0;
  for (let i = 0; i < n; i++) {
    const d = measured[i] - meanY;
    ssTot += d * d;
  }
  const rmse = Math.sqrt(sumSq / n);
  const mae = sumAbs / n;
  const r2 = ssTot > 1e-12 ? 1 - sumSq / ssTot : sumSq < 1e-12 ? 1 : 0;
  const normRatio = ssTot > 1e-12 ? Math.sqrt(sumSq) / Math.sqrt(ssTot) : 0;
  const fitPercent = Math.max(0, (1 - normRatio) * 100);

  return {
    valid: true,
    sampleCount: n,
    residuals,
    rmse,
    mae,
    maxAbsError: maxAbs,
    r2,
    fitPercent,
    caveatNote:
      'Low residual RMSE confirms curve fit on this dataset, NOT physical correctness under untested excitations or unmodeled dynamics.',
  };
}

/** Evaluates regressor rank, singular values, condition number, collinearity, and identifiability warnings. */
export function analyzeIdentifiability(X: number[][]): IdentifiabilityReport {
  if (!X.length || !X[0].length) {
    return {
      rank: 0,
      parameterCount: 0,
      singularValues: [],
      conditionNumber: Infinity,
      correlationMatrix: [],
      warnings: ['Empty design matrix X; parameters cannot be identified.'],
    };
  }
  const p = X[0].length;
  const Xt = matT(X);
  const XtX = matMul(Xt, X);
  const eigVals = symmetricEigenvaluesJacobi(XtX, 120)
    .map((v) => Math.max(0, v))
    .sort((a, b) => b - a);
  const singularValues = eigVals.map((lam) => Math.sqrt(lam));
  const sigmaMax = singularValues[0] ?? 0;
  const tol = Math.max(1e-9, sigmaMax * 1e-6);
  const rank = singularValues.filter((s) => s > tol).length;
  const sigmaMin = singularValues[singularValues.length - 1] ?? 0;
  const conditionNumber = sigmaMin > 1e-12 ? sigmaMax / sigmaMin : Infinity;

  // Approximate parameter covariance & correlation from regularized (X^T X + 1e-9 I)^-1
  const reg = XtX.map((row, r) => row.map((v, c) => (r === c ? v + 1e-9 : v)));
  const invCols: number[][] = [];
  let covValid = true;
  for (let col = 0; col < p; col++) {
    const e = new Array<number>(p).fill(0);
    e[col] = 1;
    const solved = solveLinearSystem(reg, e);
    if (!solved) {
      covValid = false;
      break;
    }
    invCols.push(solved);
  }
  const corr: number[][] = Array.from({ length: p }, () => new Array<number>(p).fill(0));
  const warnings: string[] = [];
  if (rank < p) {
    warnings.push(
      `Rank-deficient regressor matrix (rank ${rank} < ${p}): excitation lacks persistent richness to uniquely separate all parameters.`
    );
  }
  if (!Number.isFinite(conditionNumber) || conditionNumber > 1e4) {
    warnings.push(
      `Ill-conditioned information matrix (κ = ${Number.isFinite(conditionNumber) ? conditionNumber.toExponential(2) : '∞'}): estimates are sensitive to noise.`
    );
  }
  if (covValid) {
    for (let i = 0; i < p; i++) {
      for (let j = 0; j < p; j++) {
        const covIJ = invCols[j][i];
        const di = Math.sqrt(Math.max(1e-15, invCols[i][i]));
        const dj = Math.sqrt(Math.max(1e-15, invCols[j][j]));
        corr[i][j] = covIJ / (di * dj);
        if (i < j && Math.abs(corr[i][j]) > 0.92) {
          warnings.push(`High parameter collinearity (|ρ_${i + 1},${j + 1}| = ${Math.abs(corr[i][j]).toFixed(3)}).`);
        }
      }
    }
  }

  return {
    rank,
    parameterCount: p,
    singularValues,
    conditionNumber,
    correlationMatrix: corr,
    warnings,
  };
}

/** Ordinary, Weighted, and Damped (Ridge) Linear Least Squares Solver: min ||W^(1/2)(X theta - y)||^2 + lambda ||theta||^2. */
export function solveLinearLeastSquares(
  X: number[][],
  y: number[],
  weights?: number[],
  dampingLambda = 0
): LinearRegressionResult {
  if (!X.length || X.length !== y.length || !X[0].length) {
    return {
      valid: false,
      error: 'Invalid regressor X or target vector y dimensions.',
      coefficients: [],
      predictions: [],
      residuals: [],
      rmse: Infinity,
      mae: Infinity,
      r2: 0,
      fitPercent: 0,
    };
  }
  const n = X.length;
  const p = X[0].length;
  const Xw = X.map((row, i) => {
    const wSqrt = weights ? Math.sqrt(Math.max(0, weights[i] ?? 1)) : 1;
    return row.map((val) => val * wSqrt);
  });
  const yw = y.map((val, i) => val * (weights ? Math.sqrt(Math.max(0, weights[i] ?? 1)) : 1));

  const Xt = matT(Xw);
  const A = matMul(Xt, Xw);
  const b = matVecMul(Xt, yw);
  const lam = Math.max(1e-12, dampingLambda);
  for (let i = 0; i < p; i++) A[i][i] += lam;

  const beta = solveLinearSystem(A, b);
  if (!beta) {
    return {
      valid: false,
      error: 'Normal equations singular even with regularization.',
      coefficients: [],
      predictions: [],
      residuals: [],
      rmse: Infinity,
      mae: Infinity,
      r2: 0,
      fitPercent: 0,
    };
  }

  const pred = matVecMul(X, beta);
  const val = computeValidationMetrics(y, pred);
  return {
    valid: val.valid,
    error: val.error,
    coefficients: beta,
    predictions: pred,
    residuals: val.residuals,
    rmse: val.rmse,
    mae: val.mae,
    r2: val.r2,
    fitPercent: val.fitPercent,
  };
}

/** Forward simulation of standard educational dynamic models using RK4 for 2nd-order dynamics. */
export function simulateModelResponse(
  modelKind: SysIdModelKind,
  params: number[],
  u: number[],
  dt: number
): number[] {
  const n = u.length;
  const y = new Array<number>(n).fill(0);
  if (n === 0 || dt <= 0) return y;

  if (modelKind === 'first-order') {
    // tau * yDot + y = K * u
    const K = params[0] ?? 1;
    const tau = Math.max(1e-3, params[1] ?? 0.5);
    let state = 0;
    for (let k = 0; k < n; k++) {
      y[k] = state;
      const uVal = u[k];
      const f = (s: number) => (K * uVal - s) / tau;
      const k1 = f(state);
      const k2 = f(state + 0.5 * dt * k1);
      const k3 = f(state + 0.5 * dt * k2);
      const k4 = f(state + dt * k3);
      state += (dt / 6) * (k1 + 2 * k2 + 2 * k3 + k4);
    }
    return y;
  }

  if (modelKind === 'second-order-msd') {
    // m * xDDot + c * xDot + k_s * x = u
    const m = Math.max(1e-3, params[0] ?? 1.0);
    const c = Math.max(0, params[1] ?? 0.8);
    const ks = Math.max(1e-3, params[2] ?? 12.0);
    let x = 0;
    let v = 0;
    for (let k = 0; k < n; k++) {
      y[k] = x;
      const F = u[k];
      const deriv = (px: number, pv: number): [number, number] => [pv, (F - c * pv - ks * px) / m];
      const [k1x, k1v] = deriv(x, v);
      const [k2x, k2v] = deriv(x + 0.5 * dt * k1x, v + 0.5 * dt * k1v);
      const [k3x, k3v] = deriv(x + 0.5 * dt * k2x, v + 0.5 * dt * k2v);
      const [k4x, k4v] = deriv(x + dt * k3x, v + dt * k3v);
      x += (dt / 6) * (k1x + 2 * k2x + 2 * k3x + k4x);
      v += (dt / 6) * (k1v + 2 * k2v + 2 * k3v + k4v);
    }
    return y;
  }

  if (modelKind === 'dc-motor') {
    // Armature: L iDot = V - R i - Ke omega; Rotor: J omegaDot = Kt i - b omega
    // Simplified educational 4-param tuple [R, Kt, J, b] with L=0.01H, Ke=Kt
    const R = Math.max(0.05, params[0] ?? 1.2);
    const Kt = Math.max(0.01, params[1] ?? 0.12);
    const J = Math.max(1e-4, params[2] ?? 0.02);
    const b = Math.max(0, params[3] ?? 0.04);
    const L = 0.01;
    const Ke = Kt;
    let cur = 0;
    let omega = 0;
    for (let k = 0; k < n; k++) {
      y[k] = omega;
      const V = u[k];
      const deriv = (ic: number, w: number): [number, number] => [
        (V - R * ic - Ke * w) / L,
        (Kt * ic - b * w) / J,
      ];
      const [k1i, k1w] = deriv(cur, omega);
      const [k2i, k2w] = deriv(cur + 0.5 * dt * k1i, omega + 0.5 * dt * k1w);
      const [k3i, k3w] = deriv(cur + 0.5 * dt * k2i, omega + 0.5 * dt * k2w);
      const [k4i, k4w] = deriv(cur + dt * k3i, omega + dt * k3w);
      cur += (dt / 6) * (k1i + 2 * k2i + 2 * k3i + k4i);
      omega += (dt / 6) * (k1w + 2 * k2w + 2 * k3w + k4w);
    }
    return y;
  }

  // rotational-damping: I * omegaDot + b * omega = k_tau * tau -> output angular velocity omega
  const I = Math.max(1e-3, params[0] ?? 0.5);
  const b = Math.max(0, params[1] ?? 0.35);
  const kTau = Math.max(0.01, params[2] ?? 1.0);
  let omega = 0;
  for (let k = 0; k < n; k++) {
    y[k] = omega;
    const tau = u[k];
    const f = (w: number) => (kTau * tau - b * w) / I;
    const k1 = f(omega);
    const k2 = f(omega + 0.5 * dt * k1);
    const k3 = f(omega + 0.5 * dt * k2);
    const k4 = f(omega + dt * k3);
    omega += (dt / 6) * (k1 + 2 * k2 + 2 * k3 + k4);
  }
  return y;
}

export function getModelMetadata(kind: SysIdModelKind): {
  paramNames: string[];
  defaultGuess: number[];
  bounds: Array<[number, number]>;
} {
  switch (kind) {
    case 'first-order':
      return {
        paramNames: ['Gain K', 'Time Constant τ (s)'],
        defaultGuess: [1.0, 0.5],
        bounds: [
          [0.05, 50],
          [0.01, 20],
        ],
      };
    case 'second-order-msd':
      return {
        paramNames: ['Mass m (kg)', 'Damping c (N·s/m)', 'Stiffness k (N/m)'],
        defaultGuess: [1.0, 1.0, 10.0],
        bounds: [
          [0.05, 50],
          [0.0, 50],
          [0.1, 200],
        ],
      };
    case 'dc-motor':
      return {
        paramNames: ['Resistance R (Ω)', 'Torque Const Kt (N·m/A)', 'Inertia J (kg·m²)', 'Friction b (N·m·s)'],
        defaultGuess: [1.0, 0.1, 0.02, 0.03],
        bounds: [
          [0.1, 20],
          [0.01, 2],
          [0.001, 1],
          [0.0, 1],
        ],
      };
    case 'rotational-damping':
      return {
        paramNames: ['Inertia I (kg·m²)', 'Damping b (N·m·s/rad)', 'Torque Gain k_τ'],
        defaultGuess: [0.4, 0.2, 1.0],
        bounds: [
          [0.01, 20],
          [0.0, 20],
          [0.1, 10],
        ],
      };
  }
}

/**
 * Bounded iterative Levenberg-Marquardt nonlinear parameter estimator with numerical Jacobian sensitivity,
 * box constraints, identifiability diagnostics, and convergence termination.
 */
export function identifyParametersIterative(params: {
  modelKind: SysIdModelKind;
  u: number[];
  yMeasured: number[];
  dt: number;
  initialGuess?: number[];
  bounds?: Array<[number, number]>;
  referenceParams?: number[];
  maxIterations?: number;
  tol?: number;
}): SysIdEstimateReport {
  const meta = getModelMetadata(params.modelKind);
  const pCount = meta.paramNames.length;
  const bounds = params.bounds ?? meta.bounds;
  let theta = (params.initialGuess ?? meta.defaultGuess).map((v, i) => clamp(v, bounds[i][0], bounds[i][1]));

  const maxIter = clamp(Math.round(params.maxIterations ?? 45), 1, 120);
  const tol = params.tol ?? 1e-6;
  const n = params.yMeasured.length;
  let lambda = 1e-2;
  let iterations = 0;
  let converged = false;

  let yPred = simulateModelResponse(params.modelKind, theta, params.u, params.dt);
  let cost = yPred.reduce((s, yp, i) => s + (params.yMeasured[i] - yp) ** 2, 0);
  let lastJacobian: number[][] = Array.from({ length: n }, () => new Array<number>(pCount).fill(0));

  for (let iter = 0; iter < maxIter; iter++) {
    iterations = iter + 1;
    // Build numerical output sensitivity Jacobian J[i][j] = dy_hat[i]/dtheta[j]
    const J: number[][] = Array.from({ length: n }, () => new Array<number>(pCount).fill(0));
    for (let j = 0; j < pCount; j++) {
      const eps = Math.max(1e-4, Math.abs(theta[j]) * 1e-4);
      const tPlus = [...theta];
      tPlus[j] = clamp(tPlus[j] + eps, bounds[j][0], bounds[j][1]);
      const actualEps = tPlus[j] - theta[j];
      if (Math.abs(actualEps) < 1e-9) continue;
      const yPlus = simulateModelResponse(params.modelKind, tPlus, params.u, params.dt);
      for (let i = 0; i < n; i++) {
        J[i][j] = (yPlus[i] - yPred[i]) / actualEps;
      }
    }
    lastJacobian = J;

    const r = yPred.map((yp, i) => params.yMeasured[i] - yp); // residual = y - yHat -> J delta ~ r
    const Jt = matT(J);
    const H = matMul(Jt, J);
    const g = matVecMul(Jt, r);
    for (let j = 0; j < pCount; j++) H[j][j] += lambda * Math.max(1, H[j][j]);

    const delta = solveLinearSystem(H, g);
    if (!delta) {
      lambda *= 10;
      continue;
    }

    const cand = theta.map((v, j) => clamp(v + delta[j], bounds[j][0], bounds[j][1]));
    const stepNorm = Math.sqrt(cand.reduce((s, v, j) => s + (v - theta[j]) ** 2, 0));
    const candPred = simulateModelResponse(params.modelKind, cand, params.u, params.dt);
    const candCost = candPred.reduce((s, yp, i) => s + (params.yMeasured[i] - yp) ** 2, 0);

    if (candCost <= cost) {
      const relImprove = Math.abs(cost - candCost) / Math.max(1e-12, cost);
      theta = cand;
      yPred = candPred;
      cost = candCost;
      lambda = Math.max(1e-6, lambda * 0.35);
      if (stepNorm < tol || relImprove < tol * 0.1) {
        converged = true;
        break;
      }
    } else {
      lambda = Math.min(1e6, lambda * 5);
    }
  }

  const validation = computeValidationMetrics(params.yMeasured, yPred);
  const identifiability = analyzeIdentifiability(lastJacobian);
  const parameterErrors = params.referenceParams
    ? theta.map((est, i) => est - params.referenceParams![i])
    : undefined;

  return {
    modelKind: params.modelKind,
    method: 'iterative-lm',
    parameterNames: meta.paramNames,
    estimatedParams: theta,
    referenceParams: params.referenceParams,
    parameterErrors,
    validation,
    identifiability,
    converged,
    iterations,
    predictedOutput: yPred,
  };
}
