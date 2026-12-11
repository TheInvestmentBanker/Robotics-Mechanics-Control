/**
 * Pure TypeScript Probability Distributions, Statistical Analysis,
 * Finite-Difference Parameter Sensitivity & Experiment Design Information Engine.
 */

import { createSeededPrng } from '../../simulation/seedPrng';
import {
  clamp,
  matMul,
  matT,
  symmetricEigenvaluesJacobi,
} from '../matrix';

export type DistributionKind = 'uniform' | 'normal' | 'triangular';

export interface DistributionConfig {
  kind: DistributionKind;
  mean: number;
  stdDev: number;
  min: number;
  max: number;
  mode?: number;
}

export interface DistributionSummaryStats {
  count: number;
  mean: number;
  variance: number;
  stdDev: number;
  min: number;
  max: number;
  median: number;
  p05: number;
  p25: number;
  p75: number;
  p95: number;
  ci95Low: number;
  ci95High: number;
  histogramBins: Array<{ binStart: number; binEnd: number; count: number }>;
  assumptionsNote: string;
}

export interface SensitivityParameterResult {
  paramName: string;
  baseValue: number;
  deltaUsed: number;
  method: 'forward' | 'central';
  absoluteSensitivity: number; // dy / dp
  relativeSensitivity: number; // (p / y0) * (dy / dp)
  warning?: string;
}

export type ExcitationKind = 'step' | 'ramp' | 'sine' | 'multi-sine' | 'prbs';

export interface ExcitationConfig {
  kind: ExcitationKind;
  amplitude: number;
  offset?: number;
  baseFreqHz?: number;
  durationS: number;
  sampleRateHz: number;
  seed?: number;
}

export interface ExcitationSignalResult {
  t: number[];
  u: number[];
  dt: number;
  nyquistHz: number;
  persistentExcitationNote: string;
}

export interface ExperimentDesignMetrics {
  rank: number;
  conditionNumber: number;
  minSingularValue: number;
  dOptimalityLogDet: number;
  persistentlyExciting: boolean;
  diagnosticNote: string;
}

export function sampleDistribution(rng: () => number, cfg: DistributionConfig): number {
  const lo = Math.min(cfg.min, cfg.max);
  const hi = Math.max(cfg.min, cfg.max);
  if (cfg.kind === 'uniform') {
    return lo + rng() * (hi - lo);
  }
  if (cfg.kind === 'triangular') {
    const mode = clamp(cfg.mode ?? cfg.mean, lo, hi);
    const u = rng();
    const fc = hi > lo ? (mode - lo) / (hi - lo) : 0.5;
    if (u < fc) {
      return lo + Math.sqrt(u * (hi - lo) * (mode - lo));
    }
    return hi - Math.sqrt((1 - u) * (hi - lo) * (hi - mode));
  }
  // Box-Muller normal clamped softly inside [min, max] when finite bounds differ strictly from mean
  const u1 = Math.max(1e-12, rng());
  const u2 = rng();
  const z = Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
  const val = cfg.mean + cfg.stdDev * z;
  return hi > lo ? clamp(val, lo, hi) : val;
}

function percentileSorted(sorted: number[], p: number): number {
  if (sorted.length === 0) return 0;
  if (sorted.length === 1) return sorted[0];
  const idx = clamp(p, 0, 1) * (sorted.length - 1);
  const lo = Math.floor(idx);
  const hi = Math.ceil(idx);
  const frac = idx - lo;
  return sorted[lo] * (1 - frac) + sorted[hi] * frac;
}

export function computeDistributionStats(values: number[], binCount = 12): DistributionSummaryStats {
  const valid = values.filter((v) => Number.isFinite(v));
  const n = valid.length;
  if (n === 0) {
    return {
      count: 0,
      mean: 0,
      variance: 0,
      stdDev: 0,
      min: 0,
      max: 0,
      median: 0,
      p05: 0,
      p25: 0,
      p75: 0,
      p95: 0,
      ci95Low: 0,
      ci95High: 0,
      histogramBins: [],
      assumptionsNote: 'No finite samples.',
    };
  }
  const sorted = [...valid].sort((a, b) => a - b);
  const mean = valid.reduce((s, v) => s + v, 0) / n;
  const variance = n > 1 ? valid.reduce((s, v) => s + (v - mean) ** 2, 0) / (n - 1) : 0;
  const stdDev = Math.sqrt(variance);
  const sem = stdDev / Math.sqrt(n);
  const ci95Low = mean - 1.96 * sem;
  const ci95High = mean + 1.96 * sem;
  const min = sorted[0];
  const max = sorted[n - 1];

  const k = Math.max(4, Math.min(30, binCount));
  const span = Math.max(1e-9, max - min);
  const width = span / k;
  const histogramBins = Array.from({ length: k }, (_, i) => ({
    binStart: min + i * width,
    binEnd: min + (i + 1) * width,
    count: 0,
  }));
  for (const v of valid) {
    const idx = Math.min(k - 1, Math.floor((v - min) / width));
    histogramBins[idx].count += 1;
  }

  return {
    count: n,
    mean,
    variance,
    stdDev,
    min,
    max,
    median: percentileSorted(sorted, 0.5),
    p05: percentileSorted(sorted, 0.05),
    p25: percentileSorted(sorted, 0.25),
    p75: percentileSorted(sorted, 0.75),
    p95: percentileSorted(sorted, 0.95),
    ci95Low,
    ci95High,
    histogramBins,
    assumptionsNote:
      '95% CI uses normal mean approximation (mean ± 1.96·σ/√N); percentile intervals [p05, p95] hold for general skewed simulation outputs.',
  };
}

/** Finite-difference local parameter sensitivity with conditioning & tiny-perturbation guards. */
export function computeFiniteDifferenceSensitivity(params: {
  paramNames: string[];
  baseValues: number[];
  deltaFraction: number;
  method: 'forward' | 'central';
  evaluateScalar: (p: number[]) => number;
}): {
  baseOutput: number;
  results: SensitivityParameterResult[];
  illConditionedWarning: string | null;
} {
  const y0 = params.evaluateScalar(params.baseValues);
  const results: SensitivityParameterResult[] = [];
  const frac = params.deltaFraction;

  for (let i = 0; i < params.paramNames.length; i++) {
    const p0 = params.baseValues[i];
    const delta = Math.abs(p0) > 1e-9 ? p0 * frac : frac;
    let warning: string | undefined;

    if (!Number.isFinite(delta) || Math.abs(delta) < 1e-8) {
      warning = `Perturbation δ = ${delta.toExponential(2)} is too small; floating-point cancellation makes derivative unreliable.`;
      results.push({
        paramName: params.paramNames[i],
        baseValue: p0,
        deltaUsed: delta,
        method: params.method,
        absoluteSensitivity: 0,
        relativeSensitivity: 0,
        warning,
      });
      continue;
    }

    let absSens = 0;
    if (params.method === 'central') {
      const pPlus = [...params.baseValues];
      const pMinus = [...params.baseValues];
      pPlus[i] += delta;
      pMinus[i] -= delta;
      const yPlus = params.evaluateScalar(pPlus);
      const yMinus = params.evaluateScalar(pMinus);
      absSens = (yPlus - yMinus) / (2 * delta);
    } else {
      const pPlus = [...params.baseValues];
      pPlus[i] += delta;
      const yPlus = params.evaluateScalar(pPlus);
      absSens = (yPlus - y0) / delta;
    }

    const relSens = Math.abs(y0) > 1e-12 ? absSens * (p0 / y0) : 0;
    results.push({
      paramName: params.paramNames[i],
      baseValue: p0,
      deltaUsed: delta,
      method: params.method,
      absoluteSensitivity: absSens,
      relativeSensitivity: relSens,
      warning,
    });
  }

  const maxS = Math.max(...results.map((r) => Math.abs(r.relativeSensitivity)), 0);
  const minS = Math.min(...results.map((r) => Math.abs(r.relativeSensitivity)), Infinity);
  const illConditionedWarning =
    maxS > 0 && minS >= 0 && maxS / Math.max(1e-9, minS) > 1e4
      ? 'Sensitivity scales span >4 orders of magnitude across parameters; multi-parameter regression may become poorly conditioned.'
      : null;

  return { baseOutput: y0, results, illConditionedWarning };
}

export function runOneAtATimeSweep(
  baseValues: number[],
  paramIndex: number,
  sweepValues: number[],
  evaluateScalar: (p: number[]) => number
): Array<{ paramValue: number; outputValue: number }> {
  return sweepValues.map((val) => {
    const next = [...baseValues];
    next[paramIndex] = val;
    return { paramValue: val, outputValue: evaluateScalar(next) };
  });
}

export function generateExcitationSignal(cfg: ExcitationConfig): ExcitationSignalResult {
  const fs = clamp(cfg.sampleRateHz, 5, 1000);
  const dur = clamp(cfg.durationS, 0.2, 20);
  const N = Math.max(10, Math.round(dur * fs));
  const dt = 1 / fs;
  const amp = cfg.amplitude;
  const off = cfg.offset ?? 0;
  const f0 = clamp(cfg.baseFreqHz ?? 0.8, 0.05, fs * 0.4);
  const rng = createSeededPrng(cfg.seed ?? 2026);

  const t = new Array<number>(N);
  const u = new Array<number>(N);
  let holdPrbs = amp;

  for (let k = 0; k < N; k++) {
    const tk = k * dt;
    t[k] = Number(tk.toFixed(5));
    if (cfg.kind === 'step') {
      u[k] = tk >= dur * 0.1 ? off + amp : off;
    } else if (cfg.kind === 'ramp') {
      u[k] = off + (amp * tk) / dur;
    } else if (cfg.kind === 'sine') {
      u[k] = off + amp * Math.sin(2 * Math.PI * f0 * tk);
    } else if (cfg.kind === 'multi-sine') {
      u[k] =
        off +
        amp *
          (0.45 * Math.sin(2 * Math.PI * f0 * tk) +
            0.35 * Math.sin(2 * Math.PI * (2.3 * f0) * tk + 0.6) +
            0.2 * Math.sin(2 * Math.PI * (4.1 * f0) * tk + 1.3));
    } else {
      // Bounded pseudo-random binary excitation switching every ~8 samples
      if (k % Math.max(2, Math.round(fs * 0.12)) === 0) {
        holdPrbs = rng.chance(0.5) ? amp : -amp;
      }
      u[k] = off + holdPrbs;
    }
  }

  const persistentExcitationNote =
    cfg.kind === 'step' || cfg.kind === 'ramp'
      ? `${cfg.kind.toUpperCase()} has narrow spectral content (mostly DC/low-f) — sufficient only for simple gain/time-constant checks, weak for decoupling multi-parameter inertia + damping + stiffness.`
      : cfg.kind === 'sine'
        ? 'Single-tone SINE excites 1 frequency (sufficient for at most 2 linear parameters). Multi-parameter mechanical models require multi-frequency or PRBS excitation.'
        : `${cfg.kind.toUpperCase()} injects broadband multi-frequency energy, improving Fisher information rank and lowering condition number κ for multi-parameter identification.`;

  return {
    t,
    u,
    dt,
    nyquistHz: fs / 2,
    persistentExcitationNote,
  };
}

/**
 * Evaluates persistent excitation & information-matrix D-optimality on the lagged excitation
 * trajectory (checked over the trailing half-window so non-persistent step/impulse edges fail PE properly).
 */
export function evaluateExcitationInformation(u: number[]): ExperimentDesignMetrics {
  if (u.length < 12) {
    return {
      rank: 0,
      conditionNumber: Infinity,
      minSingularValue: 0,
      dOptimalityLogDet: -Infinity,
      persistentlyExciting: false,
      diagnosticNote: 'Too few samples to form lagged information matrix.',
    };
  }
  const startIdx = Math.max(2, Math.floor(u.length * 0.35));
  const X: number[][] = [];
  for (let k = startIdx; k < u.length; k++) {
    X.push([u[k], u[k - 1], u[k - 2]]);
  }
  const XtX = matMul(matT(X), X);
  const eig = symmetricEigenvaluesJacobi(XtX, 80)
    .map((v) => Math.max(0, v))
    .sort((a, b) => b - a);
  const sMax = Math.sqrt(eig[0] ?? 0);
  const sMin = Math.sqrt(eig[eig.length - 1] ?? 0);
  const rank = eig.filter((lam) => Math.sqrt(lam) > Math.max(1e-7, sMax * 1e-4)).length;
  const conditionNumber = sMin > 1e-10 ? sMax / sMin : Infinity;
  const logDet = eig.reduce((acc, lam) => acc + Math.log(Math.max(1e-12, lam)), 0);
  const pe = rank === 3 && conditionNumber < 250;

  return {
    rank,
    conditionNumber,
    minSingularValue: sMin,
    dOptimalityLogDet: logDet,
    persistentlyExciting: pe,
    diagnosticNote: pe
      ? `Persistently exciting of order ≥ 3 (rank=${rank}, κ=${conditionNumber.toFixed(1)}). Suitable for 2nd-order dynamics identification.`
      : `Low persistent excitation richness (rank=${rank}, κ=${Number.isFinite(conditionNumber) ? conditionNumber.toFixed(1) : '∞'}). Switch to multi-sine or PRBS.`,
  };
}
