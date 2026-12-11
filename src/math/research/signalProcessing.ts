/**
 * Pure TypeScript Signal Processing Library (Zero React/Zustand/Three/DOM)
 * Filtering, finite-difference calculus, integration, normalization, detrending, peak & zero-crossing analysis.
 */

export interface SignalStats {
  count: number;
  mean: number;
  variance: number;
  stdDev: number;
  rms: number;
  min: number;
  max: number;
  peakToPeak: number;
}

export interface PeakPoint {
  index: number;
  timeS: number;
  value: number;
}

export interface ZeroCrossingEvent {
  index: number;
  timeS: number;
  direction: 'rising' | 'falling';
}

export interface SignalValidationResult {
  valid: boolean;
  uniformSampling: boolean;
  estimatedSampleRateHz: number | null;
  error?: string;
}

export function validateTimeSeries(values: number[], timestampsS?: number[]): SignalValidationResult {
  if (!Array.isArray(values) || values.length === 0) {
    return { valid: false, uniformSampling: false, estimatedSampleRateHz: null, error: 'Signal array is empty.' };
  }
  for (let i = 0; i < values.length; i++) {
    if (!Number.isFinite(values[i])) {
      return {
        valid: false,
        uniformSampling: false,
        estimatedSampleRateHz: null,
        error: `Non-finite signal value at index ${i}.`,
      };
    }
  }
  if (!timestampsS) {
    return { valid: true, uniformSampling: true, estimatedSampleRateHz: null };
  }
  if (timestampsS.length !== values.length) {
    return {
      valid: false,
      uniformSampling: false,
      estimatedSampleRateHz: null,
      error: `Timestamp length (${timestampsS.length}) does not match signal length (${values.length}).`,
    };
  }
  if (values.length < 2) {
    return { valid: true, uniformSampling: true, estimatedSampleRateHz: null };
  }
  const dts: number[] = [];
  for (let i = 1; i < timestampsS.length; i++) {
    if (!Number.isFinite(timestampsS[i]) || !Number.isFinite(timestampsS[i - 1])) {
      return { valid: false, uniformSampling: false, estimatedSampleRateHz: null, error: `Non-finite timestamp at index ${i}.` };
    }
    const dt = timestampsS[i] - timestampsS[i - 1];
    if (dt <= 0) {
      return {
        valid: false,
        uniformSampling: false,
        estimatedSampleRateHz: null,
        error: `Timestamps must be strictly increasing (index ${i - 1} -> ${i}).`,
      };
    }
    dts.push(dt);
  }
  const meanDt = dts.reduce((s, d) => s + d, 0) / dts.length;
  const maxRelDev = Math.max(...dts.map((d) => Math.abs(d - meanDt) / Math.max(1e-12, meanDt)));
  return {
    valid: true,
    uniformSampling: maxRelDev <= 0.05,
    estimatedSampleRateHz: meanDt > 0 ? 1 / meanDt : null,
  };
}

export function computeSignalStats(values: number[]): SignalStats {
  const check = validateTimeSeries(values);
  if (!check.valid) throw new Error(check.error);
  const n = values.length;
  let sum = 0;
  let sumSq = 0;
  let min = Infinity;
  let max = -Infinity;
  for (const v of values) {
    sum += v;
    sumSq += v * v;
    if (v < min) min = v;
    if (v > max) max = v;
  }
  const mean = sum / n;
  let varSum = 0;
  for (const v of values) varSum += (v - mean) * (v - mean);
  const variance = n > 1 ? varSum / (n - 1) : 0;
  return {
    count: n,
    mean,
    variance,
    stdDev: Math.sqrt(variance),
    rms: Math.sqrt(sumSq / n),
    min,
    max,
    peakToPeak: max - min,
  };
}

/** Causal trailing moving average filter over `windowSize` samples. */
export function movingAverage(values: number[], windowSize: number): number[] {
  const check = validateTimeSeries(values);
  if (!check.valid) throw new Error(check.error);
  const w = Math.max(1, Math.min(201, Math.round(windowSize)));
  const out = new Array<number>(values.length);
  let sum = 0;
  for (let i = 0; i < values.length; i++) {
    sum += values[i];
    if (i >= w) sum -= values[i - w];
    const count = Math.min(i + 1, w);
    out[i] = sum / count;
  }
  return out;
}

/** Exponential moving average y[n] = alpha * x[n] + (1 - alpha) * y[n-1]. */
export function exponentialMovingAverage(values: number[], alpha: number): number[] {
  const check = validateTimeSeries(values);
  if (!check.valid) throw new Error(check.error);
  const a = Math.max(1e-4, Math.min(1, alpha));
  const out = new Array<number>(values.length);
  out[0] = values[0];
  for (let i = 1; i < values.length; i++) {
    out[i] = a * values[i] + (1 - a) * out[i - 1];
  }
  return out;
}

/** First-order discrete RC low-pass filter assuming uniform sampling `sampleRateHz`. */
export function firstOrderLowPass(values: number[], cutoffHz: number, sampleRateHz: number): number[] {
  const check = validateTimeSeries(values);
  if (!check.valid) throw new Error(check.error);
  if (sampleRateHz <= 0 || cutoffHz <= 0) throw new Error('sampleRateHz and cutoffHz must be > 0.');
  const dt = 1 / sampleRateHz;
  const rc = 1 / (2 * Math.PI * cutoffHz);
  const alpha = dt / (rc + dt);
  return exponentialMovingAverage(values, alpha);
}

/** First-order discrete RC high-pass filter removing DC/low-frequency drift. */
export function firstOrderHighPass(values: number[], cutoffHz: number, sampleRateHz: number): number[] {
  const check = validateTimeSeries(values);
  if (!check.valid) throw new Error(check.error);
  if (sampleRateHz <= 0 || cutoffHz <= 0) throw new Error('sampleRateHz and cutoffHz must be > 0.');
  const dt = 1 / sampleRateHz;
  const rc = 1 / (2 * Math.PI * cutoffHz);
  const alpha = rc / (rc + dt);
  const out = new Array<number>(values.length);
  out[0] = 0;
  for (let i = 1; i < values.length; i++) {
    out[i] = alpha * (out[i - 1] + values[i] - values[i - 1]);
  }
  return out;
}

/**
 * Second-order Butterworth low-pass biquad filter via bilinear transform with frequency pre-warping.
 * Requires cutoffHz strictly below Nyquist frequency (sampleRateHz / 2).
 */
export function butterworthLowPass2ndOrder(
  values: number[],
  cutoffHz: number,
  sampleRateHz: number
): number[] {
  const check = validateTimeSeries(values);
  if (!check.valid) throw new Error(check.error);
  if (sampleRateHz <= 0) throw new Error('sampleRateHz must be > 0.');
  const nyquist = sampleRateHz / 2;
  if (cutoffHz <= 0 || cutoffHz >= nyquist * 0.99) {
    throw new Error(`Butterworth cutoff (${cutoffHz} Hz) must lie strictly inside (0, ${nyquist.toFixed(2)} Hz).`);
  }
  const omega = Math.tan((Math.PI * cutoffHz) / sampleRateHz);
  const omega2 = omega * omega;
  const sqrt2 = Math.SQRT2;
  const denom = 1 + sqrt2 * omega + omega2;
  const b0 = omega2 / denom;
  const b1 = (2 * omega2) / denom;
  const b2 = b0;
  const a1 = (2 * (omega2 - 1)) / denom;
  const a2 = (1 - sqrt2 * omega + omega2) / denom;

  const out = new Array<number>(values.length);
  let x1 = values[0];
  let x2 = values[0];
  let y1 = values[0];
  let y2 = values[0];
  for (let i = 0; i < values.length; i++) {
    const x0 = values[i];
    const y0 = b0 * x0 + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
    out[i] = y0;
    x2 = x1;
    x1 = x0;
    y2 = y1;
    y1 = y0;
  }
  return out;
}

/** Odd-window centered median filter effective against impulse spikes. */
export function medianFilter(values: number[], windowSize = 3): number[] {
  const check = validateTimeSeries(values);
  if (!check.valid) throw new Error(check.error);
  const w = Math.max(1, Math.min(51, Math.round(windowSize) | 1));
  const half = (w - 1) >> 1;
  return values.map((_, i) => {
    const lo = Math.max(0, i - half);
    const hi = Math.min(values.length - 1, i + half);
    const slice = values.slice(lo, hi + 1).sort((a, b) => a - b);
    return slice[Math.floor(slice.length / 2)];
  });
}

/** Numerical time derivative supporting general strictly-increasing timestamps. */
export function numericalDifferentiate(
  values: number[],
  timestampsS: number[],
  scheme: 'forward' | 'backward' | 'central' = 'central'
): number[] {
  const check = validateTimeSeries(values, timestampsS);
  if (!check.valid) throw new Error(check.error);
  const n = values.length;
  if (n < 2) return values.map(() => 0);
  const out = new Array<number>(n);

  for (let i = 0; i < n; i++) {
    if (i === 0 || (scheme === 'forward' && i < n - 1)) {
      const idx0 = i === n - 1 ? n - 2 : i;
      const idx1 = i === n - 1 ? n - 1 : i + 1;
      out[i] = (values[idx1] - values[idx0]) / (timestampsS[idx1] - timestampsS[idx0]);
    } else if (i === n - 1 || scheme === 'backward') {
      out[i] = (values[i] - values[i - 1]) / (timestampsS[i] - timestampsS[i - 1]);
    } else {
      out[i] = (values[i + 1] - values[i - 1]) / (timestampsS[i + 1] - timestampsS[i - 1]);
    }
  }
  return out;
}

/** Cumulative trapezoidal numerical integration int_t0^t x(tau) dtau. */
export function numericalIntegrate(values: number[], timestampsS: number[]): number[] {
  const check = validateTimeSeries(values, timestampsS);
  if (!check.valid) throw new Error(check.error);
  const out = new Array<number>(values.length);
  out[0] = 0;
  for (let i = 1; i < values.length; i++) {
    const dt = timestampsS[i] - timestampsS[i - 1];
    out[i] = out[i - 1] + 0.5 * (values[i] + values[i - 1]) * dt;
  }
  return out;
}

export function normalizeSeries(values: number[], mode: 'zscore' | 'minmax' = 'zscore'): number[] {
  const stats = computeSignalStats(values);
  if (mode === 'minmax') {
    const span = stats.max - stats.min;
    return span > 1e-12 ? values.map((v) => (v - stats.min) / span) : values.map(() => 0);
  }
  return stats.stdDev > 1e-12 ? values.map((v) => (v - stats.mean) / stats.stdDev) : values.map(() => 0);
}

/** Ordinary least-squares linear trend removal y_detrend = y - (a*t + b). */
export function detrendLinear(values: number[], timestampsS?: number[]): number[] {
  const check = validateTimeSeries(values, timestampsS);
  if (!check.valid) throw new Error(check.error);
  const n = values.length;
  if (n < 2) return values.map(() => 0);
  const t = timestampsS ?? values.map((_, i) => i);
  const meanT = t.reduce((s, v) => s + v, 0) / n;
  const meanY = values.reduce((s, v) => s + v, 0) / n;
  let num = 0;
  let den = 0;
  for (let i = 0; i < n; i++) {
    const dt = t[i] - meanT;
    num += dt * (values[i] - meanY);
    den += dt * dt;
  }
  const slope = den > 1e-15 ? num / den : 0;
  const intercept = meanY - slope * meanT;
  return values.map((v, i) => v - (slope * t[i] + intercept));
}

export function detectPeaks(
  values: number[],
  timestampsS: number[],
  minProminence = 0
): PeakPoint[] {
  const check = validateTimeSeries(values, timestampsS);
  if (!check.valid) throw new Error(check.error);
  const peaks: PeakPoint[] = [];
  for (let i = 1; i < values.length - 1; i++) {
    if (values[i] > values[i - 1] && values[i] >= values[i + 1]) {
      const localMin = Math.min(values[i - 1], values[i + 1]);
      if (values[i] - localMin >= minProminence) {
        peaks.push({ index: i, timeS: timestampsS[i], value: values[i] });
      }
    }
  }
  return peaks;
}

export function detectZeroCrossings(values: number[], timestampsS: number[]): ZeroCrossingEvent[] {
  const check = validateTimeSeries(values, timestampsS);
  if (!check.valid) throw new Error(check.error);
  const events: ZeroCrossingEvent[] = [];
  for (let i = 1; i < values.length; i++) {
    const prev = values[i - 1];
    const curr = values[i];
    if (prev < 0 && curr >= 0) {
      events.push({ index: i, timeS: timestampsS[i], direction: 'rising' });
    } else if (prev > 0 && curr <= 0) {
      events.push({ index: i, timeS: timestampsS[i], direction: 'falling' });
    }
  }
  return events;
}
