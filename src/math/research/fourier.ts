/**
 * Pure TypeScript Educational Discrete Fourier / Radix-2 FFT Spectrum Analyzer
 * Explicit sampling-rate, Nyquist frequency, frequency resolution (Delta f = fs / N),
 * Rectangular vs Hann windowing, and spectral leakage / aliasing explanation.
 */

import { validateTimeSeries } from './signalProcessing';

export type WindowKind = 'rectangular' | 'hann';

export interface SpectrumAnalysisResult {
  valid: boolean;
  error?: string;
  sampleCount: number;
  sampleRateHz: number;
  nyquistHz: number;
  freqResolutionHz: number;
  windowKind: WindowKind;
  dcComponent: number;
  dominantFreqHz: number;
  dominantMagnitude: number;
  frequenciesHz: number[]; // single-sided [0 .. fs/2]
  magnitudes: number[]; // amplitude-scaled single-sided spectrum
  phasesRad: number[];
  aliasingRiskNote: string;
  spectralLeakageNote: string;
}

const MAX_FOURIER_SAMPLES = 4096;

export function applyWindow(samples: number[], kind: WindowKind): { windowed: number[]; coherentGain: number } {
  const N = samples.length;
  if (kind === 'rectangular' || N <= 1) {
    return { windowed: [...samples], coherentGain: 1 };
  }
  const windowed = new Array<number>(N);
  let gainSum = 0;
  for (let n = 0; n < N; n++) {
    const w = 0.5 * (1 - Math.cos((2 * Math.PI * n) / (N - 1)));
    windowed[n] = samples[n] * w;
    gainSum += w;
  }
  return { windowed, coherentGain: gainSum / N };
}

function isPowerOfTwo(n: number): boolean {
  return n > 0 && (n & (n - 1)) === 0;
}

/** Exact in-place iterative Cooley-Tukey Radix-2 FFT when N is a power of 2. */
function fftRadix2(re: number[], im: number[]): void {
  const n = re.length;
  // Bit-reversal permutation
  for (let i = 1, j = 0; i < n; i++) {
    let bit = n >> 1;
    while (j & bit) {
      j ^= bit;
      bit >>= 1;
    }
    j ^= bit;
    if (i < j) {
      [re[i], re[j]] = [re[j], re[i]];
      [im[i], im[j]] = [im[j], im[i]];
    }
  }
  for (let len = 2; len <= n; len <<= 1) {
    const ang = (-2 * Math.PI) / len;
    const wlenRe = Math.cos(ang);
    const wlenIm = Math.sin(ang);
    for (let i = 0; i < n; i += len) {
      let wRe = 1;
      let wIm = 0;
      for (let j = 0; j < len >> 1; j++) {
        const uRe = re[i + j];
        const uIm = im[i + j];
        const vRe = re[i + j + (len >> 1)] * wRe - im[i + j + (len >> 1)] * wIm;
        const vIm = re[i + j + (len >> 1)] * wIm + im[i + j + (len >> 1)] * wRe;
        re[i + j] = uRe + vRe;
        im[i + j] = uIm + vIm;
        re[i + j + (len >> 1)] = uRe - vRe;
        im[i + j + (len >> 1)] = uIm - vIm;
        const nextWRe = wRe * wlenRe - wIm * wlenIm;
        wIm = wRe * wlenIm + wIm * wlenRe;
        wRe = nextWRe;
      }
    }
  }
}

export function analyzeSpectrum(
  samples: number[],
  sampleRateHz: number,
  windowKind: WindowKind = 'hann'
): SpectrumAnalysisResult {
  const emptyError = (error: string): SpectrumAnalysisResult => ({
    valid: false,
    error,
    sampleCount: samples.length,
    sampleRateHz,
    nyquistHz: sampleRateHz > 0 ? sampleRateHz / 2 : 0,
    freqResolutionHz: 0,
    windowKind,
    dcComponent: 0,
    dominantFreqHz: 0,
    dominantMagnitude: 0,
    frequenciesHz: [],
    magnitudes: [],
    phasesRad: [],
    aliasingRiskNote: '',
    spectralLeakageNote: '',
  });

  const check = validateTimeSeries(samples);
  if (!check.valid) return emptyError(check.error ?? 'Invalid sample series.');
  if (samples.length < 4) return emptyError('At least 4 uniform samples are required for spectral analysis.');
  if (samples.length > MAX_FOURIER_SAMPLES) {
    return emptyError(`Sample count (${samples.length}) exceeds MAX_FOURIER_SAMPLES (${MAX_FOURIER_SAMPLES}).`);
  }
  if (!Number.isFinite(sampleRateHz) || sampleRateHz <= 0) {
    return emptyError('sampleRateHz must be finite and > 0.');
  }

  const N = samples.length;
  const { windowed, coherentGain } = applyWindow(samples, windowKind);
  const nyquistHz = sampleRateHz / 2;
  const freqResolutionHz = sampleRateHz / N;

  const re = [...windowed];
  const im = new Array<number>(N).fill(0);

  if (isPowerOfTwo(N)) {
    fftRadix2(re, im);
  } else {
    // Exact direct DFT for arbitrary window lengths so frequency resolution = fs / N remains exact
    const orig = [...windowed];
    for (let k = 0; k < N; k++) {
      let sRe = 0;
      let sIm = 0;
      for (let n = 0; n < N; n++) {
        const theta = (-2 * Math.PI * k * n) / N;
        sRe += orig[n] * Math.cos(theta);
        sIm += orig[n] * Math.sin(theta);
      }
      re[k] = sRe;
      im[k] = sIm;
    }
  }

  const halfBins = Math.floor(N / 2) + 1;
  const frequenciesHz = new Array<number>(halfBins);
  const magnitudes = new Array<number>(halfBins);
  const phasesRad = new Array<number>(halfBins);

  const scaleFactor = 1 / (N * Math.max(1e-9, coherentGain));
  let dominantFreqHz = 0;
  let dominantMagnitude = 0;

  for (let k = 0; k < halfBins; k++) {
    const rawMag = Math.hypot(re[k], im[k]);
    const isEndpoint = k === 0 || (N % 2 === 0 && k === N / 2);
    const amp = rawMag * scaleFactor * (isEndpoint ? 1 : 2);
    frequenciesHz[k] = k * freqResolutionHz;
    magnitudes[k] = amp;
    phasesRad[k] = Math.atan2(im[k], re[k]);

    if (k > 0 && amp > dominantMagnitude) {
      dominantMagnitude = amp;
      dominantFreqHz = frequenciesHz[k];
    }
  }

  const dcComponent = magnitudes[0];
  const nearNyquist = dominantFreqHz > nyquistHz * 0.85;

  return {
    valid: true,
    sampleCount: N,
    sampleRateHz,
    nyquistHz,
    freqResolutionHz,
    windowKind,
    dcComponent,
    dominantFreqHz,
    dominantMagnitude,
    frequenciesHz,
    magnitudes,
    phasesRad,
    aliasingRiskNote: nearNyquist
      ? `Dominant bin (${dominantFreqHz.toFixed(2)} Hz) approaches Nyquist (${nyquistHz.toFixed(2)} Hz). Frequencies above ${nyquistHz.toFixed(2)} Hz fold cleanly into [0, f_nyq] (aliasing) and cannot be resolved at f_s = ${sampleRateHz} Hz.`
      : `Resolvable band: [0, ${nyquistHz.toFixed(2)} Hz] at bin width Δf = ${freqResolutionHz.toFixed(3)} Hz. Components above ${nyquistHz.toFixed(2)} Hz require higher f_s or analog anti-aliasing.`,
    spectralLeakageNote:
      windowKind === 'hann'
        ? 'Hann window tapers record boundaries to zero, reducing sidelobe spectral leakage at the expense of slightly wider main-lobe width.'
        : 'Rectangular window gives sharpest bin resolution on integer-cycle periodic tones, but leaks energy across neighboring bins if cycles are non-integer.',
  };
}
