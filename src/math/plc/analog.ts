/**
 * Educational Simulated Analog I/O Scaling (0-10 V, 4-20 mA, Normalized [0..1])
 * Pure TypeScript — includes range validation, clamping, and live wire-break detection.
 */

import { clamp } from '../matrix';
import type { AnalogSignalStandard } from './types';

export interface AnalogScalingSpec {
  standard: AnalogSignalStandard;
  rawMin: number;
  rawMax: number;
  engMin: number;
  engMax: number;
}

export interface AnalogConversionResult {
  valid: boolean;
  rawValue: number;
  engineeringValue: number;
  normalized: number; // [0..1]
  wireBreakFault: boolean; // < 3.6 mA on 4-20 mA loop
  clamped: boolean;
  error?: string;
}

export function defaultAnalogRange(standard: AnalogSignalStandard): { rawMin: number; rawMax: number } {
  if (standard === '0-10V') return { rawMin: 0, rawMax: 10 };
  if (standard === '4-20mA') return { rawMin: 4, rawMax: 20 };
  return { rawMin: 0, rawMax: 1 };
}

export function validateAnalogScalingSpec(spec: AnalogScalingSpec): { valid: boolean; error?: string } {
  const vals = [spec.rawMin, spec.rawMax, spec.engMin, spec.engMax];
  if (!vals.every(Number.isFinite)) {
    return { valid: false, error: 'Analog scaling range contains non-finite values.' };
  }
  if (spec.rawMax <= spec.rawMin) {
    return { valid: false, error: `rawMax (${spec.rawMax}) must exceed rawMin (${spec.rawMin}).` };
  }
  if (Math.abs(spec.engMax - spec.engMin) < 1e-9) {
    return { valid: false, error: 'engMin and engMax must define a non-zero span.' };
  }
  return { valid: true };
}

export function scaleAnalogToEngineering(
  rawValue: number,
  spec: AnalogScalingSpec
): AnalogConversionResult {
  const valCheck = validateAnalogScalingSpec(spec);
  if (!valCheck.valid || !Number.isFinite(rawValue)) {
    return {
      valid: false,
      rawValue,
      engineeringValue: Number.NaN,
      normalized: 0,
      wireBreakFault: false,
      clamped: false,
      error: valCheck.error ?? 'Raw analog input is non-finite.',
    };
  }

  const wireBreakFault = spec.standard === '4-20mA' && rawValue < 3.6;
  const rawClamped = clamp(rawValue, spec.rawMin, spec.rawMax);
  const clamped = Math.abs(rawClamped - rawValue) > 1e-9;
  const norm = (rawClamped - spec.rawMin) / (spec.rawMax - spec.rawMin);
  const eng = spec.engMin + norm * (spec.engMax - spec.engMin);

  return {
    valid: true,
    rawValue: rawClamped,
    engineeringValue: eng,
    normalized: norm,
    wireBreakFault,
    clamped,
  };
}

export function scaleEngineeringToAnalog(
  engineeringValue: number,
  spec: AnalogScalingSpec
): AnalogConversionResult {
  const valCheck = validateAnalogScalingSpec(spec);
  if (!valCheck.valid || !Number.isFinite(engineeringValue)) {
    return {
      valid: false,
      rawValue: Number.NaN,
      engineeringValue,
      normalized: 0,
      wireBreakFault: false,
      clamped: false,
      error: valCheck.error ?? 'Engineering analog value is non-finite.',
    };
  }

  const lo = Math.min(spec.engMin, spec.engMax);
  const hi = Math.max(spec.engMin, spec.engMax);
  const engClamped = clamp(engineeringValue, lo, hi);
  const clamped = Math.abs(engClamped - engineeringValue) > 1e-9;
  const norm = (engClamped - spec.engMin) / (spec.engMax - spec.engMin);
  const raw = spec.rawMin + norm * (spec.rawMax - spec.rawMin);

  return {
    valid: true,
    rawValue: raw,
    engineeringValue: engClamped,
    normalized: clamp(norm, 0, 1),
    wireBreakFault: false,
    clamped,
  };
}
