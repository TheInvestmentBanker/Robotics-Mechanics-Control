/**
 * Deterministic PLC Timers (TON, TOF, TP) & Counters (CTU, CTD, CTUD)
 * Pure TypeScript using explicit simulated delta time dt (never wall-clock timers).
 */

import type { PLCCounterState, PLCTimerState } from './types';

export function createTimerState(
  id: string,
  type: 'TON' | 'TOF' | 'TP',
  presetS: number
): PLCTimerState {
  return {
    id,
    type,
    presetS: Math.max(0, Number.isFinite(presetS) ? presetS : 0),
    accumulatedS: 0,
    done: false,
    timing: false,
    prevInput: false,
  };
}

/** On-Delay Timer (TON): accumulates while IN=true, Q turns true at ET >= PT, resets immediately on IN=false. */
export function stepTON(timer: PLCTimerState, input: boolean, dt: number): PLCTimerState {
  const safeDt = Math.max(0, Number.isFinite(dt) ? dt : 0);
  const pt = Math.max(0, timer.presetS);
  let et = timer.accumulatedS;
  let done = false;
  let timing = false;

  if (!input) {
    et = 0;
    done = false;
    timing = false;
  } else {
    et = Math.min(pt, et + safeDt);
    done = et >= pt - 1e-9;
    timing = !done;
  }

  return { ...timer, type: 'TON', accumulatedS: et, done, timing, prevInput: input };
}

/** Off-Delay Timer (TOF): Q=true whenever IN=true (ET=0); holds Q=true for PT seconds after falling edge. */
export function stepTOF(timer: PLCTimerState, input: boolean, dt: number): PLCTimerState {
  const safeDt = Math.max(0, Number.isFinite(dt) ? dt : 0);
  const pt = Math.max(0, timer.presetS);
  let et = timer.accumulatedS;
  let done = timer.done;
  let timing = false;

  if (input) {
    et = 0;
    done = true;
    timing = false;
  } else if (done || timer.prevInput) {
    et = Math.min(pt, et + safeDt);
    if (et >= pt - 1e-9) {
      done = false;
      timing = false;
    } else {
      done = true;
      timing = true;
    }
  } else {
    et = pt;
    done = false;
    timing = false;
  }

  return { ...timer, type: 'TOF', accumulatedS: et, done, timing, prevInput: input };
}

/** Pulse Timer (TP): Rising edge triggers non-retriggerable fixed-width pulse Q=true for exact PT seconds. */
export function stepTP(timer: PLCTimerState, input: boolean, dt: number): PLCTimerState {
  const safeDt = Math.max(0, Number.isFinite(dt) ? dt : 0);
  const pt = Math.max(0, timer.presetS);
  const risingEdge = input && !timer.prevInput;

  let et = timer.accumulatedS;
  let timing = timer.timing;
  let done = timer.done;

  if (!timing && risingEdge && pt > 0) {
    timing = true;
    done = true;
    et = Math.min(pt, safeDt);
    if (et >= pt - 1e-9) {
      timing = false;
      done = false;
    }
  } else if (timing) {
    et = Math.min(pt, et + safeDt);
    if (et >= pt - 1e-9) {
      timing = false;
      done = false;
    } else {
      done = true;
    }
  } else {
    if (!input) et = 0;
    done = false;
    timing = false;
  }

  return { ...timer, type: 'TP', accumulatedS: et, done, timing, prevInput: input };
}

export function stepTimerBlock(timer: PLCTimerState, input: boolean, dt: number): PLCTimerState {
  if (timer.type === 'TON') return stepTON(timer, input, dt);
  if (timer.type === 'TOF') return stepTOF(timer, input, dt);
  return stepTP(timer, input, dt);
}

export function createCounterState(
  id: string,
  type: 'CTU' | 'CTD' | 'CTUD',
  presetValue: number
): PLCCounterState {
  const pv = Math.round(Number.isFinite(presetValue) ? presetValue : 1);
  return {
    id,
    type,
    presetValue: pv,
    currentValue: type === 'CTD' ? pv : 0,
    doneUp: false,
    doneDown: type !== 'CTD',
    prevCU: false,
    prevCD: false,
  };
}

/** Count-Up Counter (CTU): increments CV on rising CU edge; R resets CV=0. */
export function stepCTU(counter: PLCCounterState, cu: boolean, reset: boolean): PLCCounterState {
  let cv = counter.currentValue;
  if (reset) {
    cv = 0;
  } else if (cu && !counter.prevCU) {
    cv += 1;
  }
  return {
    ...counter,
    type: 'CTU',
    currentValue: cv,
    doneUp: cv >= counter.presetValue,
    doneDown: cv <= 0,
    prevCU: cu,
  };
}

/** Count-Down Counter (CTD): loads PV on LD=true; decrements CV on rising CD edge; QD=true when CV <= 0. */
export function stepCTD(counter: PLCCounterState, cd: boolean, load: boolean): PLCCounterState {
  let cv = counter.currentValue;
  if (load) {
    cv = counter.presetValue;
  } else if (cd && !counter.prevCD) {
    cv = Math.max(0, cv - 1);
  }
  return {
    ...counter,
    type: 'CTD',
    currentValue: cv,
    doneUp: cv >= counter.presetValue,
    doneDown: cv <= 0,
    prevCD: cd,
  };
}

/** Reversible Up/Down Counter (CTUD): edge-triggered CU increments & CD decrements deterministically. */
export function stepCTUD(
  counter: PLCCounterState,
  cu: boolean,
  cd: boolean,
  reset: boolean,
  load: boolean
): PLCCounterState {
  let cv = counter.currentValue;
  if (reset) {
    cv = 0;
  } else if (load) {
    cv = counter.presetValue;
  } else {
    if (cu && !counter.prevCU) cv += 1;
    if (cd && !counter.prevCD) cv -= 1;
  }
  return {
    ...counter,
    type: 'CTUD',
    currentValue: cv,
    doneUp: cv >= counter.presetValue,
    doneDown: cv <= 0,
    prevCU: cu,
    prevCD: cd,
  };
}
