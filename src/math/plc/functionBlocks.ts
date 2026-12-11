/**
 * Educational Typed Function-Block Diagram (FBD) Engine
 * Supports a clean deterministic subset:
 *   AND, OR, NOT, R_TRIG, F_TRIG, TON, TOF, TP, CTU, CTD, GT, LT, EQ, SCALE, ADD, SUB, LIMIT
 * Clearly scoped as an educational subset—does NOT implement full IEC 61131-3.
 */

import { clamp } from '../matrix';
import { scaleAnalogToEngineering } from './analog';
import {
  createCounterState,
  createTimerState,
  stepCTD,
  stepCTU,
  stepTimerBlock,
} from './timersCounters';
import type { PLCCounterState, PLCTimerState } from './types';

export type FunctionBlockType =
  | 'AND'
  | 'OR'
  | 'NOT'
  | 'R_TRIG'
  | 'F_TRIG'
  | 'TON'
  | 'TOF'
  | 'TP'
  | 'CTU'
  | 'CTD'
  | 'GT'
  | 'LT'
  | 'EQ'
  | 'SCALE'
  | 'ADD'
  | 'SUB'
  | 'LIMIT';

export type FbdDataType = 'bool' | 'real';

export interface FbdBlockNode {
  id: string;
  type: FunctionBlockType;
  label: string;
  x: number;
  y: number;
  in1Address?: string;
  in2Address?: string;
  in3Address?: string;
  outAddress?: string; // Optional writeback to PLC %MX / %QX / %QW
  const1?: number;
  const2?: number;
  const3?: number;
}

export interface FbdWire {
  id: string;
  fromBlockId: string;
  toBlockId: string;
  toPin: 1 | 2 | 3;
}

export interface FunctionBlockGraph {
  id: string;
  name: string;
  blocks: FbdBlockNode[];
  wires: FbdWire[];
}

export interface FbdValidationResult {
  valid: boolean;
  errors: string[];
  topoOrder: string[];
}

export interface FbdRuntimeState {
  prevBool: Record<string, boolean>;
  timers: Record<string, PLCTimerState>;
  counters: Record<string, PLCCounterState>;
  lastBoolOutputs: Record<string, boolean>;
  lastRealOutputs: Record<string, number>;
}

export function getBlockOutputType(type: FunctionBlockType): FbdDataType {
  if (type === 'SCALE' || type === 'ADD' || type === 'SUB' || type === 'LIMIT') return 'real';
  return 'bool';
}

export function getBlockExpectedInputType(type: FunctionBlockType, pin: 1 | 2 | 3): FbdDataType {
  if (type === 'GT' || type === 'LT' || type === 'EQ' || type === 'SCALE' || type === 'ADD' || type === 'SUB' || type === 'LIMIT') {
    return 'real';
  }
  void pin;
  return 'bool';
}

export function validateFunctionBlockGraph(graph: FunctionBlockGraph): FbdValidationResult {
  const errors: string[] = [];
  const blockMap = new Map(graph.blocks.map((b) => [b.id, b]));
  const adj = new Map<string, string[]>();
  const inDeg = new Map<string, number>();

  for (const b of graph.blocks) {
    adj.set(b.id, []);
    inDeg.set(b.id, 0);
  }

  for (const w of graph.wires) {
    const src = blockMap.get(w.fromBlockId);
    const dst = blockMap.get(w.toBlockId);
    if (!src || !dst) {
      errors.push(`Wire "${w.id}" references missing block.`);
      continue;
    }
    if (src.id === dst.id) {
      errors.push(`Self-feedback loop on block "${src.label}" is disallowed without explicit delay.`);
      continue;
    }
    const outType = getBlockOutputType(src.type);
    const expectedInType = getBlockExpectedInputType(dst.type, w.toPin);
    if (outType !== expectedInType) {
      errors.push(
        `Type mismatch on wire "${w.id}": "${src.label}" (${outType}) cannot drive "${dst.label}" pin ${w.toPin} (${expectedInType}).`
      );
    }
    adj.get(src.id)!.push(dst.id);
    inDeg.set(dst.id, (inDeg.get(dst.id) ?? 0) + 1);
  }

  // Kahn's topological sort
  const queue = graph.blocks.filter((b) => (inDeg.get(b.id) ?? 0) === 0).map((b) => b.id);
  const topoOrder: string[] = [];
  const deg = new Map(inDeg);
  while (queue.length > 0) {
    const cur = queue.shift()!;
    topoOrder.push(cur);
    for (const nxt of adj.get(cur) ?? []) {
      const nd = (deg.get(nxt) ?? 0) - 1;
      deg.set(nxt, nd);
      if (nd === 0) queue.push(nxt);
    }
  }
  if (topoOrder.length !== graph.blocks.length) {
    errors.push('Algebraic cycle detected in Function-Block diagram.');
  }

  return { valid: errors.length === 0, errors, topoOrder };
}

export function createFbdRuntimeState(): FbdRuntimeState {
  return {
    prevBool: {},
    timers: {},
    counters: {},
    lastBoolOutputs: {},
    lastRealOutputs: {},
  };
}

export function executeFunctionBlockGraph(
  graph: FunctionBlockGraph,
  runtime: FbdRuntimeState,
  boolIO: Record<string, boolean>,
  analogIO: Record<string, number>,
  dt: number
): FbdValidationResult {
  const val = validateFunctionBlockGraph(graph);
  if (!val.valid) return val;

  const blockMap = new Map(graph.blocks.map((b) => [b.id, b]));
  const incoming = new Map<string, Partial<Record<1 | 2 | 3, string>>>();
  for (const w of graph.wires) {
    const m = incoming.get(w.toBlockId) ?? {};
    m[w.toPin] = w.fromBlockId;
    incoming.set(w.toBlockId, m);
  }

  const readBoolPin = (b: FbdBlockNode, pin: 1 | 2): boolean => {
    const srcId = incoming.get(b.id)?.[pin];
    if (srcId) return Boolean(runtime.lastBoolOutputs[srcId]);
    const addr = pin === 1 ? b.in1Address : b.in2Address;
    if (addr) return Boolean(boolIO[addr.trim()]);
    const c = pin === 1 ? b.const1 : b.const2;
    return Boolean(c);
  };

  const readRealPin = (b: FbdBlockNode, pin: 1 | 2 | 3): number => {
    const srcId = incoming.get(b.id)?.[pin];
    if (srcId && runtime.lastRealOutputs[srcId] !== undefined) return runtime.lastRealOutputs[srcId];
    const addr = pin === 1 ? b.in1Address : pin === 2 ? b.in2Address : b.in3Address;
    if (addr && Number.isFinite(analogIO[addr.trim()])) return analogIO[addr.trim()];
    if (pin === 1) return b.const1 ?? 0;
    if (pin === 2) return b.const2 ?? 0;
    return b.const3 ?? 0;
  };

  for (const bid of val.topoOrder) {
    const b = blockMap.get(bid)!;
    const isRealOut = getBlockOutputType(b.type) === 'real';

    if (!isRealOut) {
      let outBool = false;
      const in1 = readBoolPin(b, 1);
      const in2 = readBoolPin(b, 2);

      if (b.type === 'AND') outBool = in1 && in2;
      else if (b.type === 'OR') outBool = in1 || in2;
      else if (b.type === 'NOT') outBool = !in1;
      else if (b.type === 'R_TRIG') {
        outBool = in1 && !Boolean(runtime.prevBool[b.id]);
        runtime.prevBool[b.id] = in1;
      } else if (b.type === 'F_TRIG') {
        outBool = !in1 && Boolean(runtime.prevBool[b.id]);
        runtime.prevBool[b.id] = in1;
      } else if (b.type === 'TON' || b.type === 'TOF' || b.type === 'TP') {
        const pt = Math.max(0.05, b.const1 ?? 1.0);
        const curT = runtime.timers[b.id] ?? createTimerState(b.id, b.type, pt);
        const nextT = stepTimerBlock({ ...curT, type: b.type, presetS: pt }, in1, dt);
        runtime.timers[b.id] = nextT;
        outBool = nextT.done;
      } else if (b.type === 'CTU') {
        const pv = Math.max(1, Math.round(b.const1 ?? 5));
        const curC = runtime.counters[b.id] ?? createCounterState(b.id, 'CTU', pv);
        const nextC = stepCTU({ ...curC, presetValue: pv }, in1, in2);
        runtime.counters[b.id] = nextC;
        outBool = nextC.doneUp;
      } else if (b.type === 'CTD') {
        const pv = Math.max(1, Math.round(b.const1 ?? 5));
        const curC = runtime.counters[b.id] ?? createCounterState(b.id, 'CTD', pv);
        const nextC = stepCTD({ ...curC, presetValue: pv }, in1, in2);
        runtime.counters[b.id] = nextC;
        outBool = nextC.doneDown;
      } else if (b.type === 'GT') {
        outBool = readRealPin(b, 1) > readRealPin(b, 2);
      } else if (b.type === 'LT') {
        outBool = readRealPin(b, 1) < readRealPin(b, 2);
      } else if (b.type === 'EQ') {
        outBool = Math.abs(readRealPin(b, 1) - readRealPin(b, 2)) <= 1e-4;
      }

      runtime.lastBoolOutputs[b.id] = outBool;
      if (b.outAddress && /^(%QX|%MX)/.test(b.outAddress.trim())) {
        boolIO[b.outAddress.trim()] = outBool;
      }
    } else {
      let outReal = 0;
      const x1 = readRealPin(b, 1);
      const x2 = readRealPin(b, 2);
      if (b.type === 'ADD') outReal = x1 + x2;
      else if (b.type === 'SUB') outReal = x1 - x2;
      else if (b.type === 'LIMIT') {
        const lo = Math.min(b.const1 ?? 0, b.const2 ?? 100);
        const hi = Math.max(b.const1 ?? 0, b.const2 ?? 100);
        outReal = clamp(x1, lo, hi);
      } else if (b.type === 'SCALE') {
        const scaled = scaleAnalogToEngineering(x1, {
          standard: '0-10V',
          rawMin: b.const1 ?? 0,
          rawMax: b.const2 ?? 10,
          engMin: 0,
          engMax: b.const3 ?? 100,
        });
        outReal = scaled.valid ? scaled.engineeringValue : 0;
      }
      runtime.lastRealOutputs[b.id] = outReal;
      if (b.outAddress && b.outAddress.trim().startsWith('%QW')) {
        analogIO[b.outAddress.trim()] = outReal;
      }
    }
  }

  return val;
}
