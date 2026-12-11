/**
 * Executable Ladder Logic Validation & Power-Flow Evaluator
 * Pure TypeScript — independent of React, Zustand, Three.js, or DOM.
 */

import {
  createCounterState,
  createTimerState,
  stepCTD,
  stepCTU,
  stepCTUD,
  stepTimerBlock,
} from './timersCounters';
import type {
  IoChannelConfig,
  LadderConditionNode,
  LadderProgram,
  LadderRungEvalTrace,
  LadderValidationIssue,
  PLCCounterState,
  PLCTimerState,
} from './types';

const VALID_BOOL_ADDR_RE = /^(%(IX|QX|MX)\d+\.\d+|(T|C)\d+\.(Q|QU|QD|TT))$/;

export function isValidBoolOperand(operand: string): boolean {
  return VALID_BOOL_ADDR_RE.test(operand.trim());
}

function collectConditionValidationIssues(
  node: LadderConditionNode,
  rungId: string,
  knownAddresses: Set<string>,
  issues: LadderValidationIssue[],
  visitedTimerIds: Set<string>,
  visitedCounterIds: Set<string>
): void {
  if (node.kind === 'contact') {
    if (!node.operand || !node.operand.trim()) {
      issues.push({ severity: 'error', rungId, code: 'MISSING_OPERAND', message: `Contact "${node.id}" has missing operand.` });
      return;
    }
    if (!isValidBoolOperand(node.operand)) {
      issues.push({ severity: 'error', rungId, code: 'INVALID_ADDRESS', message: `Invalid PLC boolean address "${node.operand}".` });
      return;
    }
    const baseAddr = node.operand.trim();
    if (baseAddr.startsWith('%I') || baseAddr.startsWith('%Q') || baseAddr.startsWith('%M')) {
      if (knownAddresses.size > 0 && !knownAddresses.has(baseAddr)) {
        issues.push({
          severity: 'warning',
          rungId,
          code: 'UNDECLARED_TAG',
          message: `Operand "${baseAddr}" is not registered in configured I/O table (defaults false unless memory bit).`,
        });
      }
    }
  } else if (node.kind === 'timer') {
    if (!node.timerId.trim()) {
      issues.push({ severity: 'error', rungId, code: 'MISSING_TIMER_ID', message: `Timer block "${node.id}" missing timer ID.` });
    } else if (visitedTimerIds.has(node.timerId)) {
      issues.push({ severity: 'warning', rungId, code: 'DUPLICATE_TIMER_CALL', message: `Timer "${node.timerId}" called multiple times per scan.` });
    } else {
      visitedTimerIds.add(node.timerId);
    }
    if (!Number.isFinite(node.presetS) || node.presetS < 0) {
      issues.push({ severity: 'error', rungId, code: 'INVALID_TIMER_PT', message: `Timer "${node.timerId}" preset PT must be >= 0 s.` });
    }
  } else if (node.kind === 'counter') {
    if (!node.counterId.trim()) {
      issues.push({ severity: 'error', rungId, code: 'MISSING_COUNTER_ID', message: `Counter "${node.id}" missing counter ID.` });
    } else if (visitedCounterIds.has(node.counterId)) {
      issues.push({ severity: 'warning', rungId, code: 'DUPLICATE_COUNTER_CALL', message: `Counter "${node.counterId}" called multiple times per scan.` });
    } else {
      visitedCounterIds.add(node.counterId);
    }
    if (!Number.isFinite(node.presetValue) || node.presetValue < 1) {
      issues.push({ severity: 'error', rungId, code: 'INVALID_COUNTER_PV', message: `Counter "${node.counterId}" preset PV must be >= 1.` });
    }
  } else if (node.kind === 'series') {
    if (node.items.length === 0) {
      issues.push({ severity: 'error', rungId, code: 'EMPTY_SERIES', message: `Series branch "${node.id}" contains no contacts.` });
    }
    for (const item of node.items) {
      collectConditionValidationIssues(item, rungId, knownAddresses, issues, visitedTimerIds, visitedCounterIds);
    }
  } else if (node.kind === 'parallel') {
    if (node.branches.length < 2) {
      issues.push({ severity: 'warning', rungId, code: 'TRIVIAL_PARALLEL', message: `Parallel branch "${node.id}" has fewer than 2 parallel paths.` });
    }
    for (const br of node.branches) {
      collectConditionValidationIssues(br, rungId, knownAddresses, issues, visitedTimerIds, visitedCounterIds);
    }
  }
}

/** Validates complete Ladder program structure, duplicate IDs, conflicting coils, and operands. */
export function validateLadderProgram(
  program: LadderProgram,
  ioChannels: IoChannelConfig[] = []
): LadderValidationIssue[] {
  const issues: LadderValidationIssue[] = [];
  if (!program.rungs || program.rungs.length === 0) {
    issues.push({ severity: 'error', code: 'EMPTY_PROGRAM', message: 'Ladder program contains 0 rungs.' });
    return issues;
  }

  const knownAddresses = new Set(ioChannels.map((c) => c.address.trim()));
  const seenRungIds = new Set<string>();
  const stdCoilTargets = new Map<string, string[]>();
  const visitedTimers = new Set<string>();
  const visitedCounters = new Set<string>();

  for (const rung of program.rungs) {
    if (seenRungIds.has(rung.id)) {
      issues.push({ severity: 'error', rungId: rung.id, code: 'DUPLICATE_RUNG_ID', message: `Duplicate rung ID "${rung.id}".` });
    }
    seenRungIds.add(rung.id);

    collectConditionValidationIssues(rung.condition, rung.id, knownAddresses, issues, visitedTimers, visitedCounters);

    if (!rung.coils || rung.coils.length === 0) {
      issues.push({ severity: 'error', rungId: rung.id, code: 'NO_OUTPUT_COIL', message: `Rung "${rung.id}" has no output coil.` });
      continue;
    }

    for (const coil of rung.coils) {
      const target = coil.operand.trim();
      if (!target) {
        issues.push({ severity: 'error', rungId: rung.id, code: 'MISSING_COIL_OPERAND', message: `Coil "${coil.id}" missing target address.` });
        continue;
      }
      if (!/^(%QX|%MX)\d+\.\d+$/.test(target)) {
        issues.push({
          severity: 'error',
          rungId: rung.id,
          code: 'INVALID_COIL_TARGET',
          message: `Coil target "${target}" must be an output (%QX) or memory bit (%MX), never an input (%IX).`,
        });
        continue;
      }
      if (coil.coilType === 'COIL' || coil.coilType === 'NEG_COIL') {
        const list = stdCoilTargets.get(target) ?? [];
        list.push(rung.id);
        stdCoilTargets.set(target, list);
      }
    }
  }

  for (const [addr, rungIds] of stdCoilTargets.entries()) {
    if (rungIds.length > 1) {
      issues.push({
        severity: 'error',
        rungId: rungIds[rungIds.length - 1],
        code: 'CONFLICTING_COILS',
        message: `Multiple standard coils write to "${addr}" (${rungIds.join(', ')}). Last-rung-wins hazard; use SET/RESET coils or branch merge.`,
      });
    }
  }

  return issues;
}

export interface LadderExecutionMemory {
  boolMemory: Record<string, boolean>; // %MX, %QX, %IX snapshot resolved by scan
  prevContactStates: Record<string, boolean>; // key = `${rungId}:${nodeId}` for P_TRIG / N_TRIG
  timers: Record<string, PLCTimerState>;
  counters: Record<string, PLCCounterState>;
}

function readBoolOperand(
  operand: string,
  inputs: Record<string, boolean>,
  outputs: Record<string, boolean>,
  mem: LadderExecutionMemory
): boolean {
  const op = operand.trim();
  if (op.startsWith('%IX')) return Boolean(inputs[op]);
  if (op.startsWith('%QX')) return Boolean(outputs[op]);
  if (op.startsWith('%MX')) return Boolean(mem.boolMemory[op]);
  const dot = op.indexOf('.');
  if (dot > 0) {
    const id = op.slice(0, dot);
    const field = op.slice(dot + 1);
    if (mem.timers[id]) {
      if (field === 'Q') return mem.timers[id].done;
      if (field === 'TT') return mem.timers[id].timing;
    }
    if (mem.counters[id]) {
      if (field === 'QU' || field === 'Q') return mem.counters[id].doneUp;
      if (field === 'QD') return mem.counters[id].doneDown;
    }
  }
  return false;
}

function evalConditionNode(
  node: LadderConditionNode,
  powerIn: boolean,
  rungId: string,
  dt: number,
  inputs: Record<string, boolean>,
  outputs: Record<string, boolean>,
  mem: LadderExecutionMemory,
  nodePowerMap: Record<string, boolean>
): boolean {
  if (node.kind === 'contact') {
    const raw = readBoolOperand(node.operand, inputs, outputs, mem);
    const edgeKey = `${rungId}:${node.id}`;
    const prev = Boolean(mem.prevContactStates[edgeKey]);
    mem.prevContactStates[edgeKey] = raw;

    let closed = false;
    if (node.contactType === 'NO') closed = raw;
    else if (node.contactType === 'NC') closed = !raw;
    else if (node.contactType === 'P_TRIG') closed = raw && !prev;
    else if (node.contactType === 'N_TRIG') closed = !raw && prev;

    const out = powerIn && closed;
    nodePowerMap[node.id] = out;
    return out;
  }

  if (node.kind === 'timer') {
    const existing = mem.timers[node.timerId] ?? createTimerState(node.timerId, node.timerType, node.presetS);
    const updated = stepTimerBlock({ ...existing, type: node.timerType, presetS: node.presetS }, powerIn, dt);
    mem.timers[node.timerId] = updated;
    nodePowerMap[node.id] = updated.done;
    return updated.done;
  }

  if (node.kind === 'counter') {
    const existing = mem.counters[node.counterId] ?? createCounterState(node.counterId, node.counterType, node.presetValue);
    const resetVal = node.resetOperand ? readBoolOperand(node.resetOperand, inputs, outputs, mem) : false;
    let updated: PLCCounterState;
    if (node.counterType === 'CTD') {
      updated = stepCTD({ ...existing, presetValue: node.presetValue }, powerIn, resetVal);
    } else if (node.counterType === 'CTUD') {
      updated = stepCTUD({ ...existing, presetValue: node.presetValue }, powerIn, false, resetVal, false);
    } else {
      updated = stepCTU({ ...existing, presetValue: node.presetValue }, powerIn, resetVal);
    }
    mem.counters[node.counterId] = updated;
    const out = node.counterType === 'CTD' ? updated.doneDown : updated.doneUp;
    nodePowerMap[node.id] = out;
    return out;
  }

  if (node.kind === 'series') {
    let cur = powerIn;
    for (const item of node.items) {
      cur = evalConditionNode(item, cur, rungId, dt, inputs, outputs, mem, nodePowerMap);
    }
    nodePowerMap[node.id] = cur;
    return cur;
  }

  // Parallel OR branch merging: evaluate EVERY branch cleanly so edge-detectors/timers update deterministically
  let anyTrue = false;
  for (const br of node.branches) {
    const res = evalConditionNode(br, powerIn, rungId, dt, inputs, outputs, mem, nodePowerMap);
    if (res) anyTrue = true;
  }
  nodePowerMap[node.id] = anyTrue;
  return anyTrue;
}

/**
 * Evaluates all ordered rungs across one deterministic PLC scan using frozen input snapshot.
 * Updates output image table & internal memory deterministically and returns rung power traces.
 */
export function executeLadderProgramScan(
  program: LadderProgram,
  inputSnapshot: Record<string, boolean>,
  outputImage: Record<string, boolean>,
  mem: LadderExecutionMemory,
  dt: number
): LadderRungEvalTrace[] {
  const traces: LadderRungEvalTrace[] = [];
  const ordered = [...program.rungs].sort((a, b) => a.order - b.order);

  for (const rung of ordered) {
    const nodePowerMap: Record<string, boolean> = {};
    const powerOut = evalConditionNode(
      rung.condition,
      true,
      rung.id,
      dt,
      inputSnapshot,
      outputImage,
      mem,
      nodePowerMap
    );

    const writtenOutputs: LadderRungEvalTrace['writtenOutputs'] = [];
    for (const coil of rung.coils) {
      const target = coil.operand.trim();
      const isMem = target.startsWith('%MX');
      const table = isMem ? mem.boolMemory : outputImage;

      if (coil.coilType === 'COIL') {
        table[target] = powerOut;
        writtenOutputs.push({ operand: target, coilType: coil.coilType, value: powerOut });
      } else if (coil.coilType === 'NEG_COIL') {
        table[target] = !powerOut;
        writtenOutputs.push({ operand: target, coilType: coil.coilType, value: !powerOut });
      } else if (coil.coilType === 'SET') {
        if (powerOut) table[target] = true;
        writtenOutputs.push({ operand: target, coilType: coil.coilType, value: Boolean(table[target]) });
      } else if (coil.coilType === 'RESET') {
        if (powerOut) table[target] = false;
        writtenOutputs.push({ operand: target, coilType: coil.coilType, value: Boolean(table[target]) });
      }
    }

    traces.push({
      rungId: rung.id,
      powerOut,
      nodePowerMap,
      writtenOutputs,
    });
  }

  return traces;
}
