/**
 * Virtual PLC Data Models, Operating Modes, I/O Addressing & Ladder AST
 * Pure TypeScript — zero React, Zustand, Three.js, DOM, or browser storage imports.
 */

export type PLCMode = 'STOP' | 'RUN' | 'PAUSE' | 'FAULT';

export type IoDirection = 'DI' | 'DO' | 'AI' | 'AO' | 'MEM';

export type AnalogSignalStandard = '0-10V' | '4-20mA' | 'normalized';

export interface IoChannelConfig {
  id: string;
  address: string; // e.g. %IX0.0, %QX0.0, %MX0.0, %IW0, %QW0
  name: string;
  direction: IoDirection;
  forced: boolean;
  forcedBoolValue: boolean;
  forcedNumericValue: number;
  analogStandard?: AnalogSignalStandard;
  rawMin?: number;
  rawMax?: number;
  engMin?: number;
  engMax?: number;
  unit?: string;
  equipmentBinding?: string;
}

export interface PLCTimerState {
  id: string;
  type: 'TON' | 'TOF' | 'TP';
  presetS: number; // PT >= 0
  accumulatedS: number; // ET
  done: boolean; // Q
  timing: boolean; // TT
  prevInput: boolean;
}

export interface PLCCounterState {
  id: string;
  type: 'CTU' | 'CTD' | 'CTUD';
  presetValue: number; // PV
  currentValue: number; // CV
  doneUp: boolean; // QU (CV >= PV)
  doneDown: boolean; // QD (CV <= 0)
  prevCU: boolean;
  prevCD: boolean;
}

export type LadderContactKind = 'NO' | 'NC' | 'P_TRIG' | 'N_TRIG';
export type LadderCoilKind = 'COIL' | 'NEG_COIL' | 'SET' | 'RESET';

export type LadderConditionNode =
  | {
      kind: 'contact';
      id: string;
      contactType: LadderContactKind;
      operand: string; // Boolean address (%IX0.0, %MX0.0, %QX0.0, T1.Q, C1.QU)
    }
  | {
      kind: 'timer';
      id: string;
      timerType: 'TON' | 'TOF' | 'TP';
      timerId: string;
      presetS: number;
    }
  | {
      kind: 'counter';
      id: string;
      counterType: 'CTU' | 'CTD' | 'CTUD';
      counterId: string;
      presetValue: number;
      resetOperand?: string;
    }
  | {
      kind: 'series';
      id: string;
      items: LadderConditionNode[];
    }
  | {
      kind: 'parallel';
      id: string;
      branches: LadderConditionNode[];
    };

export interface LadderCoilAction {
  id: string;
  coilType: LadderCoilKind;
  operand: string; // Target %QX or %MX address
}

export interface LadderRung {
  id: string;
  order: number;
  comment: string;
  condition: LadderConditionNode;
  coils: LadderCoilAction[];
}

export interface LadderProgram {
  id: string;
  name: string;
  rungs: LadderRung[];
}

export interface PLCDiagnostics {
  scanCount: number;
  scanIntervalS: number;
  lastScanTimeS: number;
  lastExecDurationUs: number; // Virtual deterministic instruction count proxy (µs simulated label)
  rungCount: number;
  activeInputCount: number;
  activeOutputCount: number;
  lastError: string | null;
}

export interface LadderValidationIssue {
  severity: 'error' | 'warning';
  rungId?: string;
  code: string;
  message: string;
}

export interface LadderRungEvalTrace {
  rungId: string;
  powerOut: boolean;
  nodePowerMap: Record<string, boolean>;
  writtenOutputs: Array<{ operand: string; coilType: LadderCoilKind; value: boolean }>;
}

const VALID_PLC_MODE_TRANSITIONS: Record<PLCMode, PLCMode[]> = {
  STOP: ['RUN', 'FAULT'],
  RUN: ['STOP', 'PAUSE', 'FAULT'],
  PAUSE: ['RUN', 'STOP', 'FAULT'],
  FAULT: ['STOP'], // Requires explicit STOP reset before RUN
};

export function canTransitionPlcMode(from: PLCMode, to: PLCMode): boolean {
  if (from === to) return true;
  return VALID_PLC_MODE_TRANSITIONS[from].includes(to);
}
