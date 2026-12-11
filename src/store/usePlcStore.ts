/**
 * Zustand Store for Educational Industrial PLC & Automation Studio (Milestone 13)
 * Shares the Factory Studio deterministic clock when running in coupled mode.
 */

import { create } from 'zustand';
import type { FunctionBlockType } from '../math/plc/functionBlocks';
import type { RobotInstructionKind } from '../math/plc/robotProgram';
import type {
  IoChannelConfig,
  IoDirection,
  LadderCoilKind,
  LadderContactKind,
  LadderProgram,
  LadderRung,
  PLCMode,
} from '../math/plc/types';
import {
  applyPlcOutputsToFactory,
  runJamAndRecoveryDemonstrationStep,
  stepCoupledFactoryAndPlc,
  syncFactoryInputsToPlc,
} from '../simulation/plc/factoryAdapter';
import {
  createVirtualPlc,
  executePlcScanCycle,
  transitionVirtualPlcMode,
  VirtualPlcController,
} from '../simulation/plc/plcRuntime';
import { stepRobotInterpreter } from '../math/plc/robotProgram';
import { validateLadderProgram } from '../math/plc/ladder';
import { registerFactoryPlcPreStepHook, useFactoryStore } from './useFactoryStore';

export type PlcSubTab =
  | 'ladder'
  | 'fbd'
  | 'io'
  | 'sfc'
  | 'robot'
  | 'hmi'
  | 'alarms';

interface PlcStoreState {
  activeSubTab: PlcSubTab;
  plc: VirtualPlcController;
  plcVersion: number;
  plcAuthorityEnabled: boolean;
  selectedRungId: string;
  selectedNodeId: string | null;
  statusBanner: string | null;

  setActiveSubTab: (tab: PlcSubTab) => void;
  setPlcAuthorityEnabled: (enabled: boolean) => void;
  clearStatusBanner: () => void;

  // Controller Lifecycle & Deterministic Scan Actions
  setPlcMode: (mode: PLCMode) => void;
  stepPlcScanOnce: (dt?: number) => void;
  stepFactoryWithPlcOnce: (dt?: number) => void;

  // HMI Pushbuttons & Mode Controls
  pressHmiStart: () => void;
  pressHmiStop: () => void;
  toggleHmiEStop: () => void;
  toggleGuardDoor: () => void;
  pressHmiReset: () => void;
  setHmiAutoMode: (auto: boolean, explicitOverride?: boolean) => void;
  triggerSignatureDemoStart: () => void;
  triggerSignatureJamFault: () => void;
  acknowledgeAndRecoverJam: () => void;

  // I/O Configuration & Forcing
  toggleForceIoBool: (channelId: string, forced: boolean, val?: boolean) => void;
  setAnalogRawValue: (channelId: string, rawVal: number, forced?: boolean) => void;
  addIoChannel: (address: string, name: string, direction: IoDirection) => void;

  // Ladder Editor Editing, Branching & Persistence
  selectRung: (rungId: string, nodeId?: string | null) => void;
  addLadderRung: (comment?: string) => void;
  deleteLadderRung: (rungId: string) => void;
  moveLadderRung: (rungId: string, dir: -1 | 1) => void;
  insertContactInRung: (rungId: string, contactType: LadderContactKind, operand: string) => void;
  insertParallelBranchContact: (rungId: string, operand: string) => void;
  insertTimerInRung: (rungId: string, timerType: 'TON' | 'TOF' | 'TP', timerId: string, presetS: number) => void;
  insertCounterInRung: (rungId: string, counterType: 'CTU' | 'CTD' | 'CTUD', counterId: string, presetVal: number) => void;
  updateRungCoil: (rungId: string, coilType: LadderCoilKind, operand: string) => void;
  exportLadderProgramJSON: () => string;
  importLadderProgramJSON: (raw: string) => { ok: boolean; error?: string };

  // Function Block Editor
  addFbdBlock: (type: FunctionBlockType, label: string, outAddr?: string) => void;
  connectFbdBlocks: (fromId: string, toId: string, toPin: 1 | 2 | 3) => void;

  // Robot Program Editor & Debugger
  addRobotInstruction: (op: RobotInstructionKind, operand?: string) => void;
  stepRobotProgramOnce: () => void;
  resetRobotProgram: () => void;

  // Alarms
  acknowledgeAlarm: (alarmId: string) => void;
  acknowledgeAllAlarms: () => void;
}

const initialPlc = createVirtualPlc();

export const usePlcStore = create<PlcStoreState>((set, get) => ({
  activeSubTab: 'ladder',
  plc: initialPlc,
  plcVersion: 0,
  plcAuthorityEnabled: false,
  selectedRungId: initialPlc.program.rungs[0]?.id ?? '',
  selectedNodeId: null,
  statusBanner: null,

  setActiveSubTab: (tab) => set({ activeSubTab: tab }),
  setPlcAuthorityEnabled: (enabled) => set({ plcAuthorityEnabled: enabled }),
  clearStatusBanner: () => set({ statusBanner: null }),

  setPlcMode: (mode) =>
    set((s) => {
      const fState = useFactoryStore.getState();
      const ok = transitionVirtualPlcMode(s.plc, mode, fState.sim.simTimeS);
      if (ok && s.plcAuthorityEnabled) {
        applyPlcOutputsToFactory(s.plc, fState.sim, true);
        useFactoryStore.setState({ simVersion: fState.simVersion + 1 });
      }
      return {
        plcVersion: s.plcVersion + 1,
        statusBanner: ok ? `PLC switched to ${mode}.` : `Invalid mode transition ${s.plc.mode} -> ${mode}.`,
      };
    }),

  stepPlcScanOnce: (dt) =>
    set((s) => {
      const fState = useFactoryStore.getState();
      syncFactoryInputsToPlc(fState.sim, s.plc);
      executePlcScanCycle(s.plc, dt ?? s.plc.scanIntervalS, fState.sim.simTimeS);
      if (s.plcAuthorityEnabled) {
        applyPlcOutputsToFactory(s.plc, fState.sim, true);
        useFactoryStore.setState({ simVersion: fState.simVersion + 1 });
      }
      return { plcVersion: s.plcVersion + 1 };
    }),

  stepFactoryWithPlcOnce: (dt = 0.2) =>
    set((s) => {
      const fState = useFactoryStore.getState();
      stepCoupledFactoryAndPlc(fState.sim, s.plc, dt, s.plcAuthorityEnabled);
      useFactoryStore.setState({
        simVersion: fState.simVersion + 1,
        playing: fState.sim.status === 'completed' ? false : fState.playing,
      });
      return { plcVersion: s.plcVersion + 1 };
    }),

  pressHmiStart: () =>
    set((s) => {
      const fState = useFactoryStore.getState();
      if (s.plc.mode !== 'RUN') transitionVirtualPlcMode(s.plc, 'RUN', fState.sim.simTimeS);
      s.plc.simInputBools['%IX0.1'] = true;
      s.plc.simInputBools['%IX0.0'] = true;
      syncFactoryInputsToPlc(fState.sim, s.plc);
      executePlcScanCycle(s.plc, s.plc.scanIntervalS, fState.sim.simTimeS);
      s.plc.simInputBools['%IX0.0'] = false; // Momentary PB release after seal-in latched
      executePlcScanCycle(s.plc, s.plc.scanIntervalS, fState.sim.simTimeS);
      if (true) {
        applyPlcOutputsToFactory(s.plc, fState.sim, true);
        useFactoryStore.setState({ simVersion: fState.simVersion + 1 });
      }
      return {
        plcVersion: s.plcVersion + 1,
        plcAuthorityEnabled: true,
        statusBanner: s.plc.interlockStatus.cellPermissive
          ? 'HMI Start: Auto latch engaged (%MX0.0) & Conveyor Run active.'
          : `HMI Start blocked by interlock: ${s.plc.interlockStatus.activeBlocks.join(', ')}`,
      };
    }),

  pressHmiStop: () =>
    set((s) => {
      const fState = useFactoryStore.getState();
      s.plc.simInputBools['%IX0.1'] = false;
      executePlcScanCycle(s.plc, s.plc.scanIntervalS, fState.sim.simTimeS);
      s.plc.simInputBools['%IX0.1'] = true;
      if (s.plcAuthorityEnabled) {
        applyPlcOutputsToFactory(s.plc, fState.sim, true);
        useFactoryStore.setState({ playing: false, simVersion: fState.simVersion + 1 });
      }
      return { plcVersion: s.plcVersion + 1, statusBanner: 'HMI Stop pressed: Seal-in dropped safely.' };
    }),

  toggleHmiEStop: () =>
    set((s) => {
      const fState = useFactoryStore.getState();
      const nextHealthy = !s.plc.simInputBools['%IX1.1'];
      s.plc.simInputBools['%IX1.1'] = nextHealthy;
      syncFactoryInputsToPlc(fState.sim, s.plc);
      executePlcScanCycle(s.plc, s.plc.scanIntervalS, fState.sim.simTimeS);
      if (!nextHealthy && s.plcAuthorityEnabled) {
        applyPlcOutputsToFactory(s.plc, fState.sim, true);
        useFactoryStore.setState({ playing: false, simVersion: fState.simVersion + 1 });
      }
      return {
        plcVersion: s.plcVersion + 1,
        statusBanner: nextHealthy
          ? 'Simulated E-Stop released (press Reset PB before restarting).'
          : 'SIMULATED E-STOP ACTIVE: Conveyor & stations latched off.',
      };
    }),

  toggleGuardDoor: () =>
    set((s) => {
      const fState = useFactoryStore.getState();
      const nextClosed = !s.plc.simInputBools['%IX0.7'];
      s.plc.simInputBools['%IX0.7'] = nextClosed;
      executePlcScanCycle(s.plc, s.plc.scanIntervalS, fState.sim.simTimeS);
      if (s.plcAuthorityEnabled) {
        applyPlcOutputsToFactory(s.plc, fState.sim, true);
        useFactoryStore.setState({ simVersion: fState.simVersion + 1 });
      }
      return { plcVersion: s.plcVersion + 1 };
    }),

  pressHmiReset: () =>
    set((s) => {
      const fState = useFactoryStore.getState();
      if (s.plc.mode === 'FAULT') transitionVirtualPlcMode(s.plc, 'STOP', fState.sim.simTimeS);
      if (s.plc.mode === 'STOP') transitionVirtualPlcMode(s.plc, 'RUN', fState.sim.simTimeS);
      runJamAndRecoveryDemonstrationStep(fState.sim, s.plc, 'acknowledge');
      runJamAndRecoveryDemonstrationStep(fState.sim, s.plc, 'recover');
      useFactoryStore.setState({ simVersion: fState.simVersion + 1 });
      return { plcVersion: s.plcVersion + 1, statusBanner: 'Fault latches reset & production ready.' };
    }),

  setHmiAutoMode: (auto, explicitOverride = false) =>
    set((s) => {
      s.plc.hmiAutoMode = auto;
      s.plc.explicitManualOverride = !auto && explicitOverride;
      const fState = useFactoryStore.getState();
      executePlcScanCycle(s.plc, s.plc.scanIntervalS, fState.sim.simTimeS);
      return { plcVersion: s.plcVersion + 1 };
    }),

  triggerSignatureDemoStart: () =>
    set((s) => {
      useFactoryStore.getState().loadTemplate('smart-factory-line');
      const fState = useFactoryStore.getState();
      s.plc.mode = 'RUN';
      s.plc.simInputBools['%IX1.1'] = true;
      s.plc.simInputBools['%IX0.7'] = true;
      s.plc.simInputBools['%IX0.1'] = true;
      s.plc.simInputBools['%IX0.0'] = true;
      syncFactoryInputsToPlc(fState.sim, s.plc);
      executePlcScanCycle(s.plc, s.plc.scanIntervalS, fState.sim.simTimeS);
      s.plc.simInputBools['%IX0.0'] = false;
      executePlcScanCycle(s.plc, s.plc.scanIntervalS, fState.sim.simTimeS);
      applyPlcOutputsToFactory(s.plc, fState.sim, true);
      useFactoryStore.setState({ playing: true, simVersion: fState.simVersion + 1 });
      return {
        plcVersion: s.plcVersion + 1,
        plcAuthorityEnabled: true,
        statusBanner: 'Signature Scenario Active: PLC-Controlled Automated Sorting & Assembly Cell.',
      };
    }),

  triggerSignatureJamFault: () =>
    set((s) => {
      const fState = useFactoryStore.getState();
      runJamAndRecoveryDemonstrationStep(fState.sim, s.plc, 'inject-jam');
      useFactoryStore.setState({ playing: false, simVersion: fState.simVersion + 1 });
      return {
        plcVersion: s.plcVersion + 1,
        statusBanner: 'Conveyor Jam detected by PLC! Interlock stopped belt & raised Alarm.',
      };
    }),

  acknowledgeAndRecoverJam: () =>
    set((s) => {
      const fState = useFactoryStore.getState();
      runJamAndRecoveryDemonstrationStep(fState.sim, s.plc, 'acknowledge');
      runJamAndRecoveryDemonstrationStep(fState.sim, s.plc, 'recover');
      useFactoryStore.setState({ playing: true, simVersion: fState.simVersion + 1 });
      return {
        plcVersion: s.plcVersion + 1,
        statusBanner: 'Jam acknowledged & recovered; line safely resumed.',
      };
    }),

  toggleForceIoBool: (channelId, forced, val) =>
    set((s) => {
      s.plc.ioChannels = s.plc.ioChannels.map((ch) =>
        ch.id === channelId
          ? {
              ...ch,
              forced,
              forcedBoolValue: val !== undefined ? val : ch.forcedBoolValue,
            }
          : ch
      );
      const fState = useFactoryStore.getState();
      executePlcScanCycle(s.plc, s.plc.scanIntervalS, fState.sim.simTimeS);
      return { plcVersion: s.plcVersion + 1 };
    }),

  setAnalogRawValue: (channelId, rawVal, forced) =>
    set((s) => {
      const ch = s.plc.ioChannels.find((c) => c.id === channelId);
      if (ch) {
        if (forced !== undefined) ch.forced = forced;
        ch.forcedNumericValue = rawVal;
        s.plc.simAnalogRaw[ch.address] = rawVal;
      }
      const fState = useFactoryStore.getState();
      executePlcScanCycle(s.plc, s.plc.scanIntervalS, fState.sim.simTimeS);
      return { plcVersion: s.plcVersion + 1 };
    }),

  addIoChannel: (address, name, direction) =>
    set((s) => {
      const id = `io-custom-${s.plc.ioChannels.length + 1}`;
      const newCh: IoChannelConfig = {
        id,
        address: address.trim() || `%MX0.${s.plc.ioChannels.length}`,
        name: name.trim() || `Signal_${s.plc.ioChannels.length + 1}`,
        direction,
        forced: false,
        forcedBoolValue: false,
        forcedNumericValue: direction === 'AI' ? 5.0 : 0,
        ...(direction === 'AI' || direction === 'AO'
          ? { analogStandard: '0-10V' as const, rawMin: 0, rawMax: 10, engMin: 0, engMax: 100, unit: '%' }
          : {}),
      };
      s.plc.ioChannels = [...s.plc.ioChannels, newCh];
      s.plc.validationIssues = validateLadderProgram(s.plc.program, s.plc.ioChannels);
      return { plcVersion: s.plcVersion + 1, statusBanner: `Added I/O ${newCh.address} (${newCh.name}).` };
    }),

  selectRung: (rungId, nodeId = null) => set({ selectedRungId: rungId, selectedNodeId: nodeId }),

  addLadderRung: (comment) =>
    set((s) => {
      const n = s.plc.program.rungs.length + 1;
      const newRung: LadderRung = {
        id: `rung-${n}-${Date.now().toString(36).slice(-3)}`,
        order: n,
        comment: comment ?? `User Rung ${n}`,
        condition: {
          kind: 'series',
          id: `r${n}-ser`,
          items: [{ kind: 'contact', id: `r${n}-c1`, contactType: 'NO', operand: '%IX0.0' }],
        },
        coils: [{ id: `r${n}-coil`, coilType: 'COIL', operand: `%MX0.${n + 2}` }],
      };
      s.plc.program = { ...s.plc.program, rungs: [...s.plc.program.rungs, newRung] };
      s.plc.validationIssues = validateLadderProgram(s.plc.program, s.plc.ioChannels);
      return { selectedRungId: newRung.id, plcVersion: s.plcVersion + 1 };
    }),

  deleteLadderRung: (rungId) =>
    set((s) => {
      const rem = s.plc.program.rungs
        .filter((r) => r.id !== rungId)
        .map((r, i) => ({ ...r, order: i + 1 }));
      s.plc.program = { ...s.plc.program, rungs: rem };
      s.plc.validationIssues = validateLadderProgram(s.plc.program, s.plc.ioChannels);
      return {
        selectedRungId: rem[0]?.id ?? '',
        plcVersion: s.plcVersion + 1,
      };
    }),

  moveLadderRung: (rungId, dir) =>
    set((s) => {
      const list = [...s.plc.program.rungs].sort((a, b) => a.order - b.order);
      const idx = list.findIndex((r) => r.id === rungId);
      const target = idx + dir;
      if (idx < 0 || target < 0 || target >= list.length) return s;
      const tmp = list[idx];
      list[idx] = list[target];
      list[target] = tmp;
      const reordered = list.map((r, i) => ({ ...r, order: i + 1 }));
      s.plc.program = { ...s.plc.program, rungs: reordered };
      return { plcVersion: s.plcVersion + 1 };
    }),

  insertContactInRung: (rungId, contactType, operand) =>
    set((s) => {
      const rungs = s.plc.program.rungs.map((r) => {
        if (r.id !== rungId) return r;
        const nid = `${r.id}-ct-${Date.now().toString(36).slice(-3)}`;
        const newNode = { kind: 'contact' as const, id: nid, contactType, operand };
        if (r.condition.kind === 'series') {
          return { ...r, condition: { ...r.condition, items: [...r.condition.items, newNode] } };
        }
        return {
          ...r,
          condition: { kind: 'series' as const, id: `${r.id}-ser`, items: [r.condition, newNode] },
        };
      });
      s.plc.program = { ...s.plc.program, rungs };
      s.plc.validationIssues = validateLadderProgram(s.plc.program, s.plc.ioChannels);
      return { plcVersion: s.plcVersion + 1 };
    }),

  insertParallelBranchContact: (rungId, operand) =>
    set((s) => {
      const rungs = s.plc.program.rungs.map((r) => {
        if (r.id !== rungId) return r;
        const nid = `${r.id}-par-${Date.now().toString(36).slice(-3)}`;
        const newLeaf = { kind: 'contact' as const, id: nid, contactType: 'NO' as const, operand };
        if (r.condition.kind === 'parallel') {
          return { ...r, condition: { ...r.condition, branches: [...r.condition.branches, newLeaf] } };
        }
        return {
          ...r,
          condition: {
            kind: 'parallel' as const,
            id: `${r.id}-or`,
            branches: [r.condition, newLeaf],
          },
        };
      });
      s.plc.program = { ...s.plc.program, rungs };
      s.plc.validationIssues = validateLadderProgram(s.plc.program, s.plc.ioChannels);
      return { plcVersion: s.plcVersion + 1 };
    }),

  insertTimerInRung: (rungId, timerType, timerId, presetS) =>
    set((s) => {
      const rungs = s.plc.program.rungs.map((r) => {
        if (r.id !== rungId) return r;
        const nid = `${r.id}-tm-${Date.now().toString(36).slice(-3)}`;
        const tNode = { kind: 'timer' as const, id: nid, timerType, timerId, presetS };
        if (r.condition.kind === 'series') {
          return { ...r, condition: { ...r.condition, items: [...r.condition.items, tNode] } };
        }
        return {
          ...r,
          condition: { kind: 'series' as const, id: `${r.id}-ser`, items: [r.condition, tNode] },
        };
      });
      s.plc.program = { ...s.plc.program, rungs };
      s.plc.validationIssues = validateLadderProgram(s.plc.program, s.plc.ioChannels);
      return { plcVersion: s.plcVersion + 1 };
    }),

  insertCounterInRung: (rungId, counterType, counterId, presetValue) =>
    set((s) => {
      const rungs = s.plc.program.rungs.map((r) => {
        if (r.id !== rungId) return r;
        const nid = `${r.id}-cnt-${Date.now().toString(36).slice(-3)}`;
        const cNode = { kind: 'counter' as const, id: nid, counterType, counterId, presetValue, resetOperand: '%IX1.2' };
        if (r.condition.kind === 'series') {
          return { ...r, condition: { ...r.condition, items: [...r.condition.items, cNode] } };
        }
        return {
          ...r,
          condition: { kind: 'series' as const, id: `${r.id}-ser`, items: [r.condition, cNode] },
        };
      });
      s.plc.program = { ...s.plc.program, rungs };
      s.plc.validationIssues = validateLadderProgram(s.plc.program, s.plc.ioChannels);
      return { plcVersion: s.plcVersion + 1 };
    }),

  updateRungCoil: (rungId, coilType, operand) =>
    set((s) => {
      const rungs = s.plc.program.rungs.map((r) => {
        if (r.id !== rungId) return r;
        const c0 = r.coils[0];
        const nextCoils = c0
          ? [{ ...c0, coilType, operand }, ...r.coils.slice(1)]
          : [{ id: `${r.id}-c1`, coilType, operand }];
        return { ...r, coils: nextCoils };
      });
      s.plc.program = { ...s.plc.program, rungs };
      s.plc.validationIssues = validateLadderProgram(s.plc.program, s.plc.ioChannels);
      return { plcVersion: s.plcVersion + 1 };
    }),

  exportLadderProgramJSON: () => JSON.stringify(get().plc.program, null, 2),

  importLadderProgramJSON: (raw) => {
    try {
      const parsed = JSON.parse(raw) as Partial<LadderProgram>;
      if (!parsed || typeof parsed !== 'object' || !Array.isArray(parsed.rungs)) {
        return { ok: false, error: 'Malformed Ladder JSON: expected object with rungs array.' };
      }
      const nextProg: LadderProgram = {
        id: typeof parsed.id === 'string' ? parsed.id : 'imported-prog',
        name: typeof parsed.name === 'string' ? parsed.name : 'Imported Ladder Program',
        rungs: parsed.rungs,
      };
      const issues = validateLadderProgram(nextProg, get().plc.ioChannels);
      if (issues.some((i) => i.severity === 'error')) {
        return { ok: false, error: issues[0].message };
      }
      set((s) => {
        s.plc.program = nextProg;
        s.plc.validationIssues = issues;
        return { selectedRungId: nextProg.rungs[0]?.id ?? '', plcVersion: s.plcVersion + 1, statusBanner: `Imported "${nextProg.name}".` };
      });
      return { ok: true };
    } catch (err) {
      return { ok: false, error: err instanceof Error ? err.message : 'Invalid JSON syntax.' };
    }
  },

  addFbdBlock: (type, label, outAddr) =>
    set((s) => {
      const n = s.plc.fbdGraph.blocks.length + 1;
      s.plc.fbdGraph = {
        ...s.plc.fbdGraph,
        blocks: [
          ...s.plc.fbdGraph.blocks,
          {
            id: `b-${n}`,
            type,
            label: label || `${type}_${n}`,
            x: 60 + ((n * 130) % 450),
            y: 120,
            in1Address: '%IX0.3',
            outAddress: outAddr,
            const1: 1.0,
          },
        ],
      };
      return { plcVersion: s.plcVersion + 1 };
    }),

  connectFbdBlocks: (fromId, toId, toPin) =>
    set((s) => {
      s.plc.fbdGraph = {
        ...s.plc.fbdGraph,
        wires: [
          ...s.plc.fbdGraph.wires,
          { id: `w-${s.plc.fbdGraph.wires.length + 1}`, fromBlockId: fromId, toBlockId: toId, toPin },
        ],
      };
      return { plcVersion: s.plcVersion + 1 };
    }),

  addRobotInstruction: (op, operand) =>
    set((s) => {
      const idx = s.plc.robotProgram.length;
      s.plc.robotProgram = [
        ...s.plc.robotProgram,
        {
          id: `r-custom-${idx}`,
          op,
          operand,
          boolValue: true,
          durationS: 0.8,
          delayS: 0.4,
          targetQ: [0, 0.45, -0.65, 0, 0.5, 0],
          targetPoseW: [0.42, -0.15, 0.35],
          comment: `Added ${op}`,
        },
      ];
      return { plcVersion: s.plcVersion + 1 };
    }),

  stepRobotProgramOnce: () =>
    set((s) => {
      stepRobotInterpreter(s.plc.robotInterpreter, s.plc.robotProgram, {
        dt: 0.15,
        plcPermissive: s.plc.interlockStatus.cellPermissive,
        inputs: s.plc.inputSnapshot,
        outputs: s.plc.outputImage,
      });
      return { plcVersion: s.plcVersion + 1 };
    }),

  resetRobotProgram: () =>
    set((s) => {
      s.plc.robotInterpreter.pc = 0;
      s.plc.robotInterpreter.callStack = [];
      s.plc.robotInterpreter.status = 'idle';
      s.plc.robotInterpreter.waitingReason = null;
      s.plc.robotInterpreter.faultReason = null;
      s.plc.robotInterpreter.activeTrajectoryQ = [];
      return { plcVersion: s.plcVersion + 1 };
    }),

  acknowledgeAlarm: (alarmId) =>
    set((s) => {
      s.plc.alarms.acknowledgeAlarm(alarmId, useFactoryStore.getState().sim.simTimeS);
      return { plcVersion: s.plcVersion + 1 };
    }),

  acknowledgeAllAlarms: () =>
    set((s) => {
      s.plc.alarms.acknowledgeAll(useFactoryStore.getState().sim.simTimeS);
      return { plcVersion: s.plcVersion + 1 };
    }),
}));

// Register shared-clock hook so Factory Studio playback runs virtual PLC scans synchronously
registerFactoryPlcPreStepHook((sim, dt) => {
  const st = usePlcStore.getState();
  if (!st.plcAuthorityEnabled) return;
  syncFactoryInputsToPlc(sim, st.plc);
  if (st.plc.scanIntervalS <= dt + 1e-6) {
    executePlcScanCycle(st.plc, dt, sim.simTimeS);
  } else {
    executePlcScanCycle(st.plc, st.plc.scanIntervalS, sim.simTimeS);
  }
  applyPlcOutputsToFactory(st.plc, sim, true);
  usePlcStore.setState({ plcVersion: st.plcVersion + 1 });
});
