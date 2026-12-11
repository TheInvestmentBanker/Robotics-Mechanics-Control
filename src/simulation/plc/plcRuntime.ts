/**
 * Deterministic Virtual PLC Controller Runtime & Explicit 7-Step Scan Cycle
 * Pure TypeScript — independent of React, Zustand, Three.js, or wall-clock timers.
 *
 * Explicit 7-Step Virtual Scan Order:
 *  1. Read physical/simulated inputs & apply explicit forced-input table -> frozen input snapshot.
 *  2. Execute Ladder Logic rungs deterministically in ascending order.
 *  3. Update internal memory (%MX), Edge Detectors, Timers (TON/TOF/TP), Counters (CTU/CTD/CTUD).
 *  4. Execute attached Function-Block Diagram (FBD) & Sequential Function Chart (SFC).
 *  5. Resolve permitted output image (gating actuators under operational interlocks).
 *  6. Step Robot Program Interpreter respecting PLC permissive latches.
 *  7. Record deterministic virtual diagnostics & advance scan clock.
 */

import { scaleAnalogToEngineering } from '../../math/plc/analog';
import {
  createFbdRuntimeState,
  executeFunctionBlockGraph,
  FbdRuntimeState,
  FunctionBlockGraph,
} from '../../math/plc/functionBlocks';
import {
  CellInterlockStatus,
  evaluateCellInterlocks,
  InterlockLatchMemory,
} from '../../math/plc/interlocks';
import {
  executeLadderProgramScan,
  LadderExecutionMemory,
  validateLadderProgram,
} from '../../math/plc/ladder';
import {
  buildDefaultRobotAssemblyProgram,
  createRobotInterpreter,
  RobotInterpreterState,
  RobotProgramInstruction,
  stepRobotInterpreter,
} from '../../math/plc/robotProgram';
import {
  buildDefaultSortingAssemblySfc,
  createSfcRuntime,
  SFCContextSignals,
  SFCRuntime,
  SFCStep,
  SFCTransition,
  stepSfcRuntime,
} from '../../math/plc/sequentialControl';
import {
  canTransitionPlcMode,
  IoChannelConfig,
  LadderProgram,
  LadderRungEvalTrace,
  LadderValidationIssue,
  PLCDiagnostics,
  PLCMode,
} from '../../math/plc/types';
import { AlarmManager } from './alarms';

export interface VirtualPlcController {
  id: string;
  name: string;
  mode: PLCMode;
  hmiAutoMode: boolean;
  explicitManualOverride: boolean;
  scanIntervalS: number;
  accumScanTimeS: number;

  ioChannels: IoChannelConfig[];
  simInputBools: Record<string, boolean>; // Live field equipment values BEFORE forcing
  inputSnapshot: Record<string, boolean>; // Frozen per-scan snapshot (forced overrides field)
  outputImage: Record<string, boolean>; // Resolved %QX values
  simAnalogRaw: Record<string, number>; // Simulated raw 0-10V / 4-20mA
  analogEng: Record<string, number>; // Scaled engineering units

  program: LadderProgram;
  validationIssues: LadderValidationIssue[];
  lastRungTraces: LadderRungEvalTrace[];
  ladderMem: LadderExecutionMemory;

  fbdGraph: FunctionBlockGraph;
  fbdRuntime: FbdRuntimeState;

  sfcSteps: SFCStep[];
  sfcTransitions: SFCTransition[];
  sfcRuntime: SFCRuntime;

  robotProgram: RobotProgramInstruction[];
  robotInterpreter: RobotInterpreterState;

  interlockLatch: InterlockLatchMemory;
  interlockStatus: CellInterlockStatus;
  alarms: AlarmManager;

  diagnostics: PLCDiagnostics;
  executionLog: Array<{ timeS: number; scan: number; message: string }>;
}

export function buildDefaultPlcIoChannels(): IoChannelConfig[] {
  return [
    { id: 'io-di0', address: '%IX0.0', name: 'Start_PB', direction: 'DI', forced: false, forcedBoolValue: false, forcedNumericValue: 0, equipmentBinding: 'HMI Start Button' },
    { id: 'io-di1', address: '%IX0.1', name: 'Stop_PB_NC', direction: 'DI', forced: false, forcedBoolValue: true, forcedNumericValue: 0, equipmentBinding: 'HMI Stop Button (NC)' },
    { id: 'io-di2', address: '%IX0.2', name: 'Conveyor_Jam_Sensor', direction: 'DI', forced: false, forcedBoolValue: false, forcedNumericValue: 0, equipmentBinding: 'conv-in Jam Photo-Eye' },
    { id: 'io-di3', address: '%IX0.3', name: 'Entry_Part_Sensor', direction: 'DI', forced: false, forcedBoolValue: false, forcedNumericValue: 0, equipmentBinding: 'conv-in Entry Sensor' },
    { id: 'io-di4', address: '%IX0.4', name: 'Exit_Sensor', direction: 'DI', forced: false, forcedBoolValue: false, forcedNumericValue: 0, equipmentBinding: 'conv-in Exit Sensor' },
    { id: 'io-di5', address: '%IX0.5', name: 'Workstation_Ready', direction: 'DI', forced: false, forcedBoolValue: true, forcedNumericValue: 0, equipmentBinding: 'ws-sort & ws-asm Ready' },
    { id: 'io-di6', address: '%IX0.6', name: 'Robot_Op_Complete', direction: 'DI', forced: false, forcedBoolValue: false, forcedNumericValue: 0, equipmentBinding: 'Robot Cycle Feedback' },
    { id: 'io-di7', address: '%IX0.7', name: 'Guard_Door_Closed', direction: 'DI', forced: false, forcedBoolValue: true, forcedNumericValue: 0, equipmentBinding: 'Cell Light Curtain / Door' },
    { id: 'io-di8', address: '%IX1.0', name: 'Vision_Color_Red', direction: 'DI', forced: false, forcedBoolValue: false, forcedNumericValue: 0, equipmentBinding: 'Vision Classification' },
    { id: 'io-di9', address: '%IX1.1', name: 'EStop_Healthy_NC', direction: 'DI', forced: false, forcedBoolValue: true, forcedNumericValue: 0, equipmentBinding: 'Simulated E-Stop Mushroom' },
    { id: 'io-di10', address: '%IX1.2', name: 'Fault_Reset_PB', direction: 'DI', forced: false, forcedBoolValue: false, forcedNumericValue: 0, equipmentBinding: 'HMI Reset PB' },

    { id: 'io-do0', address: '%QX0.0', name: 'Conveyor_Run_Cmd', direction: 'DO', forced: false, forcedBoolValue: false, forcedNumericValue: 0, equipmentBinding: 'conv-in / conv-mid Run' },
    { id: 'io-do1', address: '%QX0.1', name: 'Conveyor_Rev_Cmd', direction: 'DO', forced: false, forcedBoolValue: false, forcedNumericValue: 0, equipmentBinding: 'conv-in Reverse Drive' },
    { id: 'io-do2', address: '%QX0.2', name: 'Sort_Gate_Reject', direction: 'DO', forced: false, forcedBoolValue: false, forcedNumericValue: 0, equipmentBinding: 'Diverter Sort Gate' },
    { id: 'io-do3', address: '%QX0.3', name: 'SCARA_Sort_Req', direction: 'DO', forced: false, forcedBoolValue: false, forcedNumericValue: 0, equipmentBinding: 'ws-sort Start Task' },
    { id: 'io-do4', address: '%QX0.4', name: 'PUMA_Assemble_Req', direction: 'DO', forced: false, forcedBoolValue: false, forcedNumericValue: 0, equipmentBinding: 'ws-asm Start Task' },
    { id: 'io-do5', address: '%QX0.5', name: 'Gripper_Close_Cmd', direction: 'DO', forced: false, forcedBoolValue: false, forcedNumericValue: 0, equipmentBinding: 'Workstation Gripper' },
    { id: 'io-do6', address: '%QX0.6', name: 'Stack_Green_Run', direction: 'DO', forced: false, forcedBoolValue: false, forcedNumericValue: 0, equipmentBinding: 'HMI Stack Light Green' },
    { id: 'io-do7', address: '%QX0.7', name: 'Stack_Red_Alarm', direction: 'DO', forced: false, forcedBoolValue: false, forcedNumericValue: 0, equipmentBinding: 'HMI Alarm Horn / Lamp' },

    { id: 'io-ai0', address: '%IW0', name: 'Belt_Speed_Pot_V', direction: 'AI', forced: false, forcedBoolValue: false, forcedNumericValue: 5.5, analogStandard: '0-10V', rawMin: 0, rawMax: 10, engMin: 0.1, engMax: 1.5, unit: 'm/s', equipmentBinding: 'Conveyor Target Speed' },
    { id: 'io-ai1', address: '%IW1', name: 'Drive_Current_mA', direction: 'AI', forced: false, forcedBoolValue: false, forcedNumericValue: 8.2, analogStandard: '4-20mA', rawMin: 4, rawMax: 20, engMin: 0, engMax: 15, unit: 'A', equipmentBinding: 'Conveyor Motor Load' },
    { id: 'io-ao0', address: '%QW0', name: 'Conveyor_Speed_AO', direction: 'AO', forced: false, forcedBoolValue: false, forcedNumericValue: 0.55, analogStandard: '0-10V', rawMin: 0, rawMax: 10, engMin: 0.1, engMax: 1.5, unit: 'm/s', equipmentBinding: 'Belt VFD Setpoint' },

    { id: 'io-mx0', address: '%MX0.0', name: 'Auto_Seal_In', direction: 'MEM', forced: false, forcedBoolValue: false, forcedNumericValue: 0, equipmentBinding: 'Internal Auto Latch' },
    { id: 'io-mx1', address: '%MX0.1', name: 'Cycle_Count_Done', direction: 'MEM', forced: false, forcedBoolValue: false, forcedNumericValue: 0, equipmentBinding: 'Counter C1 Done Bit' },
    { id: 'io-mx2', address: '%MX0.2', name: 'FBD_Permissive', direction: 'MEM', forced: false, forcedBoolValue: false, forcedNumericValue: 0, equipmentBinding: 'FBD Safety Gate Bit' },
  ];
}

export function buildSignatureCellPlcProgram(): LadderProgram {
  return {
    id: 'prog-smart-cell',
    name: 'Automated Sorting & Assembly Cell PLC Logic',
    rungs: [
      {
        id: 'rung-1',
        order: 1,
        comment: 'Start / Stop Seal-In Latch gated by Simulated E-Stop (%IX1.1) & No Jam (%IX0.2)',
        condition: {
          kind: 'series',
          id: 'r1-ser',
          items: [
            {
              kind: 'parallel',
              id: 'r1-seal',
              branches: [
                { kind: 'contact', id: 'r1-start', contactType: 'NO', operand: '%IX0.0' },
                { kind: 'contact', id: 'r1-latch', contactType: 'NO', operand: '%MX0.0' },
              ],
            },
            { kind: 'contact', id: 'r1-stop', contactType: 'NO', operand: '%IX0.1' },
            { kind: 'contact', id: 'r1-estop', contactType: 'NO', operand: '%IX1.1' },
            { kind: 'contact', id: 'r1-door', contactType: 'NO', operand: '%IX0.7' },
            { kind: 'contact', id: 'r1-nojam', contactType: 'NC', operand: '%IX0.2' },
          ],
        },
        coils: [
          { id: 'r1-c1', coilType: 'COIL', operand: '%MX0.0' },
          { id: 'r1-c2', coilType: 'COIL', operand: '%QX0.6' },
        ],
      },
      {
        id: 'rung-2',
        order: 2,
        comment: 'Run Input Conveyor (%QX0.0) when Auto Latch active and NOT Reverse (%QX0.1)',
        condition: {
          kind: 'series',
          id: 'r2-ser',
          items: [
            { kind: 'contact', id: 'r2-auto', contactType: 'NO', operand: '%MX0.0' },
            { kind: 'contact', id: 'r2-notrev', contactType: 'NC', operand: '%QX0.1' },
          ],
        },
        coils: [{ id: 'r2-c1', coilType: 'COIL', operand: '%QX0.0' }],
      },
      {
        id: 'rung-3',
        order: 3,
        comment: 'Entry Sensor (%IX0.3) starts TON T1 (0.4s) & Requests SCARA Sorter (%QX0.3)',
        condition: {
          kind: 'series',
          id: 'r3-ser',
          items: [
            { kind: 'contact', id: 'r3-auto', contactType: 'NO', operand: '%MX0.0' },
            { kind: 'contact', id: 'r3-entry', contactType: 'NO', operand: '%IX0.3' },
            { kind: 'timer', id: 'r3-t1', timerType: 'TON', timerId: 'T1', presetS: 0.4 },
          ],
        },
        coils: [{ id: 'r3-c1', coilType: 'COIL', operand: '%QX0.3' }],
      },
      {
        id: 'rung-4',
        order: 4,
        comment: 'Station Ready (%IX0.5) & Upstream Complete (%IX0.6) trigger PUMA Assemble (%QX0.4)',
        condition: {
          kind: 'series',
          id: 'r4-ser',
          items: [
            { kind: 'contact', id: 'r4-auto', contactType: 'NO', operand: '%MX0.0' },
            { kind: 'contact', id: 'r4-ready', contactType: 'NO', operand: '%IX0.5' },
            { kind: 'contact', id: 'r4-done', contactType: 'NO', operand: '%IX0.6' },
          ],
        },
        coils: [
          { id: 'r4-c1', coilType: 'COIL', operand: '%QX0.4' },
          { id: 'r4-c2', coilType: 'COIL', operand: '%QX0.5' },
        ],
      },
      {
        id: 'rung-5',
        order: 5,
        comment: 'Count Completed Cycles via CTU C1 on Rising Edge (%IX0.6) with Reset (%IX1.2)',
        condition: {
          kind: 'series',
          id: 'r5-ser',
          items: [
            { kind: 'contact', id: 'r5-edge', contactType: 'P_TRIG', operand: '%IX0.6' },
            { kind: 'counter', id: 'r5-ctu', counterType: 'CTU', counterId: 'C1', presetValue: 6, resetOperand: '%IX1.2' },
          ],
        },
        coils: [{ id: 'r5-c1', coilType: 'COIL', operand: '%MX0.1' }],
      },
      {
        id: 'rung-6',
        order: 6,
        comment: 'Alarm Indicator (%QX0.7) latches on Jam (%IX0.2) or E-Stop Fault (%IX1.1 NC)',
        condition: {
          kind: 'parallel',
          id: 'r6-par',
          branches: [
            { kind: 'contact', id: 'r6-jam', contactType: 'NO', operand: '%IX0.2' },
            { kind: 'contact', id: 'r6-estop', contactType: 'NC', operand: '%IX1.1' },
            { kind: 'contact', id: 'r6-door', contactType: 'NC', operand: '%IX0.7' },
          ],
        },
        coils: [{ id: 'r6-c1', coilType: 'COIL', operand: '%QX0.7' }],
      },
    ],
  };
}

export function buildDefaultFbdGraph(): FunctionBlockGraph {
  return {
    id: 'fbd-cell-supervision',
    name: 'Speed Scaling & Permissive Gate FBD',
    blocks: [
      { id: 'b-scale', type: 'SCALE', label: 'Scale 0-10V Speed', x: 50, y: 50, in1Address: '%IW0', outAddress: '%QW0', const1: 0, const2: 10, const3: 1.5 },
      { id: 'b-gt', type: 'GT', label: 'Speed > 0.2 m/s', x: 230, y: 50, const2: 0.2 },
      { id: 'b-and', type: 'AND', label: 'Auto & Safe', x: 400, y: 60, in1Address: '%MX0.0', in2Address: '%IX1.1', outAddress: '%MX0.2' },
    ],
    wires: [{ id: 'w-1', fromBlockId: 'b-scale', toBlockId: 'b-gt', toPin: 1 }],
  };
}

export function createVirtualPlc(params?: { id?: string; name?: string; scanIntervalS?: number }): VirtualPlcController {
  const ioChannels = buildDefaultPlcIoChannels();
  const program = buildSignatureCellPlcProgram();
  const sfc = buildDefaultSortingAssemblySfc();
  const alarms = new AlarmManager();

  const simInputBools: Record<string, boolean> = {
    '%IX0.1': true,
    '%IX0.5': true,
    '%IX0.7': true,
    '%IX1.1': true,
  };
  const simAnalogRaw: Record<string, number> = {
    '%IW0': 5.5,
    '%IW1': 8.2,
  };

  return {
    id: params?.id ?? 'plc-cell-1',
    name: params?.name ?? 'Smart Cell PLC Controller #1',
    mode: 'RUN',
    hmiAutoMode: true,
    explicitManualOverride: false,
    scanIntervalS: params?.scanIntervalS ?? 0.05,
    accumScanTimeS: 0,
    ioChannels,
    simInputBools,
    inputSnapshot: { ...simInputBools },
    outputImage: {},
    simAnalogRaw,
    analogEng: { '%IW0': 0.55, '%IW1': 4.2, '%QW0': 0.55 },
    program,
    validationIssues: validateLadderProgram(program, ioChannels),
    lastRungTraces: [],
    ladderMem: {
      boolMemory: {},
      prevContactStates: {},
      timers: {},
      counters: {},
    },
    fbdGraph: buildDefaultFbdGraph(),
    fbdRuntime: createFbdRuntimeState(),
    sfcSteps: sfc.steps,
    sfcTransitions: sfc.transitions,
    sfcRuntime: createSfcRuntime('S0_IDLE'),
    robotProgram: buildDefaultRobotAssemblyProgram(),
    robotInterpreter: createRobotInterpreter('puma-560'),
    interlockLatch: { shutdownLatched: false, faultLatched: false },
    interlockStatus: evaluateCellInterlocks(
      {
        eStopHealthy: true,
        guardDoorClosed: true,
        plcRunMode: true,
        conveyorJamActive: false,
        workstationFaultActive: false,
        stationReady: true,
        upstreamComplete: true,
        requiredMaterialPresent: true,
        manualModeActive: false,
        explicitOverridePermitted: false,
        resetPressed: false,
      },
      { shutdownLatched: false, faultLatched: false }
    ),
    alarms,
    diagnostics: {
      scanCount: 0,
      scanIntervalS: params?.scanIntervalS ?? 0.05,
      lastScanTimeS: 0,
      lastExecDurationUs: 0,
      rungCount: program.rungs.length,
      activeInputCount: ioChannels.filter((c) => c.direction === 'DI' || c.direction === 'AI').length,
      activeOutputCount: ioChannels.filter((c) => c.direction === 'DO' || c.direction === 'AO').length,
      lastError: null,
    },
    executionLog: [],
  };
}

export function transitionVirtualPlcMode(plc: VirtualPlcController, nextMode: PLCMode, simTimeS: number): boolean {
  if (!canTransitionPlcMode(plc.mode, nextMode)) return false;
  plc.mode = nextMode;
  if (nextMode === 'STOP' || nextMode === 'FAULT') {
    // Safety principle: STOPPED / FAULTED PLC clears non-retentive output actuators cleanly
    for (const k of Object.keys(plc.outputImage)) {
      plc.outputImage[k] = k === '%QX0.7' && nextMode === 'FAULT';
    }
    plc.ladderMem.boolMemory['%MX0.0'] = false;
  }
  plc.executionLog.push({ timeS: simTimeS, scan: plc.diagnostics.scanCount, message: `PLC mode -> ${nextMode}` });
  if (plc.executionLog.length > 80) plc.executionLog.shift();
  return true;
}

/** Executes one strict 7-step deterministic scan cycle at simulated time simTimeS over interval dt. */
export function executePlcScanCycle(plc: VirtualPlcController, dt: number, simTimeS: number): void {
  // Stopped, paused, or faulted PLC NEVER executes ladder/output logic
  if (plc.mode !== 'RUN') return;

  plc.validationIssues = validateLadderProgram(plc.program, plc.ioChannels);
  const hasErrors = plc.validationIssues.some((i) => i.severity === 'error');
  if (hasErrors) {
    plc.diagnostics.lastError = plc.validationIssues.find((i) => i.severity === 'error')?.message ?? 'Validation error';
    transitionVirtualPlcMode(plc, 'FAULT', simTimeS);
    plc.alarms.raiseAlarm({
      source: plc.id,
      severity: 'critical',
      description: `PLC Program Validation Fault: ${plc.diagnostics.lastError}`,
      timeS: simTimeS,
    });
    return;
  }

  // Step 1: Read field inputs & apply forced-input table into frozen scan snapshot
  const snapshot: Record<string, boolean> = { ...plc.simInputBools };
  for (const ch of plc.ioChannels) {
    if (ch.direction === 'DI') {
      snapshot[ch.address] = ch.forced ? ch.forcedBoolValue : Boolean(plc.simInputBools[ch.address]);
    } else if (ch.direction === 'AI') {
      const raw = ch.forced ? ch.forcedNumericValue : (plc.simAnalogRaw[ch.address] ?? 0);
      const scaled = scaleAnalogToEngineering(raw, {
        standard: ch.analogStandard ?? '0-10V',
        rawMin: ch.rawMin ?? 0,
        rawMax: ch.rawMax ?? 10,
        engMin: ch.engMin ?? 0,
        engMax: ch.engMax ?? 100,
      });
      if (scaled.valid) {
        plc.analogEng[ch.address] = scaled.engineeringValue;
        if (scaled.wireBreakFault) {
          plc.alarms.raiseAlarm({
            source: ch.address,
            severity: 'major',
            description: `4-20mA wire-break fault on ${ch.name} (${raw.toFixed(1)} mA < 3.6 mA).`,
            timeS: simTimeS,
          });
        }
      }
    }
  }
  plc.inputSnapshot = snapshot;

  // Evaluate operational interlocks cleanly
  plc.interlockStatus = evaluateCellInterlocks(
    {
      eStopHealthy: Boolean(snapshot['%IX1.1']),
      guardDoorClosed: Boolean(snapshot['%IX0.7']),
      plcRunMode: true,
      conveyorJamActive: Boolean(snapshot['%IX0.2']),
      workstationFaultActive: !Boolean(snapshot['%IX0.5']) && Boolean(plc.alarms.getActive().length > 0),
      stationReady: Boolean(snapshot['%IX0.5']),
      upstreamComplete: Boolean(snapshot['%IX0.6']) || plc.ladderMem.boolMemory['%MX0.0'],
      requiredMaterialPresent: Boolean(snapshot['%IX0.3']) || Boolean(plc.ladderMem.boolMemory['%MX0.0']),
      manualModeActive: !plc.hmiAutoMode,
      explicitOverridePermitted: plc.explicitManualOverride,
      resetPressed: Boolean(snapshot['%IX1.2']),
    },
    plc.interlockLatch
  );

  // Raise alarms automatically for tripped interlocks
  if (!snapshot['%IX1.1']) {
    plc.alarms.raiseAlarm({ source: 'E-STOP', severity: 'critical', description: 'Simulated Emergency Stop activated.', timeS: simTimeS });
  } else {
    plc.alarms.clearAlarmsForSource('E-STOP', simTimeS);
  }
  if (!snapshot['%IX0.7']) {
    plc.alarms.raiseAlarm({ source: 'GUARD-DOOR', severity: 'major', description: 'Safety guard door / light curtain opened.', timeS: simTimeS });
  } else {
    plc.alarms.clearAlarmsForSource('GUARD-DOOR', simTimeS);
  }

  // Step 2 & 3: Execute Ladder Logic rungs deterministically & update internal timers/counters
  plc.lastRungTraces = executeLadderProgramScan(plc.program, snapshot, plc.outputImage, plc.ladderMem, dt);

  // Apply explicit forced outputs if student forced a %QX channel for testing
  for (const ch of plc.ioChannels) {
    if (ch.direction === 'DO' && ch.forced) {
      plc.outputImage[ch.address] = ch.forcedBoolValue;
    }
  }

  // Step 4: Execute Function-Block Graph & SFC on consolidated PLC I/O
  const combinedBool: Record<string, boolean> = {
    ...snapshot,
    ...plc.outputImage,
    ...plc.ladderMem.boolMemory,
  };
  executeFunctionBlockGraph(plc.fbdGraph, plc.fbdRuntime, combinedBool, plc.analogEng, dt);
  for (const [k, v] of Object.entries(combinedBool)) {
    if (k.startsWith('%MX')) plc.ladderMem.boolMemory[k] = v;
  }

  const sfcSignals: SFCContextSignals = {
    startRequested: Boolean(plc.ladderMem.boolMemory['%MX0.0']),
    permissiveOk: plc.interlockStatus.cellPermissive,
    entrySensor: Boolean(snapshot['%IX0.3']),
    visionClassified: Boolean(snapshot['%IX1.0']) || Boolean(snapshot['%IX0.3']),
    scaraComplete: Boolean(snapshot['%IX0.5']),
    partsReadyForAssembly: Boolean(snapshot['%IX0.3']) || Boolean(snapshot['%IX0.6']),
    pumaComplete: Boolean(snapshot['%IX0.6']),
    qcFinished: Boolean(snapshot['%IX0.4']),
    faultActive: plc.interlockStatus.faultLatched || !snapshot['%IX1.1'],
    resetRequested: Boolean(snapshot['%IX1.2']),
    stepElapsedS: plc.sfcRuntime.stepElapsedS,
  };
  stepSfcRuntime(plc.sfcRuntime, plc.sfcSteps, plc.sfcTransitions, sfcSignals, dt, simTimeS);

  // Step 5: Enforce Interlock Gating on Output Image
  if (!plc.interlockStatus.conveyorStartPermitted) {
    plc.outputImage['%QX0.0'] = false;
  }
  if (!plc.interlockStatus.sortingGatePermitted) {
    plc.outputImage['%QX0.2'] = false;
  }
  if (!plc.interlockStatus.workstationStartPermitted) {
    plc.outputImage['%QX0.3'] = false;
    plc.outputImage['%QX0.4'] = false;
  }

  // Step 6: Step Educational Robot Program Interpreter when active
  if (plc.robotInterpreter.status === 'running' || plc.robotInterpreter.status === 'waiting' || plc.robotInterpreter.status === 'paused-interlock') {
    stepRobotInterpreter(plc.robotInterpreter, plc.robotProgram, {
      dt,
      plcPermissive: plc.interlockStatus.cellPermissive,
      inputs: snapshot,
      outputs: plc.outputImage,
    });
  }

  // Step 7: Update Virtual Diagnostics cleanly
  plc.diagnostics.scanCount += 1;
  plc.diagnostics.lastScanTimeS = simTimeS;
  plc.diagnostics.rungCount = plc.program.rungs.length;
  plc.diagnostics.lastExecDurationUs = 45 + plc.program.rungs.length * 14 + plc.fbdGraph.blocks.length * 9;
  plc.diagnostics.activeInputCount = Object.values(snapshot).filter(Boolean).length;
  plc.diagnostics.activeOutputCount = Object.values(plc.outputImage).filter(Boolean).length;
  plc.diagnostics.lastError = null;
}

/** Advances virtual PLC by fixed interval scans inside dt without drift. */
export function stepPlcByDt(plc: VirtualPlcController, dt: number, simTimeS: number): void {
  if (plc.mode !== 'RUN') return;
  plc.accumScanTimeS += Math.max(0, dt);
  const scanDt = Math.max(0.01, plc.scanIntervalS);
  let guard = 0;
  while (plc.accumScanTimeS + 1e-9 >= scanDt && guard < 16) {
    executePlcScanCycle(plc, scanDt, simTimeS);
    plc.accumScanTimeS -= scanDt;
    guard++;
  }
}
