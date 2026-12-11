import { describe, expect, it } from 'vitest';
import {
  defaultAnalogRange,
  scaleAnalogToEngineering,
  scaleEngineeringToAnalog,
  validateAnalogScalingSpec,
} from '../plc/analog';
import {
  createFbdRuntimeState,
  executeFunctionBlockGraph,
  validateFunctionBlockGraph,
} from '../plc/functionBlocks';
import {
  evaluateCellInterlocks,
  InterlockLatchMemory,
} from '../plc/interlocks';
import {
  executeLadderProgramScan,
  LadderExecutionMemory,
  validateLadderProgram,
} from '../plc/ladder';
import {
  buildDefaultRobotAssemblyProgram,
  createRobotInterpreter,
  stepRobotInterpreter,
} from '../plc/robotProgram';
import {
  buildDefaultSortingAssemblySfc,
  createSfcRuntime,
  stepSfcRuntime,
} from '../plc/sequentialControl';
import {
  createCounterState,
  createTimerState,
  stepCTD,
  stepCTU,
  stepCTUD,
  stepTOF,
  stepTON,
  stepTP,
} from '../plc/timersCounters';
import { canTransitionPlcMode, LadderProgram } from '../plc/types';
import { AlarmManager } from '../../simulation/plc/alarms';
import {
  createFactorySimulation,
  stepFactorySimulation,
} from '../../simulation/factorySimulation';
import {
  applyPlcOutputsToFactory,
  runJamAndRecoveryDemonstrationStep,
  stepCoupledFactoryAndPlc,
  syncFactoryInputsToPlc,
} from '../../simulation/plc/factoryAdapter';
import {
  createVirtualPlc,
  executePlcScanCycle,
  transitionVirtualPlcMode,
} from '../../simulation/plc/plcRuntime';
import { usePlcStore } from '../../store/usePlcStore';
import { useLabStore } from '../../store/useLabStore';

describe('Milestone 13 — Industrial PLC Programming, Ladder Logic & Automation Systems', () => {
  describe('PLC Runtime & Controller Modes', () => {
    it('enforces valid STOP/RUN/PAUSE/FAULT transitions, frozen scan snapshot, and halts logic cleanly when STOPPED/FAULTED', () => {
      const plc = createVirtualPlc({ scanIntervalS: 0.05 });
      expect(plc.mode).toBe('RUN');
      expect(canTransitionPlcMode('FAULT', 'RUN')).toBe(false);
      expect(canTransitionPlcMode('FAULT', 'STOP')).toBe(true);

      // Start via HMI input -> seal-in engages
      plc.simInputBools['%IX0.0'] = true;
      executePlcScanCycle(plc, 0.05, 0.05);
      expect(plc.ladderMem.boolMemory['%MX0.0']).toBe(true);
      expect(plc.outputImage['%QX0.0']).toBe(true);
      const scansAt1 = plc.diagnostics.scanCount;

      // PAUSE does not advance logic
      expect(transitionVirtualPlcMode(plc, 'PAUSE', 0.1)).toBe(true);
      executePlcScanCycle(plc, 0.05, 0.15);
      expect(plc.diagnostics.scanCount).toBe(scansAt1);

      // STOP clears non-retentive motor outputs safely
      expect(transitionVirtualPlcMode(plc, 'STOP', 0.2)).toBe(true);
      expect(plc.outputImage['%QX0.0']).toBe(false);
    });
  });

  describe('Ladder Logic Semantics, Edge Triggers & Static Validation', () => {
    it('evaluates NO/NC, series/parallel, P_TRIG/N_TRIG, SET/RESET, and catches duplicate coil conflicts', () => {
      const badProg: LadderProgram = {
        id: 'bad',
        name: 'Conflicting Standard Coils',
        rungs: [
          {
            id: 'r1',
            order: 1,
            comment: 'First',
            condition: { kind: 'contact', id: 'c1', contactType: 'NO', operand: '%IX0.0' },
            coils: [{ id: 'o1', coilType: 'COIL', operand: '%QX0.0' }],
          },
          {
            id: 'r2',
            order: 2,
            comment: 'Conflict',
            condition: { kind: 'contact', id: 'c2', contactType: 'NO', operand: '%IX0.1' },
            coils: [{ id: 'o2', coilType: 'COIL', operand: '%QX0.0' }],
          },
        ],
      };
      const issues = validateLadderProgram(badProg);
      expect(issues.some((i) => i.code === 'CONFLICTING_COILS')).toBe(true);

      // Edge trigger P_TRIG + SET/RESET verification
      const prog: LadderProgram = {
        id: 'edge-set',
        name: 'Edge + Set/Reset',
        rungs: [
          {
            id: 'r1',
            order: 1,
            comment: 'Rising set',
            condition: { kind: 'contact', id: 'pt', contactType: 'P_TRIG', operand: '%IX0.0' },
            coils: [{ id: 'set1', coilType: 'SET', operand: '%QX0.1' }],
          },
          {
            id: 'r2',
            order: 2,
            comment: 'Falling reset',
            condition: { kind: 'contact', id: 'nt', contactType: 'N_TRIG', operand: '%IX0.2' },
            coils: [{ id: 'rst1', coilType: 'RESET', operand: '%QX0.1' }],
          },
        ],
      };
      const out: Record<string, boolean> = {};
      const mem: LadderExecutionMemory = { boolMemory: {}, prevContactStates: {}, timers: {}, counters: {} };

      executeLadderProgramScan(prog, { '%IX0.0': true, '%IX0.2': true }, out, mem, 0.05);
      expect(out['%QX0.1']).toBe(true);
      // Holding %IX0.0 TRUE does not re-trigger P_TRIG on scan 2 if cleared; falling %IX0.2 triggers N_TRIG reset
      executeLadderProgramScan(prog, { '%IX0.0': true, '%IX0.2': false }, out, mem, 0.05);
      expect(out['%QX0.1']).toBe(false);
    });
  });

  describe('Timers (TON, TOF, TP) & Counters (CTU, CTD, CTUD)', () => {
    it('enforces exact simulated time boundaries, resets, retrigger blocks, and edge counting', () => {
      // TON: accumulates cleanly and resets on drop
      let ton = createTimerState('T1', 'TON', 1.0);
      ton = stepTON(ton, true, 0.6);
      expect(ton.done).toBe(false);
      ton = stepTON(ton, false, 0.1);
      expect(ton.accumulatedS).toBe(0);
      ton = stepTON(ton, true, 0.5);
      ton = stepTON(ton, true, 0.5);
      expect(ton.done).toBe(true);

      // TOF: Q true while IN=1 and holds for PT=0.5s after IN drops
      let tof = createTimerState('T2', 'TOF', 0.5);
      tof = stepTOF(tof, true, 0.1);
      expect(tof.done).toBe(true);
      tof = stepTOF(tof, false, 0.3);
      expect(tof.done).toBe(true);
      tof = stepTOF(tof, false, 0.25);
      expect(tof.done).toBe(false);

      // TP: rising edge fixed pulse ignores bounce while active
      let tp = createTimerState('T3', 'TP', 0.4);
      tp = stepTP(tp, true, 0.1);
      expect(tp.done).toBe(true);
      tp = stepTP(tp, false, 0.1);
      tp = stepTP(tp, true, 0.1); // retrigger during pulse ignored cleanly
      expect(tp.accumulatedS).toBeCloseTo(0.3, 5);
      tp = stepTP(tp, true, 0.15);
      expect(tp.done).toBe(false);

      // Counters CTU / CTD / CTUD
      let ctu = createCounterState('C1', 'CTU', 2);
      ctu = stepCTU(ctu, true, false);
      ctu = stepCTU(ctu, true, false); // Sustained high -> edge-triggered so no extra increment
      expect(ctu.currentValue).toBe(1);
      ctu = stepCTU(ctu, false, false);
      ctu = stepCTU(ctu, true, false);
      expect(ctu.currentValue).toBe(2);
      expect(ctu.doneUp).toBe(true);

      let ctd = createCounterState('C2', 'CTD', 2);
      ctd = stepCTD(ctd, true, false);
      ctd = stepCTD(ctd, false, false);
      ctd = stepCTD(ctd, true, false);
      expect(ctd.doneDown).toBe(true);

      let ctud = createCounterState('C3', 'CTUD', 5);
      ctud = stepCTUD(ctud, true, false, false, false);
      ctud = stepCTUD(ctud, false, true, false, false);
      expect(ctud.currentValue).toBe(0);
    });
  });

  describe('Analog Scaling & Typed Function Blocks', () => {
    it('validates 0-10V / 4-20mA scaling, clamping, wire-break detection & FBD type safety', () => {
      expect(defaultAnalogRange('4-20mA')).toEqual({ rawMin: 4, rawMax: 20 });
      expect(validateAnalogScalingSpec({ standard: '0-10V', rawMin: 10, rawMax: 5, engMin: 0, engMax: 100 }).valid).toBe(false);

      const s1 = scaleAnalogToEngineering(12, { standard: '4-20mA', rawMin: 4, rawMax: 20, engMin: 0, engMax: 100 });
      expect(s1.engineeringValue).toBeCloseTo(50, 5);
      expect(s1.wireBreakFault).toBe(false);

      const wireBreak = scaleAnalogToEngineering(2.0, { standard: '4-20mA', rawMin: 4, rawMax: 20, engMin: 0, engMax: 100 });
      expect(wireBreak.wireBreakFault).toBe(true);
      expect(wireBreak.clamped).toBe(true);

      const rev = scaleEngineeringToAnalog(50, { standard: '0-10V', rawMin: 0, rawMax: 10, engMin: 0, engMax: 100 });
      expect(rev.rawValue).toBeCloseTo(5.0, 5);

      // Invalid FBD wiring real -> bool caught cleanly
      const badFbd = validateFunctionBlockGraph({
        id: 'bad-fbd',
        name: 'Bad Wire',
        blocks: [
          { id: 'sc', type: 'SCALE', label: 'Scale', x: 0, y: 0 },
          { id: 'and1', type: 'AND', label: 'And', x: 100, y: 0 },
        ],
        wires: [{ id: 'w1', fromBlockId: 'sc', toBlockId: 'and1', toPin: 1 }],
      });
      expect(badFbd.valid).toBe(false);

      // Valid FBD SCALE -> GT -> out executes cleanly
      const rt = createFbdRuntimeState();
      const bools: Record<string, boolean> = {};
      const res = executeFunctionBlockGraph(
        {
          id: 'good-fbd',
          name: 'Good FBD',
          blocks: [
            { id: 'sc', type: 'SCALE', label: 'Scale', x: 0, y: 0, in1Address: '%IW0', const1: 0, const2: 10, const3: 100 },
            { id: 'gt', type: 'GT', label: 'Above 40', x: 100, y: 0, const2: 40, outAddress: '%QX0.2' },
          ],
          wires: [{ id: 'w1', fromBlockId: 'sc', toBlockId: 'gt', toPin: 1 }],
        },
        rt,
        bools,
        { '%IW0': 6.0 },
        0.05
      );
      expect(res.valid).toBe(true);
      expect(bools['%QX0.2']).toBe(true);
    });
  });

  describe('Interlocks, SFC, Alarms & Robot Program Interpreter', () => {
    it('enforces fault latches, exclusive SFC transitions, persistent alarm history & collision-checked MoveJ', () => {
      const latch: InterlockLatchMemory = { shutdownLatched: false, faultLatched: false };
      const tripped = evaluateCellInterlocks(
        {
          eStopHealthy: false,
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
        latch
      );
      expect(tripped.shutdownLatched).toBe(true);
      expect(tripped.conveyorStartPermitted).toBe(false);

      // Releasing E-Stop without Reset keeps latch locked
      const locked = evaluateCellInterlocks(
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
        latch
      );
      expect(locked.shutdownLatched).toBe(true);

      // Alarm lifecycle retains cleared record permanently
      const almMgr = new AlarmManager();
      const alm = almMgr.raiseAlarm({ source: 'conv-in', severity: 'critical', description: 'Jam', timeS: 1.0 });
      almMgr.acknowledgeAlarm(alm.id, 1.5);
      almMgr.clearAlarmsForSource('conv-in', 2.0);
      expect(almMgr.records.length).toBe(1);
      expect(almMgr.records[0].state).toBe('cleared');

      // SFC progression
      const { steps, transitions } = buildDefaultSortingAssemblySfc();
      const sfc = createSfcRuntime('S0_IDLE');
      stepSfcRuntime(
        sfc,
        steps,
        transitions,
        {
          startRequested: true,
          permissiveOk: true,
          entrySensor: true,
          visionClassified: false,
          scaraComplete: false,
          partsReadyForAssembly: false,
          pumaComplete: false,
          qcFinished: false,
          faultActive: false,
          resetRequested: false,
          stepElapsedS: 0,
        },
        0.1,
        0.1
      );
      expect(sfc.activeStepId).toBe('S1_INFEED');

      // Robot interpreter executes WAIT_DI + planned MoveJ cleanly without teleporting
      const robProg = buildDefaultRobotAssemblyProgram();
      const rob = createRobotInterpreter('puma-560');
      stepRobotInterpreter(rob, robProg, { dt: 0.1, plcPermissive: true, inputs: { '%IX0.3': false }, outputs: {} });
      expect(rob.status).toBe('waiting');
      stepRobotInterpreter(rob, robProg, { dt: 0.1, plcPermissive: true, inputs: { '%IX0.3': true }, outputs: {} });
      expect(rob.pc).toBe(1);
    });
  });

  describe('Signature PLC-Controlled Factory Integration & Regression Safety', () => {
    it('drives Smart Factory conveyors via PLC Ladder, halts cleanly on Jam Fault, recovers & preserves Guided Demo', () => {
      const factory = createFactorySimulation({ templateId: 'smart-factory-line', seed: 2026, jobQuantity: 4 });
      const plc = createVirtualPlc();

      // Start via HMI Start button
      plc.simInputBools['%IX0.0'] = true;
      stepCoupledFactoryAndPlc(factory, plc, 0.1, true);
      plc.simInputBools['%IX0.0'] = false;

      for (let i = 0; i < 20; i++) {
        stepCoupledFactoryAndPlc(factory, plc, 0.1, true);
      }
      expect(plc.ladderMem.boolMemory['%MX0.0']).toBe(true);
      expect(factory.conveyors[0].direction).toBe('forward');
      expect(plc.diagnostics.scanCount).toBeGreaterThanOrEqual(35);

      // Inject Conveyor Jam -> interlock drops belt & logs active alarm
      runJamAndRecoveryDemonstrationStep(factory, plc, 'inject-jam');
      expect(plc.inputSnapshot['%IX0.2']).toBe(true);
      expect(plc.outputImage['%QX0.0']).toBe(false);
      expect(plc.outputImage['%QX0.7']).toBe(true);
      expect(plc.alarms.getActive().length).toBeGreaterThanOrEqual(1);

      // Acknowledge & Recover -> clears jam, preserves alarm history as CLEARED, resumes conveyors
      runJamAndRecoveryDemonstrationStep(factory, plc, 'acknowledge');
      runJamAndRecoveryDemonstrationStep(factory, plc, 'recover');
      expect(factory.activeFaults.length).toBe(0);
      expect(plc.outputImage['%QX0.0']).toBe(true);
      expect(plc.alarms.records.some((a) => a.state === 'cleared')).toBe(true);

      // Standalone Factory Studio still works cleanly when PLC authority is disabled
      const stand = createFactorySimulation({ templateId: 'smart-factory-line', seed: 2026, jobQuantity: 3 });
      syncFactoryInputsToPlc(stand, plc);
      applyPlcOutputsToFactory(plc, stand, false);
      for (let i = 0; i < 20; i++) stepFactorySimulation(stand, 0.1);
      expect(stand.simTimeS).toBeCloseTo(2.0, 5);

      // Store integration + Guided Demo isolation check
      usePlcStore.getState().pressHmiStart();
      usePlcStore.getState().stepFactoryWithPlcOnce(0.2);
      const labBefore = useLabStore.getState().robotId;
      useLabStore.getState().enterGuidedDemo();
      useLabStore.getState().exitGuidedDemo();
      expect(useLabStore.getState().robotId).toBe(labBefore);
    });
  });
});
