/**
 * Explicit Adapter Connecting Virtual PLC Controllers to Smart Factory Simulation
 * Enforces deterministic command ownership & arbitration without circular factory dependencies:
 * - When PLC Authority is enabled: PLC outputs (%QX0.0..%QX0.7, %QW0) own conveyor drives,
 *   reverse direction, sorting gate routing, and workstation permissives; Factory equipment telemetry
 *   drives PLC inputs (%IX0.2 jam, %IX0.3 entry, %IX0.4 exit, %IX0.5 ready, %IX0.6 complete, %IW0/%IW1).
 * - Factory faults raise centralized industrial alarms preserving alarm history across recovery.
 */

import {
  FactorySimulationState,
  injectFactoryFault,
  recoverAllFactoryFaults,
  stepFactorySimulation,
} from '../factorySimulation';
import { executePlcScanCycle, stepPlcByDt, VirtualPlcController } from './plcRuntime';

/** Reads actual factory sensors, stations & inspection signals into virtual PLC input tables. */
export function syncFactoryInputsToPlc(
  factory: FactorySimulationState,
  plc: VirtualPlcController
): void {
  const c0 = factory.conveyors[0];
  const anyJam = factory.conveyors.some((c) => c.state === 'jammed' || c.sensors.some((s) => s.kind === 'jam' && s.triggered));
  const anyEntry = factory.conveyors.some((c) => c.sensors.some((s) => s.kind === 'entry' && s.triggered));
  const anyExit = factory.conveyors.some((c) => c.sensors.some((s) => s.kind === 'exit' && s.triggered));
  const anyPart = factory.materials.some((m) => m.status === 'moving' || m.status === 'inspecting' || m.status === 'holding');
  const allStationsHealthy = factory.workstations.every((w) => w.state !== 'fault' && w.state !== 'maintenance');
  const anyCompletedRecently = factory.jobs.some((j) => j.status === 'completed');
  const latestInsp = factory.inspectionLogs[factory.inspectionLogs.length - 1];

  plc.simInputBools['%IX0.2'] = anyJam;
  plc.simInputBools['%IX0.3'] = anyEntry || anyPart;
  plc.simInputBools['%IX0.4'] = anyExit;
  plc.simInputBools['%IX0.5'] = allStationsHealthy;
  plc.simInputBools['%IX0.6'] = anyCompletedRecently || factory.workstations.some((w) => w.completedOps > 0);
  plc.simInputBools['%IX1.0'] = latestInsp ? latestInsp.visionDetectedColor === 'red' : false;

  // Analog sensor feed mapping
  if (c0) {
    plc.simAnalogRaw['%IW0'] = ((c0.speedMps - 0.1) / 1.4) * 10;
    const isMoving = c0.state === 'running' && c0.direction !== 'stopped';
    plc.simAnalogRaw['%IW1'] = anyJam ? 18.8 : isMoving ? 8.5 + factory.materials.length * 0.6 : 4.2;
  }

  // Synchronize active Factory Faults cleanly into Industrial Alarm Manager
  const activeSrc = new Set(factory.activeFaults.map((f) => f.id));
  for (const fault of factory.activeFaults) {
    plc.alarms.raiseAlarm({
      source: fault.id,
      severity: fault.severity === 'critical' ? 'critical' : fault.severity === 'major' ? 'major' : 'warning',
      description: fault.description,
      timeS: factory.simTimeS,
    });
  }
  for (const alm of plc.alarms.records) {
    if (alm.source.startsWith('FLT-') && !activeSrc.has(alm.source) && alm.state !== 'cleared') {
      plc.alarms.clearAlarmsForSource(alm.source, factory.simTimeS);
    }
  }
}

/** Applies permitted PLC outputs to actual factory equipment under explicit command ownership. */
export function applyPlcOutputsToFactory(
  plc: VirtualPlcController,
  factory: FactorySimulationState,
  plcAuthorityActive: boolean
): void {
  if (!plcAuthorityActive) return;

  // If PLC STOPPED, PAUSED, or FAULTED -> hold conveyor motion safely
  const convRun = plc.mode === 'RUN' && Boolean(plc.outputImage['%QX0.0']) && plc.interlockStatus.conveyorStartPermitted;
  const convRev = plc.mode === 'RUN' && Boolean(plc.outputImage['%QX0.1']) && plc.interlockStatus.conveyorStartPermitted;
  const sortRejectBranch = plc.mode === 'RUN' && Boolean(plc.outputImage['%QX0.2']) && plc.interlockStatus.sortingGatePermitted;
  const targetSpeedAO = plc.analogEng['%QW0'];

  for (const c of factory.conveyors) {
    if (c.state === 'jammed') {
      c.direction = 'stopped';
      continue;
    }
    if (convRev) {
      c.state = 'running';
      c.direction = 'reverse';
    } else if (convRun) {
      c.state = 'running';
      c.direction = 'forward';
    } else {
      c.state = 'stopped';
      c.direction = 'stopped';
    }
    if (Number.isFinite(targetSpeedAO) && targetSpeedAO >= 0.1 && targetSpeedAO <= 1.8) {
      c.speedMps = targetSpeedAO;
    }
    c.branchGateMode = sortRejectBranch ? 'reject-branch' : 'default';
  }

  // PLC Gripper output reflects onto workstation visual gripper state when idle/custom controlled
  if (plc.outputImage['%QX0.5']) {
    const asmWs = factory.workstations.find((w) => w.id === 'ws-asm');
    if (asmWs && asmWs.state === 'executing') {
      asmWs.gripperClosed = true;
    }
  }
}

/**
 * Single Shared-Clock Coupled Simulation Step:
 * Runs PLC scan cycle cleanly inside the same dt & simTimeS as stepFactorySimulation.
 */
export function stepCoupledFactoryAndPlc(
  factory: FactorySimulationState,
  plc: VirtualPlcController,
  dt: number,
  plcAuthorityActive = true
): void {
  syncFactoryInputsToPlc(factory, plc);
  if (plc.scanIntervalS <= dt + 1e-6) {
    stepPlcByDt(plc, dt, factory.simTimeS);
  } else {
    executePlcScanCycle(plc, dt, factory.simTimeS);
  }
  applyPlcOutputsToFactory(plc, factory, plcAuthorityActive);

  // Only advance physical factory belts/ops if conveyors or stations aren't held by E-Stop / Stop
  stepFactorySimulation(factory, dt);
  syncFactoryInputsToPlc(factory, plc);
}

/** Executes the Feature M demonstration jam-and-recovery lifecycle deterministically. */
export function runJamAndRecoveryDemonstrationStep(
  factory: FactorySimulationState,
  plc: VirtualPlcController,
  action: 'inject-jam' | 'acknowledge' | 'recover'
): void {
  if (action === 'inject-jam') {
    injectFactoryFault(factory, 'conveyor-jam', factory.conveyors[0]?.id);
    syncFactoryInputsToPlc(factory, plc);
    executePlcScanCycle(plc, plc.scanIntervalS, factory.simTimeS);
    applyPlcOutputsToFactory(plc, factory, true);
  } else if (action === 'acknowledge') {
    plc.alarms.acknowledgeAll(factory.simTimeS);
  } else if (action === 'recover') {
    recoverAllFactoryFaults(factory);
    plc.simInputBools['%IX1.2'] = true;
    syncFactoryInputsToPlc(factory, plc);
    executePlcScanCycle(plc, plc.scanIntervalS, factory.simTimeS);
    plc.simInputBools['%IX1.2'] = false;
    plc.simInputBools['%IX0.0'] = true; // Re-pulse Start PB to resume Auto Seal-In cleanly
    executePlcScanCycle(plc, plc.scanIntervalS, factory.simTimeS);
    plc.simInputBools['%IX0.0'] = false;
    applyPlcOutputsToFactory(plc, factory, true);
  }
}
