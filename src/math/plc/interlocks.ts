/**
 * Educational Industrial Permissives, Fault Latches & Operational Interlocks
 * Pure TypeScript — explicitly distinguishes simulated educational interlocks
 * from certified hardware safety PLCs / Category-3/SIL emergency-stop relays.
 */

export interface CellInterlockInputs {
  eStopHealthy: boolean; // Simulated E-Stop NC healthy = true (false triggers shutdown latch)
  guardDoorClosed: boolean;
  plcRunMode: boolean;
  conveyorJamActive: boolean;
  workstationFaultActive: boolean;
  stationReady: boolean;
  upstreamComplete: boolean;
  requiredMaterialPresent: boolean;
  manualModeActive: boolean;
  explicitOverridePermitted: boolean;
  resetPressed: boolean;
}

export interface CellInterlockStatus {
  shutdownLatched: boolean;
  faultLatched: boolean;
  cellPermissive: boolean;
  conveyorStartPermitted: boolean;
  sortingGatePermitted: boolean;
  workstationStartPermitted: boolean;
  assemblyPermitted: boolean;
  downstreamTransferPermitted: boolean;
  activeBlocks: string[];
  disclaimer: string;
}

export interface InterlockLatchMemory {
  shutdownLatched: boolean;
  faultLatched: boolean;
}

export function evaluateCellInterlocks(
  inputs: CellInterlockInputs,
  latch: InterlockLatchMemory
): CellInterlockStatus {
  const blocks: string[] = [];

  // Trip latches cleanly
  if (!inputs.eStopHealthy) {
    latch.shutdownLatched = true;
    blocks.push('Virtual Emergency-Stop Activated');
  }
  if (inputs.conveyorJamActive) {
    latch.faultLatched = true;
    blocks.push('Conveyor Jam Detected');
  }
  if (inputs.workstationFaultActive) {
    latch.faultLatched = true;
    blocks.push('Workstation Hardware Fault Active');
  }
  if (!inputs.guardDoorClosed) {
    blocks.push('Cell Guard Door Open');
  }

  // Require explicit operator Reset with healthy field conditions before clearing latches
  const canClearReset =
    inputs.resetPressed &&
    inputs.eStopHealthy &&
    inputs.guardDoorClosed &&
    !inputs.conveyorJamActive &&
    !inputs.workstationFaultActive;

  if (canClearReset) {
    latch.shutdownLatched = false;
    latch.faultLatched = false;
  }

  const cellPermissive =
    inputs.plcRunMode &&
    inputs.eStopHealthy &&
    inputs.guardDoorClosed &&
    !latch.shutdownLatched &&
    !latch.faultLatched;

  const conveyorStartPermitted =
    (cellPermissive || (inputs.manualModeActive && inputs.explicitOverridePermitted && inputs.eStopHealthy)) &&
    !inputs.conveyorJamActive;

  const sortingGatePermitted = cellPermissive && !inputs.workstationFaultActive;
  const workstationStartPermitted = cellPermissive && inputs.stationReady;
  const assemblyPermitted = workstationStartPermitted && inputs.requiredMaterialPresent;
  const downstreamTransferPermitted = cellPermissive && inputs.upstreamComplete;

  return {
    shutdownLatched: latch.shutdownLatched,
    faultLatched: latch.faultLatched,
    cellPermissive,
    conveyorStartPermitted,
    sortingGatePermitted,
    workstationStartPermitted,
    assemblyPermitted,
    downstreamTransferPermitted,
    activeBlocks: blocks,
    disclaimer:
      'Educational operational interlocks only — simulated software latches do NOT replace physical dual-channel safety relays or certified safety PLCs.',
  };
}
