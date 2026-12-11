/**
 * Industrial Factory Fault Models, Severity Classification & Recovery Rules
 * Pure TypeScript — deterministic fault state & safe recovery actions.
 */

export type FactoryFaultType =
  | 'conveyor-jam'
  | 'workstation-fault'
  | 'collision-warning'
  | 'sensor-failure'
  | 'rejected-component'
  | 'material-shortage'
  | 'comm-loss';

export type FaultSeverity = 'warning' | 'major' | 'critical';
export type FaultResolutionStatus = 'active' | 'recovering' | 'resolved';

export interface FactoryFaultRecord {
  id: string;
  type: FactoryFaultType;
  affectedEntityId: string;
  affectedEntityName: string;
  occurredAtS: number;
  resolvedAtS: number | null;
  severity: FaultSeverity;
  recoveryRequirement: string;
  resolutionStatus: FaultResolutionStatus;
  description: string;
}

export function buildFaultTemplate(
  id: string,
  type: FactoryFaultType,
  entityId: string,
  entityName: string,
  timeS: number
): FactoryFaultRecord {
  const catalog: Record<
    FactoryFaultType,
    { severity: FaultSeverity; recoveryRequirement: string; description: string }
  > = {
    'conveyor-jam': {
      severity: 'critical',
      recoveryRequirement: 'Stop affected belt, clear jammed part spacing, and resume motor drive.',
      description: `Conveyor "${entityName}" stopped due to photo-eye jam detection.`,
    },
    'workstation-fault': {
      severity: 'critical',
      recoveryRequirement: 'Hold active op safely, return arm to home, reset servo drive, reassign queued jobs.',
      description: `Workstation "${entityName}" entered FAULT state (servo/drive interlock).`,
    },
    'collision-warning': {
      severity: 'critical',
      recoveryRequirement: 'Halt robot trajectory before obstacle interference and re-validate workspace.',
      description: `Arm proximity/collision guard tripped on "${entityName}".`,
    },
    'sensor-failure': {
      severity: 'major',
      recoveryRequirement: 'Hold automated vision sorting until sensor calibration check recovers.',
      description: `Inspection/photo-eye sensor "${entityName}" lost valid signal.`,
    },
    'rejected-component': {
      severity: 'warning',
      recoveryRequirement: 'Divert unit to Reject/Rework bin and log quality defect.',
      description: `Quality gate flagged defective component at "${entityName}".`,
    },
    'material-shortage': {
      severity: 'major',
      recoveryRequirement: 'Replenish raw material hopper / infeed buffer to unblock waiting jobs.',
      description: `Material buffer exhausted at "${entityName}"; downstream jobs blocked.`,
    },
    'comm-loss': {
      severity: 'critical',
      recoveryRequirement: 'Pause remote dispatching until simulated cell controller heartbeat restores.',
      description: `Simulated controller link timeout affecting "${entityName}".`,
    },
  };

  const info = catalog[type];
  return {
    id,
    type,
    affectedEntityId: entityId,
    affectedEntityName: entityName,
    occurredAtS: timeS,
    resolvedAtS: null,
    severity: info.severity,
    recoveryRequirement: info.recoveryRequirement,
    resolutionStatus: 'active',
    description: info.description,
  };
}
