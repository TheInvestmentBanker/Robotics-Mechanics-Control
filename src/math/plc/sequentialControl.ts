/**
 * Sequential Function Chart (SFC) & Deterministic Sequential State Controller
 * Pure TypeScript — enforces exclusive priority transitions unless explicitly configured.
 */

export type SFCStepRole = 'initial' | 'normal' | 'complete' | 'fault';

export interface SFCStep {
  id: string;
  name: string;
  role: SFCStepRole;
  actions: string[]; // Output commands or coil tags active while step active
}

export interface SFCTransition {
  id: string;
  fromStepId: string;
  toStepId: string;
  priority: number; // Lower fires first cleanly on simultaneous guard matches
  conditionLabel: string;
  guard: (ctx: SFCContextSignals) => boolean;
}

export interface SFCContextSignals {
  startRequested: boolean;
  permissiveOk: boolean;
  entrySensor: boolean;
  visionClassified: boolean;
  scaraComplete: boolean;
  partsReadyForAssembly: boolean;
  pumaComplete: boolean;
  qcFinished: boolean;
  faultActive: boolean;
  resetRequested: boolean;
  stepElapsedS: number;
}

export interface SFCRuntime {
  activeStepId: string;
  stepElapsedS: number;
  completedCycles: number;
  history: Array<{ timeS: number; from: string; to: string; transitionId: string; reason: string }>;
}

export function buildDefaultSortingAssemblySfc(): { steps: SFCStep[]; transitions: SFCTransition[] } {
  const steps: SFCStep[] = [
    { id: 'S0_IDLE', name: 'S0: Idle Ready', role: 'initial', actions: ['StackBlue/Idle'] },
    { id: 'S1_INFEED', name: 'S1: Index Conveyor', role: 'normal', actions: ['%QX0.0 ConveyRun'] },
    { id: 'S2_VISION', name: 'S2: Vision Classify', role: 'normal', actions: ['TriggerCameraInspect'] },
    { id: 'S3_SORT', name: 'S3: SCARA Sort', role: 'normal', actions: ['%QX0.3 SortReq', '%QX0.2 GateSelect'] },
    { id: 'S4_ASM', name: 'S4: PUMA Assemble', role: 'normal', actions: ['%QX0.4 AssembleReq', '%QX0.5 GripClose'] },
    { id: 'S5_QC_OUT', name: 'S5: QC & Package', role: 'complete', actions: ['%QX0.6 CycleCountUp'] },
    { id: 'S9_FAULT', name: 'S9: Fault Hold', role: 'fault', actions: ['%QX0.7 AlarmLamp', 'HoldMotors'] },
  ];

  const transitions: SFCTransition[] = [
    // Fault transitions always take priority 1 across active steps cleanly
    ...['S1_INFEED', 'S2_VISION', 'S3_SORT', 'S4_ASM', 'S5_QC_OUT'].map((sid, idx) => ({
      id: `T_FLT_${idx}`,
      fromStepId: sid,
      toStepId: 'S9_FAULT',
      priority: 1,
      conditionLabel: 'Fault / E-Stop',
      guard: (c: SFCContextSignals) => c.faultActive || !c.permissiveOk,
    })),
    {
      id: 'T_FAULT_RESET',
      fromStepId: 'S9_FAULT',
      toStepId: 'S0_IDLE',
      priority: 1,
      conditionLabel: 'Permissive & Reset',
      guard: (c) => !c.faultActive && c.permissiveOk && c.resetRequested,
    },
    {
      id: 'T0_START',
      fromStepId: 'S0_IDLE',
      toStepId: 'S1_INFEED',
      priority: 2,
      conditionLabel: 'Start & Permissive',
      guard: (c) => c.startRequested && c.permissiveOk && !c.faultActive,
    },
    {
      id: 'T1_ENTRY',
      fromStepId: 'S1_INFEED',
      toStepId: 'S2_VISION',
      priority: 2,
      conditionLabel: 'Entry Sensor / Timed',
      guard: (c) => c.entrySensor || c.stepElapsedS >= 1.0,
    },
    {
      id: 'T2_CLASSIFIED',
      fromStepId: 'S2_VISION',
      toStepId: 'S3_SORT',
      priority: 2,
      conditionLabel: 'Vision Done',
      guard: (c) => c.visionClassified || c.stepElapsedS >= 0.9,
    },
    {
      id: 'T3_SORTED',
      fromStepId: 'S3_SORT',
      toStepId: 'S4_ASM',
      priority: 2,
      conditionLabel: 'SCARA Complete & Ready',
      guard: (c) => (c.scaraComplete && c.partsReadyForAssembly) || c.stepElapsedS >= 1.5,
    },
    {
      id: 'T4_ASSEMBLED',
      fromStepId: 'S4_ASM',
      toStepId: 'S5_QC_OUT',
      priority: 2,
      conditionLabel: 'PUMA Assembled',
      guard: (c) => c.pumaComplete || c.stepElapsedS >= 1.6,
    },
    {
      id: 'T5_DONE',
      fromStepId: 'S5_QC_OUT',
      toStepId: 'S0_IDLE',
      priority: 2,
      conditionLabel: 'QC Verified',
      guard: (c) => c.qcFinished || c.stepElapsedS >= 0.8,
    },
  ];

  return { steps, transitions };
}

export function createSfcRuntime(initialStepId = 'S0_IDLE'): SFCRuntime {
  return {
    activeStepId: initialStepId,
    stepElapsedS: 0,
    completedCycles: 0,
    history: [],
  };
}

/** Evaluates at most ONE highest-priority enabled outgoing transition per scan (deterministic, prevents race jumps). */
export function stepSfcRuntime(
  rt: SFCRuntime,
  steps: SFCStep[],
  transitions: SFCTransition[],
  signals: SFCContextSignals,
  dt: number,
  simTimeS: number
): SFCRuntime {
  rt.stepElapsedS += Math.max(0, dt);
  const fullSignals: SFCContextSignals = { ...signals, stepElapsedS: rt.stepElapsedS };

  const outgoing = transitions
    .filter((t) => t.fromStepId === rt.activeStepId)
    .sort((a, b) => a.priority - b.priority || a.id.localeCompare(b.id));

  for (const tr of outgoing) {
    if (tr.guard(fullSignals)) {
      const from = rt.activeStepId;
      rt.activeStepId = tr.toStepId;
      rt.stepElapsedS = 0;
      const toStep = steps.find((s) => s.id === tr.toStepId);
      if (toStep?.role === 'complete') {
        rt.completedCycles += 1;
      }
      rt.history.push({
        timeS: simTimeS,
        from,
        to: tr.toStepId,
        transitionId: tr.id,
        reason: tr.conditionLabel,
      });
      if (rt.history.length > 60) rt.history.shift();
      break;
    }
  }
  return rt;
}
