/**
 * Deterministic Smart Factory Discrete-Event Production Runtime
 * Pure TypeScript — integrates Factory Layout, Workstations, Conveyors,
 * Production Jobs, Scheduling Policies, Vision Quality Inspection, Faults & OEE.
 */

import { computeCameraLookAtWorld, DEFAULT_CAMERA_INTRINSICS } from '../math/camera';
import { renderSyntheticCameraScene, segmentHsvColor } from '../math/imageProcessing';
import { extractConnectedComponents } from '../math/vision';
import { clamp, Vec3 } from '../math/matrix';
import {
  computeFactoryKPIReport,
  FactoryKPIReport,
  FactoryMetricSample,
} from '../math/factory/analytics';
import {
  ConveyorSegment,
  createConveyorsFromLayout,
  evaluateConveyorPoint,
  FactoryMaterialItem,
  stepConveyorNetwork,
} from '../math/factory/conveyor';
import {
  buildFaultTemplate,
  FactoryFaultRecord,
  FactoryFaultType,
} from '../math/factory/faults';
import {
  buildFactoryTemplate,
  FactoryLayout,
  FactoryTemplateId,
} from '../math/factory/layout';
import {
  createProductionJob,
  DEFAULT_PRODUCT_CATALOG,
  ProductOperationTemplate,
  ProductionJob,
  ProductionOperationInstance,
  refreshJobOperationReadiness,
} from '../math/factory/production';
import {
  analyzeFactoryBottleneck,
  BottleneckReport,
  DispatchCandidate,
  findCompatibleWorkstation,
  SchedulingComparisonRow,
  SchedulingPolicy,
  sortDispatchCandidates,
} from '../math/factory/scheduling';
import {
  compileWorkflowToOperations,
  FactoryWorkflowGraph,
} from '../math/factory/workflow';
import {
  createWorkstationsFromLayout,
  planWorkstationTaskMotion,
  RobotWorkstation,
  stepWorkstationKinematics,
  transitionWorkstationState,
} from '../math/factory/workstation';
import {
  DeterministicEventQueue,
  DiscreteFactoryEvent,
  FactoryEventType,
} from './eventQueue';
import { createSeededPrng, SeededPrng } from './seedPrng';

const MAX_EVENTS_PER_STEP = 128;

export interface QualityInspectionLog {
  timeS: number;
  materialId: string;
  jobId: string;
  visionDetectedColor: string;
  visionDetectedShape: string;
  visionConfidenceOk: boolean;
  syntheticDefectInjected: boolean;
  outcome: 'accepted' | 'rejected' | 'rework';
  defectCategory: string | null;
  inspectionDurationS: number;
}

export interface FactorySimulationConfig {
  templateId?: FactoryTemplateId;
  customLayout?: FactoryLayout;
  seed?: number;
  jobQuantity?: number;
  conveyorSpeedMps?: number;
  stationCycleMultiplier?: number;
  schedulingPolicy?: SchedulingPolicy;
  syntheticDefectRate?: number; // [0..0.6] configurable synthetic defect injection
  materialShortageActive?: boolean;
  commInterrupted?: boolean;
  sensorFailureActive?: boolean;
  customOperations?: ProductOperationTemplate[];
}

export interface FactorySimulationState {
  config: Required<
    Omit<FactorySimulationConfig, 'customLayout' | 'customOperations'>
  > & {
    customOperations?: ProductOperationTemplate[];
  };
  layout: FactoryLayout;
  simTimeS: number;
  stepCount: number;
  workstations: RobotWorkstation[];
  conveyors: ConveyorSegment[];
  materials: FactoryMaterialItem[];
  jobs: ProductionJob[];
  activeFaults: FactoryFaultRecord[];
  faultHistory: FactoryFaultRecord[];
  eventLog: DiscreteFactoryEvent[];
  inspectionLogs: QualityInspectionLog[];
  metricHistory: FactoryMetricSample[];
  acceptedUnits: number;
  rejectedUnits: number;
  reworkUnits: number;
  eventFrequency: Record<string, number>;
  mobileAgvPos: Vec3;
  mobileAgvYaw: number;
  status: 'idle' | 'running' | 'paused' | 'completed' | 'fault-paused';
  kpis: FactoryKPIReport;
  bottleneck: BottleneckReport;
  queue: DeterministicEventQueue;
  prng: SeededPrng;
  nextMaterialNum: number;
  nextFaultNum: number;
  nextLogSeq: number;
  lastSampleTimeS: number;
}

function recordLoggedEvent(
  sim: FactorySimulationState,
  type: FactoryEventType,
  entityId: string,
  detail: string,
  extra?: { jobId?: string; operationId?: string; materialId?: string }
): void {
  const ev: DiscreteFactoryEvent = {
    id: `log-${sim.nextLogSeq}`,
    seq: sim.nextLogSeq++,
    timeS: sim.simTimeS,
    type,
    entityId,
    jobId: extra?.jobId,
    operationId: extra?.operationId,
    materialId: extra?.materialId,
    detail,
    cancelled: false,
  };
  sim.eventLog.push(ev);
  if (sim.eventLog.length > 250) {
    sim.eventLog.splice(0, sim.eventLog.length - 250);
  }
  sim.eventFrequency[type] = (sim.eventFrequency[type] ?? 0) + 1;
}

/** Runs lightweight deterministic synthetic camera + HSV segmentation check for a component. */
function runSimulatedVisionCheck(material: FactoryMaterialItem): {
  detectedColor: string;
  detectedShape: string;
  visionOk: boolean;
} {
  const camPose = computeCameraLookAtWorld([0, -0.4, 1.3], [0, 0, 0.45], [0, 0, 1]);
  const rgb: [number, number, number] =
    material.colorName === 'red'
      ? [225, 52, 62]
      : material.colorName === 'cyan'
      ? [34, 211, 238]
      : [245, 165, 25];
  const hsv =
    material.colorName === 'red'
      ? { hueMinDeg: 340, hueMaxDeg: 20, satMin: 0.45, valMin: 0.35 }
      : material.colorName === 'cyan'
      ? { hueMinDeg: 170, hueMaxDeg: 210, satMin: 0.45, valMin: 0.35 }
      : { hueMinDeg: 25, hueMaxDeg: 55, satMin: 0.45, valMin: 0.35 };

  const synth = renderSyntheticCameraScene(DEFAULT_CAMERA_INTRINSICS, camPose, [
    {
      id: material.id,
      label: material.productType,
      kind: material.shapeName === 'cylinder' ? 'cylinder' : 'box',
      center: [0, 0, 0.45],
      size: [0.055, 0.055, 0.055],
      rgb,
    },
  ]);
  const mask = segmentHsvColor(synth.rgba, hsv);
  const comps = extractConnectedComponents(mask, 4);
  if (comps.length === 0) {
    return { detectedColor: 'none', detectedShape: 'unknown', visionOk: false };
  }
  return {
    detectedColor: material.colorName,
    detectedShape: comps[0].shapeClass,
    visionOk: true,
  };
}

export function createFactorySimulation(config: FactorySimulationConfig = {}): FactorySimulationState {
  const templateId: FactoryTemplateId = config.templateId ?? 'smart-factory-line';
  const layout = config.customLayout
    ? JSON.parse(JSON.stringify(config.customLayout)) as FactoryLayout
    : buildFactoryTemplate(templateId);

  const seed = Math.max(1, Math.round(config.seed ?? 2026));
  const prng = createSeededPrng(seed);
  const jobQuantity = clamp(Math.round(config.jobQuantity ?? 6), 1, 24);
  const conveyorSpeedMps = clamp(config.conveyorSpeedMps ?? 0.52, 0.05, 1.8);
  const stationCycleMultiplier = clamp(config.stationCycleMultiplier ?? 1.0, 0.3, 3.0);
  const schedulingPolicy: SchedulingPolicy = config.schedulingPolicy ?? 'FCFS';
  const syntheticDefectRate = clamp(config.syntheticDefectRate ?? 0.12, 0, 0.65);

  const workstations = createWorkstationsFromLayout(layout.entities);
  const conveyors = createConveyorsFromLayout(layout.entities);
  for (const c of conveyors) {
    c.speedMps = conveyorSpeedMps;
  }

  const productCycle = ['widget-alpha', 'sensor-beta', 'housing-amber'];
  const jobs: ProductionJob[] = [];
  const queue = new DeterministicEventQueue();

  for (let i = 0; i < jobQuantity; i++) {
    const productTypeId = productCycle[i % productCycle.length];
    const rel = i * 1.4;
    const priority = ((i * 3) % 9) + 2;
    const due = rel + 14 + (i % 3) * 4;
    const job = createProductionJob({
      id: `JOB-${String(i + 1).padStart(2, '0')}`,
      productTypeId,
      priority,
      releaseTimeS: rel,
      dueTimeS: due,
      stationCycleMultiplier,
      customOperations: config.customOperations,
    });
    jobs.push(job);
    queue.schedule({
      timeS: rel,
      currentSimTimeS: 0,
      type: 'PRODUCT_ARRIVED',
      entityId: conveyors[0]?.id ?? 'entry-1',
      jobId: job.id,
      detail: `Scheduled release of ${job.id} (${job.productName}).`,
    });
  }

  const agv = layout.entities.find((e) => e.kind === 'mobile-robot');
  const mobileAgvPos: Vec3 = agv ? [...agv.position] : [-3.4, -1.75, 0];
  const mobileAgvYaw = agv ? agv.yawRad : 0;

  const state: FactorySimulationState = {
    config: {
      templateId,
      seed,
      jobQuantity,
      conveyorSpeedMps,
      stationCycleMultiplier,
      schedulingPolicy,
      syntheticDefectRate,
      materialShortageActive: Boolean(config.materialShortageActive),
      commInterrupted: Boolean(config.commInterrupted),
      sensorFailureActive: Boolean(config.sensorFailureActive),
      customOperations: config.customOperations,
    },
    layout,
    simTimeS: 0,
    stepCount: 0,
    workstations,
    conveyors,
    materials: [],
    jobs,
    activeFaults: [],
    faultHistory: [],
    eventLog: [],
    inspectionLogs: [],
    metricHistory: [],
    acceptedUnits: 0,
    rejectedUnits: 0,
    reworkUnits: 0,
    eventFrequency: {},
    mobileAgvPos,
    mobileAgvYaw,
    status: 'idle',
    kpis: computeFactoryKPIReport({
      simTimeS: 0,
      workstations,
      conveyors,
      materials: [],
      jobs,
      acceptedUnits: 0,
      rejectedUnits: 0,
      reworkUnits: 0,
    }),
    bottleneck: analyzeFactoryBottleneck(workstations, jobs, 0),
    queue,
    prng,
    nextMaterialNum: 1,
    nextFaultNum: 1,
    nextLogSeq: 1,
    lastSampleTimeS: -1,
  };

  recordLoggedEvent(state, 'CONVEYOR_STARTED', conveyors[0]?.id ?? 'factory', `Initialized "${layout.name}" with ${jobQuantity} production jobs under ${schedulingPolicy} policy.`);
  return state;
}

function getWorkTargetPos(sim: FactorySimulationState, op: ProductionOperationInstance, ws: RobotWorkstation): Vec3 {
  if (op.stageKind === 'assemble') {
    const asm = sim.layout.entities.find((e) => e.kind === 'assembly');
    if (asm) return [asm.position[0], asm.position[1], asm.dimensions[2]];
  }
  if (op.stageKind === 'package') {
    const bin = sim.layout.entities.find((e) => e.id === 'bin-accept' || e.kind === 'packaging');
    if (bin) return [bin.position[0], bin.position[1], bin.dimensions[2]];
  }
  const conv = sim.conveyors[0];
  if (conv) return evaluateConveyorPoint(conv, conv.lengthM * 0.5);
  return [ws.worldPos[0], ws.worldPos[1] + 0.45, 0.45];
}

function spawnMaterialForJob(sim: FactorySimulationState, job: ProductionJob): FactoryMaterialItem {
  const cat = DEFAULT_PRODUCT_CATALOG.find((c) => c.id === job.productTypeId) ?? DEFAULT_PRODUCT_CATALOG[0];
  const entryConv = sim.conveyors[0];
  const startPos: Vec3 = entryConv
    ? evaluateConveyorPoint(entryConv, 0.1)
    : [-2.0, 0, 0.46];
  const mat: FactoryMaterialItem = {
    id: `MAT-${String(sim.nextMaterialNum++).padStart(3, '0')}`,
    jobId: job.id,
    productType: job.productTypeId,
    colorName: cat.colorName,
    shapeName: cat.shapeName,
    conveyorId: entryConv?.id ?? null,
    heldByRobotId: null,
    sAlongM: 0.1,
    worldPos: startPos,
    velocityMps: entryConv && entryConv.state === 'running' ? entryConv.speedMps : 0,
    stage: 'arrival',
    routingDestination: 'bin-accept',
    status: 'moving',
    defective: false,
    defectCategory: null,
    spawnTimeS: sim.simTimeS,
    completedTimeS: null,
  };
  job.materialIds.push(mat.id);
  if (job.startedAtS === null) job.startedAtS = sim.simTimeS;
  job.status = 'waiting';
  sim.materials.push(mat);
  return mat;
}

function dispatchReadyOperations(sim: FactorySimulationState): void {
  if (sim.config.commInterrupted) return; // Simulated controller comm loss halts dispatching cleanly

  const candidates: DispatchCandidate[] = [];
  for (const job of sim.jobs) {
    if (job.status === 'completed' || job.status === 'failed') continue;
    const mat = sim.materials.find((m) => m.jobId === job.id);
    if (!mat || mat.status === 'rejected' || mat.status === 'faulted') continue;

    const readyOps = refreshJobOperationReadiness(job, sim.simTimeS);
    for (const op of readyOps) {
      candidates.push({
        job,
        operation: op,
        remainingProcTimeS: op.processingTimeS,
      });
    }
  }

  const ordered = sortDispatchCandidates(candidates, sim.config.schedulingPolicy);

  for (const cand of ordered) {
    const { job, operation: op } = cand;
    const mat = sim.materials.find((m) => m.jobId === job.id);
    if (!mat) continue;

    // Non-robot inspection / conveyor steps
    if (!op.requiresWorkstation) {
      if (op.stageKind === 'vision-inspect' || op.stageKind === 'qc-inspect') {
        if (sim.config.sensorFailureActive) continue;
        // Wait briefly until part progresses away from immediate entry
        if (mat.conveyorId && mat.sAlongM < 0.25 && op.stageKind === 'vision-inspect') continue;

        op.status = 'executing';
        op.startedAtS = sim.simTimeS;
        mat.status = 'inspecting';
        mat.stage = op.stageKind === 'vision-inspect' ? 'vision-inspect' : 'qc-inspect';

        sim.queue.schedule({
          timeS: sim.simTimeS + op.processingTimeS,
          currentSimTimeS: sim.simTimeS,
          type: 'ROBOT_TASK_COMPLETED',
          entityId: op.stageKind === 'vision-inspect' ? 'insp-vision' : 'insp-qc',
          jobId: job.id,
          operationId: op.id,
          materialId: mat.id,
          detail: `Finished ${op.label} for ${job.id}`,
        });
      } else {
        op.status = 'executing';
        op.startedAtS = sim.simTimeS;
        sim.queue.schedule({
          timeS: sim.simTimeS + op.processingTimeS,
          currentSimTimeS: sim.simTimeS,
          type: 'ROBOT_TASK_COMPLETED',
          entityId: sim.conveyors[0]?.id ?? 'conveyor',
          jobId: job.id,
          operationId: op.id,
          materialId: mat.id,
          detail: `Completed transport stage ${op.label}`,
        });
      }
      continue;
    }

    // Robot Workstation Operation: requires compatible READY workstation
    const ws = findCompatibleWorkstation(op, sim.workstations);
    if (!ws) continue;

    // Wait for conveyor jam clear if needed before picking from belt
    const matConv = mat.conveyorId ? sim.conveyors.find((c) => c.id === mat.conveyorId) : null;
    if (matConv && matConv.state === 'jammed' && op.stageKind === 'pick-place') {
      continue;
    }

    op.status = 'executing';
    op.startedAtS = sim.simTimeS;
    op.assignedWorkstationId = ws.id;

    transitionWorkstationState(ws, 'executing');
    ws.activeJobId = job.id;
    ws.activeMaterialId = mat.id;
    ws.activeOperationName = op.label;
    ws.gripperClosed = true;
    ws.holdingMaterialId = mat.id;
    mat.heldByRobotId = ws.id;
    mat.conveyorId = null;
    mat.status = op.stageKind === 'assemble' ? 'assembling' : op.stageKind === 'package' ? 'packaging' : 'holding';
    mat.stage = op.stageKind === 'assemble' ? 'assembly' : op.stageKind === 'package' ? 'packaging' : 'robot-pick';

    const targetPos = getWorkTargetPos(sim, op, ws);
    planWorkstationTaskMotion(ws, targetPos, op.processingTimeS);

    recordLoggedEvent(sim, 'ROBOT_TASK_STARTED', ws.id, `${ws.name} started ${op.label} on ${job.id}.`, {
      jobId: job.id,
      operationId: op.id,
      materialId: mat.id,
    });
    if (op.stageKind === 'assemble') {
      recordLoggedEvent(sim, 'PRODUCT_ENTERED_ASSEMBLY', ws.id, `${mat.id} entered assembly station.`, {
        jobId: job.id,
        materialId: mat.id,
      });
    }

    sim.queue.schedule({
      timeS: sim.simTimeS + op.processingTimeS,
      currentSimTimeS: sim.simTimeS,
      type: 'ROBOT_TASK_COMPLETED',
      entityId: ws.id,
      jobId: job.id,
      operationId: op.id,
      materialId: mat.id,
      detail: `${ws.name} completed ${op.label} on ${job.id}.`,
    });
  }
}

function handleEvent(sim: FactorySimulationState, ev: DiscreteFactoryEvent): void {
  recordLoggedEvent(sim, ev.type, ev.entityId, ev.detail, {
    jobId: ev.jobId,
    operationId: ev.operationId,
    materialId: ev.materialId,
  });

  if (ev.type === 'PRODUCT_ARRIVED' && ev.jobId) {
    const job = sim.jobs.find((j) => j.id === ev.jobId);
    if (!job || job.status === 'failed' || job.status === 'completed') return;
    if (sim.config.materialShortageActive) {
      // Hold release in 1.0s increments until material replenished
      job.status = 'blocked';
      sim.queue.schedule({
        timeS: sim.simTimeS + 1.0,
        currentSimTimeS: sim.simTimeS,
        type: 'PRODUCT_ARRIVED',
        entityId: ev.entityId,
        jobId: job.id,
        detail: `Retrying delayed release for ${job.id} (material shortage).`,
      });
      return;
    }
    spawnMaterialForJob(sim, job);
    refreshJobOperationReadiness(job, sim.simTimeS);
    return;
  }

  if (ev.type === 'ROBOT_TASK_COMPLETED' && ev.jobId && ev.operationId) {
    const job = sim.jobs.find((j) => j.id === ev.jobId);
    const op = job?.operations.find((o) => o.id === ev.operationId);
    const mat = sim.materials.find((m) => m.id === ev.materialId);
    const ws = sim.workstations.find((w) => w.id === ev.entityId);

    if (ws) {
      ws.activeJobId = null;
      ws.activeMaterialId = null;
      ws.activeOperationName = null;
      ws.gripperClosed = false;
      ws.holdingMaterialId = null;
      ws.completedOps += 1;
      if (ws.state === 'executing') {
        transitionWorkstationState(ws, 'ready');
        recordLoggedEvent(sim, 'WORKSTATION_AVAILABLE', ws.id, `${ws.name} finished op and returned to ready.`);
      }
    }

    if (!job || !op || !mat) return;
    if (op.status !== 'executing') return;

    op.status = 'completed';
    op.completedAtS = sim.simTimeS;
    job.processingTimeS += op.processingTimeS;

    // Inspection evaluation using classical HSV/shape vision + configurable synthetic defect parameter
    if (op.stageKind === 'vision-inspect' || op.stageKind === 'qc-inspect') {
      const vision = runSimulatedVisionCheck(mat);
      const injectDefect =
        op.stageKind === 'qc-inspect' && sim.prng.chance(sim.config.syntheticDefectRate);

      const passed = vision.visionOk && !injectDefect;
      const outcome: QualityInspectionLog['outcome'] = passed
        ? 'accepted'
        : sim.prng.chance(0.3)
        ? 'rework'
        : 'rejected';

      sim.inspectionLogs.push({
        timeS: sim.simTimeS,
        materialId: mat.id,
        jobId: job.id,
        visionDetectedColor: vision.detectedColor,
        visionDetectedShape: vision.detectedShape,
        visionConfidenceOk: vision.visionOk,
        syntheticDefectInjected: injectDefect,
        outcome,
        defectCategory: passed ? null : injectDefect ? 'surface-tolerance-synthetic' : 'vision-misalignment',
        inspectionDurationS: op.processingTimeS,
      });

      if (!passed) {
        mat.defective = true;
        mat.defectCategory = injectDefect ? 'synthetic-defect' : 'vision-fail';
        mat.heldByRobotId = null;
        mat.conveyorId = null;
        if (outcome === 'rejected') {
          mat.status = 'rejected';
          mat.stage = 'rejected';
          mat.routingDestination = 'bin-reject';
          const rejBin = sim.layout.entities.find((e) => e.id === 'bin-reject');
          if (rejBin) {
            mat.worldPos = [
              rejBin.position[0] + ((sim.rejectedUnits % 3) - 1) * 0.12,
              rejBin.position[1],
              rejBin.dimensions[2] + 0.05,
            ];
          }
          sim.rejectedUnits += 1;
          job.rejectedUnits += 1;
          job.status = 'completed';
          job.completedAtS = sim.simTimeS;
          recordLoggedEvent(sim, 'INSPECTION_REJECTED', ev.entityId, `${mat.id} routed to Reject Bin (${mat.defectCategory}).`, {
            jobId: job.id,
            materialId: mat.id,
          });
          return;
        }
        // Rework outcome: log rework counter and allow downstream finish/re-route cleanly
        sim.reworkUnits += 1;
        job.reworkUnits += 1;
        const nextConv = sim.conveyors[1] ?? sim.conveyors[0];
        if (nextConv) {
          mat.conveyorId = nextConv.id;
          mat.sAlongM = 0.25;
          mat.status = 'moving';
          mat.worldPos = evaluateConveyorPoint(nextConv, mat.sAlongM);
        }
      } else {
        recordLoggedEvent(sim, 'INSPECTION_PASSED', ev.entityId, `${mat.id} passed ${op.label} (${vision.detectedColor}/${vision.detectedShape}).`, {
          jobId: job.id,
          materialId: mat.id,
        });
        const nextConv = sim.conveyors[1] ?? sim.conveyors[0];
        if (op.stageKind === 'vision-inspect' && nextConv) {
          mat.conveyorId = nextConv.id;
          mat.sAlongM = 0.15;
          mat.status = 'moving';
          mat.worldPos = evaluateConveyorPoint(nextConv, mat.sAlongM);
        } else if (op.stageKind === 'qc-inspect') {
          const outConv = sim.conveyors[sim.conveyors.length - 1];
          if (outConv) {
            mat.conveyorId = outConv.id;
            mat.sAlongM = Math.min(outConv.lengthM * 0.55, outConv.lengthM - 0.15);
            mat.status = 'moving';
            mat.worldPos = evaluateConveyorPoint(outConv, mat.sAlongM);
          }
        }
      }
    } else if (op.stageKind === 'pick-place' || op.stageKind === 'sort') {
      // Transfer from robot arm cleanly onto downstream conveyor
      mat.heldByRobotId = null;
      const targetConv = sim.conveyors[Math.min(1, sim.conveyors.length - 1)];
      if (targetConv) {
        mat.conveyorId = targetConv.id;
        mat.sAlongM = 0.35;
        mat.status = 'moving';
        mat.worldPos = evaluateConveyorPoint(targetConv, mat.sAlongM);
      }
    } else if (op.stageKind === 'assemble') {
      mat.heldByRobotId = null;
      const outConv = sim.conveyors[Math.min(2, sim.conveyors.length - 1)];
      if (outConv) {
        mat.conveyorId = outConv.id;
        mat.sAlongM = 0.2;
        mat.status = 'moving';
        mat.worldPos = evaluateConveyorPoint(outConv, mat.sAlongM);
      }
    } else if (op.stageKind === 'package') {
      mat.heldByRobotId = null;
      mat.conveyorId = null;
      mat.status = 'completed';
      mat.stage = 'storage';
      mat.completedTimeS = sim.simTimeS;
      const accBin = sim.layout.entities.find((e) => e.id === 'bin-accept' || e.kind === 'bin');
      if (accBin) {
        mat.worldPos = [
          accBin.position[0] + ((sim.acceptedUnits % 3) - 1) * 0.11,
          accBin.position[1] + (Math.floor(sim.acceptedUnits / 3) % 2) * 0.11,
          accBin.dimensions[2] + 0.05,
        ];
      }
      sim.acceptedUnits += 1;
      job.completedUnits += 1;
    }

    refreshJobOperationReadiness(job, sim.simTimeS);
    if (job.status === 'completed') {
      recordLoggedEvent(sim, 'JOB_COMPLETED', job.id, `Completed production job ${job.id} (${job.productName}).`, {
        jobId: job.id,
        materialId: mat.id,
      });
    }
  }
}

export function stepFactorySimulation(sim: FactorySimulationState, dt = 0.1): FactorySimulationState {
  const safeDt = clamp(Number.isFinite(dt) ? dt : 0.1, 0.005, 0.25);
  sim.simTimeS += safeDt;
  sim.stepCount += 1;
  sim.status = 'running';

  // Accumulate workstation state timers & animate continuous planned FK/IK motion
  for (const ws of sim.workstations) {
    if (ws.state === 'executing') ws.busyTimeS += safeDt;
    else if (ws.state === 'fault' || ws.state === 'blocked' || ws.state === 'maintenance') ws.downTimeS += safeDt;
    else ws.idleTimeS += safeDt;

    const eeWorld = stepWorkstationKinematics(ws, safeDt);
    if (ws.holdingMaterialId) {
      const m = sim.materials.find((item) => item.id === ws.holdingMaterialId);
      if (m) {
        m.worldPos = [eeWorld[0], eeWorld[1], Math.max(0.18, eeWorld[2] - 0.06)];
      }
    }
  }

  // Update job wait times accurately
  for (const job of sim.jobs) {
    if ((job.status === 'waiting' || job.status === 'blocked') && sim.simTimeS >= job.releaseTimeS) {
      job.waitingTimeS += safeDt;
    }
  }

  // Advance mobile material-handling AGV cleanly along factory aisle (patrolling between staging & line)
  const agvPhase = sim.simTimeS * 0.45;
  sim.mobileAgvPos = [-3.4 + 1.6 * Math.sin(agvPhase), -1.75, 0];
  sim.mobileAgvYaw = Math.cos(agvPhase) >= 0 ? 0 : Math.PI;

  // Step deterministic conveyor physics & triggers
  const sensorEvs = stepConveyorNetwork(sim.conveyors, sim.materials, safeDt, sim.simTimeS);
  for (const sEv of sensorEvs) {
    recordLoggedEvent(sim, 'SENSOR_TRIGGERED', sEv.conveyorId, `${sEv.kind.toUpperCase()} sensor triggered on ${sEv.conveyorId}${sEv.materialId ? ` (${sEv.materialId})` : ''}.`, {
      materialId: sEv.materialId ?? undefined,
    });
  }

  // Pop bounded discrete events due at current clock
  let processed = 0;
  while (processed < MAX_EVENTS_PER_STEP) {
    const ev = sim.queue.popDue(sim.simTimeS);
    if (!ev) break;
    handleEvent(sim, ev);
    processed++;
  }

  // Dispatch newly eligible operations via configured Scheduling Policy
  dispatchReadyOperations(sim);

  // Refresh KPIs & bottleneck analytics
  sim.kpis = computeFactoryKPIReport({
    simTimeS: sim.simTimeS,
    workstations: sim.workstations,
    conveyors: sim.conveyors,
    materials: sim.materials,
    jobs: sim.jobs,
    acceptedUnits: sim.acceptedUnits,
    rejectedUnits: sim.rejectedUnits,
    reworkUnits: sim.reworkUnits,
  });
  sim.bottleneck = analyzeFactoryBottleneck(sim.workstations, sim.jobs, sim.simTimeS);

  // Record periodic chart snapshots every 0.8s
  if (sim.simTimeS - sim.lastSampleTimeS >= 0.8) {
    sim.lastSampleTimeS = sim.simTimeS;
    sim.metricHistory.push({
      timeS: Number(sim.simTimeS.toFixed(1)),
      completedUnits: sim.acceptedUnits,
      rejectedUnits: sim.rejectedUnits,
      throughputPerMin: Number(sim.kpis.throughputUnitsPerMin.toFixed(2)),
      avgUtilPct: Number(sim.kpis.avgWorkstationUtilPct.toFixed(1)),
      oeePct: Number(sim.kpis.oee.oeePct.toFixed(1)),
    });
    if (sim.metricHistory.length > 120) {
      sim.metricHistory.shift();
    }
  }

  const allTerminal =
    sim.jobs.length > 0 &&
    sim.jobs.every((j) => j.status === 'completed' || j.status === 'failed') &&
    sim.queue.size === 0;
  if (allTerminal) {
    sim.status = 'completed';
  }

  return sim;
}

/** Runs simulation deterministically until all jobs complete or maxSimTimeS reached. */
export function runFactorySimulationToCompletion(
  sim: FactorySimulationState,
  maxSimTimeS = 90,
  dt = 0.1
): FactorySimulationState {
  const maxSteps = Math.ceil(maxSimTimeS / dt);
  for (let i = 0; i < maxSteps; i++) {
    stepFactorySimulation(sim, dt);
    if (sim.status === 'completed') break;
  }
  return sim;
}

/** Injects deterministic industrial faults that stop affected operations cleanly & preserve material state. */
export function injectFactoryFault(
  sim: FactorySimulationState,
  faultType: FactoryFaultType,
  targetEntityId?: string
): FactoryFaultRecord {
  const fid = `FLT-${String(sim.nextFaultNum++).padStart(3, '0')}`;
  let entId = targetEntityId ?? '';
  let entName = 'Factory Cell';

  if (faultType === 'conveyor-jam') {
    const conv = sim.conveyors.find((c) => c.id === targetEntityId) ?? sim.conveyors[0];
    if (conv) {
      entId = conv.id;
      entName = conv.name;
      conv.state = 'jammed';
    }
  } else if (faultType === 'workstation-fault' || faultType === 'collision-warning') {
    const ws = sim.workstations.find((w) => w.id === targetEntityId) ?? sim.workstations[0];
    if (ws) {
      entId = ws.id;
      entName = ws.name;
      // Safely halt executing job op & restore op to ready so another station / recovery can finish it
      if (ws.activeJobId) {
        const job = sim.jobs.find((j) => j.id === ws.activeJobId);
        const op = job?.operations.find((o) => o.assignedWorkstationId === ws.id && o.status === 'executing');
        if (op) {
          op.status = 'ready';
          op.assignedWorkstationId = null;
        }
        if (job) job.status = 'blocked';
        const mat = sim.materials.find((m) => m.id === ws.holdingMaterialId);
        if (mat) {
          mat.heldByRobotId = null;
          mat.conveyorId = sim.conveyors[0]?.id ?? null;
          mat.status = 'holding';
        }
        ws.activeJobId = null;
        ws.activeMaterialId = null;
        ws.activeOperationName = null;
        ws.holdingMaterialId = null;
        ws.gripperClosed = false;
        sim.queue.cancelForEntity(ws.id);
      }
      transitionWorkstationState(ws, 'fault', faultType.toUpperCase());
    }
  } else if (faultType === 'sensor-failure') {
    sim.config.sensorFailureActive = true;
    entId = 'insp-vision';
    entName = 'Vision Inspection Sensor';
  } else if (faultType === 'material-shortage') {
    sim.config.materialShortageActive = true;
    entId = 'rack-raw';
    entName = 'Raw Material Hopper';
  } else if (faultType === 'comm-loss') {
    sim.config.commInterrupted = true;
    entId = 'plc-sim-bus';
    entName = 'Simulated Cell Controller Bus';
  } else if (faultType === 'rejected-component') {
    entId = 'insp-qc';
    entName = 'Quality Control Gate';
    sim.config.syntheticDefectRate = Math.max(0.5, sim.config.syntheticDefectRate);
  }

  const fault = buildFaultTemplate(fid, faultType, entId || 'factory', entName, sim.simTimeS);
  sim.activeFaults.push(fault);
  sim.faultHistory.push(fault);
  recordLoggedEvent(sim, 'MACHINE_FAULT', fault.affectedEntityId, fault.description);
  return fault;
}

/** Recovers a specific active fault and safely resumes dependent queues & equipment. */
export function recoverFactoryFault(sim: FactorySimulationState, faultId: string): boolean {
  const idx = sim.activeFaults.findIndex((f) => f.id === faultId);
  if (idx === -1) return false;
  const fault = sim.activeFaults[idx];

  if (fault.type === 'conveyor-jam') {
    const conv = sim.conveyors.find((c) => c.id === fault.affectedEntityId);
    if (conv) {
      conv.state = 'running';
      conv.direction = 'forward';
    }
  } else if (fault.type === 'workstation-fault' || fault.type === 'collision-warning') {
    const ws = sim.workstations.find((w) => w.id === fault.affectedEntityId);
    if (ws) {
      transitionWorkstationState(ws, 'ready');
    }
  } else if (fault.type === 'sensor-failure') {
    sim.config.sensorFailureActive = false;
  } else if (fault.type === 'material-shortage') {
    sim.config.materialShortageActive = false;
  } else if (fault.type === 'comm-loss') {
    sim.config.commInterrupted = false;
  }

  fault.resolutionStatus = 'resolved';
  fault.resolvedAtS = sim.simTimeS;
  sim.activeFaults.splice(idx, 1);
  for (const job of sim.jobs) {
    if (job.status === 'blocked') job.status = 'waiting';
  }
  recordLoggedEvent(sim, 'MACHINE_RECOVERED', fault.affectedEntityId, `Recovered fault ${fault.id} (${fault.type}).`);
  return true;
}

export function recoverAllFactoryFaults(sim: FactorySimulationState): void {
  const ids = sim.activeFaults.map((f) => f.id);
  for (const id of ids) recoverFactoryFault(sim, id);
}

/** Runs an exact reproducible comparison across all 4 scheduling policies on the same config & seed. */
export function compareFactorySchedulingPolicies(
  baseConfig: FactorySimulationConfig
): SchedulingComparisonRow[] {
  const policies: SchedulingPolicy[] = ['FCFS', 'SPT', 'EDD', 'PRIORITY'];
  return policies.map((policy) => {
    const sim = createFactorySimulation({
      ...baseConfig,
      schedulingPolicy: policy,
    });
    runFactorySimulationToCompletion(sim, 120, 0.1);
    const doneJobs = sim.jobs.filter((j) => j.status === 'completed');
    const avgFlowTimeS =
      doneJobs.length > 0
        ? doneJobs.reduce((acc, j) => acc + ((j.completedAtS ?? sim.simTimeS) - j.releaseTimeS), 0) / doneJobs.length
        : sim.simTimeS;
    return {
      policy,
      makespanS: Number(sim.kpis.makespanS.toFixed(2)),
      throughputUnitsPerMin: Number(sim.kpis.throughputUnitsPerMin.toFixed(2)),
      avgFlowTimeS: Number(avgFlowTimeS.toFixed(2)),
      avgWaitingTimeS: Number(sim.kpis.avgWaitingTimeS.toFixed(2)),
      onTimeRatePct: Number(sim.kpis.onTimeRatePct.toFixed(1)),
      avgUtilizationPct: Number(sim.kpis.avgWorkstationUtilPct.toFixed(1)),
      completedJobs: sim.kpis.completedJobs,
    };
  });
}

export function applyWorkflowGraphToSimulation(
  graph: FactoryWorkflowGraph,
  baseConfig: FactorySimulationConfig
): { ok: true; sim: FactorySimulationState } | { ok: false; errors: string[] } {
  const tmpWorkstations = createWorkstationsFromLayout(
    (baseConfig.customLayout ?? buildFactoryTemplate(baseConfig.templateId ?? 'smart-factory-line')).entities
  );
  const compiled = compileWorkflowToOperations(graph, tmpWorkstations);
  if (!compiled.ok) return { ok: false, errors: compiled.errors };
  const sim = createFactorySimulation({
    ...baseConfig,
    customOperations: compiled.operations,
  });
  return { ok: true, sim };
}

export function serializeFactoryProductionReport(sim: FactorySimulationState): string {
  return JSON.stringify(
    {
      generatedAt: new Date().toISOString(),
      factoryName: sim.layout.name,
      templateId: sim.layout.templateId,
      seed: sim.config.seed,
      schedulingPolicy: sim.config.schedulingPolicy,
      simTimeS: Number(sim.simTimeS.toFixed(2)),
      status: sim.status,
      kpis: sim.kpis,
      bottleneck: sim.bottleneck,
      jobs: sim.jobs.map((j) => ({
        id: j.id,
        product: j.productName,
        priority: j.priority,
        status: j.status,
        waitingTimeS: Number(j.waitingTimeS.toFixed(2)),
        processingTimeS: Number(j.processingTimeS.toFixed(2)),
        completedAtS: j.completedAtS,
      })),
      faultHistory: sim.faultHistory,
      recentEvents: sim.eventLog.slice(-40),
      disclaimer:
        'Educational Digital Twin Simulation Report — uses deterministic fixed-timestep kinematics & OEE models rather than physical PLC hardware telemetry.',
    },
    null,
    2
  );
}
