/**
 * Production Catalog, Manufacturing Jobs & Predecessor Operation Dependencies
 * Pure TypeScript — zero React, Zustand, Three.js, or DOM dependencies.
 */

import type { FactoryTaskKind } from './workstation';

export interface ProductOperationTemplate {
  opKey: string;
  label: string;
  stageKind: 'arrival' | 'conveyor-transport' | FactoryTaskKind | 'storage';
  processingTimeS: number;
  requiresWorkstation: boolean;
  predecessorKeys: string[];
}

export interface ProductDefinition {
  id: string;
  name: string;
  colorName: 'red' | 'cyan' | 'amber';
  shapeName: 'square-block' | 'cylinder';
  components: string[];
  qualityTargetScore: number;
  idealCycleTimeS: number;
  operations: ProductOperationTemplate[];
}

export type OperationStatus = 'pending' | 'ready' | 'executing' | 'completed' | 'failed' | 'blocked';
export type ProductionJobStatus = 'queued' | 'waiting' | 'active' | 'completed' | 'blocked' | 'failed';

export interface ProductionOperationInstance {
  id: string;
  jobId: string;
  opKey: string;
  label: string;
  stageKind: ProductOperationTemplate['stageKind'];
  processingTimeS: number;
  requiresWorkstation: boolean;
  predecessorIds: string[];
  assignedWorkstationId: string | null;
  status: OperationStatus;
  startedAtS: number | null;
  completedAtS: number | null;
  failureReason: string | null;
}

export interface ProductionJob {
  id: string;
  productTypeId: string;
  productName: string;
  quantity: number;
  completedUnits: number;
  rejectedUnits: number;
  reworkUnits: number;
  priority: number; // Higher number = higher priority (1..10)
  releaseTimeS: number;
  dueTimeS: number;
  status: ProductionJobStatus;
  materialIds: string[];
  operations: ProductionOperationInstance[];
  startedAtS: number | null;
  completedAtS: number | null;
  waitingTimeS: number;
  processingTimeS: number;
  failureReason: string | null;
}

export const DEFAULT_PRODUCT_CATALOG: ProductDefinition[] = [
  {
    id: 'widget-alpha',
    name: 'Red Precision Block Assembly',
    colorName: 'red',
    shapeName: 'square-block',
    components: ['machined-base', 'fastener-cap'],
    qualityTargetScore: 0.92,
    idealCycleTimeS: 6.5,
    operations: [
      { opKey: 'vision-inspect', label: '1. Vision Inspection', stageKind: 'vision-inspect', processingTimeS: 1.0, requiresWorkstation: false, predecessorKeys: [] },
      { opKey: 'pick-sort', label: '2. Robot Sort / Pick', stageKind: 'pick-place', processingTimeS: 1.6, requiresWorkstation: true, predecessorKeys: ['vision-inspect'] },
      { opKey: 'assemble', label: '3. Subcomponent Assembly', stageKind: 'assemble', processingTimeS: 1.8, requiresWorkstation: true, predecessorKeys: ['pick-sort'] },
      { opKey: 'qc-inspect', label: '4. Quality Control Verification', stageKind: 'qc-inspect', processingTimeS: 1.0, requiresWorkstation: false, predecessorKeys: ['assemble'] },
      { opKey: 'package', label: '5. Package & Store Output', stageKind: 'package', processingTimeS: 1.1, requiresWorkstation: true, predecessorKeys: ['qc-inspect'] },
    ],
  },
  {
    id: 'sensor-beta',
    name: 'Cyan Sensor Housing Unit',
    colorName: 'cyan',
    shapeName: 'cylinder',
    components: ['cyan-cylinder', 'lens-collar'],
    qualityTargetScore: 0.95,
    idealCycleTimeS: 5.4,
    operations: [
      { opKey: 'vision-inspect', label: '1. Vision Inspection', stageKind: 'vision-inspect', processingTimeS: 0.9, requiresWorkstation: false, predecessorKeys: [] },
      { opKey: 'pick-sort', label: '2. High-Speed Robot Pick', stageKind: 'sort', processingTimeS: 1.3, requiresWorkstation: true, predecessorKeys: ['vision-inspect'] },
      { opKey: 'qc-inspect', label: '3. Quality Control Check', stageKind: 'qc-inspect', processingTimeS: 0.9, requiresWorkstation: false, predecessorKeys: ['pick-sort'] },
      { opKey: 'package', label: '4. Packaging Bin Transfer', stageKind: 'package', processingTimeS: 1.0, requiresWorkstation: true, predecessorKeys: ['qc-inspect'] },
    ],
  },
  {
    id: 'housing-amber',
    name: 'Amber Dual-Op Industrial Kit',
    colorName: 'amber',
    shapeName: 'square-block',
    components: ['amber-body', 'seal-gasket', 'mounting-plate'],
    qualityTargetScore: 0.9,
    idealCycleTimeS: 7.2,
    operations: [
      { opKey: 'vision-inspect', label: '1. Initial Scan', stageKind: 'vision-inspect', processingTimeS: 1.0, requiresWorkstation: false, predecessorKeys: [] },
      { opKey: 'pick-sort', label: '2. Primary Pick & Orient', stageKind: 'pick-place', processingTimeS: 1.8, requiresWorkstation: true, predecessorKeys: ['vision-inspect'] },
      { opKey: 'assemble', label: '3. Heavy Arm Assembly', stageKind: 'assemble', processingTimeS: 2.2, requiresWorkstation: true, predecessorKeys: ['pick-sort'] },
      { opKey: 'qc-inspect', label: '4. Final QC Audit', stageKind: 'qc-inspect', processingTimeS: 1.1, requiresWorkstation: false, predecessorKeys: ['assemble'] },
      { opKey: 'package', label: '5. Package & Route', stageKind: 'package', processingTimeS: 1.1, requiresWorkstation: true, predecessorKeys: ['qc-inspect'] },
    ],
  },
];

export function createProductionJob(params: {
  id: string;
  productTypeId: string;
  priority?: number;
  releaseTimeS?: number;
  dueTimeS?: number;
  stationCycleMultiplier?: number;
  customOperations?: ProductOperationTemplate[];
}): ProductionJob {
  const catalog = DEFAULT_PRODUCT_CATALOG.find((p) => p.id === params.productTypeId) ?? DEFAULT_PRODUCT_CATALOG[0];
  const opsTemplate = params.customOperations && params.customOperations.length > 0 ? params.customOperations : catalog.operations;
  const mult = Math.max(0.25, params.stationCycleMultiplier ?? 1);
  const rel = Math.max(0, params.releaseTimeS ?? 0);

  const keyToId = new Map<string, string>();
  opsTemplate.forEach((op, i) => keyToId.set(op.opKey, `${params.id}-op-${i + 1}-${op.opKey}`));

  const ops: ProductionOperationInstance[] = opsTemplate.map((op) => ({
    id: keyToId.get(op.opKey)!,
    jobId: params.id,
    opKey: op.opKey,
    label: op.label,
    stageKind: op.stageKind,
    processingTimeS: Math.max(0.25, op.processingTimeS * mult),
    requiresWorkstation: op.requiresWorkstation,
    predecessorIds: op.predecessorKeys.map((k) => keyToId.get(k)).filter((v): v is string => Boolean(v)),
    assignedWorkstationId: null,
    status: op.predecessorKeys.length === 0 ? 'ready' : 'pending',
    startedAtS: null,
    completedAtS: null,
    failureReason: null,
  }));

  return {
    id: params.id,
    productTypeId: catalog.id,
    productName: catalog.name,
    quantity: 1,
    completedUnits: 0,
    rejectedUnits: 0,
    reworkUnits: 0,
    priority: params.priority ?? 5,
    releaseTimeS: rel,
    dueTimeS: params.dueTimeS ?? rel + Math.max(12, ops.reduce((s, o) => s + o.processingTimeS, 0) * 2.5),
    status: rel === 0 ? 'waiting' : 'queued',
    materialIds: [],
    operations: ops,
    startedAtS: null,
    completedAtS: null,
    waitingTimeS: 0,
    processingTimeS: 0,
    failureReason: null,
  };
}

/** Updates operation readiness strictly from predecessor completion statuses (predecessor gating). */
export function refreshJobOperationReadiness(job: ProductionJob, simTimeS: number): ProductionOperationInstance[] {
  if (job.status === 'failed' || job.status === 'completed') return [];
  if (simTimeS < job.releaseTimeS) {
    job.status = 'queued';
    return [];
  }
  const doneIds = new Set(job.operations.filter((o) => o.status === 'completed').map((o) => o.id));
  const ready: ProductionOperationInstance[] = [];

  for (const op of job.operations) {
    if (op.status === 'pending' && op.predecessorIds.every((pid) => doneIds.has(pid))) {
      op.status = 'ready';
    }
    if (op.status === 'ready') ready.push(op);
  }

  if (job.operations.every((o) => o.status === 'completed')) {
    job.status = 'completed';
    if (job.completedAtS === null) job.completedAtS = simTimeS;
  } else if (job.operations.some((o) => o.status === 'executing')) {
    job.status = 'active';
  } else if (job.operations.some((o) => o.status === 'blocked')) {
    job.status = 'blocked';
  } else if (job.status === 'queued') {
    job.status = 'waiting';
  }

  return ready;
}

export function getJobProgressFraction(job: ProductionJob): number {
  if (job.operations.length === 0) return 0;
  const done = job.operations.filter((o) => o.status === 'completed').length;
  return done / job.operations.length;
}
