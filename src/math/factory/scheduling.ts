/**
 * Production Scheduling Policies, Resource Allocation & Bottleneck Detection
 * Supports FCFS, SPT, EDD, and Highest-Priority-First deterministically.
 */

import { ProductionJob, ProductionOperationInstance } from './production';
import { FactoryTaskKind, RobotWorkstation } from './workstation';

export type SchedulingPolicy = 'FCFS' | 'SPT' | 'EDD' | 'PRIORITY';

export interface DispatchCandidate {
  job: ProductionJob;
  operation: ProductionOperationInstance;
  remainingProcTimeS: number;
}

export interface DispatchAssignment {
  jobId: string;
  operationId: string;
  workstationId: string;
}

/** Estimates remaining processing duration for SPT dispatching. */
export function estimateRemainingJobTime(job: ProductionJob): number {
  return job.operations
    .filter((o) => o.status !== 'completed')
    .reduce((acc, o) => acc + o.processingTimeS, 0);
}

/** Deterministic comparator implementing FCFS, SPT, EDD, and Priority rules cleanly. */
export function sortDispatchCandidates(
  candidates: DispatchCandidate[],
  policy: SchedulingPolicy
): DispatchCandidate[] {
  const copy = [...candidates];
  copy.sort((a, b) => {
    if (policy === 'SPT') {
      const diff = a.operation.processingTimeS - b.operation.processingTimeS;
      if (Math.abs(diff) > 1e-6) return diff;
    } else if (policy === 'EDD') {
      const diff = a.job.dueTimeS - b.job.dueTimeS;
      if (Math.abs(diff) > 1e-6) return diff;
    } else if (policy === 'PRIORITY') {
      const diff = b.job.priority - a.job.priority; // higher priority first
      if (diff !== 0) return diff;
    }
    // FCFS + universal deterministic tie-breakers
    const rel = a.job.releaseTimeS - b.job.releaseTimeS;
    if (Math.abs(rel) > 1e-6) return rel;
    return a.job.id.localeCompare(b.job.id);
  });
  return copy;
}

/** Matches an operation to the best available compatible workstation (load-balanced by completedOps). */
export function findCompatibleWorkstation(
  op: ProductionOperationInstance,
  workstations: RobotWorkstation[]
): RobotWorkstation | null {
  if (!op.requiresWorkstation) return null;
  const needed = op.stageKind as FactoryTaskKind;
  const avail = workstations.filter(
    (ws) =>
      ws.state === 'ready' &&
      ws.activeJobId === null &&
      (ws.capabilities.includes(needed) || needed === 'pick-place')
  );
  if (avail.length > 0) {
    avail.sort((a, b) => a.busyTimeS - b.busyTimeS || a.id.localeCompare(b.id));
    return avail[0];
  }
  // If factory template lacks a specialized station for this task (e.g. single-robot sorting cell),
  // fall back cleanly to any ready generalist workstation only when no specialized station exists in the layout.
  const hasSpecialistInFactory = workstations.some((ws) => ws.capabilities.includes(needed));
  if (!hasSpecialistInFactory) {
    const anyReady = workstations
      .filter((ws) => ws.state === 'ready' && ws.activeJobId === null)
      .sort((a, b) => a.busyTimeS - b.busyTimeS || a.id.localeCompare(b.id));
    return anyReady[0] ?? null;
  }
  return null;
}

export interface SchedulingComparisonRow {
  policy: SchedulingPolicy;
  makespanS: number;
  throughputUnitsPerMin: number;
  avgFlowTimeS: number;
  avgWaitingTimeS: number;
  onTimeRatePct: number;
  avgUtilizationPct: number;
  completedJobs: number;
}

export interface BottleneckReport {
  bottleneckWorkstationId: string | null;
  bottleneckWorkstationName: string | null;
  utilizationPct: number;
  queuedWaitingCount: number;
  explanation: string;
}

export function analyzeFactoryBottleneck(
  workstations: RobotWorkstation[],
  jobs: ProductionJob[],
  simTimeS: number
): BottleneckReport {
  if (workstations.length === 0 || simTimeS <= 0.05) {
    return {
      bottleneckWorkstationId: null,
      bottleneckWorkstationName: null,
      utilizationPct: 0,
      queuedWaitingCount: 0,
      explanation: 'No active workstation bottlenecks detected yet.',
    };
  }
  let topWs: RobotWorkstation | null = null;
  let topUtil = -1;
  for (const ws of workstations) {
    const util = (ws.busyTimeS / Math.max(0.1, simTimeS)) * 100;
    if (util > topUtil) {
      topUtil = util;
      topWs = ws;
    }
  }
  const waitingCount = jobs.filter((j) => j.status === 'waiting' || j.status === 'blocked').length;
  if (!topWs) {
    return {
      bottleneckWorkstationId: null,
      bottleneckWorkstationName: null,
      utilizationPct: 0,
      queuedWaitingCount: waitingCount,
      explanation: 'No workstations configured.',
    };
  }
  const hasFault = workstations.some((w) => w.state === 'fault');
  const reason = hasFault
    ? `Upstream or parallel workstation fault shifted load onto "${topWs.name}".`
    : topUtil > 70 || waitingCount >= 2
    ? `"${topWs.name}" has highest busy share (${topUtil.toFixed(1)}%) with ${waitingCount} job(s) waiting in queue.`
    : `"${topWs.name}" currently leads utilization (${topUtil.toFixed(1)}%), balanced within capacity.`;
  return {
    bottleneckWorkstationId: topWs.id,
    bottleneckWorkstationName: topWs.name,
    utilizationPct: topUtil,
    queuedWaitingCount: waitingCount,
    explanation: reason,
  };
}
