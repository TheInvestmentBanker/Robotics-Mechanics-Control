/**
 * Factory Analytics, KPI Metrics & Educational OEE Model
 * Uses strictly simulated production telemetry with explicit educational assumptions.
 */

import { clamp } from '../matrix';
import type { ConveyorSegment, FactoryMaterialItem } from './conveyor';
import type { ProductionJob } from './production';
import type { RobotWorkstation } from './workstation';

export interface OEEReport {
  availabilityPct: number;
  performancePct: number;
  qualityPct: number;
  oeePct: number;
  plannedTimeS: number;
  operatingTimeS: number;
  downtimeS: number;
  idealCycleTimeS: number;
  educationalDisclaimer: string;
}

export interface FactoryKPIReport {
  simTimeS: number;
  activeWorkstations: number;
  idleWorkstations: number;
  faultedWorkstations: number;
  activeConveyors: number;
  productsInProduction: number;
  completedJobs: number;
  failedJobs: number;
  totalProducedUnits: number;
  inspectedUnits: number;
  acceptedUnits: number;
  rejectedUnits: number;
  reworkUnits: number;
  throughputUnitsPerMin: number;
  avgCycleTimeS: number;
  avgWaitingTimeS: number;
  makespanS: number;
  onTimeRatePct: number;
  avgWorkstationUtilPct: number;
  qualityAcceptancePct: number;
  downtimeTotalS: number;
  oee: OEEReport;
}

export interface FactoryMetricSample {
  timeS: number;
  completedUnits: number;
  rejectedUnits: number;
  throughputPerMin: number;
  avgUtilPct: number;
  oeePct: number;
}

/** Computes transparent educational OEE = Availability * Performance * Quality from simulated counters. */
export function computeEducationalOEE(params: {
  simTimeS: number;
  totalDowntimeS: number;
  workstationCount: number;
  totalProcessedUnits: number;
  acceptedUnits: number;
  idealUnitCycleTimeS: number;
}): OEEReport {
  const stations = Math.max(1, params.workstationCount);
  const plannedTimeS = Math.max(0.1, params.simTimeS * stations);
  const downtimeS = clamp(params.totalDowntimeS, 0, plannedTimeS);
  const operatingTimeS = Math.max(0.001, plannedTimeS - downtimeS);

  const availability = clamp(operatingTimeS / plannedTimeS, 0, 1);
  // Performance compares actual simulated unit completions against theoretical ideal rate during active time
  const activeMinutesTime = Math.max(0.1, params.simTimeS - downtimeS / stations);
  const rawPerf =
    params.totalProcessedUnits > 0
      ? (params.idealUnitCycleTimeS * params.totalProcessedUnits) / activeMinutesTime
      : 0;
  const performance = clamp(rawPerf, 0, 1);
  const quality =
    params.totalProcessedUnits > 0 ? clamp(params.acceptedUnits / params.totalProcessedUnits, 0, 1) : 1;
  const oee = availability * performance * quality;

  return {
    availabilityPct: availability * 100,
    performancePct: performance * 100,
    qualityPct: quality * 100,
    oeePct: oee * 100,
    plannedTimeS,
    operatingTimeS,
    downtimeS,
    idealCycleTimeS: params.idealUnitCycleTimeS,
    educationalDisclaimer:
      'Educational OEE model computed directly from discrete-event simulation runtime, downtime, ideal cycle time, and inspection counts — not real factory PLC hardware measurements.',
  };
}

export function computeFactoryKPIReport(params: {
  simTimeS: number;
  workstations: RobotWorkstation[];
  conveyors: ConveyorSegment[];
  materials: FactoryMaterialItem[];
  jobs: ProductionJob[];
  acceptedUnits: number;
  rejectedUnits: number;
  reworkUnits: number;
  idealCycleTimeS?: number;
}): FactoryKPIReport {
  const { simTimeS, workstations, conveyors, materials, jobs, acceptedUnits, rejectedUnits, reworkUnits } = params;
  const activeWorkstations = workstations.filter((w) => w.state === 'executing').length;
  const idleWorkstations = workstations.filter((w) => w.state === 'ready' || w.state === 'idle' || w.state === 'waiting').length;
  const faultedWorkstations = workstations.filter((w) => w.state === 'fault' || w.state === 'blocked').length;
  const activeConveyors = conveyors.filter((c) => c.state === 'running' && c.direction !== 'stopped').length;
  const productsInProduction = materials.filter(
    (m) => m.status !== 'completed' && m.status !== 'rejected' && m.status !== 'faulted'
  ).length;

  const completedJobsList = jobs.filter((j) => j.status === 'completed');
  const failedJobs = jobs.filter((j) => j.status === 'failed').length;
  const totalProducedUnits = acceptedUnits + rejectedUnits + reworkUnits;
  const inspectedUnits = totalProducedUnits;

  const cycleTimes = completedJobsList
    .filter((j) => j.completedAtS !== null)
    .map((j) => (j.completedAtS as number) - (j.startedAtS ?? j.releaseTimeS));
  const avgCycleTimeS =
    cycleTimes.length > 0 ? cycleTimes.reduce((s, v) => s + v, 0) / cycleTimes.length : 0;
  const avgWaitingTimeS =
    jobs.length > 0 ? jobs.reduce((s, j) => s + j.waitingTimeS, 0) / jobs.length : 0;
  const makespanS =
    completedJobsList.length > 0
      ? Math.max(...completedJobsList.map((j) => j.completedAtS ?? 0))
      : simTimeS;
  const onTimeCount = completedJobsList.filter((j) => (j.completedAtS ?? Infinity) <= j.dueTimeS).length;
  const onTimeRatePct =
    completedJobsList.length > 0 ? (onTimeCount / completedJobsList.length) * 100 : 100;

  const totalDowntimeS = workstations.reduce((s, w) => s + w.downTimeS, 0);
  const avgWorkstationUtilPct =
    workstations.length > 0 && simTimeS > 0.05
      ? (workstations.reduce((s, w) => s + w.busyTimeS, 0) / (workstations.length * simTimeS)) * 100
      : 0;
  const throughputUnitsPerMin = simTimeS > 0.1 ? (acceptedUnits / simTimeS) * 60 : 0;
  const qualityAcceptancePct = inspectedUnits > 0 ? (acceptedUnits / inspectedUnits) * 100 : 100;

  const oee = computeEducationalOEE({
    simTimeS,
    totalDowntimeS,
    workstationCount: workstations.length,
    totalProcessedUnits: totalProducedUnits,
    acceptedUnits,
    idealUnitCycleTimeS: params.idealCycleTimeS ?? 6.2,
  });

  return {
    simTimeS,
    activeWorkstations,
    idleWorkstations,
    faultedWorkstations,
    activeConveyors,
    productsInProduction,
    completedJobs: completedJobsList.length,
    failedJobs,
    totalProducedUnits,
    inspectedUnits,
    acceptedUnits,
    rejectedUnits,
    reworkUnits,
    throughputUnitsPerMin,
    avgCycleTimeS,
    avgWaitingTimeS,
    makespanS,
    onTimeRatePct,
    avgWorkstationUtilPct,
    qualityAcceptancePct,
    downtimeTotalS: totalDowntimeS,
    oee,
  };
}
