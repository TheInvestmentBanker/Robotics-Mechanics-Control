/**
 * Conveyor Belts, Routing Network, Material Tracking & Conveyor Sensors
 * Pure TypeScript — deterministic fixed-timestep kinematics & graph routing.
 */

import { clamp, Vec3 } from '../matrix';
import type { FactoryEntitySpec } from './layout';

export type ConveyorDirection = 'forward' | 'reverse' | 'stopped';
export type ConveyorOperatingState = 'running' | 'stopped' | 'jammed' | 'fault';
export type ConveyorCurveKind = 'straight' | 'curved-left' | 'curved-right';

export type ConveyorSensorKind = 'entry' | 'position' | 'object-detect' | 'exit' | 'jam';

export interface ConveyorSensor {
  id: string;
  conveyorId: string;
  kind: ConveyorSensorKind;
  positionAlongM: number;
  triggered: boolean;
  triggeredMaterialId: string | null;
  lastTriggeredTimeS: number | null;
}

export interface ConveyorSegment {
  id: string;
  name: string;
  startPos: Vec3; // World endpoint at s = 0
  yawRad: number; // Travel heading along +u
  lengthM: number;
  widthM: number;
  heightM: number;
  speedMps: number; // Nominal positive belt speed (m/s)
  direction: ConveyorDirection;
  state: ConveyorOperatingState;
  capacity: number;
  curveKind: ConveyorCurveKind;
  nextConveyorIds: string[]; // Downstream connections (1 = linear, 2+ = branch)
  prevConveyorIds: string[];
  branchGateMode: 'default' | 'reject-branch' | 'alternating';
  sensors: ConveyorSensor[];
}

export type MaterialStage =
  | 'arrival'
  | 'conveyor'
  | 'vision-inspect'
  | 'robot-pick'
  | 'assembly'
  | 'qc-inspect'
  | 'packaging'
  | 'storage'
  | 'rejected';

export type MaterialStatus =
  | 'queued'
  | 'moving'
  | 'holding'
  | 'inspecting'
  | 'assembling'
  | 'packaging'
  | 'completed'
  | 'rejected'
  | 'rework'
  | 'faulted';

export interface FactoryMaterialItem {
  id: string;
  jobId: string;
  productType: string;
  colorName: 'red' | 'cyan' | 'amber';
  shapeName: 'square-block' | 'cylinder';
  conveyorId: string | null;
  heldByRobotId: string | null;
  sAlongM: number; // Normalized / metric distance along active conveyor [0, lengthM]
  worldPos: Vec3;
  velocityMps: number;
  stage: MaterialStage;
  routingDestination: string;
  status: MaterialStatus;
  defective: boolean;
  defectCategory: string | null;
  spawnTimeS: number;
  completedTimeS: number | null;
}

export interface ConveyorSensorEvent {
  timeS: number;
  sensorId: string;
  conveyorId: string;
  kind: ConveyorSensorKind;
  materialId: string | null;
}

/** Computes 3D World coordinates at normalized/metric distance s along a straight or curved segment. */
export function evaluateConveyorPoint(seg: ConveyorSegment, sAlongM: number): Vec3 {
  const s = clamp(sAlongM, 0, seg.lengthM);
  const ux = Math.cos(seg.yawRad);
  const uy = Math.sin(seg.yawRad);
  const nx = -uy;
  const ny = ux;
  let lateral = 0;
  if (seg.curveKind !== 'straight') {
    const frac = s / Math.max(0.1, seg.lengthM);
    const sign = seg.curveKind === 'curved-left' ? 1 : -1;
    lateral = sign * 0.35 * Math.sin(Math.PI * frac);
  }
  return [
    seg.startPos[0] + ux * s + nx * lateral,
    seg.startPos[1] + uy * s + ny * lateral,
    seg.startPos[2] + seg.heightM + 0.045,
  ];
}

/** Builds default connected conveyors directly from layout conveyor entities. */
export function createConveyorsFromLayout(entities: FactoryEntitySpec[]): ConveyorSegment[] {
  const convEntities = entities
    .filter((e) => e.kind === 'conveyor')
    .sort((a, b) => a.position[0] - b.position[0]);

  const segments: ConveyorSegment[] = convEntities.map((e) => {
    const len = Math.max(0.8, e.dimensions[0]);
    const w = Math.max(0.3, e.dimensions[1]);
    const h = Math.max(0.25, e.dimensions[2]);
    const ux = Math.cos(e.yawRad);
    const uy = Math.sin(e.yawRad);
    const startPos: Vec3 = [
      e.position[0] - 0.5 * len * ux,
      e.position[1] - 0.5 * len * uy,
      e.position[2],
    ];
    return {
      id: e.id,
      name: e.name,
      startPos,
      yawRad: e.yawRad,
      lengthM: len,
      widthM: w,
      heightM: h,
      speedMps: 0.48,
      direction: 'forward',
      state: 'running',
      capacity: Math.max(2, Math.floor(len / 0.45)),
      curveKind: 'straight',
      nextConveyorIds: [],
      prevConveyorIds: [],
      branchGateMode: 'default',
      sensors: [
        { id: `${e.id}-sens-entry`, conveyorId: e.id, kind: 'entry', positionAlongM: 0.15, triggered: false, triggeredMaterialId: null, lastTriggeredTimeS: null },
        { id: `${e.id}-sens-mid`, conveyorId: e.id, kind: 'object-detect', positionAlongM: len * 0.5, triggered: false, triggeredMaterialId: null, lastTriggeredTimeS: null },
        { id: `${e.id}-sens-exit`, conveyorId: e.id, kind: 'exit', positionAlongM: Math.max(0.25, len - 0.15), triggered: false, triggeredMaterialId: null, lastTriggeredTimeS: null },
        { id: `${e.id}-sens-jam`, conveyorId: e.id, kind: 'jam', positionAlongM: len * 0.85, triggered: false, triggeredMaterialId: null, lastTriggeredTimeS: null },
      ],
    };
  });

  // Chain collinear segments along +X automatically when gaps < 1.2m
  for (let i = 0; i < segments.length - 1; i++) {
    const a = segments[i];
    const b = segments[i + 1];
    const endA = evaluateConveyorPoint(a, a.lengthM);
    const gap = Math.hypot(b.startPos[0] - endA[0], b.startPos[1] - endA[1]);
    if (gap < 1.4) {
      a.nextConveyorIds.push(b.id);
      b.prevConveyorIds.push(a.id);
    }
  }
  return segments;
}

/** Validates routing references, capacity constraints, and isolated loops. */
export function validateConveyorNetwork(segments: ConveyorSegment[]): { valid: boolean; issues: string[] } {
  const issues: string[] = [];
  const ids = new Set(segments.map((s) => s.id));
  for (const seg of segments) {
    if (seg.capacity < 1) issues.push(`Conveyor "${seg.name}" has capacity < 1.`);
    if (seg.speedMps < 0 || !Number.isFinite(seg.speedMps)) {
      issues.push(`Conveyor "${seg.name}" has invalid speed ${seg.speedMps}.`);
    }
    for (const nextId of seg.nextConveyorIds) {
      if (!ids.has(nextId)) {
        issues.push(`Conveyor "${seg.name}" points to missing downstream conveyor "${nextId}".`);
      }
      if (nextId === seg.id) {
        issues.push(`Conveyor "${seg.name}" connects directly to itself.`);
      }
    }
  }
  return { valid: issues.length === 0, issues };
}

/** Advances items on active belts, handles spacing/blocking/reverse/transfers, and emits sensor triggers. */
export function stepConveyorNetwork(
  segments: ConveyorSegment[],
  materials: FactoryMaterialItem[],
  dt: number,
  simTimeS: number,
  options?: { minItemSpacingM?: number; autoTransferToNext?: boolean }
): ConveyorSensorEvent[] {
  const events: ConveyorSensorEvent[] = [];
  const segMap = new Map(segments.map((s) => [s.id, s]));
  const minSpacing = options?.minItemSpacingM ?? 0.32;
  const autoTransfer = options?.autoTransferToNext ?? true;

  // Reset instantaneous sensor edge state; edge transitions record events
  const prevTrig = new Map<string, boolean>();
  for (const seg of segments) {
    for (const sens of seg.sensors) {
      prevTrig.set(sens.id, sens.triggered);
      sens.triggered = false;
      sens.triggeredMaterialId = null;
    }
  }

  for (const seg of segments) {
    const itemsOnBelt = materials
      .filter((m) => m.conveyorId === seg.id && m.heldByRobotId === null)
      .sort((a, b) => (seg.direction === 'reverse' ? a.sAlongM - b.sAlongM : b.sAlongM - a.sAlongM));

    // Jam detection if capacity exceeded or belt explicitly jammed
    const jammed = seg.state === 'jammed' || itemsOnBelt.length > seg.capacity;
    if (jammed && seg.state === 'running') {
      seg.state = 'jammed';
    }

    const signedSpeed =
      seg.state !== 'running' || seg.direction === 'stopped'
        ? 0
        : seg.direction === 'reverse'
        ? -Math.max(0, seg.speedMps)
        : Math.max(0, seg.speedMps);

    for (let idx = 0; idx < itemsOnBelt.length; idx++) {
      const item = itemsOnBelt[idx];
      if (item.status === 'inspecting' || item.status === 'assembling' || item.status === 'packaging' || item.status === 'holding') {
        item.velocityMps = 0;
        item.worldPos = evaluateConveyorPoint(seg, item.sAlongM);
        continue;
      }

      if (signedSpeed === 0) {
        item.velocityMps = 0;
        item.worldPos = evaluateConveyorPoint(seg, item.sAlongM);
        continue;
      }

      let targetS = item.sAlongM + signedSpeed * dt;
      // Enforce spacing behind leading item on belt so parts queue physically rather than overlapping
      if (idx > 0) {
        const leader = itemsOnBelt[idx - 1];
        if (signedSpeed > 0) {
          targetS = Math.min(targetS, leader.sAlongM - minSpacing);
        } else {
          targetS = Math.max(targetS, leader.sAlongM + minSpacing);
        }
      }

      if (signedSpeed > 0 && targetS >= seg.lengthM - 0.08) {
        const nextSegId =
          seg.nextConveyorIds.length > 1 && seg.branchGateMode === 'reject-branch'
            ? seg.nextConveyorIds[1]
            : seg.nextConveyorIds[0];
        const nextSeg = nextSegId ? segMap.get(nextSegId) : undefined;
        const nextItems = nextSeg
          ? materials.filter((m) => m.conveyorId === nextSeg.id && m.heldByRobotId === null)
          : [];
        const entryFree =
          nextSeg &&
          nextSeg.state === 'running' &&
          nextItems.length < nextSeg.capacity &&
          nextItems.every((o) => o.sAlongM > minSpacing);

        if (autoTransfer && nextSeg && entryFree) {
          item.conveyorId = nextSeg.id;
          item.sAlongM = 0.05;
          item.velocityMps = nextSeg.speedMps;
          item.worldPos = evaluateConveyorPoint(nextSeg, item.sAlongM);
          continue;
        }
        targetS = seg.lengthM - 0.08;
        item.velocityMps = 0;
        item.status = 'holding';
      } else if (signedSpeed < 0 && targetS <= 0.06) {
        targetS = 0.06;
        item.velocityMps = 0;
        item.status = 'holding';
      } else {
        item.velocityMps = signedSpeed;
        if (item.status === 'queued') item.status = 'moving';
      }

      item.sAlongM = clamp(targetS, 0, seg.lengthM);
      item.worldPos = evaluateConveyorPoint(seg, item.sAlongM);
    }

    // Evaluate sensors from actual simulated object positions
    for (const sens of seg.sensors) {
      if (sens.kind === 'jam') {
        if (seg.state === 'jammed') {
          sens.triggered = true;
          sens.triggeredMaterialId = itemsOnBelt[0]?.id ?? null;
        }
      } else {
        const hit = itemsOnBelt.find((m) => Math.abs(m.sAlongM - sens.positionAlongM) <= 0.16);
        if (hit) {
          sens.triggered = true;
          sens.triggeredMaterialId = hit.id;
        }
      }

      if (sens.triggered && !prevTrig.get(sens.id)) {
        sens.lastTriggeredTimeS = simTimeS;
        events.push({
          timeS: simTimeS,
          sensorId: sens.id,
          conveyorId: seg.id,
          kind: sens.kind,
          materialId: sens.triggeredMaterialId,
        });
      }
    }
  }

  return events;
}
