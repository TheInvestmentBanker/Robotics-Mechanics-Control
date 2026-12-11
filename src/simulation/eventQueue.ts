/**
 * Deterministic Discrete-Event Priority Queue with Cancellation & Bounded Processing
 * Pure TypeScript — independent of browser timers and rendering FPS.
 */

export type FactoryEventType =
  | 'PRODUCT_ARRIVED'
  | 'SENSOR_TRIGGERED'
  | 'ROBOT_TASK_STARTED'
  | 'ROBOT_TASK_COMPLETED'
  | 'CONVEYOR_STARTED'
  | 'CONVEYOR_STOPPED'
  | 'WORKSTATION_AVAILABLE'
  | 'PRODUCT_ENTERED_ASSEMBLY'
  | 'INSPECTION_PASSED'
  | 'INSPECTION_REJECTED'
  | 'JOB_COMPLETED'
  | 'MACHINE_FAULT'
  | 'MACHINE_RECOVERED';

export interface DiscreteFactoryEvent {
  id: string;
  seq: number;
  timeS: number;
  type: FactoryEventType;
  entityId: string;
  jobId?: string;
  operationId?: string;
  materialId?: string;
  detail: string;
  cancelled: boolean;
}

export class DeterministicEventQueue {
  private items: DiscreteFactoryEvent[] = [];
  private nextSeq = 1;
  private nextIdNum = 1;

  get size(): number {
    return this.items.length;
  }

  schedule(params: {
    timeS: number;
    currentSimTimeS: number;
    type: FactoryEventType;
    entityId: string;
    jobId?: string;
    operationId?: string;
    materialId?: string;
    detail: string;
  }): { ok: true; event: DiscreteFactoryEvent } | { ok: false; reason: string } {
    if (!Number.isFinite(params.timeS) || params.timeS < 0) {
      return { ok: false, reason: `Invalid negative or non-finite timestamp: ${params.timeS}` };
    }
    if (params.timeS + 1e-9 < params.currentSimTimeS) {
      return { ok: false, reason: `Cannot schedule past event (${params.timeS.toFixed(3)}s < ${params.currentSimTimeS.toFixed(3)}s).` };
    }
    const ev: DiscreteFactoryEvent = {
      id: `evt-${this.nextIdNum++}`,
      seq: this.nextSeq++,
      timeS: Math.max(params.currentSimTimeS, params.timeS),
      type: params.type,
      entityId: params.entityId,
      jobId: params.jobId,
      operationId: params.operationId,
      materialId: params.materialId,
      detail: params.detail,
      cancelled: false,
    };
    this.items.push(ev);
    this.items.sort((a, b) => a.timeS - b.timeS || a.seq - b.seq);
    return { ok: true, event: ev };
  }

  peek(): DiscreteFactoryEvent | undefined {
    while (this.items.length > 0 && this.items[0].cancelled) {
      this.items.shift();
    }
    return this.items[0];
  }

  popDue(upToTimeS: number): DiscreteFactoryEvent | null {
    while (this.items.length > 0) {
      const head = this.items[0];
      if (head.cancelled) {
        this.items.shift();
        continue;
      }
      if (head.timeS <= upToTimeS + 1e-9) {
        return this.items.shift()!;
      }
      return null;
    }
    return null;
  }

  cancelById(eventId: string): boolean {
    const found = this.items.find((e) => e.id === eventId && !e.cancelled);
    if (!found) return false;
    found.cancelled = true;
    return true;
  }

  cancelForEntity(entityId: string): number {
    let count = 0;
    for (const ev of this.items) {
      if (!ev.cancelled && ev.entityId === entityId) {
        ev.cancelled = true;
        count++;
      }
    }
    return count;
  }

  cancelForJob(jobId: string): number {
    let count = 0;
    for (const ev of this.items) {
      if (!ev.cancelled && ev.jobId === jobId) {
        ev.cancelled = true;
        count++;
      }
    }
    return count;
  }

  clear(): void {
    this.items = [];
  }

  listPending(): DiscreteFactoryEvent[] {
    return this.items.filter((e) => !e.cancelled);
  }
}
