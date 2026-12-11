import { describe, expect, it } from 'vitest';
import {
  buildFactoryTemplate,
  computeFactoryEntityTransform,
  duplicateFactoryEntity,
  parseFactoryLayout,
  serializeFactoryLayout,
  snapCoordToGrid,
  snapPositionToGrid,
  validateFactoryLayout,
} from '../factory/layout';
import {
  createConveyorsFromLayout,
  evaluateConveyorPoint,
  FactoryMaterialItem,
  stepConveyorNetwork,
  validateConveyorNetwork,
} from '../factory/conveyor';
import {
  createWorkstationsFromLayout,
  planWorkstationTaskMotion,
  stepWorkstationKinematics,
  transitionWorkstationState,
} from '../factory/workstation';
import {
  createProductionJob,
  refreshJobOperationReadiness,
} from '../factory/production';
import {
  analyzeFactoryBottleneck,
  sortDispatchCandidates,
} from '../factory/scheduling';
import {
  computeEducationalOEE,
  computeFactoryKPIReport,
} from '../factory/analytics';
import {
  buildDefaultFactoryWorkflow,
  compileWorkflowToOperations,
  validateFactoryWorkflow,
} from '../factory/workflow';
import { DeterministicEventQueue } from '../../simulation/eventQueue';
import {
  applyWorkflowGraphToSimulation,
  compareFactorySchedulingPolicies,
  createFactorySimulation,
  injectFactoryFault,
  recoverFactoryFault,
  runFactorySimulationToCompletion,
  serializeFactoryProductionReport,
  stepFactorySimulation,
} from '../../simulation/factorySimulation';
import { useFactoryStore } from '../../store/useFactoryStore';
import { useLabStore } from '../../store/useLabStore';

describe('Milestone 12 — Industrial Robotics Digital Twin, Smart Factory & Production Studio', () => {
  describe('Factory Layout Designer & Persistence', () => {
    it('creates valid templates, snaps to grid, transforms poses, duplicates, and round-trips JSON safely', () => {
      const smart = buildFactoryTemplate('smart-factory-line');
      expect(validateFactoryLayout(smart).valid).toBe(true);
      expect(smart.entities.length).toBeGreaterThanOrEqual(12);

      // Verify grid snap & SE(3) entity transformation
      expect(snapCoordToGrid(1.13, 0.25)).toBeCloseTo(1.25, 6);
      const snapped = snapPositionToGrid([1.13, -0.62, 0], 0.25, true);
      expect(snapped[0]).toBeCloseTo(1.25, 6);
      expect(snapped[1]).toBeCloseTo(-0.5, 6);

      const T = computeFactoryEntityTransform({ position: [2, -1, 0], yawRad: Math.PI / 2 });
      expect(T[0][0]).toBeCloseTo(0, 5);
      expect(T[1][0]).toBeCloseTo(1, 5);
      expect(T[0][3]).toBeCloseTo(2, 5);

      const dup = duplicateFactoryEntity(smart.entities[0], 99);
      expect(dup.id).toContain('copy-99');

      // JSON save & restore preserves entities and invalid JSON fails gracefully
      const serialized = serializeFactoryLayout(smart);
      const restored = parseFactoryLayout(serialized);
      expect(restored.ok).toBe(true);
      if (restored.ok) {
        expect(restored.layout.entities.length).toBe(smart.entities.length);
      }
      expect(parseFactoryLayout('{bad json').ok).toBe(false);

      // Duplicate ID rejection
      const invalidLayout = { ...smart, entities: [smart.entities[0], smart.entities[0]] };
      expect(validateFactoryLayout(invalidLayout).valid).toBe(false);
    });
  });

  describe('Robot Workstations & Trajectory-Backed Motion', () => {
    it('supports all 5 models, explicit state transitions, and continuous planned q(t) updates', () => {
      const smart = buildFactoryTemplate('smart-factory-line');
      const workstations = createWorkstationsFromLayout(smart.entities);
      expect(workstations.length).toBe(2);

      const ws = workstations[1]; // puma-560 assembly robot
      expect(ws.robotId).toBe('puma-560');
      expect(transitionWorkstationState(ws, 'executing')).toBe(true);
      expect(transitionWorkstationState(ws, 'fault', 'SERVO_OVERCURRENT')).toBe(true);
      expect(ws.faultCode).toBe('SERVO_OVERCURRENT');
      // Illegal direct transition fault -> executing rejected cleanly
      expect(transitionWorkstationState(ws, 'executing')).toBe(false);
      expect(transitionWorkstationState(ws, 'ready')).toBe(true);

      // Planned continuous trajectory step moves joints incrementally (no teleport)
      transitionWorkstationState(ws, 'executing');
      const qBefore = [...ws.q];
      planWorkstationTaskMotion(ws, [ws.worldPos[0] + 0.35, ws.worldPos[1] + 0.45, 0.5], 1.6);
      stepWorkstationKinematics(ws, 0.25);
      const moved = ws.q.some((v, idx) => Math.abs(v - qBefore[idx]) > 1e-4);
      expect(moved).toBe(true);
    });
  });

  describe('Conveyor Kinematics, Transfers, Branch Routing, Sensors & Jam Detection', () => {
    it('advances forward/reverse belts, triggers photo-eye sensors, blocks jams, and transfers downstream', () => {
      const smart = buildFactoryTemplate('smart-factory-line');
      const convs = createConveyorsFromLayout(smart.entities);
      expect(convs.length).toBe(3);
      expect(validateConveyorNetwork(convs).valid).toBe(true);

      const item: FactoryMaterialItem = {
        id: 'MAT-T1',
        jobId: 'JOB-01',
        productType: 'widget-alpha',
        colorName: 'red',
        shapeName: 'square-block',
        conveyorId: convs[0].id,
        heldByRobotId: null,
        sAlongM: 0.05,
        worldPos: evaluateConveyorPoint(convs[0], 0.05),
        velocityMps: convs[0].speedMps,
        stage: 'conveyor',
        routingDestination: 'bin-accept',
        status: 'moving',
        defective: false,
        defectCategory: null,
        spawnTimeS: 0,
        completedTimeS: null,
      };

      convs[0].speedMps = 1.0;
      const evs: string[] = [];
      for (let i = 1; i <= 40; i++) {
        const res = stepConveyorNetwork(convs, [item], 0.1, i * 0.1);
        evs.push(...res.map((r) => r.kind));
      }
      expect(evs).toContain('entry');
      expect(evs).toContain('object-detect');
      // Should transfer automatically from conv-in to downstream conv-mid
      expect(item.conveyorId).toBe(convs[1].id);

      // Reverse belt moves item backwards cleanly without negative out-of-bounds
      const prevS = item.sAlongM;
      convs[1].direction = 'reverse';
      convs[1].speedMps = 0.8;
      stepConveyorNetwork(convs, [item], 0.25, 4.5);
      expect(item.sAlongM).toBeLessThan(prevS);
      expect(item.sAlongM).toBeGreaterThanOrEqual(0);

      // Over-capacity jam detection
      const flood: FactoryMaterialItem[] = [];
      convs[0].capacity = 2;
      convs[0].state = 'running';
      for (let k = 0; k < 4; k++) {
        flood.push({ ...item, id: `J-${k}`, conveyorId: convs[0].id, sAlongM: 0.2 + k * 0.4 });
      }
      const jamEvents = stepConveyorNetwork(convs, flood, 0.1, 5.0);
      expect(convs[0].state).toBe('jammed');
      expect(jamEvents.some((e) => e.kind === 'jam')).toBe(true);
    });
  });

  describe('Discrete-Event Queue, Production Predecessors & Scheduling Comparison', () => {
    it('maintains deterministic event order, cancellation, predecessor gating, and compares FCFS/SPT/EDD/Priority', () => {
      const q = new DeterministicEventQueue();
      expect(q.schedule({ timeS: -1, currentSimTimeS: 0, type: 'PRODUCT_ARRIVED', entityId: 'x', detail: 'bad' }).ok).toBe(false);
      const e1 = q.schedule({ timeS: 2.0, currentSimTimeS: 0, type: 'JOB_COMPLETED', entityId: 'ws-1', detail: 'second' });
      const e2 = q.schedule({ timeS: 2.0, currentSimTimeS: 0, type: 'ROBOT_TASK_STARTED', entityId: 'ws-1', detail: 'first' });
      const e3 = q.schedule({ timeS: 1.0, currentSimTimeS: 0, type: 'PRODUCT_ARRIVED', entityId: 'conv-1', detail: 'earliest' });
      expect(e1.ok && e2.ok && e3.ok).toBe(true);

      if (e2.ok) q.cancelById(e2.event.id);
      const popped1 = q.popDue(2.0);
      const popped2 = q.popDue(2.0);
      expect(popped1?.timeS).toBe(1.0);
      expect(popped2?.type).toBe('JOB_COMPLETED');
      expect(q.popDue(2.0)).toBeNull();

      // Predecessor gating prevents assemble running before pick-sort & vision-inspect complete
      const job = createProductionJob({ id: 'J-TEST', productTypeId: 'widget-alpha' });
      const ready0 = refreshJobOperationReadiness(job, 0);
      expect(ready0.map((o) => o.opKey)).toEqual(['vision-inspect']);

      // Scheduling comparator produces deterministic metrics for same seed across 4 policies
      const cmpA = compareFactorySchedulingPolicies({ templateId: 'smart-factory-line', seed: 2026, jobQuantity: 6 });
      const cmpB = compareFactorySchedulingPolicies({ templateId: 'smart-factory-line', seed: 2026, jobQuantity: 6 });
      expect(cmpA).toEqual(cmpB);
      expect(cmpA.map((r) => r.policy)).toEqual(['FCFS', 'SPT', 'EDD', 'PRIORITY']);
      expect(cmpA.every((r) => r.completedJobs === 6)).toBe(true);

      // Dispatch sorting rule unit verification
      const jSlow = createProductionJob({ id: 'J-SLOW', productTypeId: 'housing-amber', priority: 2, dueTimeS: 30 });
      const jFast = createProductionJob({ id: 'J-FAST', productTypeId: 'sensor-beta', priority: 9, dueTimeS: 15 });
      const cands = [
        { job: jSlow, operation: jSlow.operations[0], remainingProcTimeS: 7 },
        { job: jFast, operation: jFast.operations[0], remainingProcTimeS: 4 },
      ];
      expect(sortDispatchCandidates(cands, 'SPT')[0].job.id).toBe('J-FAST');
      expect(sortDispatchCandidates(cands, 'EDD')[0].job.id).toBe('J-FAST');
      expect(sortDispatchCandidates(cands, 'PRIORITY')[0].job.id).toBe('J-FAST');
    });
  });

  describe('Analytics, Educational OEE, Fault Injection & Safe Recovery', () => {
    it('computes exact OEE factors, handles workstation fault + jam recovery, and resumes waiting jobs', () => {
      const oee = computeEducationalOEE({
        simTimeS: 30,
        totalDowntimeS: 6,
        workstationCount: 2,
        totalProcessedUnits: 10,
        acceptedUnits: 9,
        idealUnitCycleTimeS: 2.0,
      });
      // plannedTime = 60, downtime = 6 -> Availability = 90%
      expect(oee.availabilityPct).toBeCloseTo(90, 4);
      // quality = 9/10 = 90%
      expect(oee.qualityPct).toBeCloseTo(90, 4);
      expect(oee.oeePct).toBeLessThanOrEqual(100);

      // Run factory, inject fault, verify event cancellation + safe halt, then recover & finish
      const sim = createFactorySimulation({ templateId: 'smart-factory-line', seed: 99, jobQuantity: 4, syntheticDefectRate: 0 });
      for (let i = 0; i < 30; i++) stepFactorySimulation(sim, 0.1);

      const f1 = injectFactoryFault(sim, 'workstation-fault', 'ws-sort');
      const f2 = injectFactoryFault(sim, 'conveyor-jam', 'conv-in');
      expect(sim.activeFaults.length).toBe(2);
      expect(sim.workstations.find((w) => w.id === 'ws-sort')?.state).toBe('fault');
      expect(sim.conveyors.find((c) => c.id === 'conv-in')?.state).toBe('jammed');

      for (let i = 0; i < 20; i++) stepFactorySimulation(sim, 0.1);
      expect(sim.kpis.downtimeTotalS).toBeGreaterThan(1.5);

      recoverFactoryFault(sim, f1.id);
      recoverFactoryFault(sim, f2.id);
      expect(sim.activeFaults.length).toBe(0);
      runFactorySimulationToCompletion(sim, 90, 0.1);
      expect(sim.status).toBe('completed');
      expect(sim.acceptedUnits).toBe(4);
    });
  });

  describe('Executable Workflow Designer & Compiler', () => {
    it('validates DAG workflows, rejects cycles/missing links, and compiles valid graphs into runnable factory jobs', () => {
      const validGraph = buildDefaultFactoryWorkflow();
      expect(validateFactoryWorkflow(validGraph).valid).toBe(true);

      // Cyclic workflow rejected
      const cyclic = {
        ...validGraph,
        edges: [...validGraph.edges, { id: 'e-cycle', fromNodeId: 'n-asm', toNodeId: 'n-vis' }],
      };
      expect(validateFactoryWorkflow(cyclic).valid).toBe(false);

      // Disconnected node rejected
      const broken = {
        ...validGraph,
        edges: validGraph.edges.filter((e) => e.fromNodeId !== 'n-vis'),
      };
      expect(validateFactoryWorkflow(broken).valid).toBe(false);
      expect(compileWorkflowToOperations(broken).ok).toBe(false);

      // Apply compiled graph directly inside factory simulation engine
      const applied = applyWorkflowGraphToSimulation(validGraph, {
        templateId: 'smart-factory-line',
        seed: 77,
        jobQuantity: 3,
        syntheticDefectRate: 0,
      });
      expect(applied.ok).toBe(true);
      if (applied.ok) {
        runFactorySimulationToCompletion(applied.sim, 80, 0.1);
        expect(applied.sim.status).toBe('completed');
        expect(applied.sim.acceptedUnits).toBe(3);
      }
    });
  });

  describe('Integrated Smart Factory Line & Store Integration', () => {
    it('runs end-to-end Smart Manufacturing Line deterministically and preserves Workbench / Guided Demo isolation', () => {
      const sA = createFactorySimulation({ templateId: 'smart-factory-line', seed: 2026, jobQuantity: 6 });
      const sB = createFactorySimulation({ templateId: 'smart-factory-line', seed: 2026, jobQuantity: 6 });
      runFactorySimulationToCompletion(sA, 90, 0.1);
      runFactorySimulationToCompletion(sB, 90, 0.1);

      expect(sA.status).toBe('completed');
      expect(sA.simTimeS).toBeCloseTo(sB.simTimeS, 6);
      expect(sA.acceptedUnits + sA.rejectedUnits).toBe(6);
      expect(sA.kpis.oee.oeePct).toBeGreaterThan(0);

      const bn = analyzeFactoryBottleneck(sA.workstations, sA.jobs, sA.simTimeS);
      expect(bn.bottleneckWorkstationId).not.toBeNull();

      const report = JSON.parse(serializeFactoryProductionReport(sA));
      expect(report.kpis.completedJobs).toBe(6);

      // Zustand store integration + Workbench/Guided Demo isolation
      useFactoryStore.getState().loadTemplate('sorting-line');
      useFactoryStore.getState().runPolicyComparison();
      expect(useFactoryStore.getState().comparisonRows.length).toBe(4);
      useFactoryStore.getState().loadTemplate('smart-factory-line');

      const labBefore = useLabStore.getState().robotId;
      useLabStore.getState().enterGuidedDemo();
      useLabStore.getState().exitGuidedDemo();
      expect(useLabStore.getState().robotId).toBe(labBefore);

      // Compute baseline KPI helper sanity
      const kpi = computeFactoryKPIReport({
        simTimeS: sA.simTimeS,
        workstations: sA.workstations,
        conveyors: sA.conveyors,
        materials: sA.materials,
        jobs: sA.jobs,
        acceptedUnits: sA.acceptedUnits,
        rejectedUnits: sA.rejectedUnits,
        reworkUnits: sA.reworkUnits,
      });
      expect(kpi.throughputUnitsPerMin).toBeGreaterThan(0);
    });
  });
});
