/**
 * Dedicated Zustand Store for Smart Factory & Digital Twin Simulation Studio (Milestone 12)
 * Strictly decoupled from robotics manipulator Workbench / Guided Demo state.
 */

import { create } from 'zustand';
import {
  buildFactoryTemplate,
  duplicateFactoryEntity,
  FactoryEntityKind,
  FactoryEntitySpec,
  FactoryLayout,
  FactoryTemplateId,
  parseFactoryLayout,
  serializeFactoryLayout,
  snapPositionToGrid,
} from '../math/factory/layout';
import type { ConveyorDirection } from '../math/factory/conveyor';
import type { FactoryFaultType } from '../math/factory/faults';
import { createProductionJob } from '../math/factory/production';
import type { SchedulingComparisonRow, SchedulingPolicy } from '../math/factory/scheduling';
import {
  buildDefaultFactoryWorkflow,
  FactoryWorkflowGraph,
  validateFactoryWorkflow,
  WorkflowNode,
  WorkflowNodeType,
} from '../math/factory/workflow';
import type { WorkstationState } from '../math/factory/workstation';
import {
  applyWorkflowGraphToSimulation,
  compareFactorySchedulingPolicies,
  createFactorySimulation,
  FactorySimulationState,
  injectFactoryFault,
  recoverAllFactoryFaults,
  recoverFactoryFault,
  serializeFactoryProductionReport,
  stepFactorySimulation,
} from '../simulation/factorySimulation';
import { cloneDHRows, ROBOT_PRESETS, type RobotId } from '../math/robots';
import { Vec3 } from '../math/matrix';

export type FactorySubTab =
  | 'overview'
  | 'designer'
  | 'stations'
  | 'jobs'
  | 'quality'
  | 'twin'
  | 'workflow';

export type FactoryCameraPreset = 'iso' | 'top' | 'line' | 'inspect';

interface FactoryStoreState {
  activeSubTab: FactorySubTab;
  templateId: FactoryTemplateId;
  seed: number;
  jobQuantity: number;
  conveyorSpeedMps: number;
  stationCycleMultiplier: number;
  schedulingPolicy: SchedulingPolicy;
  syntheticDefectRate: number;
  simSpeed: number; // 0.5x .. 4x
  playing: boolean;
  cameraPreset: FactoryCameraPreset;
  cameraResetNonce: number;

  selectedEntityId: string | null;
  layout: FactoryLayout;
  sim: FactorySimulationState;
  simVersion: number; // bumped cleanly on step/mutation without copying deep graphs in React selectors

  comparisonRows: SchedulingComparisonRow[];
  workflowGraph: FactoryWorkflowGraph;
  workflowErrors: string[];
  workflowWarnings: string[];
  workflowApplied: boolean;
  statusBanner: string | null;

  // Navigation & Camera
  setActiveSubTab: (tab: FactorySubTab) => void;
  setCameraPreset: (preset: FactoryCameraPreset) => void;
  clearStatusBanner: () => void;

  // Simulation Playback & Parameters
  setSimConfig: (patch: {
    templateId?: FactoryTemplateId;
    seed?: number;
    jobQuantity?: number;
    conveyorSpeedMps?: number;
    stationCycleMultiplier?: number;
    schedulingPolicy?: SchedulingPolicy;
    syntheticDefectRate?: number;
    simSpeed?: number;
  }) => void;
  loadTemplate: (templateId: FactoryTemplateId) => void;
  startOrResume: () => void;
  pauseSimulation: () => void;
  resetSimulation: () => void;
  stepOnce: (dt?: number) => void;
  tickFrame: (wallDt: number) => void;

  // Feature A: Factory Environment Designer
  selectEntity: (id: string | null) => void;
  addEntity: (kind: FactoryEntityKind) => void;
  updateEntityPose: (id: string, pos: Vec3, yawRad?: number) => void;
  toggleEntityVisible: (id: string) => void;
  duplicateEntity: (id: string) => void;
  deleteEntity: (id: string) => void;
  setGridSnap: (snap: boolean, stepM?: number) => void;
  exportLayoutJSON: () => string;
  importLayoutJSON: (json: string) => { ok: boolean; error?: string };

  // Feature B & C: Workstations & Conveyors
  setWorkstationRobotModel: (wsId: string, model: RobotId) => void;
  setWorkstationState: (wsId: string, state: WorkstationState) => void;
  setConveyorControl: (
    convId: string,
    patch: { speedMps?: number; direction?: ConveyorDirection; state?: 'running' | 'stopped' | 'jammed' }
  ) => void;
  setConveyorBranchMode: (convId: string, mode: 'default' | 'reject-branch' | 'alternating') => void;

  // Feature E & F: Jobs & Scheduling
  addCustomProductionJob: (productTypeId: string, priority: number, dueOffsetS: number) => void;
  runPolicyComparison: () => void;

  // Feature I: Fault Injection & Recovery
  injectFault: (faultType: FactoryFaultType, entityId?: string) => void;
  recoverFault: (faultId: string) => void;
  recoverAllFaults: () => void;

  // Feature J: Executable Workflow Designer
  addWorkflowNode: (type: WorkflowNodeType, label: string, workstationId?: string) => void;
  connectWorkflowNodes: (fromNodeId: string, toNodeId: string) => void;
  removeWorkflowNode: (nodeId: string) => void;
  validateAndCompileWorkflow: () => boolean;
  resetDefaultWorkflow: () => void;

  // Feature K Report
  exportProductionReportJSON: () => string;
}

function makeInitialSim(templateId: FactoryTemplateId = 'smart-factory-line') {
  const sim = createFactorySimulation({
    templateId,
    seed: 2026,
    jobQuantity: 6,
    conveyorSpeedMps: 0.55,
    stationCycleMultiplier: 1.0,
    schedulingPolicy: 'FCFS',
    syntheticDefectRate: 0.14,
  });
  return sim;
}

let preStepPlcHook: ((sim: FactorySimulationState, dt: number) => void) | null = null;
export function registerFactoryPlcPreStepHook(
  fn: ((sim: FactorySimulationState, dt: number) => void) | null
): void {
  preStepPlcHook = fn;
}

const initialSim = makeInitialSim('smart-factory-line');
const initialWorkflow = buildDefaultFactoryWorkflow();

export const useFactoryStore = create<FactoryStoreState>((set, get) => ({
  activeSubTab: 'overview',
  templateId: 'smart-factory-line',
  seed: 2026,
  jobQuantity: 6,
  conveyorSpeedMps: 0.55,
  stationCycleMultiplier: 1.0,
  schedulingPolicy: 'FCFS',
  syntheticDefectRate: 0.14,
  simSpeed: 1.0,
  playing: false,
  cameraPreset: 'iso',
  cameraResetNonce: 0,

  selectedEntityId: 'ws-asm',
  layout: initialSim.layout,
  sim: initialSim,
  simVersion: 0,

  comparisonRows: [],
  workflowGraph: initialWorkflow,
  workflowErrors: [],
  workflowWarnings: [],
  workflowApplied: false,
  statusBanner: null,

  setActiveSubTab: (tab) => set({ activeSubTab: tab }),
  setCameraPreset: (preset) => set((s) => ({ cameraPreset: preset, cameraResetNonce: s.cameraResetNonce + 1 })),
  clearStatusBanner: () => set({ statusBanner: null }),

  setSimConfig: (patch) =>
    set((s) => {
      const nextPolicy = patch.schedulingPolicy ?? s.schedulingPolicy;
      const nextSpeed = patch.conveyorSpeedMps ?? s.conveyorSpeedMps;
      const nextDefect = patch.syntheticDefectRate ?? s.syntheticDefectRate;
      const sim = s.sim;
      sim.config.schedulingPolicy = nextPolicy;
      sim.config.conveyorSpeedMps = nextSpeed;
      sim.config.syntheticDefectRate = nextDefect;
      for (const c of sim.conveyors) c.speedMps = nextSpeed;

      const structuralChange =
        (patch.jobQuantity !== undefined && patch.jobQuantity !== s.jobQuantity) ||
        (patch.seed !== undefined && patch.seed !== s.seed) ||
        (patch.stationCycleMultiplier !== undefined && patch.stationCycleMultiplier !== s.stationCycleMultiplier);

      if (structuralChange) {
        const rebuilt = createFactorySimulation({
          templateId: s.templateId,
          customLayout: s.layout,
          seed: patch.seed ?? s.seed,
          jobQuantity: patch.jobQuantity ?? s.jobQuantity,
          conveyorSpeedMps: nextSpeed,
          stationCycleMultiplier: patch.stationCycleMultiplier ?? s.stationCycleMultiplier,
          schedulingPolicy: nextPolicy,
          syntheticDefectRate: nextDefect,
        });
        return {
          seed: patch.seed ?? s.seed,
          jobQuantity: patch.jobQuantity ?? s.jobQuantity,
          conveyorSpeedMps: nextSpeed,
          stationCycleMultiplier: patch.stationCycleMultiplier ?? s.stationCycleMultiplier,
          schedulingPolicy: nextPolicy,
          syntheticDefectRate: nextDefect,
          simSpeed: patch.simSpeed ?? s.simSpeed,
          playing: false,
          sim: rebuilt,
          simVersion: s.simVersion + 1,
          statusBanner: `Rebuilt factory simulation (${rebuilt.jobs.length} jobs, seed ${rebuilt.config.seed}).`,
        };
      }

      return {
        schedulingPolicy: nextPolicy,
        conveyorSpeedMps: nextSpeed,
        syntheticDefectRate: nextDefect,
        simSpeed: patch.simSpeed ?? s.simSpeed,
        simVersion: s.simVersion + 1,
      };
    }),

  loadTemplate: (templateId) =>
    set((s) => {
      const nextLayout = buildFactoryTemplate(templateId);
      const nextSim = createFactorySimulation({
        templateId,
        customLayout: nextLayout,
        seed: s.seed,
        jobQuantity: s.jobQuantity,
        conveyorSpeedMps: s.conveyorSpeedMps,
        stationCycleMultiplier: s.stationCycleMultiplier,
        schedulingPolicy: s.schedulingPolicy,
        syntheticDefectRate: s.syntheticDefectRate,
      });
      return {
        templateId,
        layout: nextLayout,
        selectedEntityId: nextLayout.entities[0]?.id ?? null,
        playing: false,
        sim: nextSim,
        simVersion: s.simVersion + 1,
        comparisonRows: [],
        workflowApplied: false,
        cameraResetNonce: s.cameraResetNonce + 1,
        statusBanner: `Loaded template: "${nextLayout.name}".`,
      };
    }),

  startOrResume: () =>
    set((s) => {
      if (s.sim.status === 'completed') {
        const nextSim = createFactorySimulation({
          templateId: s.templateId,
          customLayout: s.layout,
          seed: s.seed,
          jobQuantity: s.jobQuantity,
          conveyorSpeedMps: s.conveyorSpeedMps,
          stationCycleMultiplier: s.stationCycleMultiplier,
          schedulingPolicy: s.schedulingPolicy,
          syntheticDefectRate: s.syntheticDefectRate,
        });
        return { sim: nextSim, playing: true, simVersion: s.simVersion + 1, statusBanner: 'Restarted factory production line.' };
      }
      return { playing: true, statusBanner: 'Factory discrete-event simulation running.' };
    }),

  pauseSimulation: () =>
    set((s) => {
      if (s.sim.status === 'running') s.sim.status = 'paused';
      return { playing: false, simVersion: s.simVersion + 1 };
    }),

  resetSimulation: () =>
    set((s) => {
      const nextSim = createFactorySimulation({
        templateId: s.templateId,
        customLayout: s.layout,
        seed: s.seed,
        jobQuantity: s.jobQuantity,
        conveyorSpeedMps: s.conveyorSpeedMps,
        stationCycleMultiplier: s.stationCycleMultiplier,
        schedulingPolicy: s.schedulingPolicy,
        syntheticDefectRate: s.syntheticDefectRate,
      });
      return {
        playing: false,
        sim: nextSim,
        simVersion: s.simVersion + 1,
        workflowApplied: false,
        statusBanner: 'Factory simulation reset to t = 0.0 s.',
      };
    }),

  stepOnce: (dt = 0.2) =>
    set((s) => {
      if (preStepPlcHook) preStepPlcHook(s.sim, dt);
      stepFactorySimulation(s.sim, dt);
      return {
        playing: s.sim.status === 'completed' ? false : s.playing,
        simVersion: s.simVersion + 1,
      };
    }),

  tickFrame: (wallDt) => {
    const s = get();
    if (!s.playing) return;
    const simDt = Math.min(0.2, wallDt * s.simSpeed);
    if (preStepPlcHook) preStepPlcHook(s.sim, simDt);
    stepFactorySimulation(s.sim, simDt);
    set({
      playing: s.sim.status === 'completed' ? false : true,
      simVersion: s.simVersion + 1,
    });
  },

  selectEntity: (id) => set({ selectedEntityId: id }),

  addEntity: (kind) =>
    set((s) => {
      const n = s.layout.entities.length + 1;
      const defaults: Record<FactoryEntityKind, { dims: Vec3; name: string; color?: string; robot?: RobotId }> = {
        workstation: { dims: [0.6, 0.6, 0.46], name: `Workstation ${n}`, color: '#22d3ee', robot: 'puma-560' },
        'mobile-robot': { dims: [0.58, 0.46, 0.34], name: `AGV Unit ${n}`, color: '#0ea5e9' },
        conveyor: { dims: [2.2, 0.5, 0.46], name: `Conveyor ${n}` },
        workbench: { dims: [0.95, 0.6, 0.55], name: `Workbench ${n}` },
        rack: { dims: [0.95, 0.6, 1.4], name: `Storage Rack ${n}` },
        inspection: { dims: [0.5, 0.68, 1.15], name: `Vision Station ${n}`, color: '#a855f7' },
        assembly: { dims: [0.75, 0.65, 0.46], name: `Assembly Station ${n}`, color: '#f59e0b' },
        packaging: { dims: [0.7, 0.6, 0.58], name: `Packaging Station ${n}`, color: '#38bdf8' },
        bin: { dims: [0.58, 0.58, 0.4], name: `Product Bin ${n}`, color: '#10b981' },
        obstacle: { dims: [0.6, 0.6, 1.4], name: `Obstacle ${n}`, color: '#64748b' },
        'safety-zone': { dims: [2.5, 2.0, 0.02], name: `Safety Zone ${n}`, color: '#f59e0b' },
      };
      const cfg = defaults[kind];
      const snapped = snapPositionToGrid([((n % 5) - 2) * 0.85, ((Math.floor(n / 5) % 3) - 1) * 1.1, kind === 'safety-zone' ? 0.01 : 0], s.layout.gridStepM, s.layout.snapToGrid);
      const newEnt: FactoryEntitySpec = {
        id: `ent-${kind}-${n}`,
        kind,
        name: cfg.name,
        position: snapped,
        yawRad: 0,
        dimensions: cfg.dims,
        visible: true,
        robotModel: cfg.robot,
        colorHex: cfg.color,
      };
      const nextLayout: FactoryLayout = { ...s.layout, entities: [...s.layout.entities, newEnt] };
      const rebuilt = createFactorySimulation({
        templateId: s.templateId,
        customLayout: nextLayout,
        seed: s.seed,
        jobQuantity: s.jobQuantity,
        conveyorSpeedMps: s.conveyorSpeedMps,
        stationCycleMultiplier: s.stationCycleMultiplier,
        schedulingPolicy: s.schedulingPolicy,
        syntheticDefectRate: s.syntheticDefectRate,
      });
      return {
        layout: nextLayout,
        selectedEntityId: newEnt.id,
        sim: rebuilt,
        playing: false,
        simVersion: s.simVersion + 1,
        statusBanner: `Added ${cfg.name} cleanly to factory layout.`,
      };
    }),

  updateEntityPose: (id, pos, yawRad) =>
    set((s) => {
      const snapped = snapPositionToGrid(pos, s.layout.gridStepM, s.layout.snapToGrid);
      const entities = s.layout.entities.map((e) =>
        e.id === id ? { ...e, position: snapped, yawRad: yawRad ?? e.yawRad } : e
      );
      const nextLayout = { ...s.layout, entities };
      const ws = s.sim.workstations.find((w) => w.id === id);
      if (ws) {
        ws.worldPos = [...snapped];
        if (yawRad !== undefined) ws.yawRad = yawRad;
      }
      return { layout: nextLayout, simVersion: s.simVersion + 1 };
    }),

  toggleEntityVisible: (id) =>
    set((s) => ({
      layout: {
        ...s.layout,
        entities: s.layout.entities.map((e) => (e.id === id ? { ...e, visible: !e.visible } : e)),
      },
      simVersion: s.simVersion + 1,
    })),

  duplicateEntity: (id) =>
    set((s) => {
      const orig = s.layout.entities.find((e) => e.id === id);
      if (!orig) return s;
      const copy = duplicateFactoryEntity(orig, s.layout.entities.length + 1);
      const nextLayout = { ...s.layout, entities: [...s.layout.entities, copy] };
      return {
        layout: nextLayout,
        selectedEntityId: copy.id,
        simVersion: s.simVersion + 1,
        statusBanner: `Duplicated "${orig.name}".`,
      };
    }),

  deleteEntity: (id) =>
    set((s) => {
      const entities = s.layout.entities.filter((e) => e.id !== id);
      const nextLayout = { ...s.layout, entities };
      const rebuilt = createFactorySimulation({
        templateId: s.templateId,
        customLayout: nextLayout,
        seed: s.seed,
        jobQuantity: s.jobQuantity,
        conveyorSpeedMps: s.conveyorSpeedMps,
        stationCycleMultiplier: s.stationCycleMultiplier,
        schedulingPolicy: s.schedulingPolicy,
        syntheticDefectRate: s.syntheticDefectRate,
      });
      return {
        layout: nextLayout,
        selectedEntityId: entities[0]?.id ?? null,
        sim: rebuilt,
        playing: false,
        simVersion: s.simVersion + 1,
        statusBanner: `Deleted entity "${id}".`,
      };
    }),

  setGridSnap: (snap, stepM) =>
    set((s) => ({
      layout: {
        ...s.layout,
        snapToGrid: snap,
        gridStepM: stepM ?? s.layout.gridStepM,
      },
    })),

  exportLayoutJSON: () => serializeFactoryLayout(get().layout),

  importLayoutJSON: (raw) => {
    const parsed = parseFactoryLayout(raw);
    if (!parsed.ok) return { ok: false, error: parsed.error };
    const s = get();
    const rebuilt = createFactorySimulation({
      templateId: parsed.layout.templateId,
      customLayout: parsed.layout,
      seed: s.seed,
      jobQuantity: s.jobQuantity,
      conveyorSpeedMps: s.conveyorSpeedMps,
      stationCycleMultiplier: s.stationCycleMultiplier,
      schedulingPolicy: s.schedulingPolicy,
      syntheticDefectRate: s.syntheticDefectRate,
    });
    set({
      layout: parsed.layout,
      templateId: parsed.layout.templateId,
      selectedEntityId: parsed.layout.entities[0]?.id ?? null,
      sim: rebuilt,
      playing: false,
      simVersion: s.simVersion + 1,
      statusBanner: `Imported layout "${parsed.layout.name}" (${parsed.layout.entities.length} entities).`,
    });
    return { ok: true };
  },

  setWorkstationRobotModel: (wsId, model) =>
    set((s) => {
      const entities = s.layout.entities.map((e) => (e.id === wsId ? { ...e, robotModel: model } : e));
      const ws = s.sim.workstations.find((w) => w.id === wsId);
      if (ws) {
        const preset = ROBOT_PRESETS[model];
        ws.robotId = model;
        ws.dhRows = cloneDHRows(preset.dh);
        ws.qHome = [...preset.readyPose];
        ws.q = [...preset.readyPose];
      }
      return {
        layout: { ...s.layout, entities },
        simVersion: s.simVersion + 1,
        statusBanner: `Assigned ${ROBOT_PRESETS[model].name} to ${ws?.name ?? wsId}.`,
      };
    }),

  setWorkstationState: (wsId, nextState) =>
    set((s) => {
      const ws = s.sim.workstations.find((w) => w.id === wsId);
      if (ws) {
        if (nextState === 'ready' && ws.state === 'fault') {
          const matching = s.sim.activeFaults.find((f) => f.affectedEntityId === wsId);
          if (matching) recoverFactoryFault(s.sim, matching.id);
        }
        ws.state = nextState;
        if (nextState === 'ready') ws.faultCode = null;
      }
      return { simVersion: s.simVersion + 1 };
    }),

  setConveyorControl: (convId, patch) =>
    set((s) => {
      const conv = s.sim.conveyors.find((c) => c.id === convId);
      if (conv) {
        if (patch.speedMps !== undefined) conv.speedMps = Math.max(0, Math.min(2.0, patch.speedMps));
        if (patch.direction !== undefined) conv.direction = patch.direction;
        if (patch.state !== undefined) conv.state = patch.state;
      }
      return { simVersion: s.simVersion + 1 };
    }),

  setConveyorBranchMode: (convId, mode) =>
    set((s) => {
      const conv = s.sim.conveyors.find((c) => c.id === convId);
      if (conv) conv.branchGateMode = mode;
      return { simVersion: s.simVersion + 1 };
    }),

  addCustomProductionJob: (productTypeId, priority, dueOffsetS) =>
    set((s) => {
      const idx = s.sim.jobs.length + 1;
      const rel = Number((s.sim.simTimeS + 0.3).toFixed(1));
      const job = createProductionJob({
        id: `JOB-${String(idx).padStart(2, '0')}`,
        productTypeId,
        priority,
        releaseTimeS: rel,
        dueTimeS: rel + Math.max(8, dueOffsetS),
        stationCycleMultiplier: s.stationCycleMultiplier,
      });
      s.sim.jobs.push(job);
      s.sim.queue.schedule({
        timeS: rel,
        currentSimTimeS: s.sim.simTimeS,
        type: 'PRODUCT_ARRIVED',
        entityId: s.sim.conveyors[0]?.id ?? 'entry-1',
        jobId: job.id,
        detail: `Queued user-added ${job.id} (${job.productName}, P=${priority}).`,
      });
      if (s.sim.status === 'completed') s.sim.status = 'running';
      return {
        simVersion: s.simVersion + 1,
        statusBanner: `Added ${job.id} (${job.productName}, Priority ${priority}).`,
      };
    }),

  runPolicyComparison: () =>
    set((s) => {
      const rows = compareFactorySchedulingPolicies({
        templateId: s.templateId,
        customLayout: s.layout,
        seed: s.seed,
        jobQuantity: s.jobQuantity,
        conveyorSpeedMps: s.conveyorSpeedMps,
        stationCycleMultiplier: s.stationCycleMultiplier,
        syntheticDefectRate: s.syntheticDefectRate,
      });
      return {
        comparisonRows: rows,
        statusBanner: 'Compared FCFS, SPT, EDD & Priority policies across identical workload & seed.',
      };
    }),

  injectFault: (faultType, entityId) =>
    set((s) => {
      const fault = injectFactoryFault(s.sim, faultType, entityId);
      return {
        simVersion: s.simVersion + 1,
        statusBanner: `Fault injected: ${fault.description}`,
      };
    }),

  recoverFault: (faultId) =>
    set((s) => {
      recoverFactoryFault(s.sim, faultId);
      return {
        simVersion: s.simVersion + 1,
        statusBanner: `Recovered fault ${faultId} and resumed eligible operations.`,
      };
    }),

  recoverAllFaults: () =>
    set((s) => {
      recoverAllFactoryFaults(s.sim);
      return {
        simVersion: s.simVersion + 1,
        statusBanner: 'Recovered all active factory faults safely.',
      };
    }),

  addWorkflowNode: (type, label, workstationId) =>
    set((s) => {
      const n = s.workflowGraph.nodes.length + 1;
      const newNode: WorkflowNode = {
        id: `n-custom-${n}`,
        type,
        label: label || `${type} ${n}`,
        x: 120 + ((n * 95) % 720),
        y: 125,
        durationS: type === 'start' || type === 'end' ? 0 : 1.0,
        workstationId,
      };
      const nextGraph = {
        ...s.workflowGraph,
        nodes: [...s.workflowGraph.nodes, newNode],
      };
      const val = validateFactoryWorkflow(nextGraph, s.sim.workstations);
      return {
        workflowGraph: nextGraph,
        workflowErrors: val.errors,
        workflowWarnings: val.warnings,
      };
    }),

  connectWorkflowNodes: (fromNodeId, toNodeId) =>
    set((s) => {
      const nextGraph = {
        ...s.workflowGraph,
        edges: [
          ...s.workflowGraph.edges,
          { id: `e-${Date.now()}-${s.workflowGraph.edges.length}`, fromNodeId, toNodeId, branch: 'default' as const },
        ],
      };
      const val = validateFactoryWorkflow(nextGraph, s.sim.workstations);
      return {
        workflowGraph: nextGraph,
        workflowErrors: val.errors,
        workflowWarnings: val.warnings,
      };
    }),

  removeWorkflowNode: (nodeId) =>
    set((s) => {
      const nextGraph = {
        ...s.workflowGraph,
        nodes: s.workflowGraph.nodes.filter((n) => n.id !== nodeId),
        edges: s.workflowGraph.edges.filter((e) => e.fromNodeId !== nodeId && e.toNodeId !== nodeId),
      };
      const val = validateFactoryWorkflow(nextGraph, s.sim.workstations);
      return {
        workflowGraph: nextGraph,
        workflowErrors: val.errors,
        workflowWarnings: val.warnings,
      };
    }),

  validateAndCompileWorkflow: () => {
    const s = get();
    const val = validateFactoryWorkflow(s.workflowGraph, s.sim.workstations);
    if (!val.valid) {
      set({
        workflowErrors: val.errors,
        workflowWarnings: val.warnings,
        workflowApplied: false,
        statusBanner: `Workflow invalid: ${val.errors[0]}`,
      });
      return false;
    }
    const applied = applyWorkflowGraphToSimulation(s.workflowGraph, {
      templateId: s.templateId,
      customLayout: s.layout,
      seed: s.seed,
      jobQuantity: s.jobQuantity,
      conveyorSpeedMps: s.conveyorSpeedMps,
      stationCycleMultiplier: s.stationCycleMultiplier,
      schedulingPolicy: s.schedulingPolicy,
      syntheticDefectRate: s.syntheticDefectRate,
    });
    if (!applied.ok) {
      set({ workflowErrors: applied.errors, workflowApplied: false });
      return false;
    }
    set({
      workflowErrors: [],
      workflowWarnings: val.warnings,
      workflowApplied: true,
      sim: applied.sim,
      playing: false,
      simVersion: s.simVersion + 1,
      statusBanner: `Compiled & loaded workflow (${s.workflowGraph.nodes.length} nodes) into live factory simulator.`,
    });
    return true;
  },

  resetDefaultWorkflow: () => {
    const g = buildDefaultFactoryWorkflow();
    set({
      workflowGraph: g,
      workflowErrors: [],
      workflowWarnings: [],
      workflowApplied: false,
      statusBanner: 'Restored default executable smart factory workflow.',
    });
  },

  exportProductionReportJSON: () => serializeFactoryProductionReport(get().sim),
}));
