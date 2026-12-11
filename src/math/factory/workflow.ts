/**
 * Executable Factory Workflow Graph, Structural Validator & Production Compiler
 * Pure TypeScript — ensures visual workflows compile into real executable operations.
 */

import type { ProductOperationTemplate } from './production';
import type { FactoryTaskKind, RobotWorkstation } from './workstation';

export type WorkflowNodeType =
  | 'start'
  | 'material-input'
  | 'conveyor-transfer'
  | 'robot-op'
  | 'inspection'
  | 'assembly'
  | 'sorting'
  | 'storage'
  | 'condition'
  | 'delay'
  | 'end';

export interface WorkflowNode {
  id: string;
  type: WorkflowNodeType;
  label: string;
  x: number; // canvas layout px
  y: number;
  durationS: number;
  workstationId?: string;
  conditionExpr?: 'quality-pass' | 'has-material';
}

export interface WorkflowEdge {
  id: string;
  fromNodeId: string;
  toNodeId: string;
  branch?: 'default' | 'pass' | 'reject';
}

export interface FactoryWorkflowGraph {
  id: string;
  name: string;
  nodes: WorkflowNode[];
  edges: WorkflowEdge[];
}

export interface WorkflowValidationResult {
  valid: boolean;
  errors: string[];
  warnings: string[];
  orderedNodeIds: string[];
}

export function buildDefaultFactoryWorkflow(): FactoryWorkflowGraph {
  return {
    id: 'wf-smart-factory',
    name: 'Smart Manufacturing & QC Workflow',
    nodes: [
      { id: 'n-start', type: 'start', label: 'Start Job', x: 30, y: 70, durationS: 0 },
      { id: 'n-input', type: 'material-input', label: 'Raw Infeed', x: 140, y: 70, durationS: 0.4 },
      { id: 'n-conv1', type: 'conveyor-transfer', label: 'Input Belt', x: 255, y: 70, durationS: 0.8 },
      { id: 'n-vis', type: 'inspection', label: 'Vision Inspect', x: 375, y: 70, durationS: 1.0 },
      { id: 'n-pick', type: 'robot-op', label: 'Robot Sort', x: 495, y: 70, durationS: 1.5, workstationId: 'ws-sort' },
      { id: 'n-asm', type: 'assembly', label: 'Assemble', x: 615, y: 70, durationS: 1.8, workstationId: 'ws-asm' },
      { id: 'n-qc', type: 'condition', label: 'QC Pass?', x: 735, y: 70, durationS: 0.8, conditionExpr: 'quality-pass' },
      { id: 'n-pkg', type: 'storage', label: 'Package & Bin', x: 855, y: 40, durationS: 1.0, workstationId: 'ws-asm' },
      { id: 'n-end', type: 'end', label: 'Complete', x: 965, y: 70, durationS: 0 },
    ],
    edges: [
      { id: 'e-1', fromNodeId: 'n-start', toNodeId: 'n-input', branch: 'default' },
      { id: 'e-2', fromNodeId: 'n-input', toNodeId: 'n-conv1', branch: 'default' },
      { id: 'e-3', fromNodeId: 'n-conv1', toNodeId: 'n-vis', branch: 'default' },
      { id: 'e-4', fromNodeId: 'n-vis', toNodeId: 'n-pick', branch: 'default' },
      { id: 'e-5', fromNodeId: 'n-pick', toNodeId: 'n-asm', branch: 'default' },
      { id: 'e-6', fromNodeId: 'n-asm', toNodeId: 'n-qc', branch: 'default' },
      { id: 'e-7', fromNodeId: 'n-qc', toNodeId: 'n-pkg', branch: 'pass' },
      { id: 'e-8', fromNodeId: 'n-pkg', toNodeId: 'n-end', branch: 'default' },
    ],
  };
}

/** Validates workflow structure: Start/End presence, cycle detection, reachability & workstation assignments. */
export function validateFactoryWorkflow(
  graph: FactoryWorkflowGraph,
  workstations: RobotWorkstation[] = []
): WorkflowValidationResult {
  const errors: string[] = [];
  const warnings: string[] = [];
  const nodeMap = new Map(graph.nodes.map((n) => [n.id, n]));
  const wsMap = new Map(workstations.map((w) => [w.id, w]));

  const starts = graph.nodes.filter((n) => n.type === 'start');
  const ends = graph.nodes.filter((n) => n.type === 'end');
  if (starts.length !== 1) errors.push(`Workflow must have exactly 1 Start node (found ${starts.length}).`);
  if (ends.length < 1) errors.push('Workflow must include at least 1 End node.');

  const adj = new Map<string, string[]>();
  const inDeg = new Map<string, number>();
  for (const n of graph.nodes) {
    adj.set(n.id, []);
    inDeg.set(n.id, 0);
  }
  for (const e of graph.edges) {
    if (!nodeMap.has(e.fromNodeId) || !nodeMap.has(e.toNodeId)) {
      errors.push(`Edge "${e.id}" references nonexistent node.`);
      continue;
    }
    if (e.fromNodeId === e.toNodeId) {
      errors.push(`Self-loop edge detected on node "${e.fromNodeId}".`);
      continue;
    }
    adj.get(e.fromNodeId)!.push(e.toNodeId);
    inDeg.set(e.toNodeId, (inDeg.get(e.toNodeId) ?? 0) + 1);
  }

  // Kahn topological sort to detect cycles cleanly
  const queue = graph.nodes.filter((n) => (inDeg.get(n.id) ?? 0) === 0).map((n) => n.id);
  const topo: string[] = [];
  const degWork = new Map(inDeg);
  while (queue.length > 0) {
    const cur = queue.shift()!;
    topo.push(cur);
    for (const nxt of adj.get(cur) ?? []) {
      const nd = (degWork.get(nxt) ?? 0) - 1;
      degWork.set(nxt, nd);
      if (nd === 0) queue.push(nxt);
    }
  }
  if (topo.length !== graph.nodes.length) {
    errors.push('Cycle detected in production workflow DAG (disallowed loop).');
  }

  // Reachability from Start -> End
  const reachable = new Set<string>();
  if (starts.length === 1) {
    const dfs = [starts[0].id];
    while (dfs.length > 0) {
      const u = dfs.pop()!;
      if (reachable.has(u)) continue;
      reachable.add(u);
      for (const v of adj.get(u) ?? []) dfs.push(v);
    }
    for (const n of graph.nodes) {
      if (!reachable.has(n.id)) {
        errors.push(`Node "${n.label}" (${n.id}) is unreachable from Start.`);
      }
    }
    if (ends.length > 0 && !ends.some((e) => reachable.has(e.id))) {
      errors.push('No End node is reachable from Start (missing connections).');
    }
  }

  // Missing outgoing connection on non-end nodes
  for (const n of graph.nodes) {
    if (n.type !== 'end' && (adj.get(n.id)?.length ?? 0) === 0) {
      errors.push(`Node "${n.label}" has no outgoing connection.`);
    }
    if (n.workstationId && workstations.length > 0 && !wsMap.has(n.workstationId)) {
      errors.push(`Node "${n.label}" assigns unknown workstation "${n.workstationId}".`);
    }
    if ((n.type === 'assembly' || n.type === 'robot-op') && n.workstationId && wsMap.has(n.workstationId)) {
      const ws = wsMap.get(n.workstationId)!;
      if (n.type === 'assembly' && !ws.capabilities.includes('assemble') && !ws.capabilities.includes('pick-place')) {
        warnings.push(`Workstation "${ws.name}" may lack dedicated assembly tooling.`);
      }
    }
  }

  return {
    valid: errors.length === 0,
    errors,
    warnings,
    orderedNodeIds: topo,
  };
}

/** Compiles a validated workflow graph cleanly into executable ProductionOperationTemplates. */
export function compileWorkflowToOperations(
  graph: FactoryWorkflowGraph,
  workstations: RobotWorkstation[] = []
): { ok: true; operations: ProductOperationTemplate[] } | { ok: false; errors: string[] } {
  const validation = validateFactoryWorkflow(graph, workstations);
  if (!validation.valid) {
    return { ok: false, errors: validation.errors };
  }

  const nodeMap = new Map(graph.nodes.map((n) => [n.id, n]));
  const executableTypes = new Set<WorkflowNodeType>([
    'conveyor-transfer',
    'robot-op',
    'inspection',
    'assembly',
    'sorting',
    'storage',
    'condition',
    'delay',
  ]);

  const ops: ProductOperationTemplate[] = [];
  let prevOpKey: string | null = null;

  for (const nid of validation.orderedNodeIds) {
    const node = nodeMap.get(nid)!;
    if (!executableTypes.has(node.type)) continue;

    let stageKind: ProductOperationTemplate['stageKind'] = 'pick-place';
    let requiresWs = false;
    if (node.type === 'inspection' || node.type === 'condition') {
      stageKind = 'vision-inspect';
    } else if (node.type === 'assembly') {
      stageKind = 'assemble';
      requiresWs = true;
    } else if (node.type === 'sorting') {
      stageKind = 'sort';
      requiresWs = true;
    } else if (node.type === 'robot-op') {
      stageKind = 'pick-place';
      requiresWs = true;
    } else if (node.type === 'storage') {
      stageKind = 'package';
      requiresWs = true;
    } else if (node.type === 'conveyor-transfer' || node.type === 'delay') {
      stageKind = 'conveyor-transport';
    }

    const opKey = `${node.id}-${ops.length + 1}`;
    ops.push({
      opKey,
      label: node.label,
      stageKind: stageKind as FactoryTaskKind | 'conveyor-transport',
      processingTimeS: Math.max(0.25, node.durationS || 0.8),
      requiresWorkstation: requiresWs,
      predecessorKeys: prevOpKey ? [prevOpKey] : [],
    });
    prevOpKey = opKey;
  }

  if (ops.length === 0) {
    return { ok: false, errors: ['Workflow compiles to 0 executable operations.'] };
  }

  return { ok: true, operations: ops };
}
