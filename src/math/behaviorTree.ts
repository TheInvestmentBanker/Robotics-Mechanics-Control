/**
 * Reusable Behavior Tree (BT) & Complementary Finite-State Machine (FSM) Engine
 * Pure TypeScript, deterministic bounded execution, zero UI/framework dependencies.
 *
 * Supported BT Node Types:
 * - Sequence: ticks children in order; fails immediately on failure, yields running child index.
 * - Selector (Fallback): ticks children until one succeeds; fails only if all fail.
 * - Condition: pure synchronous predicate returning success or failure.
 * - Action: stateful steppable task supporting idle / running / success / failure / cancelled.
 * - Wait: bounded time or tick countdown returning running until complete.
 * - Retry: re-runs failing child up to maxAttempts before propagating failure.
 * - Timeout: fails child cleanly if elapsed ticks/seconds exceed maxDuration.
 */

export type TaskStatus = 'idle' | 'running' | 'success' | 'failure' | 'cancelled';

export interface BTTraceEntry {
  tick: number;
  nodeId: string;
  label: string;
  status: TaskStatus;
  detail?: string;
}

export interface BTExecutionContext<BB> {
  tick: number;
  dt: number;
  cancelled: boolean;
  blackboard: BB;
  nodeState: Record<string, { elapsed: number; attempts: number; childIdx: number }>;
  statuses: Record<string, TaskStatus>;
  history: BTTraceEntry[];
  activeNodeId: string | null;
  activeNodeLabel: string | null;
  failureReason: string | null;
}

export type BTNode<BB> =
  | { id: string; type: 'sequence'; label: string; children: BTNode<BB>[] }
  | { id: string; type: 'selector'; label: string; children: BTNode<BB>[] }
  | {
      id: string;
      type: 'condition';
      label: string;
      check: (bb: BB) => { ok: boolean; reason?: string };
    }
  | {
      id: string;
      type: 'action';
      label: string;
      step: (bb: BB, dt: number, ctx: BTExecutionContext<BB>) => { status: TaskStatus; detail?: string };
    }
  | { id: string; type: 'wait'; label: string; durationSec: number }
  | { id: string; type: 'retry'; label: string; maxAttempts: number; child: BTNode<BB> }
  | { id: string; type: 'timeout'; label: string; maxDurationSec: number; child: BTNode<BB> };

export function createBTContext<BB>(initialBlackboard: BB): BTExecutionContext<BB> {
  return {
    tick: 0,
    dt: 0.05,
    cancelled: false,
    blackboard: initialBlackboard,
    nodeState: {},
    statuses: {},
    history: [],
    activeNodeId: null,
    activeNodeLabel: null,
    failureReason: null,
  };
}

function recordNode<BB>(
  ctx: BTExecutionContext<BB>,
  node: BTNode<BB>,
  status: TaskStatus,
  detail?: string
): TaskStatus {
  ctx.statuses[node.id] = status;
  if (status === 'running' || status === 'failure' || status === 'cancelled') {
    ctx.activeNodeId = node.id;
    ctx.activeNodeLabel = node.label;
  }
  if (status === 'failure' && detail && !ctx.failureReason) {
    ctx.failureReason = detail;
  }
  const prev = ctx.history[ctx.history.length - 1];
  if (!prev || prev.nodeId !== node.id || prev.status !== status || prev.detail !== detail) {
    ctx.history.push({
      tick: ctx.tick,
      nodeId: node.id,
      label: node.label,
      status,
      detail,
    });
  }
  return status;
}

function evaluateNode<BB>(node: BTNode<BB>, ctx: BTExecutionContext<BB>, depth = 0): TaskStatus {
  if (ctx.cancelled) {
    return recordNode(ctx, node, 'cancelled', 'Task cancelled by operator.');
  }
  if (depth > 32) {
    return recordNode(ctx, node, 'failure', 'Behavior tree recursion depth limit exceeded.');
  }

  const state =
    ctx.nodeState[node.id] ??
    (ctx.nodeState[node.id] = { elapsed: 0, attempts: 0, childIdx: 0 });

  switch (node.type) {
    case 'condition': {
      const res = node.check(ctx.blackboard);
      return recordNode(ctx, node, res.ok ? 'success' : 'failure', res.reason);
    }

    case 'wait': {
      state.elapsed += ctx.dt;
      if (state.elapsed + 1e-9 >= node.durationSec) {
        return recordNode(ctx, node, 'success', `Waited ${node.durationSec.toFixed(2)} s.`);
      }
      return recordNode(
        ctx,
        node,
        'running',
        `${state.elapsed.toFixed(2)} / ${node.durationSec.toFixed(2)} s`
      );
    }

    case 'action': {
      const res = node.step(ctx.blackboard, ctx.dt, ctx);
      return recordNode(ctx, node, res.status, res.detail);
    }

    case 'sequence': {
      for (let i = state.childIdx; i < node.children.length; i++) {
        const ch = node.children[i];
        const st = evaluateNode(ch, ctx, depth + 1);
        if (st === 'running') {
          state.childIdx = i;
          return recordNode(ctx, node, 'running');
        }
        if (st === 'failure' || st === 'cancelled') {
          return recordNode(ctx, node, st, ctx.failureReason ?? undefined);
        }
        state.childIdx = i + 1;
      }
      state.childIdx = 0;
      return recordNode(ctx, node, 'success');
    }

    case 'selector': {
      for (let i = state.childIdx; i < node.children.length; i++) {
        const ch = node.children[i];
        const st = evaluateNode(ch, ctx, depth + 1);
        if (st === 'running') {
          state.childIdx = i;
          return recordNode(ctx, node, 'running');
        }
        if (st === 'cancelled') {
          return recordNode(ctx, node, 'cancelled');
        }
        if (st === 'success') {
          state.childIdx = 0;
          ctx.failureReason = null;
          return recordNode(ctx, node, 'success');
        }
        state.childIdx = i + 1;
      }
      state.childIdx = 0;
      return recordNode(ctx, node, 'failure', ctx.failureReason ?? 'All selector branches failed.');
    }

    case 'retry': {
      if (state.attempts === 0) state.attempts = 1;
      const st = evaluateNode(node.child, ctx, depth + 1);
      if (st === 'running' || st === 'success' || st === 'cancelled') {
        if (st === 'success') state.attempts = 0;
        return recordNode(ctx, node, st);
      }
      if (state.attempts < Math.max(1, node.maxAttempts)) {
        state.attempts += 1;
        // Reset child subtree state cleanly for retry attempt
        delete ctx.nodeState[node.child.id];
        ctx.failureReason = null;
        return recordNode(ctx, node, 'running', `Retry ${state.attempts}/${node.maxAttempts}`);
      }
      return recordNode(ctx, node, 'failure', ctx.failureReason ?? `Exhausted ${node.maxAttempts} retries.`);
    }

    case 'timeout': {
      state.elapsed += ctx.dt;
      if (state.elapsed > node.maxDurationSec) {
        return recordNode(
          ctx,
          node,
          'failure',
          `Timed out after ${node.maxDurationSec.toFixed(2)} s.`
        );
      }
      const st = evaluateNode(node.child, ctx, depth + 1);
      return recordNode(ctx, node, st);
    }
  }
}

/** Advances the Behavior Tree deterministically by one tick (dt seconds). */
export function tickBehaviorTree<BB>(
  root: BTNode<BB>,
  ctx: BTExecutionContext<BB>,
  dt = 0.1
): TaskStatus {
  ctx.tick += 1;
  ctx.dt = Math.max(1e-4, dt);
  return evaluateNode(root, ctx, 0);
}

/** Cancels active Behavior Tree execution immediately and cleanly. */
export function cancelBehaviorTree<BB>(root: BTNode<BB>, ctx: BTExecutionContext<BB>): TaskStatus {
  ctx.cancelled = true;
  return recordNode(ctx, root, 'cancelled', 'Execution cancelled by user.');
}

/**
 * Complementary Finite-State Machine (FSM) model for deterministic transition workflows.
 * Contrast with Behavior Trees: FSMs encode explicit pairwise transitions (state_i -> state_j on event),
 * while BTs compose hierarchical reactivity without combinatorial transition wiring.
 */
export interface FSMTransition<S extends string, BB> {
  from: S;
  to: S;
  label: string;
  guard: (bb: BB) => boolean;
}

export interface FSMRuntime<S extends string, BB> {
  currentState: S;
  history: Array<{ step: number; from: S; to: S; label: string }>;
  stepCount: number;
  blackboard: BB;
}

export function stepFSM<S extends string, BB>(
  runtime: FSMRuntime<S, BB>,
  transitions: FSMTransition<S, BB>[]
): { moved: boolean; state: S } {
  runtime.stepCount += 1;
  for (const tr of transitions) {
    if (tr.from === runtime.currentState && tr.guard(runtime.blackboard)) {
      const from = runtime.currentState;
      runtime.currentState = tr.to;
      runtime.history.push({ step: runtime.stepCount, from, to: tr.to, label: tr.label });
      return { moved: true, state: tr.to };
    }
  }
  return { moved: false, state: runtime.currentState };
}
