/**
 * Sampling-Based Motion Planning Engine: Joint-Space RRT & PRM + Shortcut Smoothing
 * Pure TypeScript, zero React/Zustand/Three.js/DOM dependencies.
 *
 * Features:
 * - Deterministic seeded configuration sampling inside DH joint limits.
 * - Collision-free edge subdivision reusing the pure geometric collision checker (evaluateRobotCollisions).
 * - Joint-space RRT (tree exploration with goal bias and bounded extension step).
 * - Joint-space PRM (collision-free roadmap nodes + k-NN edges + Dijkstra search).
 * - Optional shortcut path smoothing with mandatory collision re-verification of every shortcut edge.
 * - Probabilistic completeness notice: sampling planners are NOT globally optimal and finite
 *   iteration budgets may report failure even when narrow passages exist.
 */

import { CollisionObstacle, evaluateRobotCollisions } from './collision';
import { computeForwardKinematics, DHRow } from './dh';
import { clamp, Vec3 } from './matrix';
import type { RobotId } from './robots';
import { MultiJointTrajectoryResult, planMultiJointTrajectory } from './trajectory';

function createSeededRng(seed: number): () => number {
  let state = (seed >>> 0) || 1;
  return () => {
    state = (state + 0x6d2b79f5) | 0;
    let t = Math.imul(state ^ (state >>> 15), 1 | state);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function jointDist(a: number[], b: number[]): number {
  let s = 0;
  for (let i = 0; i < a.length; i++) {
    const d = (a[i] ?? 0) - (b[i] ?? 0);
    s += d * d;
  }
  return Math.sqrt(s);
}

function isWithinLimits(dhRows: DHRow[], q: number[]): boolean {
  for (let i = 0; i < dhRows.length; i++) {
    if (!Number.isFinite(q[i]) || q[i] < dhRows[i].min - 1e-4 || q[i] > dhRows[i].max + 1e-4) {
      return false;
    }
  }
  return true;
}

export interface PlannerEdge {
  fromIdx: number;
  toIdx: number;
  fromEE: Vec3;
  toEE: Vec3;
}

export interface PlannerConfig {
  dhRows: DHRow[];
  robotId?: RobotId;
  baseHeight?: number;
  obstacles: CollisionObstacle[];
  startQ: number[];
  goalQ: number[];
  seed?: number;
  maxIterations?: number; // RRT iterations or PRM sample count (bounded cleanly)
  stepSize?: number; // max joint-space steer step (rad/m norm)
  goalBias?: number; // RRT probability [0..0.5]
  kNeighbors?: number; // PRM nearest neighbors per node
  edgeResolution?: number; // joint step spacing for edge collision subdivision
  applySmoothing?: boolean;
  trajectoryDuration?: number;
}

export interface SamplingPlanResult {
  plannerType: 'RRT' | 'PRM';
  success: boolean;
  statusMessage: string;
  exploredNodesCount: number;
  roadmapEdgesCount: number;
  collisionChecks: number;
  planningDurationMs: number;
  rawPathLength: number;
  finalPathLength: number;
  smoothedApplied: boolean;
  nodesQ: number[][];
  edgesEE: PlannerEdge[];
  finalPathQ: number[][];
  finalPathEE: Vec3[];
  trajectory: MultiJointTrajectoryResult | null;
  probabilisticNote: string;
}

function checkConfigCollisionFree(
  dhRows: DHRow[],
  q: number[],
  obstacles: CollisionObstacle[],
  robotId: RobotId | undefined,
  baseHeight: number,
  counter: { checks: number }
): boolean {
  counter.checks++;
  if (!isWithinLimits(dhRows, q)) return false;
  const rep = evaluateRobotCollisions(dhRows, q, obstacles, robotId, baseHeight);
  return !rep.colliding;
}

function validateEdgeCollisionFree(
  dhRows: DHRow[],
  qA: number[],
  qB: number[],
  obstacles: CollisionObstacle[],
  robotId: RobotId | undefined,
  baseHeight: number,
  edgeRes: number,
  counter: { checks: number }
): boolean {
  const dist = jointDist(qA, qB);
  const steps = Math.max(2, Math.ceil(dist / Math.max(0.03, edgeRes)));
  for (let k = 1; k <= steps; k++) {
    const s = k / steps;
    const qMid = qA.map((v, i) => v + s * ((qB[i] ?? v) - v));
    if (!checkConfigCollisionFree(dhRows, qMid, obstacles, robotId, baseHeight, counter)) {
      return false;
    }
  }
  return true;
}

function computePathLength(path: number[][]): number {
  let len = 0;
  for (let i = 1; i < path.length; i++) len += jointDist(path[i - 1], path[i]);
  return len;
}

function shortcutSmoothPath(
  dhRows: DHRow[],
  path: number[][],
  obstacles: CollisionObstacle[],
  robotId: RobotId | undefined,
  baseHeight: number,
  edgeRes: number,
  rng: () => number,
  counter: { checks: number }
): number[][] {
  if (path.length <= 2) return path;
  let cur = path.map((p) => [...p]);
  for (let iter = 0; iter < 35; iter++) {
    if (cur.length <= 2) break;
    const i = Math.floor(rng() * (cur.length - 2));
    const j = i + 2 + Math.floor(rng() * (cur.length - i - 2));
    if (j >= cur.length) continue;
    if (
      validateEdgeCollisionFree(dhRows, cur[i], cur[j], obstacles, robotId, baseHeight, edgeRes, counter)
    ) {
      cur = [...cur.slice(0, i + 1), ...cur.slice(j)];
    }
  }
  return cur;
}

function eePos(dhRows: DHRow[], q: number[]): Vec3 {
  return computeForwardKinematics(dhRows, q).position;
}

/**
 * Joint-Space Rapidly-exploring Random Tree (RRT).
 */
export function planRRT(cfg: PlannerConfig): SamplingPlanResult {
  const tStartMs = typeof performance !== 'undefined' ? performance.now() : Date.now();
  const rng = createSeededRng(cfg.seed ?? 101);
  const maxIter = clamp(Math.round(cfg.maxIterations ?? 450), 20, 2000);
  const stepSize = clamp(cfg.stepSize ?? 0.35, 0.05, 1.5);
  const goalBias = clamp(cfg.goalBias ?? 0.2, 0.02, 0.6);
  const edgeRes = clamp(cfg.edgeResolution ?? 0.1, 0.03, 0.3);
  const baseH = cfg.baseHeight ?? 0.18;
  const counter = { checks: 0 };

  const startOk = checkConfigCollisionFree(cfg.dhRows, cfg.startQ, cfg.obstacles, cfg.robotId, baseH, counter);
  const goalOk = checkConfigCollisionFree(cfg.dhRows, cfg.goalQ, cfg.obstacles, cfg.robotId, baseH, counter);
  if (!startOk || !goalOk) {
    return {
      plannerType: 'RRT',
      success: false,
      statusMessage: !startOk
        ? 'RRT aborted: Start configuration violates limits or collides.'
        : 'RRT aborted: Goal configuration violates limits or collides.',
      exploredNodesCount: 0,
      roadmapEdgesCount: 0,
      collisionChecks: counter.checks,
      planningDurationMs: (typeof performance !== 'undefined' ? performance.now() : Date.now()) - tStartMs,
      rawPathLength: 0,
      finalPathLength: 0,
      smoothedApplied: false,
      nodesQ: [[...cfg.startQ]],
      edgesEE: [],
      finalPathQ: [],
      finalPathEE: [],
      trajectory: null,
      probabilisticNote: 'RRT is probabilistically complete only as iterations -> infinity and is not globally optimal.',
    };
  }

  const nodesQ: number[][] = [[...cfg.startQ]];
  const nodesEE: Vec3[] = [eePos(cfg.dhRows, cfg.startQ)];
  const parents: number[] = [-1];
  const edgesEE: PlannerEdge[] = [];
  let goalNodeIdx = -1;

  for (let iter = 0; iter < maxIter; iter++) {
    const sampleGoal = rng() < goalBias;
    const qRand = sampleGoal
      ? [...cfg.goalQ]
      : cfg.dhRows.map((row) => row.min + rng() * (row.max - row.min));

    // Nearest neighbor search
    let nearestIdx = 0;
    let bestDist = Infinity;
    for (let idx = 0; idx < nodesQ.length; idx++) {
      const d = jointDist(nodesQ[idx], qRand);
      if (d < bestDist) {
        bestDist = d;
        nearestIdx = idx;
      }
    }

    const qNear = nodesQ[nearestIdx];
    const dist = bestDist;
    const qNew =
      dist <= stepSize
        ? [...qRand]
        : qNear.map((v, i) => v + (stepSize / Math.max(1e-9, dist)) * ((qRand[i] ?? v) - v));

    if (
      validateEdgeCollisionFree(
        cfg.dhRows,
        qNear,
        qNew,
        cfg.obstacles,
        cfg.robotId,
        baseH,
        edgeRes,
        counter
      )
    ) {
      const newIdx = nodesQ.length;
      const newEE = eePos(cfg.dhRows, qNew);
      nodesQ.push(qNew);
      nodesEE.push(newEE);
      parents.push(nearestIdx);
      edgesEE.push({ fromIdx: nearestIdx, toIdx: newIdx, fromEE: nodesEE[nearestIdx], toEE: newEE });

      // Attempt direct connection to Goal when close
      const dToGoal = jointDist(qNew, cfg.goalQ);
      if (dToGoal <= stepSize * 1.35) {
        if (
          dToGoal < 1e-4 ||
          validateEdgeCollisionFree(
            cfg.dhRows,
            qNew,
            cfg.goalQ,
            cfg.obstacles,
            cfg.robotId,
            baseH,
            edgeRes,
            counter
          )
        ) {
          if (dToGoal >= 1e-4) {
            const gIdx = nodesQ.length;
            const gEE = eePos(cfg.dhRows, cfg.goalQ);
            nodesQ.push([...cfg.goalQ]);
            nodesEE.push(gEE);
            parents.push(newIdx);
            edgesEE.push({ fromIdx: newIdx, toIdx: gIdx, fromEE: newEE, toEE: gEE });
            goalNodeIdx = gIdx;
          } else {
            goalNodeIdx = newIdx;
          }
          break;
        }
      }
    }
  }

  const elapsed = (typeof performance !== 'undefined' ? performance.now() : Date.now()) - tStartMs;

  if (goalNodeIdx < 0) {
    return {
      plannerType: 'RRT',
      success: false,
      statusMessage: `RRT failed to connect to Goal within ${maxIter} iterations (${nodesQ.length} nodes explored).`,
      exploredNodesCount: nodesQ.length,
      roadmapEdgesCount: edgesEE.length,
      collisionChecks: counter.checks,
      planningDurationMs: elapsed,
      rawPathLength: 0,
      finalPathLength: 0,
      smoothedApplied: false,
      nodesQ,
      edgesEE,
      finalPathQ: [],
      finalPathEE: [],
      trajectory: null,
      probabilisticNote: 'Finite iteration cap reached; narrow passages may require higher sample counts or adjusted obstacles.',
    };
  }

  // Reconstruct tree path
  const rawPathQ: number[][] = [];
  let cursor = goalNodeIdx;
  while (cursor !== -1) {
    rawPathQ.push(nodesQ[cursor]);
    cursor = parents[cursor];
  }
  rawPathQ.reverse();
  const rawPathLength = computePathLength(rawPathQ);

  const smoothed = cfg.applySmoothing ?? true;
  const finalPathQ = smoothed
    ? shortcutSmoothPath(cfg.dhRows, rawPathQ, cfg.obstacles, cfg.robotId, baseH, edgeRes, rng, counter)
    : rawPathQ;
  const finalPathLength = computePathLength(finalPathQ);
  const finalPathEE = finalPathQ.map((q) => eePos(cfg.dhRows, q));

  const trajectory =
    finalPathQ.length >= 2
      ? planMultiJointTrajectory({
          method: 'quintic',
          startQ: finalPathQ[0],
          targetQ: finalPathQ[finalPathQ.length - 1],
          vMax: cfg.dhRows.map(() => 2.2),
          aMax: cfg.dhRows.map(() => 5.0),
          duration: cfg.trajectoryDuration ?? 2.5,
          sampleCount: 60,
        })
      : null;

  return {
    plannerType: 'RRT',
    success: true,
    statusMessage: `RRT found collision-free path (${finalPathQ.length} waypoints, ${nodesQ.length} nodes explored in ${elapsed.toFixed(1)} ms).`,
    exploredNodesCount: nodesQ.length,
    roadmapEdgesCount: edgesEE.length,
    collisionChecks: counter.checks,
    planningDurationMs: elapsed,
    rawPathLength,
    finalPathLength,
    smoothedApplied: smoothed,
    nodesQ,
    edgesEE,
    finalPathQ,
    finalPathEE,
    trajectory,
    probabilisticNote: 'RRT provides feasible collision-free paths (not guaranteed global length optimality).',
  };
}

/**
 * Joint-Space Probabilistic Roadmap (PRM) with k-NN connection & Dijkstra search.
 */
export function planPRM(cfg: PlannerConfig): SamplingPlanResult {
  const tStartMs = typeof performance !== 'undefined' ? performance.now() : Date.now();
  const rng = createSeededRng(cfg.seed ?? 202);
  const targetSamples = clamp(Math.round(cfg.maxIterations ?? 90), 12, 350);
  const kNeighbors = clamp(Math.round(cfg.kNeighbors ?? 6), 2, 14);
  const edgeRes = clamp(cfg.edgeResolution ?? 0.1, 0.03, 0.3);
  const baseH = cfg.baseHeight ?? 0.18;
  const counter = { checks: 0 };

  const startOk = checkConfigCollisionFree(cfg.dhRows, cfg.startQ, cfg.obstacles, cfg.robotId, baseH, counter);
  const goalOk = checkConfigCollisionFree(cfg.dhRows, cfg.goalQ, cfg.obstacles, cfg.robotId, baseH, counter);
  if (!startOk || !goalOk) {
    return {
      plannerType: 'PRM',
      success: false,
      statusMessage: !startOk
        ? 'PRM aborted: Start configuration violates limits or collides.'
        : 'PRM aborted: Goal configuration violates limits or collides.',
      exploredNodesCount: 0,
      roadmapEdgesCount: 0,
      collisionChecks: counter.checks,
      planningDurationMs: (typeof performance !== 'undefined' ? performance.now() : Date.now()) - tStartMs,
      rawPathLength: 0,
      finalPathLength: 0,
      smoothedApplied: false,
      nodesQ: [[...cfg.startQ]],
      edgesEE: [],
      finalPathQ: [],
      finalPathEE: [],
      trajectory: null,
      probabilisticNote: 'PRM requires collision-free Start and Goal endpoints within limits.',
    };
  }

  // Node 0 = Start, Node 1 = Goal
  const nodesQ: number[][] = [[...cfg.startQ], [...cfg.goalQ]];
  const nodesEE: Vec3[] = [eePos(cfg.dhRows, cfg.startQ), eePos(cfg.dhRows, cfg.goalQ)];

  let attempts = 0;
  const maxAttempts = targetSamples * 4;
  while (nodesQ.length < targetSamples + 2 && attempts < maxAttempts) {
    attempts++;
    const qCand = cfg.dhRows.map((row) => row.min + rng() * (row.max - row.min));
    if (checkConfigCollisionFree(cfg.dhRows, qCand, cfg.obstacles, cfg.robotId, baseH, counter)) {
      nodesQ.push(qCand);
      nodesEE.push(eePos(cfg.dhRows, qCand));
    }
  }

  const N = nodesQ.length;
  const adj: Array<Array<{ to: number; weight: number }>> = Array.from({ length: N }, () => []);
  const edgesEE: PlannerEdge[] = [];
  const addedEdgeKeys = new Set<string>();

  for (let i = 0; i < N; i++) {
    const dists: Array<{ j: number; d: number }> = [];
    for (let j = 0; j < N; j++) {
      if (i !== j) dists.push({ j, d: jointDist(nodesQ[i], nodesQ[j]) });
    }
    dists.sort((a, b) => a.d - b.d);

    let connected = 0;
    for (const nb of dists) {
      if (connected >= kNeighbors) break;
      const a = Math.min(i, nb.j);
      const b = Math.max(i, nb.j);
      const key = `${a}-${b}`;
      if (addedEdgeKeys.has(key)) {
        connected++;
        continue;
      }
      if (
        validateEdgeCollisionFree(
          cfg.dhRows,
          nodesQ[i],
          nodesQ[nb.j],
          cfg.obstacles,
          cfg.robotId,
          baseH,
          edgeRes,
          counter
        )
      ) {
        addedEdgeKeys.add(key);
        adj[i].push({ to: nb.j, weight: nb.d });
        adj[nb.j].push({ to: i, weight: nb.d });
        edgesEE.push({ fromIdx: a, toIdx: b, fromEE: nodesEE[a], toEE: nodesEE[b] });
        connected++;
      }
    }
  }

  // Dijkstra shortest path from Start (0) to Goal (1)
  const dist = new Array<number>(N).fill(Infinity);
  const prev = new Array<number>(N).fill(-1);
  const visited = new Array<boolean>(N).fill(false);
  dist[0] = 0;

  for (let step = 0; step < N; step++) {
    let u = -1;
    let bestD = Infinity;
    for (let i = 0; i < N; i++) {
      if (!visited[i] && dist[i] < bestD) {
        bestD = dist[i];
        u = i;
      }
    }
    if (u === -1 || u === 1) break;
    visited[u] = true;
    for (const edge of adj[u]) {
      const alt = dist[u] + edge.weight;
      if (alt < dist[edge.to]) {
        dist[edge.to] = alt;
        prev[edge.to] = u;
      }
    }
  }

  const elapsed = (typeof performance !== 'undefined' ? performance.now() : Date.now()) - tStartMs;
  if (!Number.isFinite(dist[1])) {
    return {
      plannerType: 'PRM',
      success: false,
      statusMessage: `PRM failed to find a connected path (${N} free samples, ${edgesEE.length} roadmap edges).`,
      exploredNodesCount: N,
      roadmapEdgesCount: edgesEE.length,
      collisionChecks: counter.checks,
      planningDurationMs: elapsed,
      rawPathLength: 0,
      finalPathLength: 0,
      smoothedApplied: false,
      nodesQ,
      edgesEE,
      finalPathQ: [],
      finalPathEE: [],
      trajectory: null,
      probabilisticNote: 'Disconnected roadmap components prevented reaching Goal; increase sample density or k-NN.',
    };
  }

  const rawPathQ: number[][] = [];
  let cur = 1;
  while (cur !== -1) {
    rawPathQ.push(nodesQ[cur]);
    cur = prev[cur];
  }
  rawPathQ.reverse();
  const rawPathLength = computePathLength(rawPathQ);

  const smoothed = cfg.applySmoothing ?? true;
  const finalPathQ = smoothed
    ? shortcutSmoothPath(cfg.dhRows, rawPathQ, cfg.obstacles, cfg.robotId, baseH, edgeRes, rng, counter)
    : rawPathQ;
  const finalPathLength = computePathLength(finalPathQ);
  const finalPathEE = finalPathQ.map((q) => eePos(cfg.dhRows, q));

  return {
    plannerType: 'PRM',
    success: true,
    statusMessage: `PRM found roadmap path (${finalPathQ.length} waypoints across ${N} samples / ${edgesEE.length} edges in ${elapsed.toFixed(1)} ms).`,
    exploredNodesCount: N,
    roadmapEdgesCount: edgesEE.length,
    collisionChecks: counter.checks,
    planningDurationMs: elapsed,
    rawPathLength,
    finalPathLength,
    smoothedApplied: smoothed,
    nodesQ,
    edgesEE,
    finalPathQ,
    finalPathEE,
    trajectory: null,
    probabilisticNote: 'PRM finds shortest path on the sampled k-NN roadmap graph (asymptotically sub-optimal for finite samples).',
  };
}
