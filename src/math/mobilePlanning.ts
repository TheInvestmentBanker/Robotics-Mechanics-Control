/**
 * Mobile Robot Autonomous Navigation: A* Grid Planning, Path Smoothing & Pure Pursuit
 * Pure TypeScript, zero React/Zustand/Three.js/DOM dependencies.
 */

import {
  DEFAULT_DIFF_DRIVE_PARAMS,
  DiffDriveParams,
  MobilePose2D,
  resolveClampedMobileCommand,
  stepDiffDriveRK4,
  wrapAngle,
} from './mobileRobot';
import {
  computeInflatedGridMask,
  gridToWorld,
  inGridBounds,
  OccupancyGrid,
  UnknownSpacePolicy,
  worldToGrid,
} from './occupancyGrid';

export interface AStarOptions {
  allowDiagonal?: boolean;
  inflationRadiusM?: number;
  unknownPolicy?: UnknownSpacePolicy;
  maxIterations?: number;
  smoothPath?: boolean;
}

export interface MobilePlanResult {
  success: boolean;
  failureReason: string | null;
  rawPath: Array<[number, number]>;
  path: Array<[number, number]>;
  pathLengthM: number;
  rawPathLengthM: number;
  expandedNodes: number;
  durationMs: number;
  inflatedBlockedCells: number;
}

export interface PurePursuitConfig {
  lookaheadDistanceM: number; // L_d > 0.15
  targetSpeedMps: number; // v_nom
  goalToleranceM: number; // stop radius
  maxAngularSpeed: number;
  slowdownRadiusM: number;
}

export interface PurePursuitCommand {
  v: number;
  omega: number;
  lookaheadPoint: [number, number];
  curvature: number;
  headingErrorRad: number;
  crossTrackErrorM: number;
  distanceToGoalM: number;
  closestSegmentIdx: number;
  goalReached: boolean;
}

export interface PurePursuitSample {
  t: number;
  pose: MobilePose2D;
  v: number;
  omega: number;
  headingErrorRad: number;
  crossTrackErrorM: number;
  lookaheadPoint: [number, number];
  distanceToGoalM: number;
}

export interface PurePursuitSimResult {
  status: 'reached' | 'timeout' | 'invalid';
  reason?: string;
  samples: PurePursuitSample[];
  maxCrossTrackErrorM: number;
  rmsCrossTrackErrorM: number;
  finalGoalErrorM: number;
  durationSec: number;
}

export const DEFAULT_PURE_PURSUIT_CONFIG: PurePursuitConfig = {
  lookaheadDistanceM: 0.45,
  targetSpeedMps: 0.48,
  goalToleranceM: 0.1,
  maxAngularSpeed: DEFAULT_DIFF_DRIVE_PARAMS.maxAngularSpeed,
  slowdownRadiusM: 0.5,
};

function computePolylineLength(pts: Array<[number, number]>): number {
  let len = 0;
  for (let i = 1; i < pts.length; i++) {
    len += Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
  }
  return len;
}

/** Checks whether the straight world segment A -> B is completely free of blocked cells in inflated mask. */
export function isWorldSegmentTraversable(
  grid: OccupancyGrid,
  blockedMask: Uint8Array,
  ax: number,
  ay: number,
  bx: number,
  by: number
): boolean {
  const dist = Math.hypot(bx - ax, by - ay);
  const steps = Math.max(2, Math.ceil(dist / (grid.resolution * 0.4)));
  for (let i = 0; i <= steps; i++) {
    const t = i / steps;
    const x = ax + (bx - ax) * t;
    const y = ay + (by - ay) * t;
    const g = worldToGrid(grid, x, y);
    if (!g.inBounds || blockedMask[g.gy * grid.width + g.gx] === 1) {
      return false;
    }
    // Check 1/3 cell orthogonal clearance to prevent grazing diagonal cell corners
    if (i > 0 && i < steps) {
      const c1 = worldToGrid(grid, x + grid.resolution * 0.25, y);
      const c2 = worldToGrid(grid, x - grid.resolution * 0.25, y);
      const c3 = worldToGrid(grid, x, y + grid.resolution * 0.25);
      const c4 = worldToGrid(grid, x, y - grid.resolution * 0.25);
      for (const c of [c1, c2, c3, c4]) {
        if (!c.inBounds || blockedMask[c.gy * grid.width + c.gx] === 1) {
          return false;
        }
      }
    }
  }
  return true;
}

/** Smooths a piecewise-linear grid path via collision-revalidated line-of-sight shortcuts. */
export function smoothGridPath(
  path: Array<[number, number]>,
  grid: OccupancyGrid,
  blockedMask: Uint8Array
): Array<[number, number]> {
  if (path.length <= 2) return path.map((p) => [p[0], p[1]]);
  const result: Array<[number, number]> = [[path[0][0], path[0][1]]];
  let anchor = 0;

  while (anchor < path.length - 1) {
    let farthest = anchor + 1;
    for (let cand = path.length - 1; cand > anchor + 1; cand--) {
      if (
        isWorldSegmentTraversable(
          grid,
          blockedMask,
          path[anchor][0],
          path[anchor][1],
          path[cand][0],
          path[cand][1]
        )
      ) {
        farthest = cand;
        break;
      }
    }
    result.push([path[farthest][0], path[farthest][1]]);
    anchor = farthest;
  }

  return result;
}

/** Deterministic binary min-heap for A* open set. */
class MinHeap {
  private nodes: Array<{ idx: number; f: number; order: number }> = [];

  get size() {
    return this.nodes.length;
  }

  push(item: { idx: number; f: number; order: number }) {
    this.nodes.push(item);
    let i = this.nodes.length - 1;
    while (i > 0) {
      const p = (i - 1) >> 1;
      const cur = this.nodes[i];
      const par = this.nodes[p];
      if (cur.f < par.f || (cur.f === par.f && cur.order < par.order)) {
        this.nodes[i] = par;
        this.nodes[p] = cur;
        i = p;
      } else {
        break;
      }
    }
  }

  pop(): { idx: number; f: number; order: number } | undefined {
    const top = this.nodes[0];
    const last = this.nodes.pop();
    if (this.nodes.length > 0 && last) {
      this.nodes[0] = last;
      let i = 0;
      const len = this.nodes.length;
      while (true) {
        let best = i;
        const l = 2 * i + 1;
        const r = 2 * i + 2;
        if (
          l < len &&
          (this.nodes[l].f < this.nodes[best].f ||
            (this.nodes[l].f === this.nodes[best].f &&
              this.nodes[l].order < this.nodes[best].order))
        ) {
          best = l;
        }
        if (
          r < len &&
          (this.nodes[r].f < this.nodes[best].f ||
            (this.nodes[r].f === this.nodes[best].f &&
              this.nodes[r].order < this.nodes[best].order))
        ) {
          best = r;
        }
        if (best === i) break;
        const tmp = this.nodes[i];
        this.nodes[i] = this.nodes[best];
        this.nodes[best] = tmp;
        i = best;
      }
    }
    return top;
  }
}

/**
 * Deterministic A* path planner over a 2D occupancy grid.
 * Prevents diagonal corner-cutting and validates start, goal, and smoothed segments.
 */
export function planAStarGrid(
  grid: OccupancyGrid,
  startWorld: [number, number],
  goalWorld: [number, number],
  options?: AStarOptions
): MobilePlanResult {
  const t0 = performance.now();
  const allowDiagonal = options?.allowDiagonal ?? true;
  const inflationRadiusM = Math.max(0, options?.inflationRadiusM ?? DEFAULT_DIFF_DRIVE_PARAMS.robotFootprintRadius);
  const unknownPolicy: UnknownSpacePolicy = options?.unknownPolicy ?? 'treat-unknown-as-obstacle';
  const maxIterations = Math.max(100, options?.maxIterations ?? 45000);
  const doSmooth = options?.smoothPath ?? true;

  const blocked = computeInflatedGridMask(grid, inflationRadiusM, unknownPolicy);
  let inflatedBlockedCells = 0;
  for (let i = 0; i < blocked.length; i++) if (blocked[i] === 1) inflatedBlockedCells++;

  const startCell = worldToGrid(grid, startWorld[0], startWorld[1]);
  const goalCell = worldToGrid(grid, goalWorld[0], goalWorld[1]);

  if (!startCell.inBounds) {
    return {
      success: false,
      failureReason: 'Start pose is outside occupancy grid bounds.',
      rawPath: [],
      path: [],
      pathLengthM: 0,
      rawPathLengthM: 0,
      expandedNodes: 0,
      durationMs: performance.now() - t0,
      inflatedBlockedCells,
    };
  }
  if (!goalCell.inBounds) {
    return {
      success: false,
      failureReason: 'Goal pose is outside occupancy grid bounds.',
      rawPath: [],
      path: [],
      pathLengthM: 0,
      rawPathLengthM: 0,
      expandedNodes: 0,
      durationMs: performance.now() - t0,
      inflatedBlockedCells,
    };
  }

  const startIdx = startCell.gy * grid.width + startCell.gx;
  const goalIdx = goalCell.gy * grid.width + goalCell.gx;

  if (blocked[startIdx] === 1) {
    return {
      success: false,
      failureReason: 'Start cell is blocked by obstacle, inflation margin, or unknown space policy.',
      rawPath: [],
      path: [],
      pathLengthM: 0,
      rawPathLengthM: 0,
      expandedNodes: 0,
      durationMs: performance.now() - t0,
      inflatedBlockedCells,
    };
  }
  if (blocked[goalIdx] === 1) {
    return {
      success: false,
      failureReason: 'Goal cell is occupied, inside obstacle inflation margin, or unexplored.',
      rawPath: [],
      path: [],
      pathLengthM: 0,
      rawPathLengthM: 0,
      expandedNodes: 0,
      durationMs: performance.now() - t0,
      inflatedBlockedCells,
    };
  }

  const total = grid.width * grid.height;
  const gScore = new Float64Array(total).fill(Infinity);
  const cameFrom = new Int32Array(total).fill(-1);
  const closed = new Uint8Array(total);
  const heap = new MinHeap();

  const heuristic = (gx: number, gy: number) => {
    const dx = Math.abs(gx - goalCell.gx);
    const dy = Math.abs(gy - goalCell.gy);
    if (!allowDiagonal) return dx + dy;
    return dx + dy + (Math.SQRT2 - 2) * Math.min(dx, dy);
  };

  let pushOrder = 0;
  gScore[startIdx] = 0;
  heap.push({ idx: startIdx, f: heuristic(startCell.gx, startCell.gy), order: pushOrder++ });

  const dirs: Array<[number, number, number]> = allowDiagonal
    ? [
        [1, 0, 1],
        [-1, 0, 1],
        [0, 1, 1],
        [0, -1, 1],
        [1, 1, Math.SQRT2],
        [1, -1, Math.SQRT2],
        [-1, 1, Math.SQRT2],
        [-1, -1, Math.SQRT2],
      ]
    : [
        [1, 0, 1],
        [-1, 0, 1],
        [0, 1, 1],
        [0, -1, 1],
      ];

  let expandedNodes = 0;
  let found = false;

  while (heap.size > 0 && expandedNodes < maxIterations) {
    const cur = heap.pop()!;
    if (closed[cur.idx] === 1) continue;
    closed[cur.idx] = 1;
    expandedNodes++;

    if (cur.idx === goalIdx) {
      found = true;
      break;
    }

    const cx = cur.idx % grid.width;
    const cy = Math.floor(cur.idx / grid.width);
    const curG = gScore[cur.idx];

    for (const [dx, dy, cost] of dirs) {
      const nx = cx + dx;
      const ny = cy + dy;
      if (!inGridBounds(grid, nx, ny)) continue;
      const nIdx = ny * grid.width + nx;
      if (closed[nIdx] === 1 || blocked[nIdx] === 1) continue;

      // Diagonal corner-cutting prevention: both adjacent cardinal cells must be free
      if (dx !== 0 && dy !== 0) {
        if (blocked[cy * grid.width + nx] === 1 || blocked[ny * grid.width + cx] === 1) {
          continue;
        }
      }

      const tentativeG = curG + cost;
      if (tentativeG < gScore[nIdx]) {
        cameFrom[nIdx] = cur.idx;
        gScore[nIdx] = tentativeG;
        heap.push({ idx: nIdx, f: tentativeG + heuristic(nx, ny), order: pushOrder++ });
      }
    }
  }

  if (!found) {
    return {
      success: false,
      failureReason:
        expandedNodes >= maxIterations
          ? 'A* search reached iteration budget without finding a path.'
          : 'No collision-free path exists between start and goal.',
      rawPath: [],
      path: [],
      pathLengthM: 0,
      rawPathLengthM: 0,
      expandedNodes,
      durationMs: performance.now() - t0,
      inflatedBlockedCells,
    };
  }

  const rawPath: Array<[number, number]> = [];
  let trace = goalIdx;
  while (trace !== -1) {
    const gx = trace % grid.width;
    const gy = Math.floor(trace / grid.width);
    rawPath.push(gridToWorld(grid, gx, gy));
    if (trace === startIdx) break;
    trace = cameFrom[trace];
  }
  rawPath.reverse();
  // Anchor endpoints to exact continuous coordinates when inside the same cell
  if (rawPath.length > 0) {
    rawPath[0] = [startWorld[0], startWorld[1]];
    rawPath[rawPath.length - 1] = [goalWorld[0], goalWorld[1]];
  }

  const finalPath = doSmooth ? smoothGridPath(rawPath, grid, blocked) : rawPath.map((p) => [p[0], p[1]] as [number, number]);

  return {
    success: true,
    failureReason: null,
    rawPath,
    path: finalPath,
    pathLengthM: computePolylineLength(finalPath),
    rawPathLengthM: computePolylineLength(rawPath),
    expandedNodes,
    durationMs: performance.now() - t0,
    inflatedBlockedCells,
  };
}

/** Evaluates nearest distance, closest point, segment index, and segment parameter t in [0,1]. */
function closestPointOnPolyline(
  px: number,
  py: number,
  path: Array<[number, number]>
): { point: [number, number]; segIdx: number; segT: number; distance: number } {
  let bestDist = Infinity;
  let bestPt: [number, number] = [path[0][0], path[0][1]];
  let bestSeg = 0;
  let bestT = 0;

  for (let i = 0; i < path.length - 1; i++) {
    const [ax, ay] = path[i];
    const [bx, by] = path[i + 1];
    const vx = bx - ax;
    const vy = by - ay;
    const lenSq = vx * vx + vy * vy;
    const t = lenSq > 1e-12 ? Math.max(0, Math.min(1, ((px - ax) * vx + (py - ay) * vy) / lenSq)) : 0;
    const cx = ax + t * vx;
    const cy = ay + t * vy;
    const d = Math.hypot(px - cx, py - cy);
    if (d < bestDist) {
      bestDist = d;
      bestPt = [cx, cy];
      bestSeg = i;
      bestT = t;
    }
  }
  return { point: bestPt, segIdx: bestSeg, segT: bestT, distance: bestDist };
}

/** Finds farthest forward lookahead point along polyline strictly ahead of closest progress point. */
function findLookaheadPoint(
  pose: MobilePose2D,
  path: Array<[number, number]>,
  lookaheadDist: number,
  startSeg: number,
  startT: number
): [number, number] {
  for (let i = path.length - 2; i >= startSeg; i--) {
    const [ax, ay] = path[i];
    const [bx, by] = path[i + 1];
    const dx = bx - ax;
    const dy = by - ay;
    const fx = ax - pose.x;
    const fy = ay - pose.y;
    const a = dx * dx + dy * dy;
    if (a < 1e-12) continue;
    const b = 2 * (fx * dx + fy * dy);
    const c = fx * fx + fy * fy - lookaheadDist * lookaheadDist;
    const disc = b * b - 4 * a * c;
    if (disc >= 0) {
      const s = Math.sqrt(disc);
      const tMin = i === startSeg ? startT : 0;
      const t2 = (-b + s) / (2 * a);
      const t1 = (-b - s) / (2 * a);
      if (t2 >= tMin && t2 <= 1) return [ax + t2 * dx, ay + t2 * dy];
      if (t1 >= tMin && t1 <= 1) return [ax + t1 * dx, ay + t1 * dy];
    }
  }
  // If robot is further than L_d from the polyline, steer cleanly toward the closest forward segment end
  const targetIdx = Math.min(path.length - 1, startSeg + 1);
  return [path[targetIdx][0], path[targetIdx][1]];
}

/** Computes one Pure Pursuit geometric path-following command from current pose and path. */
export function computePurePursuitCommand(
  pose: MobilePose2D,
  path: Array<[number, number]>,
  cfg: PurePursuitConfig = DEFAULT_PURE_PURSUIT_CONFIG,
  robotParams: DiffDriveParams = DEFAULT_DIFF_DRIVE_PARAMS
): PurePursuitCommand {
  if (path.length === 0) {
    return {
      v: 0,
      omega: 0,
      lookaheadPoint: [pose.x, pose.y],
      curvature: 0,
      headingErrorRad: 0,
      crossTrackErrorM: 0,
      distanceToGoalM: 0,
      closestSegmentIdx: 0,
      goalReached: true,
    };
  }
  if (path.length === 1) {
    const gx = path[0][0];
    const gy = path[0][1];
    const dist = Math.hypot(gx - pose.x, gy - pose.y);
    const headingErr = wrapAngle(Math.atan2(gy - pose.y, gx - pose.x) - pose.theta);
    return {
      v: dist <= cfg.goalToleranceM ? 0 : Math.min(cfg.targetSpeedMps, dist * 1.2),
      omega: dist <= cfg.goalToleranceM ? 0 : Math.max(-cfg.maxAngularSpeed, Math.min(cfg.maxAngularSpeed, 2.0 * headingErr)),
      lookaheadPoint: [gx, gy],
      curvature: 0,
      headingErrorRad: headingErr,
      crossTrackErrorM: dist,
      distanceToGoalM: dist,
      closestSegmentIdx: 0,
      goalReached: dist <= cfg.goalToleranceM,
    };
  }

  const goal = path[path.length - 1];
  const distanceToGoalM = Math.hypot(goal[0] - pose.x, goal[1] - pose.y);
  const closest = closestPointOnPolyline(pose.x, pose.y, path);
  const ld = Math.max(0.15, cfg.lookaheadDistanceM);
  const lookaheadPoint =
    distanceToGoalM <= ld
      ? ([goal[0], goal[1]] as [number, number])
      : findLookaheadPoint(pose, path, ld, closest.segIdx, closest.segT);

  const dx = lookaheadPoint[0] - pose.x;
  const dy = lookaheadPoint[1] - pose.y;
  const actualDist = Math.max(1e-4, Math.hypot(dx, dy));
  const targetAngle = Math.atan2(dy, dx);
  const headingErrorRad = wrapAngle(targetAngle - pose.theta);

  // Robot-frame lateral offset y_local = -sin(theta)*dx + cos(theta)*dy
  const yLocal = -Math.sin(pose.theta) * dx + Math.cos(pose.theta) * dy;
  const curvature = (2 * yLocal) / (actualDist * actualDist);

  if (distanceToGoalM <= cfg.goalToleranceM) {
    return {
      v: 0,
      omega: 0,
      lookaheadPoint,
      curvature: 0,
      headingErrorRad,
      crossTrackErrorM: closest.distance,
      distanceToGoalM,
      closestSegmentIdx: closest.segIdx,
      goalReached: true,
    };
  }

  // Slow smoothly near goal & around sharp turns
  const goalScale = Math.min(1, Math.max(0.2, distanceToGoalM / Math.max(0.1, cfg.slowdownRadiusM)));
  const turnScale = Math.abs(headingErrorRad) > Math.PI * 0.45 ? 0.25 : Math.max(0.4, Math.cos(0.6 * headingErrorRad));
  const vRaw = Math.min(robotParams.maxLinearSpeed, cfg.targetSpeedMps * goalScale * turnScale);
  const omegaRaw = Math.abs(headingErrorRad) > Math.PI * 0.55 ? 2.2 * Math.sign(headingErrorRad) : curvature * vRaw;

  const clamped = resolveClampedMobileCommand(
    { mode: 'twist', v: vRaw, omega: omegaRaw, omegaL: 0, omegaR: 0 },
    robotParams
  );

  return {
    v: clamped.v,
    omega: clamped.omega,
    lookaheadPoint,
    curvature,
    headingErrorRad,
    crossTrackErrorM: closest.distance,
    distanceToGoalM,
    closestSegmentIdx: closest.segIdx,
    goalReached: false,
  };
}

/** Simulates closed-loop Pure Pursuit tracking over an A* / geometric path with fixed RK4 step. */
export function simulatePurePursuitNavigation(params: {
  startPose: MobilePose2D;
  path: Array<[number, number]>;
  config?: Partial<PurePursuitConfig>;
  robotParams?: DiffDriveParams;
  dt?: number;
  maxDurationSec?: number;
}): PurePursuitSimResult {
  const cfg: PurePursuitConfig = { ...DEFAULT_PURE_PURSUIT_CONFIG, ...params.config };
  const robotParams = params.robotParams ?? DEFAULT_DIFF_DRIVE_PARAMS;
  const dt = params.dt ?? 0.025;
  const maxDurationSec = params.maxDurationSec ?? 25;

  if (params.path.length === 0 || dt <= 0 || dt > 0.2) {
    return {
      status: 'invalid',
      reason: 'Empty path or invalid integration step.',
      samples: [],
      maxCrossTrackErrorM: 0,
      rmsCrossTrackErrorM: 0,
      finalGoalErrorM: 0,
      durationSec: 0,
    };
  }

  const samples: PurePursuitSample[] = [];
  let pose: MobilePose2D = { ...params.startPose, theta: wrapAngle(params.startPose.theta) };
  const maxSteps = Math.ceil(maxDurationSec / dt);
  let maxCTE = 0;
  let sumSqCTE = 0;
  let reached = false;

  for (let i = 0; i <= maxSteps; i++) {
    const cmd = computePurePursuitCommand(pose, params.path, cfg, robotParams);
    maxCTE = Math.max(maxCTE, cmd.crossTrackErrorM);
    sumSqCTE += cmd.crossTrackErrorM * cmd.crossTrackErrorM;

    samples.push({
      t: Number((i * dt).toFixed(4)),
      pose,
      v: cmd.v,
      omega: cmd.omega,
      headingErrorRad: cmd.headingErrorRad,
      crossTrackErrorM: cmd.crossTrackErrorM,
      lookaheadPoint: cmd.lookaheadPoint,
      distanceToGoalM: cmd.distanceToGoalM,
    });

    if (cmd.goalReached) {
      reached = true;
      break;
    }
    pose = stepDiffDriveRK4(pose, cmd.v, cmd.omega, dt);
  }

  const last = samples[samples.length - 1];
  return {
    status: reached ? 'reached' : 'timeout',
    samples,
    maxCrossTrackErrorM: maxCTE,
    rmsCrossTrackErrorM: Math.sqrt(sumSqCTE / Math.max(1, samples.length)),
    finalGoalErrorM: last?.distanceToGoalM ?? 0,
    durationSec: last?.t ?? 0,
  };
}
