/**
 * Simulated 2D Planar LiDAR Ray Casting & Deterministic Noise Model
 * Pure TypeScript, zero React/Zustand/Three.js/DOM dependencies.
 *
 * Conventions:
 * - Ray angles alpha_i are measured in the LiDAR frame {S}, aligned with Robot Body heading theta_s.
 * - Supports axis-aligned rectangles, circles, and finite line segments (walls).
 * - Uses Mulberry32 deterministic PRNG + Box-Muller Gaussian noise and configurable invalid dropouts.
 */

import type { CollisionObstacle } from './collision';
import { bodyPointToWorld2D, DEFAULT_DIFF_DRIVE_PARAMS, MobilePose2D } from './mobileRobot';

export interface LidarRectObstacle {
  id: string;
  label: string;
  kind: 'rect';
  minX: number;
  minY: number;
  maxX: number;
  maxY: number;
  height?: number;
}

export interface LidarCircleObstacle {
  id: string;
  label: string;
  kind: 'circle';
  cx: number;
  cy: number;
  radius: number;
  height?: number;
}

export interface LidarSegmentObstacle {
  id: string;
  label: string;
  kind: 'segment';
  x1: number;
  y1: number;
  x2: number;
  y2: number;
  height?: number;
}

export type LidarObstacle2D = LidarRectObstacle | LidarCircleObstacle | LidarSegmentObstacle;

export interface LidarConfig {
  fovRad: number; // e.g. 2 * Math.PI or (270 * Math.PI) / 180
  numRays: number; // bounded [8, 360]
  minRange: number; // m (>= 0.02)
  maxRange: number; // m
  noiseStdM: number; // range Gaussian std dev (m >= 0)
  dropoutProb: number; // probability in [0, 0.5] of invalid missed reading
  seed: number;
  mountOffset: [number, number, number]; // [x, y, z] in Robot Body {B}
}

export interface LidarRayMeasurement {
  index: number;
  localAngle: number; // rad in sensor frame {S}
  worldAngle: number; // rad in World {W}
  trueRange: number; // m (exact intersection or maxRange)
  range: number; // m (noisy range if valid, NaN or maxRange when invalid)
  hit: boolean; // whether an obstacle was hit within [minRange, maxRange]
  valid: boolean; // false if dropped out or NaN
  hitX: number; // World X of noisy hit or max-range endpoint
  hitY: number; // World Y of noisy hit or max-range endpoint
}

export interface LidarScanResult {
  sensorOrigin: [number, number];
  sensorTheta: number;
  sensorHeight: number;
  config: LidarConfig;
  rays: LidarRayMeasurement[];
  validHitsCount: number;
  invalidCount: number;
}

export const DEFAULT_LIDAR_CONFIG: LidarConfig = {
  fovRad: (270 * Math.PI) / 180,
  numRays: 73,
  minRange: 0.08,
  maxRange: 5.5,
  noiseStdM: 0.015,
  dropoutProb: 0.02,
  seed: 2026,
  mountOffset: [...DEFAULT_DIFF_DRIVE_PARAMS.lidarMountOffset],
};

/**
 * Default indoor robotics arena (-3.5 m .. +3.5 m) with room boundary walls,
 * central dividing baffle, circular pillar, and workstation tables.
 */
export const DEFAULT_MOBILE_ARENA_OBSTACLES: LidarObstacle2D[] = [
  // Perimeter walls (7m x 7m arena centered at origin)
  { id: 'wall-north', label: 'North Wall', kind: 'segment', x1: -3.5, y1: 3.5, x2: 3.5, y2: 3.5, height: 0.6 },
  { id: 'wall-south', label: 'South Wall', kind: 'segment', x1: -3.5, y1: -3.5, x2: 3.5, y2: -3.5, height: 0.6 },
  { id: 'wall-east', label: 'East Wall', kind: 'segment', x1: 3.5, y1: -3.5, x2: 3.5, y2: 3.5, height: 0.6 },
  { id: 'wall-west', label: 'West Wall', kind: 'segment', x1: -3.5, y1: -3.5, x2: -3.5, y2: 3.5, height: 0.6 },
  // Interior partitions and obstacles leaving navigable corridors
  { id: 'block-baffle', label: 'Center Baffle', kind: 'rect', minX: -0.25, minY: -0.65, maxX: 0.25, maxY: 1.05, height: 0.5 },
  { id: 'pillar-east', label: 'Cylindrical Pillar', kind: 'circle', cx: 1.45, cy: 1.25, radius: 0.34, height: 0.6 },
  { id: 'block-sw', label: 'Storage Crate', kind: 'rect', minX: -2.05, minY: -2.2, maxX: -1.25, maxY: -1.45, height: 0.45 },
  { id: 'station-pick', label: 'Pickup Workstation', kind: 'rect', minX: -0.25, minY: 2.15, maxX: 0.65, maxY: 2.75, height: 0.35 },
];

function mulberry32(seed: number): () => number {
  let a = (seed >>> 0) || 1;
  return () => {
    a |= 0;
    a = (a + 0x6d2b79f5) | 0;
    let t = Math.imul(a ^ (a >>> 15), 1 | a);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

function gaussianPair(rng: () => number): number {
  const u1 = Math.max(1e-12, rng());
  const u2 = rng();
  return Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
}

/** Exact 2D ray vs line segment intersection parameter t >= 0. Returns null if no hit. */
export function intersectRaySegment(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  x1: number,
  y1: number,
  x2: number,
  y2: number
): number | null {
  const sx = x2 - x1;
  const sy = y2 - y1;
  const denom = dx * sy - dy * sx;
  if (Math.abs(denom) < 1e-11) return null; // parallel
  const qpx = x1 - ox;
  const qpy = y1 - oy;
  const t = (qpx * sy - qpy * sx) / denom;
  const u = (qpx * dy - qpy * dx) / denom;
  if (t >= 0 && u >= -1e-9 && u <= 1 + 1e-9) {
    return t;
  }
  return null;
}

/** Exact 2D ray vs axis-aligned rectangle slab test. Returns nearest t >= 0. */
export function intersectRayRect(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  minX: number,
  minY: number,
  maxX: number,
  maxY: number
): number | null {
  let tMin = 0;
  let tMax = Infinity;

  if (Math.abs(dx) < 1e-12) {
    if (ox < minX || ox > maxX) return null;
  } else {
    const invDx = 1 / dx;
    let t1 = (minX - ox) * invDx;
    let t2 = (maxX - ox) * invDx;
    if (t1 > t2) [t1, t2] = [t2, t1];
    tMin = Math.max(tMin, t1);
    tMax = Math.min(tMax, t2);
    if (tMin > tMax) return null;
  }

  if (Math.abs(dy) < 1e-12) {
    if (oy < minY || oy > maxY) return null;
  } else {
    const invDy = 1 / dy;
    let t1 = (minY - oy) * invDy;
    let t2 = (maxY - oy) * invDy;
    if (t1 > t2) [t1, t2] = [t2, t1];
    tMin = Math.max(tMin, t1);
    tMax = Math.min(tMax, t2);
    if (tMin > tMax) return null;
  }

  return tMax >= 0 ? tMin : null;
}

/** Exact 2D ray vs circle intersection. Returns nearest non-negative root. */
export function intersectRayCircle(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  cx: number,
  cy: number,
  radius: number
): number | null {
  if (radius <= 0) return null;
  const fx = ox - cx;
  const fy = oy - cy;
  const b = 2 * (fx * dx + fy * dy);
  const c = fx * fx + fy * fy - radius * radius;
  const disc = b * b - 4 * c;
  if (disc < 0) return null;
  const sqrtD = Math.sqrt(disc);
  const t1 = 0.5 * (-b - sqrtD);
  const t2 = 0.5 * (-b + sqrtD);
  if (t1 >= 0) return t1;
  if (t2 >= 0) return t2;
  return null;
}

/** Casts one unit ray from (ox, oy) along direction (cos(angle), sin(angle)). */
export function castRay2D(
  ox: number,
  oy: number,
  worldAngle: number,
  obstacles: LidarObstacle2D[],
  minRange: number,
  maxRange: number
): { range: number; hit: boolean } {
  const dx = Math.cos(worldAngle);
  const dy = Math.sin(worldAngle);
  let best = maxRange;
  let hit = false;

  for (const obs of obstacles) {
    let t: number | null = null;
    if (obs.kind === 'segment') {
      t = intersectRaySegment(ox, oy, dx, dy, obs.x1, obs.y1, obs.x2, obs.y2);
    } else if (obs.kind === 'rect') {
      t = intersectRayRect(ox, oy, dx, dy, obs.minX, obs.minY, obs.maxX, obs.maxY);
    } else if (obs.kind === 'circle') {
      t = intersectRayCircle(ox, oy, dx, dy, obs.cx, obs.cy, obs.radius);
    }
    if (t !== null && t >= minRange && t < best) {
      best = t;
      hit = true;
    }
  }

  return { range: best, hit };
}

/** Projects existing 3D workbench CollisionObstacles near mobile scan plane onto 2D LiDAR obstacles. */
export function lidarObstaclesFrom3D(obstacles3D: CollisionObstacle[], sensorZ = 0.21): LidarObstacle2D[] {
  const out: LidarObstacle2D[] = [];
  for (const obs of obstacles3D) {
    if (!obs.enabled) continue;
    const hz = obs.shape === 'sphere' ? obs.radius : obs.shape === 'box' ? obs.halfExtents[2] : obs.capsuleLength * 0.5;
    const minZ = obs.center[2] - hz;
    const maxZ = obs.center[2] + hz;
    if (sensorZ < minZ - 0.1 || sensorZ > maxZ + 0.1) continue;
    if (obs.shape === 'sphere' || obs.shape === 'capsule') {
      out.push({
        id: `proj-${obs.id}`,
        label: obs.label,
        kind: 'circle',
        cx: obs.center[0],
        cy: obs.center[1],
        radius: Math.max(0.05, obs.radius),
        height: Math.max(0.25, obs.center[2] + hz),
      });
    } else {
      out.push({
        id: `proj-${obs.id}`,
        label: obs.label,
        kind: 'rect',
        minX: obs.center[0] - obs.halfExtents[0],
        minY: obs.center[1] - obs.halfExtents[1],
        maxX: obs.center[0] + obs.halfExtents[0],
        maxY: obs.center[1] + obs.halfExtents[1],
        height: Math.max(0.25, obs.center[2] + obs.halfExtents[2]),
      });
    }
  }
  return out;
}

/** Generates a full seeded 2D LiDAR scan from the robot's current pose and sensor mount offset. */
export function simulateLidarScan(
  robotPose: MobilePose2D,
  obstacles: LidarObstacle2D[],
  partialConfig?: Partial<LidarConfig>,
  scanSeedOffset = 0
): LidarScanResult {
  const cfg: LidarConfig = {
    ...DEFAULT_LIDAR_CONFIG,
    ...partialConfig,
    mountOffset: partialConfig?.mountOffset ?? DEFAULT_LIDAR_CONFIG.mountOffset,
  };
  const numRays = Math.max(8, Math.min(360, Math.round(cfg.numRays)));
  const fovRad = Math.max(0.1, Math.min(2 * Math.PI, cfg.fovRad));
  const minRange = Math.max(0.02, cfg.minRange);
  const maxRange = Math.max(minRange + 0.2, cfg.maxRange);
  const noiseStdM = Math.max(0, cfg.noiseStdM);
  const dropoutProb = Math.max(0, Math.min(0.5, cfg.dropoutProb));

  const [sx, sy] = bodyPointToWorld2D(robotPose, cfg.mountOffset[0], cfg.mountOffset[1]);
  const sensorTheta = robotPose.theta;
  const rng = mulberry32((cfg.seed + scanSeedOffset * 1009) >>> 0);

  const rays: LidarRayMeasurement[] = [];
  let validHitsCount = 0;
  let invalidCount = 0;

  const fullCircle = Math.abs(fovRad - 2 * Math.PI) < 1e-4;
  const startAngle = -0.5 * fovRad;
  const stepAngle = numRays > 1 ? fovRad / (fullCircle ? numRays : numRays - 1) : 0;

  for (let i = 0; i < numRays; i++) {
    const localAngle = startAngle + i * stepAngle;
    const worldAngle = sensorTheta + localAngle;
    const { range: trueRange, hit } = castRay2D(sx, sy, worldAngle, obstacles, minRange, maxRange);

    const dropRoll = rng();
    const gauss = gaussianPair(rng);

    if (dropRoll < dropoutProb) {
      invalidCount++;
      rays.push({
        index: i,
        localAngle,
        worldAngle,
        trueRange,
        range: Number.NaN,
        hit: false,
        valid: false,
        hitX: sx + maxRange * Math.cos(worldAngle),
        hitY: sy + maxRange * Math.sin(worldAngle),
      });
      continue;
    }

    let measRange = trueRange;
    if (hit && noiseStdM > 0) {
      measRange = Math.max(minRange, Math.min(maxRange, trueRange + noiseStdM * gauss));
    }

    if (hit) validHitsCount++;

    rays.push({
      index: i,
      localAngle,
      worldAngle,
      trueRange,
      range: measRange,
      hit,
      valid: true,
      hitX: sx + measRange * Math.cos(worldAngle),
      hitY: sy + measRange * Math.sin(worldAngle),
    });
  }

  return {
    sensorOrigin: [sx, sy],
    sensorTheta,
    sensorHeight: cfg.mountOffset[2],
    config: { ...cfg, numRays, fovRad, minRange, maxRange, noiseStdM, dropoutProb },
    rays,
    validHitsCount,
    invalidCount,
  };
}

/** Exports LiDAR scan rays to clean RFC-4180 CSV. */
export function serializeLidarScanCSV(scan: LidarScanResult): string {
  const lines = [
    'ray_index,local_angle_rad,local_angle_deg,world_angle_rad,range_m,true_range_m,hit_x_m,hit_y_m,valid,hit',
  ];
  for (const r of scan.rays) {
    lines.push(
      [
        r.index,
        r.localAngle.toFixed(5),
        ((r.localAngle * 180) / Math.PI).toFixed(2),
        r.worldAngle.toFixed(5),
        Number.isFinite(r.range) ? r.range.toFixed(4) : 'NaN',
        r.trueRange.toFixed(4),
        r.hitX.toFixed(4),
        r.hitY.toFixed(4),
        r.valid ? 'true' : 'false',
        r.hit ? 'true' : 'false',
      ].join(',')
    );
  }
  return lines.join('\n');
}
