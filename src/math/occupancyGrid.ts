/**
 * Probabilistic 2D Log-Odds Occupancy Grid Mapping
 * Pure TypeScript, zero React/Zustand/Three.js/DOM dependencies.
 *
 * Educational Scope Note:
 * - Implements a 2D log-odds occupancy grid updated with known sensor poses and an inverse LiDAR sensor model.
 * - Occupancy probability p(m_i) recovers from log-odds via p = 1 / (1 + exp(-l)).
 * - Mapping with known ground-truth poses is a foundational mapping module, NOT full SLAM.
 */

import type { LidarScanResult } from './lidar';

export type CellState = 'unknown' | 'free' | 'occupied';
export type UnknownSpacePolicy = 'treat-unknown-as-obstacle' | 'allow-unknown';

export interface OccupancyGrid {
  width: number; // number of cells along X
  height: number; // number of cells along Y
  resolution: number; // meters per cell
  originX: number; // World X of cell (0,0) south-west corner (m)
  originY: number; // World Y of cell (0,0) south-west corner (m)
  logOdds: Float32Array;
  lOcc: number; // log-odds increment for occupied endpoint (> 0)
  lFree: number; // log-odds increment for traversed free ray (< 0)
  lMin: number; // clamping lower bound
  lMax: number; // clamping upper bound
  occThresholdProb: number; // >= -> occupied
  freeThresholdProb: number; // <= -> free
  scanCount: number;
}

export interface GridStats {
  totalCells: number;
  unknownCells: number;
  freeCells: number;
  occupiedCells: number;
  exploredPct: number;
  scanCount: number;
}

export function createOccupancyGrid(params?: {
  width?: number;
  height?: number;
  resolution?: number;
  originX?: number;
  originY?: number;
  lOcc?: number;
  lFree?: number;
}): OccupancyGrid {
  const resolution = Math.max(0.04, Math.min(0.5, params?.resolution ?? 0.1));
  const width = Math.max(10, Math.min(240, Math.round(params?.width ?? 76)));
  const height = Math.max(10, Math.min(240, Math.round(params?.height ?? 76)));
  const originX = params?.originX ?? -0.5 * width * resolution;
  const originY = params?.originY ?? -0.5 * height * resolution;
  return {
    width,
    height,
    resolution,
    originX,
    originY,
    logOdds: new Float32Array(width * height),
    lOcc: params?.lOcc ?? 0.85,
    lFree: params?.lFree ?? -0.42,
    lMin: -4.0,
    lMax: 4.5,
    occThresholdProb: 0.65,
    freeThresholdProb: 0.35,
    scanCount: 0,
  };
}

export function cloneOccupancyGrid(grid: OccupancyGrid): OccupancyGrid {
  return {
    ...grid,
    logOdds: new Float32Array(grid.logOdds),
  };
}

export function logOddsToProb(l: number): number {
  const clamped = Math.max(-20, Math.min(20, l));
  return 1 / (1 + Math.exp(-clamped));
}

export function probToLogOdds(p: number): number {
  const clamped = Math.max(1e-6, Math.min(1 - 1e-6, p));
  return Math.log(clamped / (1 - clamped));
}

export function inGridBounds(grid: OccupancyGrid, gx: number, gy: number): boolean {
  return gx >= 0 && gx < grid.width && gy >= 0 && gy < grid.height;
}

export function worldToGrid(
  grid: OccupancyGrid,
  wx: number,
  wy: number
): { gx: number; gy: number; inBounds: boolean } {
  const gx = Math.floor((wx - grid.originX) / grid.resolution);
  const gy = Math.floor((wy - grid.originY) / grid.resolution);
  return { gx, gy, inBounds: inGridBounds(grid, gx, gy) };
}

export function gridToWorld(grid: OccupancyGrid, gx: number, gy: number): [number, number] {
  return [
    grid.originX + (gx + 0.5) * grid.resolution,
    grid.originY + (gy + 0.5) * grid.resolution,
  ];
}

export function classifyCell(grid: OccupancyGrid, gx: number, gy: number): CellState {
  if (!inGridBounds(grid, gx, gy)) return 'occupied';
  const l = grid.logOdds[gy * grid.width + gx];
  const p = logOddsToProb(l);
  if (p >= grid.occThresholdProb) return 'occupied';
  if (p <= grid.freeThresholdProb) return 'free';
  return 'unknown';
}

function addCellLogOdds(grid: OccupancyGrid, gx: number, gy: number, delta: number) {
  if (!inGridBounds(grid, gx, gy)) return;
  const idx = gy * grid.width + gx;
  grid.logOdds[idx] = Math.max(grid.lMin, Math.min(grid.lMax, grid.logOdds[idx] + delta));
}

/** Discrete Bresenham line traversal returning cells from (x0, y0) to (x1, y1) inclusive. */
export function bresenhamCells(
  x0: number,
  y0: number,
  x1: number,
  y1: number
): Array<[number, number]> {
  const cells: Array<[number, number]> = [];
  let cx = x0;
  let cy = y0;
  const dx = Math.abs(x1 - x0);
  const dy = Math.abs(y1 - y0);
  const sx = x0 < x1 ? 1 : -1;
  const sy = y0 < y1 ? 1 : -1;
  let err = dx - dy;

  const maxSteps = dx + dy + 4;
  for (let s = 0; s < maxSteps; s++) {
    cells.push([cx, cy]);
    if (cx === x1 && cy === y1) break;
    const e2 = 2 * err;
    if (e2 > -dy) {
      err -= dy;
      cx += sx;
    }
    if (e2 < dx) {
      err += dx;
      cy += sy;
    }
  }
  return cells;
}

/**
 * Updates the occupancy grid in-place (or returns updated clone) using a 2D LiDAR scan
 * via a standard log-odds inverse sensor model along each valid ray.
 */
export function updateGridFromLidarScan(
  sourceGrid: OccupancyGrid,
  scan: LidarScanResult,
  inPlace = false
): OccupancyGrid {
  const grid = inPlace ? sourceGrid : cloneOccupancyGrid(sourceGrid);
  const start = worldToGrid(grid, scan.sensorOrigin[0], scan.sensorOrigin[1]);

  for (const ray of scan.rays) {
    if (!ray.valid || !Number.isFinite(ray.range)) continue;

    const end = worldToGrid(grid, ray.hitX, ray.hitY);
    const trace = bresenhamCells(start.gx, start.gy, end.gx, end.gy);

    if (trace.length === 0) continue;
    const freeEndIdx = ray.hit ? trace.length - 1 : trace.length;

    for (let k = 0; k < freeEndIdx; k++) {
      addCellLogOdds(grid, trace[k][0], trace[k][1], grid.lFree);
    }

    if (ray.hit) {
      const [hx, hy] = trace[trace.length - 1];
      addCellLogOdds(grid, hx, hy, grid.lOcc);
    }
  }

  grid.scanCount += 1;
  return grid;
}

/** Computes a boolean collision/blocked mask (1 = blocked, 0 = traversable) with C-space obstacle inflation. */
export function computeInflatedGridMask(
  grid: OccupancyGrid,
  inflationRadiusM: number,
  unknownPolicy: UnknownSpacePolicy = 'treat-unknown-as-obstacle'
): Uint8Array {
  const mask = new Uint8Array(grid.width * grid.height);
  const inflateCells = Math.max(0, Math.ceil(inflationRadiusM / grid.resolution));
  const rSq = (inflationRadiusM / grid.resolution + 0.25) ** 2;

  for (let y = 0; y < grid.height; y++) {
    for (let x = 0; x < grid.width; x++) {
      const state = classifyCell(grid, x, y);
      if (state === 'unknown' && unknownPolicy === 'treat-unknown-as-obstacle') {
        mask[y * grid.width + x] = 1;
      }
      if (state === 'occupied') {
        if (inflateCells === 0) {
          mask[y * grid.width + x] = 1;
        } else {
          const minX = Math.max(0, x - inflateCells);
          const maxX = Math.min(grid.width - 1, x + inflateCells);
          const minY = Math.max(0, y - inflateCells);
          const maxY = Math.min(grid.height - 1, y + inflateCells);
          for (let ny = minY; ny <= maxY; ny++) {
            for (let nx = minX; nx <= maxX; nx++) {
              const dSq = (nx - x) ** 2 + (ny - y) ** 2;
              if (dSq <= rSq) {
                mask[ny * grid.width + nx] = 1;
              }
            }
          }
        }
      }
    }
  }
  return mask;
}

export function computeGridStats(grid: OccupancyGrid): GridStats {
  let unknownCells = 0;
  let freeCells = 0;
  let occupiedCells = 0;
  const totalCells = grid.width * grid.height;

  for (let i = 0; i < totalCells; i++) {
    const p = logOddsToProb(grid.logOdds[i]);
    if (p >= grid.occThresholdProb) occupiedCells++;
    else if (p <= grid.freeThresholdProb) freeCells++;
    else unknownCells++;
  }

  return {
    totalCells,
    unknownCells,
    freeCells,
    occupiedCells,
    exploredPct: totalCells > 0 ? ((freeCells + occupiedCells) / totalCells) * 100 : 0,
    scanCount: grid.scanCount,
  };
}
