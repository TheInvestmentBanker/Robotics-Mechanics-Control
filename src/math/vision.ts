/**
 * Connected-Component Labeling, Contour Features & Classical Geometric Detection
 * Pure TypeScript, zero DOM/Three.js/React/Zustand dependencies.
 *
 * Educational Honesty Note:
 * - Classifies regions solely via deterministic pixel circularity (4*pi*A / P^2),
 *   extent, and bounding-box aspect ratio heuristics. Not an ML/neural detector.
 */

import type { BinaryMask } from './imageProcessing';

export type GeometricShapeClass = 'circle' | 'square-block' | 'rectangle' | 'irregular';

export interface VisionComponent {
  id: number;
  area: number; // pixel count
  bbox: { minX: number; minY: number; maxX: number; maxY: number; width: number; height: number };
  centroid: [number, number]; // [u, v] in pixels
  aspectRatio: number; // width / height
  extent: number; // area / (bbox.width * bbox.height)
  perimeterPx: number; // 4-neighbor boundary count estimate
  circularity: number; // clamped (4 * pi * area / perimeter^2)
  shapeClass: GeometricShapeClass;
}

/** Labels foreground pixels (mask > 0) into 8-connected components and extracts geometric shape descriptors. */
export function extractConnectedComponents(
  mask: BinaryMask,
  minAreaPx = 12
): VisionComponent[] {
  const { width: w, height: h, data } = mask;
  const labels = new Int32Array(w * h);
  const queueX = new Int32Array(w * h);
  const queueY = new Int32Array(w * h);
  const components: VisionComponent[] = [];
  let nextLabel = 1;

  for (let y = 0; y < h; y++) {
    for (let x = 0; x < w; x++) {
      const startIdx = y * w + x;
      if (data[startIdx] === 0 || labels[startIdx] !== 0) continue;

      const curLabel = nextLabel++;
      let head = 0;
      let tail = 0;
      queueX[tail] = x;
      queueY[tail] = y;
      tail++;
      labels[startIdx] = curLabel;

      let area = 0;
      let sumX = 0;
      let sumY = 0;
      let minX = x;
      let maxX = x;
      let minY = y;
      let maxY = y;
      let boundaryCount = 0;

      while (head < tail) {
        const cx = queueX[head];
        const cy = queueY[head];
        head++;
        area++;
        sumX += cx;
        sumY += cy;
        if (cx < minX) minX = cx;
        if (cx > maxX) maxX = cx;
        if (cy < minY) minY = cy;
        if (cy > maxY) maxY = cy;

        // 4-connected boundary count for perimeter estimation
        const isEdge =
          cx === 0 || cx === w - 1 || cy === 0 || cy === h - 1 ||
          data[cy * w + (cx - 1)] === 0 ||
          data[cy * w + (cx + 1)] === 0 ||
          data[(cy - 1) * w + cx] === 0 ||
          data[(cy + 1) * w + cx] === 0;
        if (isEdge) boundaryCount++;

        for (let dy = -1; dy <= 1; dy++) {
          const ny = cy + dy;
          if (ny < 0 || ny >= h) continue;
          for (let dx = -1; dx <= 1; dx++) {
            if (dx === 0 && dy === 0) continue;
            const nx = cx + dx;
            if (nx < 0 || nx >= w) continue;
            const nIdx = ny * w + nx;
            if (data[nIdx] > 0 && labels[nIdx] === 0) {
              labels[nIdx] = curLabel;
              queueX[tail] = nx;
              queueY[tail] = ny;
              tail++;
            }
          }
        }
      }

      if (area < minAreaPx) continue;
      const bw = maxX - minX + 1;
      const bh = maxY - minY + 1;
      const aspect = bh > 0 ? bw / bh : 1;
      const extent = area / Math.max(1, bw * bh);
      const perim = Math.max(4, boundaryCount);
      const circularity = Math.min(1.05, (4 * Math.PI * area) / (perim * perim));

      let shapeClass: GeometricShapeClass = 'irregular';
      if (extent >= 0.84 && aspect >= 0.78 && aspect <= 1.28) {
        shapeClass = 'square-block';
      } else if (circularity >= 0.72 && extent >= 0.65 && extent < 0.86 && aspect >= 0.75 && aspect <= 1.35) {
        shapeClass = 'circle';
      } else if (extent >= 0.74) {
        shapeClass = 'rectangle';
      }

      components.push({
        id: components.length + 1,
        area,
        bbox: { minX, minY, maxX, maxY, width: bw, height: bh },
        centroid: [sumX / area, sumY / area],
        aspectRatio: aspect,
        extent,
        perimeterPx: perim,
        circularity,
        shapeClass,
      });
    }
  }

  components.sort((a, b) => b.area - a.area);
  return components;
}
