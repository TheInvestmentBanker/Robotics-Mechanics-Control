/**
 * Robotic Assembly Workstation Primitives, Geometric Constraints & Task Verification
 * Pure TypeScript, zero React/Zustand/Three.js/DOM dependencies.
 *
 * Educational Honesty Note:
 * - Verifies geometric assembly placement tolerances (position, orientation, region membership,
 *   collision-free clearance). Does NOT simulate mechanical interference press-fits, screw threads,
 *   or 6-axis compliance force insertion.
 */

import type { HsvSegmentationParams, SyntheticSceneShape } from './imageProcessing';
import { clamp, Vec3, vec3Norm, vec3Sub } from './matrix';

export type AssemblyScenarioId = 'vision-pick-place' | 'color-sorting' | 'multi-step-assembly';

export interface AssemblyComponentSpec {
  id: string;
  label: string;
  colorName: 'red' | 'cyan' | 'amber';
  rgb: [number, number, number];
  hsvFilter: HsvSegmentationParams;
  initialPos: Vec3;
  size: Vec3; // [w, d, h] / 2 half-extents for SyntheticSceneShape
  targetBinId: string;
  targetPos: Vec3;
  positionToleranceM: number;
  orientationToleranceRad: number;
}

export interface AssemblyTargetRegion {
  id: string;
  label: string;
  center: Vec3;
  halfExtents: [number, number]; // planar footprint [hx, hy]
  expectedColor: 'red' | 'cyan' | 'amber';
}

export interface AssemblyVerificationResult {
  passed: boolean;
  componentId: string;
  targetRegionId: string;
  positionErrorM: number;
  orientationErrorRad: number;
  insideTargetRegion: boolean;
  collisionFree: boolean;
  reason: string;
}

export const DEFAULT_ASSEMBLY_REGIONS: AssemblyTargetRegion[] = [
  {
    id: 'bin-red',
    label: 'Zone A (Red Receiving Pad)',
    center: [1.75, -1.65, 0.16],
    halfExtents: [0.18, 0.18],
    expectedColor: 'red',
  },
  {
    id: 'bin-cyan',
    label: 'Zone B (Cyan Receiving Pad)',
    center: [1.45, -1.65, 0.16],
    halfExtents: [0.18, 0.18],
    expectedColor: 'cyan',
  },
];

export const DEFAULT_ASSEMBLY_COMPONENTS: AssemblyComponentSpec[] = [
  {
    id: 'part-red',
    label: 'Red Calibration Block',
    colorName: 'red',
    rgb: [225, 52, 62],
    hsvFilter: { hueMinDeg: 340, hueMaxDeg: 20, satMin: 0.45, valMin: 0.35 },
    initialPos: [0.2, 2.12, 0.16],
    size: [0.045, 0.045, 0.045],
    targetBinId: 'bin-red',
    targetPos: [1.75, -1.65, 0.16],
    positionToleranceM: 0.035,
    orientationToleranceRad: 0.25,
  },
  {
    id: 'part-cyan',
    label: 'Cyan Sensor Module',
    colorName: 'cyan',
    rgb: [34, 211, 238],
    hsvFilter: { hueMinDeg: 170, hueMaxDeg: 210, satMin: 0.45, valMin: 0.35 },
    initialPos: [-0.08, 2.12, 0.16],
    size: [0.045, 0.045, 0.045],
    targetBinId: 'bin-cyan',
    targetPos: [1.45, -1.65, 0.16],
    positionToleranceM: 0.035,
    orientationToleranceRad: 0.25,
  },
  {
    id: 'part-amber',
    label: 'Amber Cap Block',
    colorName: 'amber',
    rgb: [245, 165, 25],
    hsvFilter: { hueMinDeg: 25, hueMaxDeg: 55, satMin: 0.5, valMin: 0.4 },
    initialPos: [0.46, 2.12, 0.16],
    size: [0.045, 0.045, 0.045],
    targetBinId: 'bin-red',
    targetPos: [1.75, -1.65, 0.25], // Stacked neatly atop Red Calibration Block
    positionToleranceM: 0.04,
    orientationToleranceRad: 0.25,
  },
];

export function componentsToSyntheticShapes(
  components: AssemblyComponentSpec[],
  currentPositions?: Record<string, Vec3>
): SyntheticSceneShape[] {
  return components.map((c) => ({
    id: c.id,
    label: c.label,
    kind: 'box',
    center: currentPositions?.[c.id] ?? c.initialPos,
    size: c.size,
    rgb: c.rgb,
  }));
}

/** Validates geometric placement tolerance, region bounds, and collision-free approach. */
export function verifyAssemblyPlacement(params: {
  component: AssemblyComponentSpec;
  placedPosW: Vec3;
  orientationErrorRad?: number;
  targetRegion: AssemblyTargetRegion;
  collisionFree?: boolean;
}): AssemblyVerificationResult {
  const { component, placedPosW, targetRegion } = params;
  const oriErr = Math.abs(params.orientationErrorRad ?? 0);
  const colOk = params.collisionFree ?? true;
  const posErr = vec3Norm(vec3Sub(placedPosW, component.targetPos));

  const dx = Math.abs(placedPosW[0] - targetRegion.center[0]);
  const dy = Math.abs(placedPosW[1] - targetRegion.center[1]);
  const insideRegion =
    dx <= targetRegion.halfExtents[0] + 1e-6 &&
    dy <= targetRegion.halfExtents[1] + 1e-6;

  const posOk = posErr <= component.positionToleranceM;
  const oriOk = oriErr <= component.orientationToleranceRad;
  const passed = posOk && oriOk && insideRegion && colOk;

  let reason = `Placement verified within ${(posErr * 1000).toFixed(1)} mm <= ${(component.positionToleranceM * 1000).toFixed(0)} mm tolerance.`;
  if (!colOk) reason = 'Assembly verification failed: collision detected during approach or placement.';
  else if (!insideRegion) reason = `Placement outside target region ${targetRegion.label}.`;
  else if (!posOk) reason = `Position residual ${(posErr * 1000).toFixed(1)} mm exceeds tolerance ${(component.positionToleranceM * 1000).toFixed(0)} mm.`;
  else if (!oriOk) reason = `Orientation residual ${((oriErr * 180) / Math.PI).toFixed(1)}° exceeds tolerance.`;

  void clamp;

  return {
    passed,
    componentId: component.id,
    targetRegionId: targetRegion.id,
    positionErrorM: posErr,
    orientationErrorRad: oriErr,
    insideTargetRegion: insideRegion,
    collisionFree: colOk,
    reason,
  };
}

export function getAssemblyScenarioMeta(scenarioId: AssemblyScenarioId): {
  title: string;
  description: string;
  targetPartIds: string[];
} {
  if (scenarioId === 'vision-pick-place') {
    return {
      title: '1. Vision-Guided Pick & Place',
      description: 'Detect the Red Calibration Block via HSV segmentation, localize in 3D, navigate, pick, transport, and verify placement.',
      targetPartIds: ['part-red'],
    };
  }
  if (scenarioId === 'color-sorting') {
    return {
      title: '2. Color-Based Component Sorting',
      description: 'Identify the Cyan Sensor Module against Red & Amber distractors using HSV hue filtering and sort into Zone B.',
      targetPartIds: ['part-cyan'],
    };
  }
  return {
    title: '3. Multi-Step Stacked Assembly',
    description: 'Place Base Block into Zone A first, then align & stack Amber Cap Block accurately atop the base within 40 mm tolerance.',
    targetPartIds: ['part-red', 'part-amber'],
  };
}
