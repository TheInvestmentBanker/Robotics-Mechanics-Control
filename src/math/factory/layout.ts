/**
 * Factory World Geometry, Editable Entities, Grid Snapping, Layout Persistence & Starter Templates
 * Pure TypeScript — zero React, Zustand, Three.js, or DOM dependencies.
 *
 * Coordinate Convention:
 * - Factory frame {F} matches World {W}: right-handed +X right, +Y forward, +Z vertical up (meters).
 * - Plan view sits on Z = 0 floor; orientation yaw is rotation about +Z_W in radians.
 */

import { Mat4, mat4FromRAndP, rpyToMat3, Vec3 } from '../matrix';
import type { RobotId } from '../robots';

export type FactoryEntityKind =
  | 'workstation'
  | 'mobile-robot'
  | 'conveyor'
  | 'workbench'
  | 'rack'
  | 'inspection'
  | 'assembly'
  | 'packaging'
  | 'bin'
  | 'obstacle'
  | 'safety-zone';

export type FactoryTemplateId =
  | 'pick-place-cell'
  | 'sorting-line'
  | 'multi-robot-assembly'
  | 'mobile-material-handling'
  | 'smart-factory-line';

export interface FactoryEntitySpec {
  id: string;
  kind: FactoryEntityKind;
  name: string;
  position: Vec3; // [x, y, z] meters in {F}
  yawRad: number; // rotation around +Z
  dimensions: [number, number, number]; // [lengthX, widthY, heightZ] m
  visible: boolean;
  robotModel?: RobotId;
  colorHex?: string;
  meta?: Record<string, string | number | boolean>;
}

export interface FactoryLayout {
  id: string;
  name: string;
  templateId: FactoryTemplateId;
  floorWidthM: number; // X span
  floorDepthM: number; // Y span
  gridStepM: number;
  snapToGrid: boolean;
  origin: Vec3;
  entities: FactoryEntitySpec[];
  entryPoints: Array<{ id: string; label: string; position: Vec3; conveyorId?: string }>;
  exitPoints: Array<{ id: string; label: string; position: Vec3; binId?: string }>;
}

export interface FactoryLayoutValidation {
  valid: boolean;
  errors: string[];
  warnings: string[];
}

export function snapCoordToGrid(val: number, stepM: number): number {
  if (!Number.isFinite(stepM) || stepM <= 0) return val;
  return Math.round(val / stepM) * stepM;
}

export function snapPositionToGrid(pos: Vec3, stepM: number, enabled: boolean): Vec3 {
  if (!enabled) return [pos[0], pos[1], pos[2]];
  return [snapCoordToGrid(pos[0], stepM), snapCoordToGrid(pos[1], stepM), pos[2]];
}

/** Computes rigid 4x4 homogeneous transform T_F^entity from factory coordinates & yaw. */
export function computeFactoryEntityTransform(entity: Pick<FactoryEntitySpec, 'position' | 'yawRad'>): Mat4 {
  return mat4FromRAndP(rpyToMat3(0, 0, entity.yawRad), entity.position);
}

/** Validates factory floor bounds, finite poses, and workstation/obstacle overlaps. */
export function validateFactoryLayout(layout: FactoryLayout): FactoryLayoutValidation {
  const errors: string[] = [];
  const warnings: string[] = [];
  const hx = layout.floorWidthM * 0.5;
  const hy = layout.floorDepthM * 0.5;

  if (!Number.isFinite(layout.floorWidthM) || layout.floorWidthM <= 1) {
    errors.push('Factory floorWidthM must exceed 1.0 m.');
  }
  if (!Number.isFinite(layout.floorDepthM) || layout.floorDepthM <= 1) {
    errors.push('Factory floorDepthM must exceed 1.0 m.');
  }

  const seenIds = new Set<string>();
  for (const ent of layout.entities) {
    if (seenIds.has(ent.id)) {
      errors.push(`Duplicate entity id "${ent.id}".`);
    }
    seenIds.add(ent.id);
    if (!ent.position.every(Number.isFinite) || !Number.isFinite(ent.yawRad)) {
      errors.push(`Entity "${ent.name}" has non-finite pose values.`);
      continue;
    }
    if (Math.abs(ent.position[0]) > hx || Math.abs(ent.position[1]) > hy) {
      warnings.push(`Entity "${ent.name}" extends outside floor boundary (±${hx.toFixed(1)}m × ±${hy.toFixed(1)}m).`);
    }
  }

  // Pairwise physical footprint check excluding floor overlays (safety-zone)
  const solid = layout.entities.filter((e) => e.kind !== 'safety-zone' && e.visible);
  for (let i = 0; i < solid.length; i++) {
    for (let j = i + 1; j < solid.length; j++) {
      const a = solid[i];
      const b = solid[j];
      // Connected conveyors and attached inspection cameras/bins near conveyors may abut intentionally
      if (a.kind === 'conveyor' && b.kind === 'conveyor') continue;
      if ((a.kind === 'inspection' || a.kind === 'bin') && b.kind === 'conveyor') continue;
      if ((b.kind === 'inspection' || b.kind === 'bin') && a.kind === 'conveyor') continue;
      const dist = Math.hypot(a.position[0] - b.position[0], a.position[1] - b.position[1]);
      const minClear = 0.25;
      if (dist < minClear) {
        warnings.push(`Entities "${a.name}" and "${b.name}" overlap within ${dist.toFixed(2)} m.`);
      }
    }
  }

  return { valid: errors.length === 0, errors, warnings };
}

export function serializeFactoryLayout(layout: FactoryLayout): string {
  return JSON.stringify(layout, null, 2);
}

export function parseFactoryLayout(raw: string): { ok: true; layout: FactoryLayout } | { ok: false; error: string } {
  try {
    const parsed = JSON.parse(raw) as Partial<FactoryLayout>;
    if (!parsed || typeof parsed !== 'object' || !Array.isArray(parsed.entities)) {
      return { ok: false, error: 'Invalid factory layout JSON: missing entities array.' };
    }
    const layout: FactoryLayout = {
      id: typeof parsed.id === 'string' ? parsed.id : 'custom-layout',
      name: typeof parsed.name === 'string' ? parsed.name : 'Imported Factory Layout',
      templateId: parsed.templateId ?? 'smart-factory-line',
      floorWidthM: typeof parsed.floorWidthM === 'number' && parsed.floorWidthM > 1 ? parsed.floorWidthM : 12,
      floorDepthM: typeof parsed.floorDepthM === 'number' && parsed.floorDepthM > 1 ? parsed.floorDepthM : 8,
      gridStepM: typeof parsed.gridStepM === 'number' && parsed.gridStepM > 0.05 ? parsed.gridStepM : 0.25,
      snapToGrid: Boolean(parsed.snapToGrid ?? true),
      origin: Array.isArray(parsed.origin) && parsed.origin.length === 3 ? (parsed.origin as Vec3) : [0, 0, 0],
      entities: parsed.entities.map((e, i) => ({
        id: e.id || `entity-${i + 1}`,
        kind: e.kind || 'workbench',
        name: e.name || `Entity ${i + 1}`,
        position: Array.isArray(e.position) && e.position.length === 3 ? (e.position as Vec3) : [0, 0, 0],
        yawRad: Number.isFinite(e.yawRad) ? Number(e.yawRad) : 0,
        dimensions: Array.isArray(e.dimensions) && e.dimensions.length === 3 ? (e.dimensions as Vec3) : [0.6, 0.6, 0.6],
        visible: e.visible !== false,
        robotModel: e.robotModel,
        colorHex: e.colorHex,
        meta: e.meta,
      })),
      entryPoints: Array.isArray(parsed.entryPoints) ? parsed.entryPoints : [],
      exitPoints: Array.isArray(parsed.exitPoints) ? parsed.exitPoints : [],
    };
    return { ok: true, layout };
  } catch (err) {
    return { ok: false, error: err instanceof Error ? err.message : 'Malformed JSON.' };
  }
}

export function duplicateFactoryEntity(entity: FactoryEntitySpec, suffixNum: number): FactoryEntitySpec {
  return {
    ...entity,
    id: `${entity.id}-copy-${suffixNum}`,
    name: `${entity.name} (Copy ${suffixNum})`,
    position: [entity.position[0] + 0.75, entity.position[1] + 0.5, entity.position[2]],
    meta: entity.meta ? { ...entity.meta } : undefined,
  };
}

/** Builds starter templates with consistent World/Factory coordinates. */
export function buildFactoryTemplate(templateId: FactoryTemplateId): FactoryLayout {
  if (templateId === 'pick-place-cell') {
    return {
      id: 'tpl-pick-place',
      name: 'Simple Pick-and-Place Cell',
      templateId,
      floorWidthM: 8,
      floorDepthM: 6,
      gridStepM: 0.25,
      snapToGrid: true,
      origin: [0, 0, 0],
      entities: [
        { id: 'ws-pick', kind: 'workstation', name: 'PUMA 560 Pick Cell', position: [0, 0, 0], yawRad: 0, dimensions: [0.6, 0.6, 0.5], visible: true, robotModel: 'puma-560', colorHex: '#22d3ee' },
        { id: 'conv-in', kind: 'conveyor', name: 'Infeed Conveyor', position: [-1.4, 0.85, 0], yawRad: 0, dimensions: [2.2, 0.45, 0.45], visible: true },
        { id: 'bin-accept', kind: 'bin', name: 'Accepted Output Bin', position: [0.85, -0.55, 0], yawRad: 0, dimensions: [0.5, 0.5, 0.35], visible: true, colorHex: '#10b981' },
        { id: 'sz-main', kind: 'safety-zone', name: 'Cell Perimeter Guard', position: [0, 0.1, 0.01], yawRad: 0, dimensions: [4.2, 3.2, 0.02], visible: true, colorHex: '#f59e0b' },
      ],
      entryPoints: [{ id: 'entry-1', label: 'Raw Material Input', position: [-2.4, 0.85, 0.45], conveyorId: 'conv-in' }],
      exitPoints: [{ id: 'exit-1', label: 'Finished Tray', position: [0.85, -0.55, 0.35], binId: 'bin-accept' }],
    };
  }

  if (templateId === 'sorting-line') {
    return {
      id: 'tpl-sorting',
      name: 'Robotic Vision Sorting Line',
      templateId,
      floorWidthM: 10,
      floorDepthM: 6,
      gridStepM: 0.25,
      snapToGrid: true,
      origin: [0, 0, 0],
      entities: [
        { id: 'conv-in', kind: 'conveyor', name: 'Sorting Infeed Belt', position: [-1.6, 0, 0], yawRad: 0, dimensions: [3.4, 0.48, 0.45], visible: true },
        { id: 'insp-cam', kind: 'inspection', name: 'Color/Shape Vision Rig', position: [-1.2, 0, 0], yawRad: 0, dimensions: [0.45, 0.6, 1.15], visible: true, colorHex: '#a855f7' },
        { id: 'ws-sort', kind: 'workstation', name: 'SCARA High-Speed Sorter', position: [0.4, 0.8, 0], yawRad: -Math.PI / 2, dimensions: [0.55, 0.55, 0.45], visible: true, robotModel: 'scara', colorHex: '#38bdf8' },
        { id: 'bin-accept', kind: 'bin', name: 'Accepted Parts Bin', position: [1.3, 0.75, 0], yawRad: 0, dimensions: [0.5, 0.5, 0.35], visible: true, colorHex: '#10b981' },
        { id: 'bin-reject', kind: 'bin', name: 'Rejected Parts Bin', position: [1.3, -0.75, 0], yawRad: 0, dimensions: [0.5, 0.5, 0.35], visible: true, colorHex: '#ef4444' },
        { id: 'sz-sort', kind: 'safety-zone', name: 'Sorter Safety Cage', position: [0.1, 0, 0.01], yawRad: 0, dimensions: [6.0, 3.6, 0.02], visible: true, colorHex: '#f59e0b' },
      ],
      entryPoints: [{ id: 'entry-1', label: 'Sorter Input', position: [-3.2, 0, 0.45], conveyorId: 'conv-in' }],
      exitPoints: [
        { id: 'exit-acc', label: 'Accept Exit', position: [1.3, 0.75, 0.35], binId: 'bin-accept' },
        { id: 'exit-rej', label: 'Reject Exit', position: [1.3, -0.75, 0.35], binId: 'bin-reject' },
      ],
    };
  }

  if (templateId === 'multi-robot-assembly') {
    return {
      id: 'tpl-multi-robot',
      name: 'Multi-Robot Collaborative Assembly Cell',
      templateId,
      floorWidthM: 10,
      floorDepthM: 7,
      gridStepM: 0.25,
      snapToGrid: true,
      origin: [0, 0, 0],
      entities: [
        { id: 'conv-in', kind: 'conveyor', name: 'Feeder Belt A', position: [-2.4, 0.5, 0], yawRad: 0, dimensions: [2.6, 0.48, 0.45], visible: true },
        { id: 'ws-sort', kind: 'workstation', name: 'Robot A: SCARA Loader', position: [-0.9, -0.65, 0], yawRad: Math.PI / 2, dimensions: [0.55, 0.55, 0.45], visible: true, robotModel: 'scara', colorHex: '#22d3ee' },
        { id: 'asm-table', kind: 'assembly', name: 'Shared Fixture Table', position: [0.0, 0.5, 0], yawRad: 0, dimensions: [0.8, 0.7, 0.45], visible: true, colorHex: '#f59e0b' },
        { id: 'ws-asm', kind: 'workstation', name: 'Robot B: PUMA 560 Assembler', position: [1.0, -0.65, 0], yawRad: Math.PI / 2, dimensions: [0.6, 0.6, 0.45], visible: true, robotModel: 'puma-560', colorHex: '#10b981' },
        { id: 'conv-out', kind: 'conveyor', name: 'Outfeed Takeaway', position: [2.5, 0.5, 0], yawRad: 0, dimensions: [2.2, 0.48, 0.45], visible: true },
        { id: 'bin-accept', kind: 'bin', name: 'Assembled Units Bin', position: [3.9, 0.5, 0], yawRad: 0, dimensions: [0.55, 0.55, 0.4], visible: true, colorHex: '#10b981' },
      ],
      entryPoints: [{ id: 'entry-1', label: 'Subcomponent Feeder', position: [-3.6, 0.5, 0.45], conveyorId: 'conv-in' }],
      exitPoints: [{ id: 'exit-1', label: 'Finished Assembly Exit', position: [3.9, 0.5, 0.4], binId: 'bin-accept' }],
    };
  }

  if (templateId === 'mobile-material-handling') {
    return {
      id: 'tpl-mobile-mh',
      name: 'Mobile Robot Material Handling Floor',
      templateId,
      floorWidthM: 12,
      floorDepthM: 8,
      gridStepM: 0.25,
      snapToGrid: true,
      origin: [0, 0, 0],
      entities: [
        { id: 'rack-raw', kind: 'rack', name: 'Raw Material Rack', position: [-3.8, 2.0, 0], yawRad: 0, dimensions: [1.2, 0.7, 1.5], visible: true },
        { id: 'conv-in', kind: 'conveyor', name: 'Buffer Conveyor', position: [-1.6, 0, 0], yawRad: 0, dimensions: [2.6, 0.48, 0.45], visible: true },
        { id: 'ws-asm', kind: 'workstation', name: 'RPP Cylindrical Unloader', position: [0.2, -0.9, 0], yawRad: Math.PI / 2, dimensions: [0.55, 0.55, 0.45], visible: true, robotModel: 'rpp-cylindrical', colorHex: '#22d3ee' },
        { id: 'agv-1', kind: 'mobile-robot', name: 'AGV Transporter #1', position: [-1.0, -2.0, 0], yawRad: 0, dimensions: [0.6, 0.48, 0.35], visible: true, colorHex: '#38bdf8' },
        { id: 'pkg-1', kind: 'packaging', name: 'Shipping Dispatch Dock', position: [3.4, -1.8, 0], yawRad: 0, dimensions: [1.1, 0.9, 0.6], visible: true },
        { id: 'obs-1', kind: 'obstacle', name: 'Structural Column', position: [1.5, 1.6, 0], yawRad: 0, dimensions: [0.6, 0.6, 1.8], visible: true, colorHex: '#64748b' },
      ],
      entryPoints: [{ id: 'entry-1', label: 'Staging Dock', position: [-2.9, 0, 0.45], conveyorId: 'conv-in' }],
      exitPoints: [{ id: 'exit-1', label: 'Shipping Bay', position: [3.4, -1.8, 0.6], binId: 'pkg-1' }],
    };
  }

  // Default / Feature K Centerpiece: Complete Miniature Automated Production Line
  return {
    id: 'tpl-smart-factory',
    name: 'Automated Component Manufacturing & Sorting Line',
    templateId: 'smart-factory-line',
    floorWidthM: 12,
    floorDepthM: 8,
    gridStepM: 0.25,
    snapToGrid: true,
    origin: [0, 0, 0],
    entities: [
      { id: 'rack-raw', kind: 'rack', name: 'Raw Inventory Rack', position: [-4.6, 1.6, 0], yawRad: 0, dimensions: [0.9, 0.6, 1.4], visible: true },
      { id: 'conv-in', kind: 'conveyor', name: 'Main Input Conveyor', position: [-2.75, 0.0, 0], yawRad: 0, dimensions: [3.2, 0.5, 0.46], visible: true },
      { id: 'insp-vision', kind: 'inspection', name: '1. Vision Inspection Station', position: [-2.1, 0.0, 0], yawRad: 0, dimensions: [0.5, 0.68, 1.18], visible: true, colorHex: '#a855f7' },
      { id: 'ws-sort', kind: 'workstation', name: 'Robot Sorter (SCARA)', position: [-0.85, -0.9, 0], yawRad: Math.PI / 2, dimensions: [0.58, 0.58, 0.46], visible: true, robotModel: 'scara', colorHex: '#22d3ee' },
      { id: 'conv-mid', kind: 'conveyor', name: 'Transfer Conveyor', position: [0.35, 0.0, 0], yawRad: 0, dimensions: [2.2, 0.5, 0.46], visible: true },
      { id: 'asm-cell', kind: 'assembly', name: 'Assembly Fixture Bed', position: [1.45, 0.9, 0], yawRad: 0, dimensions: [0.75, 0.65, 0.46], visible: true, colorHex: '#f59e0b' },
      { id: 'ws-asm', kind: 'workstation', name: 'Assembly Robot (PUMA 560)', position: [1.45, -0.9, 0], yawRad: Math.PI / 2, dimensions: [0.62, 0.62, 0.46], visible: true, robotModel: 'puma-560', colorHex: '#10b981' },
      { id: 'insp-qc', kind: 'inspection', name: '2. Quality Control Scanner', position: [2.6, 0.0, 0], yawRad: 0, dimensions: [0.5, 0.68, 1.18], visible: true, colorHex: '#6366f1' },
      { id: 'conv-out', kind: 'conveyor', name: 'Output Conveyor', position: [3.05, 0.0, 0], yawRad: 0, dimensions: [2.6, 0.5, 0.46], visible: true },
      { id: 'pkg-station', kind: 'packaging', name: 'Automated Packaging Unit', position: [4.1, 0.95, 0], yawRad: 0, dimensions: [0.7, 0.6, 0.6], visible: true, colorHex: '#38bdf8' },
      { id: 'bin-accept', kind: 'bin', name: 'Accepted Products Bin', position: [4.65, 0.0, 0], yawRad: 0, dimensions: [0.6, 0.6, 0.42], visible: true, colorHex: '#10b981' },
      { id: 'bin-reject', kind: 'bin', name: 'Rejected Products Bin', position: [2.6, -1.55, 0], yawRad: 0, dimensions: [0.58, 0.58, 0.42], visible: true, colorHex: '#ef4444' },
      { id: 'agv-line', kind: 'mobile-robot', name: 'Material Handling AGV', position: [-3.4, -1.75, 0], yawRad: 0, dimensions: [0.58, 0.46, 0.34], visible: true, colorHex: '#0ea5e9' },
      { id: 'wb-rework', kind: 'workbench', name: 'Manual Rework Bench', position: [-0.85, 1.75, 0], yawRad: 0, dimensions: [1.0, 0.6, 0.55], visible: true },
      { id: 'sz-line', kind: 'safety-zone', name: 'Production Cell Light Curtain', position: [0.4, -0.05, 0.01], yawRad: 0, dimensions: [9.8, 4.4, 0.02], visible: true, colorHex: '#f59e0b' },
    ],
    entryPoints: [{ id: 'entry-main', label: 'Main Raw Infeed', position: [-4.3, 0, 0.46], conveyorId: 'conv-in' }],
    exitPoints: [
      { id: 'exit-acc', label: 'Accepted Bin', position: [4.65, 0, 0.42], binId: 'bin-accept' },
      { id: 'exit-rej', label: 'Reject Bin', position: [2.6, -1.55, 0.42], binId: 'bin-reject' },
    ],
  };
}
