import { create } from 'zustand';
import { computeForwardKinematics, DHRow } from '../math/dh';
import { IKResult, solveInverseKinematics } from '../math/kinematics';
import {
  Mat4,
  mat4Clone,
  mat4ExtractP,
  mat4ExtractR,
  mat4Identity,
  projectToSE3,
  validateSE3,
} from '../math/matrix';
import { cloneDHRows, ROBOT_PRESETS, RobotId } from '../math/robots';

export type TransformMode = 'robot' | 'direct-matrix';
export type CameraPreset = 'iso' | 'top' | 'front' | 'side';
export type MatrixViewSelection = 'ee' | 'selected-cumulative' | 'selected-local' | `frame-${number}`;

export const MILESTONE_ROBOT_IDS: RobotId[] = [
  'planar-2r',
  'rrp-spherical',
  'rpp-cylindrical',
];

const STORAGE_KEY = 'robotics-lab-kinematics-config-v2';

interface SavedConfig {
  robotId: RobotId;
  dhRows: DHRow[];
  isCustomDH: boolean;
  q: number[];
  baseHeight: number;
  baseRadius: number;
  transformMode: TransformMode;
  directMatrix: Mat4;
  savedAt: string;
}

export interface LabState {
  robotId: RobotId;
  dhRows: DHRow[];
  isCustomDH: boolean;
  q: number[];

  // Mechanical base pedestal dimensions (visual mount beneath Frame {0})
  baseHeight: number;
  baseRadius: number;

  // Mode separation: Robot Mode (DH-driven) vs Direct Matrix Mode (editable 4x4)
  transformMode: TransformMode;
  directMatrix: Mat4;
  selectedFrameIndex: number; // 0 = Base, 1..n = Joint/EE frames
  matrixViewSelection: MatrixViewSelection;

  // Collapsible workspace panels
  leftPanelOpen: boolean;
  rightPanelOpen: boolean;
  guideSectionOpen: boolean;

  // IK state
  ikBranch: number;
  lastIKResult: IKResult | null;

  // Granular 3D Visualization Controls (all wired directly to Three.js scene)
  showAxis: boolean; // Master "Enable to show Axis" switch
  showWorldFrame: boolean;
  showJointFrames: boolean;
  showEEFrame: boolean;
  showGroundGrid: boolean;
  showLabels: boolean;
  showWorkspace: boolean;
  showTrail: boolean;

  // Simulation playback & viewport camera
  isAnimatingDemo: boolean;
  isViewportFullscreen: boolean;
  cameraPreset: CameraPreset;
  cameraResetNonce: number;
  trailNonce: number;

  // Persistence & status feedback
  hasSavedConfig: boolean;
  statusMessage: string | null;

  // Actions
  selectRobot: (id: RobotId, overrideQ?: number[]) => void;
  setJointValue: (index: number, value: number) => void;
  setAllJoints: (q: number[]) => void;
  setJointLimits: (index: number, min: number, max: number) => void;
  setBaseDimensions: (height: number, radius: number) => void;
  resetHome: () => void;
  setSelectedFrameIndex: (index: number) => void;
  setMatrixViewSelection: (sel: MatrixViewSelection) => void;

  // Panel collapse controls
  setLeftPanelOpen: (open: boolean) => void;
  setRightPanelOpen: (open: boolean) => void;
  toggleLeftPanel: () => void;
  toggleRightPanel: () => void;
  setGuideSectionOpen: (open: boolean) => void;

  // DH editing
  updateDHParam: (
    rowIndex: number,
    field: 'thetaOffset' | 'dOffset' | 'a' | 'alpha',
    value: number
  ) => void;
  resetDHToPreset: () => void;

  // Direct 4x4 Matrix Mode
  setTransformMode: (mode: TransformMode) => void;
  setDirectMatrixCell: (row: number, col: number, value: number) => void;
  resetDirectMatrixIdentity: () => void;
  syncDirectMatrixFromFK: () => void;
  projectDirectMatrixToSE3: () => void;
  perturbDirectMatrixShear: () => void;
  applyDirectMatrixViaIK: () => IKResult;

  // Visualization toggles
  setShowAxis: (v: boolean) => void;
  setShowWorldFrame: (v: boolean) => void;
  setShowJointFrames: (v: boolean) => void;
  setShowEEFrame: (v: boolean) => void;
  setShowGroundGrid: (v: boolean) => void;
  setShowLabels: (v: boolean) => void;
  setShowWorkspace: (v: boolean) => void;
  setShowTrail: (v: boolean) => void;

  // Playback & Camera
  setAnimatingDemo: (active: boolean) => void;
  toggleViewportFullscreen: () => void;
  setViewportFullscreen: (fs: boolean) => void;
  triggerCameraPreset: (preset: CameraPreset) => void;
  clearTrail: () => void;

  // Persistence
  saveConfiguration: () => void;
  restoreConfiguration: () => void;
  clearStatusMessage: () => void;
}

function checkHasSavedConfig(): boolean {
  try {
    return typeof window !== 'undefined' && Boolean(window.localStorage.getItem(STORAGE_KEY));
  } catch {
    return false;
  }
}

const initialPreset = ROBOT_PRESETS['planar-2r'];
const initialDH = cloneDHRows(initialPreset.dh);
const initialQ = [...initialPreset.readyPose];
const initialFK = computeForwardKinematics(initialDH, initialQ);

export const useLabStore = create<LabState>((set, get) => ({
  robotId: 'planar-2r',
  dhRows: initialDH,
  isCustomDH: false,
  q: initialQ,

  baseHeight: initialPreset.visualMountHeight,
  baseRadius: 0.16,

  transformMode: 'robot',
  directMatrix: mat4Clone(initialFK.endEffector),
  selectedFrameIndex: initialDH.length,
  matrixViewSelection: 'ee',

  leftPanelOpen: true,
  rightPanelOpen: true,
  guideSectionOpen: false,

  ikBranch: 0,
  lastIKResult: null,

  showAxis: true,
  showWorldFrame: true,
  showJointFrames: true,
  showEEFrame: true,
  showGroundGrid: true,
  showLabels: true,
  showWorkspace: false,
  showTrail: true,

  isAnimatingDemo: false,
  isViewportFullscreen: false,
  cameraPreset: 'iso',
  cameraResetNonce: 0,
  trailNonce: 0,

  hasSavedConfig: checkHasSavedConfig(),
  statusMessage: null,

  selectRobot: (id, overrideQ) => {
    const preset = ROBOT_PRESETS[id];
    const dhRows = cloneDHRows(preset.dh);
    const q = overrideQ ? [...overrideQ] : [...preset.readyPose];
    const fk = computeForwardKinematics(dhRows, q);
    set((s) => ({
      robotId: id,
      dhRows,
      isCustomDH: false,
      q,
      baseHeight: preset.visualMountHeight,
      baseRadius: 0.16,
      selectedFrameIndex: dhRows.length,
      matrixViewSelection: 'ee',
      ikBranch: 0,
      lastIKResult: null,
      directMatrix: mat4Clone(fk.endEffector),
      isAnimatingDemo: false,
      cameraPreset: 'iso',
      cameraResetNonce: s.cameraResetNonce + 1,
      trailNonce: s.trailNonce + 1,
      statusMessage: null,
    }));
  },

  setJointValue: (index, value) =>
    set((s) => {
      if (!Number.isFinite(value)) return s;
      const nextQ = [...s.q];
      const row = s.dhRows[index];
      nextQ[index] = row ? Math.max(row.min, Math.min(row.max, value)) : value;
      const nextState: Partial<LabState> = { q: nextQ, isAnimatingDemo: false };
      if (s.transformMode === 'robot') {
        const fk = computeForwardKinematics(s.dhRows, nextQ);
        nextState.directMatrix = mat4Clone(fk.endEffector);
      }
      return nextState;
    }),

  setAllJoints: (q) =>
    set((s) => {
      const nextState: Partial<LabState> = { q: [...q] };
      if (s.transformMode === 'robot') {
        const fk = computeForwardKinematics(s.dhRows, q);
        nextState.directMatrix = mat4Clone(fk.endEffector);
      }
      return nextState;
    }),

  setJointLimits: (index, min, max) =>
    set((s) => {
      if (!Number.isFinite(min) || !Number.isFinite(max) || min >= max) return s;
      const nextDH = s.dhRows.map((row, idx) =>
        idx === index ? { ...row, min, max } : row
      );
      const nextQ = s.q.map((val, idx) =>
        idx === index ? Math.max(min, Math.min(max, val)) : val
      );
      const fk = computeForwardKinematics(nextDH, nextQ);
      return {
        dhRows: nextDH,
        q: nextQ,
        directMatrix: s.transformMode === 'robot' ? mat4Clone(fk.endEffector) : s.directMatrix,
      };
    }),

  setBaseDimensions: (height, radius) =>
    set((s) => ({
      baseHeight: Number.isFinite(height) ? Math.max(0.04, Math.min(0.45, height)) : s.baseHeight,
      baseRadius: Number.isFinite(radius) ? Math.max(0.1, Math.min(0.26, radius)) : s.baseRadius,
    })),

  resetHome: () => {
    const s = get();
    const preset = ROBOT_PRESETS[s.robotId];
    const dhRows = cloneDHRows(preset.dh);
    const q = [...preset.readyPose];
    const fk = computeForwardKinematics(dhRows, q);
    set({
      dhRows,
      isCustomDH: false,
      q,
      baseHeight: preset.visualMountHeight,
      baseRadius: 0.16,
      selectedFrameIndex: dhRows.length,
      matrixViewSelection: 'ee',
      isAnimatingDemo: false,
      lastIKResult: null,
      transformMode: 'robot',
      directMatrix: mat4Clone(fk.endEffector),
      cameraPreset: 'iso',
      cameraResetNonce: s.cameraResetNonce + 1,
      trailNonce: s.trailNonce + 1,
      statusMessage: `Reset ${preset.shortName} to default dimensions and home pose.`,
    });
  },

  setSelectedFrameIndex: (index) =>
    set((s) => ({
      selectedFrameIndex: Math.max(0, Math.min(s.dhRows.length, index)),
    })),

  setMatrixViewSelection: (sel) =>
    set((s) => {
      const next: Partial<LabState> = { matrixViewSelection: sel };
      if (sel === 'ee') {
        next.selectedFrameIndex = s.dhRows.length;
      } else if (sel.startsWith('frame-')) {
        const idx = Number(sel.replace('frame-', ''));
        if (Number.isFinite(idx)) {
          next.selectedFrameIndex = Math.max(0, Math.min(s.dhRows.length, idx));
        }
      }
      return next;
    }),

  setLeftPanelOpen: (open) => set({ leftPanelOpen: open }),
  setRightPanelOpen: (open) => set({ rightPanelOpen: open }),
  toggleLeftPanel: () => set((s) => ({ leftPanelOpen: !s.leftPanelOpen })),
  toggleRightPanel: () => set((s) => ({ rightPanelOpen: !s.rightPanelOpen })),
  setGuideSectionOpen: (open) => set({ guideSectionOpen: open }),

  updateDHParam: (rowIndex, field, value) =>
    set((s) => {
      if (!Number.isFinite(value)) return s;
      const nextDH = s.dhRows.map((row, idx) =>
        idx === rowIndex ? { ...row, [field]: value } : row
      );
      const nextQ = s.q.map((val, idx) => {
        const r = nextDH[idx];
        return Math.max(r.min, Math.min(r.max, val));
      });
      const fk = computeForwardKinematics(nextDH, nextQ);
      return {
        dhRows: nextDH,
        q: nextQ,
        isCustomDH: true,
        directMatrix: s.transformMode === 'robot' ? mat4Clone(fk.endEffector) : s.directMatrix,
        trailNonce: s.trailNonce + 1,
      };
    }),

  resetDHToPreset: () => {
    const s = get();
    const preset = ROBOT_PRESETS[s.robotId];
    const dhRows = cloneDHRows(preset.dh);
    const q = [...preset.readyPose];
    const fk = computeForwardKinematics(dhRows, q);
    set({
      dhRows,
      isCustomDH: false,
      q,
      baseHeight: preset.visualMountHeight,
      baseRadius: 0.16,
      selectedFrameIndex: dhRows.length,
      directMatrix: mat4Clone(fk.endEffector),
      trailNonce: s.trailNonce + 1,
      statusMessage: `Restored default ${preset.shortName} DH parameters.`,
    });
  },

  setTransformMode: (mode) =>
    set((s) => {
      if (mode === 'direct-matrix') {
        return { transformMode: mode };
      }
      const fk = computeForwardKinematics(s.dhRows, s.q);
      return {
        transformMode: mode,
        directMatrix: mat4Clone(fk.endEffector),
      };
    }),

  setDirectMatrixCell: (row, col, value) =>
    set((s) => {
      if (row < 0 || row > 3 || col < 0 || col > 3 || !Number.isFinite(value)) {
        return s;
      }
      // Never silently alter invalid matrix values
      const next = mat4Clone(s.directMatrix);
      next[row][col] = value;
      return {
        transformMode: 'direct-matrix',
        directMatrix: next,
      };
    }),

  resetDirectMatrixIdentity: () =>
    set({
      transformMode: 'direct-matrix',
      directMatrix: mat4Identity(),
      statusMessage: 'Direct matrix reset to 4×4 identity I₄.',
    }),

  syncDirectMatrixFromFK: () =>
    set((s) => {
      const fk = computeForwardKinematics(s.dhRows, s.q);
      return {
        directMatrix: mat4Clone(fk.endEffector),
        statusMessage: 'Copied physical end-effector transform into Direct Matrix Mode.',
      };
    }),

  projectDirectMatrixToSE3: () =>
    set((s) => ({
      directMatrix: projectToSE3(s.directMatrix),
      statusMessage: 'Projected matrix onto nearest valid SE(3) rigid transformation.',
    })),

  perturbDirectMatrixShear: () =>
    set((s) => {
      const m = mat4Clone(s.directMatrix);
      m[0][1] = Number((m[0][1] + 0.35).toFixed(4));
      m[1][1] = Number((m[1][1] * 1.18).toFixed(4));
      return {
        transformMode: 'direct-matrix',
        directMatrix: m,
        statusMessage: 'Applied shear perturbation to demonstrate SE(3) rigid validation.',
      };
    }),

  applyDirectMatrixViaIK: () => {
    const s = get();
    const val = validateSE3(s.directMatrix);
    if (!val.isValidSE3) {
      const fail: IKResult = {
        success: false,
        method: 'Analytical',
        q: s.q,
        branchLabel: 'Blocked (Invalid SE(3))',
        positionError: NaN,
        orientationError: NaN,
        withinLimits: false,
        message: `Blocked: matrix is ${val.classification}. Project to SE(3) before solving IK.`,
      };
      set({ lastIKResult: fail, statusMessage: fail.message });
      return fail;
    }

    const pos = mat4ExtractP(s.directMatrix);
    const ori = mat4ExtractR(s.directMatrix);
    const res = solveInverseKinematics(
      s.robotId,
      s.dhRows,
      { position: pos, orientation: ori, branchIndex: s.ikBranch },
      s.q,
      s.isCustomDH
    );
    if (res.success) {
      set({ q: res.q, lastIKResult: res, isAnimatingDemo: false, statusMessage: res.message });
    } else {
      set({ lastIKResult: res, statusMessage: res.message });
    }
    return res;
  },

  setShowAxis: (v) => set({ showAxis: v }),
  setShowWorldFrame: (v) => set({ showWorldFrame: v }),
  setShowJointFrames: (v) => set({ showJointFrames: v }),
  setShowEEFrame: (v) => set({ showEEFrame: v }),
  setShowGroundGrid: (v) => set({ showGroundGrid: v }),
  setShowLabels: (v) => set({ showLabels: v }),
  setShowWorkspace: (v) => set({ showWorkspace: v }),
  setShowTrail: (v) => set({ showTrail: v }),

  setAnimatingDemo: (active) => set({ isAnimatingDemo: active }),
  toggleViewportFullscreen: () => set((s) => ({ isViewportFullscreen: !s.isViewportFullscreen })),
  setViewportFullscreen: (fs) => set({ isViewportFullscreen: fs }),
  triggerCameraPreset: (preset) =>
    set((s) => ({ cameraPreset: preset, cameraResetNonce: s.cameraResetNonce + 1 })),
  clearTrail: () => set((s) => ({ trailNonce: s.trailNonce + 1 })),

  saveConfiguration: () => {
    const s = get();
    const payload: SavedConfig = {
      robotId: s.robotId,
      dhRows: cloneDHRows(s.dhRows),
      isCustomDH: s.isCustomDH,
      q: [...s.q],
      baseHeight: s.baseHeight,
      baseRadius: s.baseRadius,
      transformMode: s.transformMode,
      directMatrix: mat4Clone(s.directMatrix),
      savedAt: new Date().toISOString(),
    };
    try {
      window.localStorage.setItem(STORAGE_KEY, JSON.stringify(payload));
      set({
        hasSavedConfig: true,
        statusMessage: `Saved ${ROBOT_PRESETS[s.robotId].shortName} configuration to browser storage.`,
      });
    } catch {
      set({ statusMessage: 'Could not write to browser storage in this context.' });
    }
  },

  restoreConfiguration: () => {
    try {
      const raw = window.localStorage.getItem(STORAGE_KEY);
      if (!raw) {
        set({ hasSavedConfig: false, statusMessage: 'No saved configuration found.' });
        return;
      }
      const parsed = JSON.parse(raw) as SavedConfig;
      if (!parsed.robotId || !ROBOT_PRESETS[parsed.robotId] || !Array.isArray(parsed.dhRows)) {
        set({ statusMessage: 'Saved configuration format was invalid.' });
        return;
      }
      const preset = ROBOT_PRESETS[parsed.robotId];
      set((s) => ({
        robotId: parsed.robotId,
        dhRows: cloneDHRows(parsed.dhRows),
        isCustomDH: Boolean(parsed.isCustomDH),
        q: Array.isArray(parsed.q) ? [...parsed.q] : [...preset.readyPose],
        baseHeight: Number.isFinite(parsed.baseHeight) ? parsed.baseHeight : preset.visualMountHeight,
        baseRadius: Number.isFinite(parsed.baseRadius) ? parsed.baseRadius : 0.16,
        selectedFrameIndex: parsed.dhRows.length,
        matrixViewSelection: 'ee',
        transformMode: parsed.transformMode === 'direct-matrix' ? 'direct-matrix' : 'robot',
        directMatrix: parsed.directMatrix ? mat4Clone(parsed.directMatrix) : mat4Identity(),
        isAnimatingDemo: false,
        cameraPreset: 'iso',
        cameraResetNonce: s.cameraResetNonce + 1,
        trailNonce: s.trailNonce + 1,
        hasSavedConfig: true,
        statusMessage: `Restored saved ${preset.shortName} configuration.`,
      }));
    } catch {
      set({ statusMessage: 'Failed to restore saved configuration.' });
    }
  },

  clearStatusMessage: () => set({ statusMessage: null }),
}));
