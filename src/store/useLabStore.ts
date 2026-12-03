import { create } from 'zustand';
import { computeForwardKinematics, DHRow } from '../math/dh';
import {
  DEFAULT_EARTH_GRAVITY,
  getDefaultInertialParams,
  LinkInertialParams,
} from '../math/dynamics';
import {
  IKResult,
  IKSolveReport,
  solveAllInverseKinematics,
  solveInverseKinematics,
} from '../math/kinematics';
import {
  Mat4,
  mat4Clone,
  mat4ExtractP,
  mat4ExtractR,
  mat4Identity,
  projectToSE3,
  rpyToMat3,
  validateSE3,
  Vec3,
} from '../math/matrix';
import { cloneDHRows, ROBOT_PRESETS, RobotId } from '../math/robots';
import {
  ClosedLoopSimResult,
  getDefaultJointGains,
  JointPIDGains,
  simulateClosedLoopControl,
} from '../math/simulation';
import {
  MultiJointTrajectoryResult,
  planMultiJointTrajectory,
  TrajectoryMethod,
} from '../math/trajectory';
import {
  computeGuidedDemoBundle,
  DEMO_JOINT_VELOCITIES,
  DEMO_TARGET_REF_Q,
  getDemoPumaGains,
  GUIDED_DEMO_STAGES,
  GuidedDemoBundle,
} from '../demo/guidedDemo';

export type TransformMode = 'robot' | 'direct-matrix';
export type CameraPreset = 'iso' | 'top' | 'front' | 'side';
export type MatrixViewSelection = 'ee' | 'selected-cumulative' | 'selected-local' | `frame-${number}`;
export type InspectorTab =
  | 'inspector'
  | 'ik'
  | 'jacobian'
  | 'workspace'
  | 'dynamics'
  | 'trajectory'
  | 'control';

export interface IKTargetPose {
  x: number;
  y: number;
  z: number;
  roll: number;
  pitch: number;
  yaw: number;
  useOrientation: boolean;
}

export const MILESTONE_ROBOT_IDS: RobotId[] = [
  'planar-2r',
  'rrp-spherical',
  'rpp-cylindrical',
  'scara',
  'puma-560',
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
  activeInspectorTab: InspectorTab;

  // IK state
  ikBranch: number;
  lastIKResult: IKResult | null;
  ikTarget: IKTargetPose;
  ikReport: IKSolveReport | null;
  selectedIKIndex: number;
  showIKTarget: boolean;

  // Jacobian velocity lab state
  qDot: number[];

  // Workspace sampling density (bounded [100, 3000])
  workspaceDensity: number;

  // Dynamics Lab state (general n-DOF RNEA)
  linkInertialParams: LinkInertialParams[];
  gravityVec: Vec3;
  dynamicsIncludeFriction: boolean;
  dynQDot: number[];
  dynQDDot: number[];

  // Trajectory Planning Lab state
  trajMethod: TrajectoryMethod;
  trajStartQ: number[];
  trajTargetQ: number[];
  trajDuration: number;
  trajVMax: number[];
  trajAMax: number[];
  trajResult: MultiJointTrajectoryResult | null;
  trajPlaying: boolean;
  trajTime: number;
  trajSpeed: number;

  // Motion Control Lab state
  ctrlGains: JointPIDGains[];
  ctrlGravityComp: boolean;
  ctrlEnforceLimits: boolean;
  ctrlDuration: number;
  ctrlSimResult: ClosedLoopSimResult | null;
  ctrlPlaying: boolean;
  ctrlPlayTime: number;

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

  // Guided Engineering Demonstration mode (non-destructive snapshot)
  guidedDemoActive: boolean;
  guidedDemoStage: number;
  guidedDemoBundle: GuidedDemoBundle | null;
  demoSnapshot: {
    robotId: RobotId;
    dhRows: DHRow[];
    isCustomDH: boolean;
    q: number[];
    baseHeight: number;
    baseRadius: number;
    transformMode: TransformMode;
    directMatrix: Mat4;
    selectedFrameIndex: number;
    matrixViewSelection: MatrixViewSelection;
    activeInspectorTab: InspectorTab;
    leftPanelOpen: boolean;
    rightPanelOpen: boolean;
    showIKTarget: boolean;
    ikTarget: IKTargetPose;
    showWorkspace: boolean;
    showAxis: boolean;
    showLabels: boolean;
  } | null;

  // Actions
  selectRobot: (id: RobotId, overrideQ?: number[]) => void;
  setJointValue: (index: number, value: number) => void;
  setAllJoints: (q: number[]) => void;
  setJointLimits: (index: number, min: number, max: number) => void;
  setBaseDimensions: (height: number, radius: number) => void;
  resetHome: () => void;
  setSelectedFrameIndex: (index: number) => void;
  setMatrixViewSelection: (sel: MatrixViewSelection) => void;

  // Panel collapse & tab controls
  setLeftPanelOpen: (open: boolean) => void;
  setRightPanelOpen: (open: boolean) => void;
  toggleLeftPanel: () => void;
  toggleRightPanel: () => void;
  setGuideSectionOpen: (open: boolean) => void;
  setActiveInspectorTab: (tab: InspectorTab) => void;

  // IK Lab actions
  setIKTargetField: <K extends keyof IKTargetPose>(field: K, value: IKTargetPose[K]) => void;
  syncIKTargetFromEE: () => void;
  solveIKTarget: () => IKSolveReport;
  selectIKSolution: (index: number) => void;
  setShowIKTarget: (show: boolean) => void;

  // Jacobian Lab actions
  setJointVelocity: (index: number, value: number) => void;
  resetJointVelocities: () => void;

  // Workspace Analysis actions
  setWorkspaceDensity: (count: number) => void;

  // Dynamics Lab actions
  setLinkMass: (index: number, mass: number) => void;
  setLinkFriction: (index: number, kind: 'viscous' | 'coulomb', val: number) => void;
  setGravityVec: (g: Vec3) => void;
  setDynamicsIncludeFriction: (v: boolean) => void;
  setDynQDot: (index: number, val: number) => void;
  setDynQDDot: (index: number, val: number) => void;
  resetInertialDefaults: () => void;

  // Trajectory Lab actions
  setTrajMethod: (m: TrajectoryMethod) => void;
  setTrajStartQ: (index: number, val: number) => void;
  setTrajTargetQ: (index: number, val: number) => void;
  setTrajDuration: (dur: number) => void;
  setTrajVMax: (index: number, val: number) => void;
  setTrajAMax: (index: number, val: number) => void;
  generateTrajectory: () => MultiJointTrajectoryResult;
  setTrajPlaying: (playing: boolean) => void;
  setTrajTime: (t: number) => void;
  setTrajSpeed: (speed: number) => void;
  resetTrajectoryPlayback: () => void;

  // Motion Control Lab actions
  setCtrlGain: (index: number, field: keyof JointPIDGains, val: number) => void;
  setCtrlGravityComp: (v: boolean) => void;
  setCtrlEnforceLimits: (v: boolean) => void;
  setCtrlDuration: (dur: number) => void;
  runClosedLoopSimulation: () => ClosedLoopSimResult;
  setCtrlPlaying: (playing: boolean) => void;
  setCtrlPlayTime: (t: number) => void;
  resetControlDefaults: () => void;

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

  // Guided Engineering Demonstration
  enterGuidedDemo: () => void;
  setGuidedDemoStage: (stageIndex: number) => void;
  exitGuidedDemo: () => void;
}

function checkHasSavedConfig(): boolean {
  try {
    return typeof window !== 'undefined' && Boolean(window.localStorage.getItem(STORAGE_KEY));
  } catch {
    return false;
  }
}

function fkToTargetPose(dhRows: DHRow[], q: number[], robotId: RobotId): IKTargetPose {
  const fk = computeForwardKinematics(dhRows, q);
  return {
    x: Number(fk.position[0].toFixed(4)),
    y: Number(fk.position[1].toFixed(4)),
    z: Number(fk.position[2].toFixed(4)),
    roll: fk.rpy.roll,
    pitch: fk.rpy.pitch,
    yaw: fk.rpy.yaw,
    useOrientation: robotId === 'puma-560' || robotId === 'scara',
  };
}

function buildLabDefaults(dhRows: DHRow[], q: number[], robotId: RobotId) {
  const n = dhRows.length;
  const trajStartQ = [...q];
  const trajTargetQ = dhRows.map((row, idx) => {
    const base = q[idx] ?? row.home;
    const span = row.max - row.min;
    const delta = row.jointType === 'R' ? 0.55 : 0.14;
    const candidate = base + (base + delta <= row.max ? delta : -Math.min(delta, span * 0.4));
    return Math.max(row.min, Math.min(row.max, candidate));
  });
  const trajVMax = dhRows.map((row) => (row.jointType === 'R' ? 2.2 : 0.6));
  const trajAMax = dhRows.map((row) => (row.jointType === 'R' ? 4.5 : 1.5));

  return {
    ikTarget: fkToTargetPose(dhRows, q, robotId),
    ikReport: null as IKSolveReport | null,
    selectedIKIndex: 0,
    qDot: new Array<number>(n).fill(0),
    linkInertialParams: getDefaultInertialParams(dhRows, robotId),
    gravityVec: [...DEFAULT_EARTH_GRAVITY] as Vec3,
    dynamicsIncludeFriction: true,
    dynQDot: new Array<number>(n).fill(0),
    dynQDDot: new Array<number>(n).fill(0),
    trajMethod: 'quintic' as TrajectoryMethod,
    trajStartQ,
    trajTargetQ,
    trajDuration: 2.5,
    trajVMax,
    trajAMax,
    trajResult: null as MultiJointTrajectoryResult | null,
    trajPlaying: false,
    trajTime: 0,
    trajSpeed: 1,
    ctrlGains: getDefaultJointGains(dhRows),
    ctrlGravityComp: true,
    ctrlEnforceLimits: true,
    ctrlDuration: 2.5,
    ctrlSimResult: null as ClosedLoopSimResult | null,
    ctrlPlaying: false,
    ctrlPlayTime: 0,
  };
}

const initialPreset = ROBOT_PRESETS['planar-2r'];
const initialDH = cloneDHRows(initialPreset.dh);
const initialQ = [...initialPreset.readyPose];
const initialFK = computeForwardKinematics(initialDH, initialQ);
const initialLabDefaults = buildLabDefaults(initialDH, initialQ, 'planar-2r');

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
  activeInspectorTab: 'inspector',

  ikBranch: 0,
  lastIKResult: null,
  showIKTarget: false,
  workspaceDensity: 700,
  ...initialLabDefaults,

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

  guidedDemoActive: false,
  guidedDemoStage: 0,
  guidedDemoBundle: null,
  demoSnapshot: null,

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
      ...buildLabDefaults(dhRows, q, id),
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
      baseHeight: Number.isFinite(height) ? Math.max(0.04, Math.min(0.85, height)) : s.baseHeight,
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
      ...buildLabDefaults(dhRows, q, s.robotId),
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
  setActiveInspectorTab: (tab) =>
    set((s) => ({
      activeInspectorTab: tab,
      showIKTarget: tab === 'ik' ? true : s.showIKTarget,
    })),

  setIKTargetField: (field, value) =>
    set((s) => ({
      ikTarget: { ...s.ikTarget, [field]: value },
    })),

  syncIKTargetFromEE: () =>
    set((s) => ({
      ikTarget: fkToTargetPose(s.dhRows, s.q, s.robotId),
      ikReport: null,
      statusMessage: 'Synced IK target pose from current end-effector.',
    })),

  solveIKTarget: () => {
    const s = get();
    const t = s.ikTarget;
    const orientation = t.useOrientation ? rpyToMat3(t.roll, t.pitch, t.yaw) : undefined;
    const report = solveAllInverseKinematics(
      s.robotId,
      s.dhRows,
      {
        position: [t.x, t.y, t.z],
        orientation,
        yaw: s.robotId === 'scara' ? t.yaw : undefined,
      },
      s.q,
      s.isCustomDH
    );

    const best = report.solutions[0] ?? null;
    if (best && best.success) {
      const fk = computeForwardKinematics(s.dhRows, best.q);
      set({
        q: best.q,
        ikReport: report,
        selectedIKIndex: 0,
        lastIKResult: best,
        showIKTarget: true,
        isAnimatingDemo: false,
        directMatrix: s.transformMode === 'robot' ? mat4Clone(fk.endEffector) : s.directMatrix,
        statusMessage: report.summary,
      });
    } else {
      set({
        ikReport: report,
        selectedIKIndex: 0,
        lastIKResult: best,
        showIKTarget: true,
        statusMessage: report.summary,
      });
    }
    return report;
  },

  selectIKSolution: (index) =>
    set((s) => {
      const sol = s.ikReport?.solutions[index];
      if (!sol) return s;
      if (!sol.success) {
        return {
          selectedIKIndex: index,
          lastIKResult: sol,
          statusMessage: sol.message,
        };
      }
      const fk = computeForwardKinematics(s.dhRows, sol.q);
      return {
        q: sol.q,
        selectedIKIndex: index,
        lastIKResult: sol,
        isAnimatingDemo: false,
        directMatrix: s.transformMode === 'robot' ? mat4Clone(fk.endEffector) : s.directMatrix,
        statusMessage: `Applied branch: ${sol.branchLabel}`,
      };
    }),

  setShowIKTarget: (show) => set({ showIKTarget: show }),

  setJointVelocity: (index, value) =>
    set((s) => {
      if (!Number.isFinite(value)) return s;
      const next = [...s.qDot];
      while (next.length < s.dhRows.length) next.push(0);
      next[index] = Math.max(-5, Math.min(5, value));
      return { qDot: next };
    }),

  resetJointVelocities: () =>
    set((s) => ({
      qDot: new Array(s.dhRows.length).fill(0),
    })),

  setWorkspaceDensity: (count) =>
    set({
      workspaceDensity: Number.isFinite(count)
        ? Math.max(100, Math.min(3000, Math.round(count)))
        : 700,
    }),

  setLinkMass: (index, mass) =>
    set((s) => {
      const next = s.linkInertialParams.map((item, idx) =>
        idx === index ? { ...item, mass } : item
      );
      return { linkInertialParams: next };
    }),

  setLinkFriction: (index, kind, val) =>
    set((s) => {
      if (!Number.isFinite(val)) return s;
      const next = s.linkInertialParams.map((item, idx) =>
        idx === index
          ? {
              ...item,
              ...(kind === 'viscous'
                ? { viscousFriction: Math.max(0, val) }
                : { coulombFriction: Math.max(0, val) }),
            }
          : item
      );
      return { linkInertialParams: next };
    }),

  setGravityVec: (g) =>
    set((s) => ({
      gravityVec: g.every(Number.isFinite) ? [g[0], g[1], g[2]] : s.gravityVec,
    })),

  setDynamicsIncludeFriction: (v) => set({ dynamicsIncludeFriction: v }),

  setDynQDot: (index, val) =>
    set((s) => {
      if (!Number.isFinite(val)) return s;
      const next = [...s.dynQDot];
      while (next.length < s.dhRows.length) next.push(0);
      next[index] = Math.max(-10, Math.min(10, val));
      return { dynQDot: next };
    }),

  setDynQDDot: (index, val) =>
    set((s) => {
      if (!Number.isFinite(val)) return s;
      const next = [...s.dynQDDot];
      while (next.length < s.dhRows.length) next.push(0);
      next[index] = Math.max(-25, Math.min(25, val));
      return { dynQDDot: next };
    }),

  resetInertialDefaults: () =>
    set((s) => ({
      linkInertialParams: getDefaultInertialParams(s.dhRows, s.robotId),
      gravityVec: [...DEFAULT_EARTH_GRAVITY],
      dynQDot: new Array(s.dhRows.length).fill(0),
      dynQDDot: new Array(s.dhRows.length).fill(0),
      statusMessage: 'Restored educational illustrative inertial parameters and Earth gravity.',
    })),

  setTrajMethod: (m) => set({ trajMethod: m, trajResult: null, trajPlaying: false, trajTime: 0 }),

  setTrajStartQ: (index, val) =>
    set((s) => {
      if (!Number.isFinite(val)) return s;
      const row = s.dhRows[index];
      const next = [...s.trajStartQ];
      next[index] = row ? Math.max(row.min, Math.min(row.max, val)) : val;
      return { trajStartQ: next, trajResult: null, trajPlaying: false, trajTime: 0 };
    }),

  setTrajTargetQ: (index, val) =>
    set((s) => {
      if (!Number.isFinite(val)) return s;
      const row = s.dhRows[index];
      const next = [...s.trajTargetQ];
      next[index] = row ? Math.max(row.min, Math.min(row.max, val)) : val;
      return { trajTargetQ: next, trajResult: null, trajPlaying: false, trajTime: 0 };
    }),

  setTrajDuration: (dur) =>
    set({
      trajDuration: Number.isFinite(dur) ? Math.max(0.2, Math.min(10, dur)) : 2.5,
      trajResult: null,
      trajPlaying: false,
      trajTime: 0,
    }),

  setTrajVMax: (index, val) =>
    set((s) => {
      if (!Number.isFinite(val) || val <= 0) return s;
      const next = [...s.trajVMax];
      next[index] = Math.max(0.05, Math.min(15, val));
      return { trajVMax: next, trajResult: null, trajPlaying: false, trajTime: 0 };
    }),

  setTrajAMax: (index, val) =>
    set((s) => {
      if (!Number.isFinite(val) || val <= 0) return s;
      const next = [...s.trajAMax];
      next[index] = Math.max(0.1, Math.min(30, val));
      return { trajAMax: next, trajResult: null, trajPlaying: false, trajTime: 0 };
    }),

  generateTrajectory: () => {
    const s = get();
    const res = planMultiJointTrajectory({
      method: s.trajMethod,
      startQ: s.trajStartQ,
      targetQ: s.trajTargetQ,
      vMax: s.trajVMax,
      aMax: s.trajAMax,
      duration: s.trajDuration,
      sampleCount: 160,
    });
    const first = res.evaluateAt(0);
    set({
      trajResult: res,
      trajPlaying: false,
      trajTime: 0,
      q: first.q,
      isAnimatingDemo: false,
      statusMessage: res.durationExtended
        ? `Trajectory synced to ${res.duration.toFixed(2)} s to respect velocity/acceleration limits.`
        : `Generated ${res.method} trajectory (${res.duration.toFixed(2)} s).`,
    });
    return res;
  },

  setTrajPlaying: (playing) =>
    set((s) => {
      if (!s.trajResult) return { trajPlaying: false };
      if (playing && s.trajTime >= s.trajResult.duration - 1e-4) {
        const startSample = s.trajResult.evaluateAt(0);
        return { trajPlaying: true, trajTime: 0, q: startSample.q, ctrlPlaying: false };
      }
      return { trajPlaying: playing, ctrlPlaying: false };
    }),

  setTrajTime: (t) =>
    set((s) => {
      if (!s.trajResult) return { trajTime: 0, trajPlaying: false };
      const clamped = Math.max(0, Math.min(s.trajResult.duration, t));
      const sample = s.trajResult.evaluateAt(clamped);
      const fk = computeForwardKinematics(s.dhRows, sample.q);
      return {
        trajTime: clamped,
        q: sample.q,
        directMatrix: s.transformMode === 'robot' ? mat4Clone(fk.endEffector) : s.directMatrix,
        ...(clamped >= s.trajResult.duration ? { trajPlaying: false } : {}),
      };
    }),

  setTrajSpeed: (speed) =>
    set({ trajSpeed: Number.isFinite(speed) ? Math.max(0.25, Math.min(4, speed)) : 1 }),

  resetTrajectoryPlayback: () =>
    set((s) => {
      const q0 = s.trajResult ? s.trajResult.evaluateAt(0).q : [...s.trajStartQ];
      const fk = computeForwardKinematics(s.dhRows, q0);
      return {
        trajPlaying: false,
        trajTime: 0,
        q: q0,
        directMatrix: s.transformMode === 'robot' ? mat4Clone(fk.endEffector) : s.directMatrix,
      };
    }),

  setCtrlGain: (index, field, val) =>
    set((s) => {
      if (!Number.isFinite(val)) return s;
      const next = s.ctrlGains.map((g, idx) =>
        idx === index
          ? { ...g, [field]: field === 'effortLimit' ? Math.max(0.5, val) : Math.max(0, val) }
          : g
      );
      return { ctrlGains: next };
    }),

  setCtrlGravityComp: (v) => set({ ctrlGravityComp: v }),
  setCtrlEnforceLimits: (v) => set({ ctrlEnforceLimits: v }),
  setCtrlDuration: (dur) =>
    set({ ctrlDuration: Number.isFinite(dur) ? Math.max(0.4, Math.min(8, dur)) : 2.5 }),

  runClosedLoopSimulation: () => {
    const s = get();
    const traj =
      s.trajResult ??
      planMultiJointTrajectory({
        method: s.trajMethod,
        startQ: s.trajStartQ,
        targetQ: s.trajTargetQ,
        vMax: s.trajVMax,
        aMax: s.trajAMax,
        duration: Math.min(s.trajDuration, s.ctrlDuration),
        sampleCount: 120,
      });

    const simDur = Math.max(s.ctrlDuration, traj.duration);
    const res = simulateClosedLoopControl({
      dhRows: s.dhRows,
      links: s.linkInertialParams,
      initialQ: s.trajStartQ,
      referenceAt: (t) => traj.evaluateAt(Math.min(t, traj.duration)).q,
      gains: s.ctrlGains,
      gravity: s.gravityVec,
      gravityCompensation: s.ctrlGravityComp,
      enforceEffortLimits: s.ctrlEnforceLimits,
      includeFriction: s.dynamicsIncludeFriction,
      duration: simDur,
      dt: 0.004,
    });

    const first = res.samples[0];
    set({
      ctrlSimResult: res,
      ctrlPlaying: false,
      ctrlPlayTime: 0,
      ...(first ? { q: [...first.q] } : {}),
      statusMessage: res.statusMessage,
    });
    return res;
  },

  setCtrlPlaying: (playing) =>
    set((s) => {
      if (!s.ctrlSimResult || s.ctrlSimResult.samples.length === 0) {
        return { ctrlPlaying: false };
      }
      if (playing && s.ctrlPlayTime >= s.ctrlSimResult.duration - 1e-4) {
        return { ctrlPlaying: true, ctrlPlayTime: 0, trajPlaying: false };
      }
      return { ctrlPlaying: playing, trajPlaying: false };
    }),

  setCtrlPlayTime: (t) =>
    set((s) => {
      const sim = s.ctrlSimResult;
      if (!sim || sim.samples.length === 0) return { ctrlPlayTime: 0, ctrlPlaying: false };
      const clamped = Math.max(0, Math.min(sim.duration, t));
      const idx = Math.min(
        sim.samples.length - 1,
        Math.round((clamped / Math.max(1e-4, sim.duration)) * (sim.samples.length - 1))
      );
      const qSample = sim.samples[idx].q;
      const fk = computeForwardKinematics(s.dhRows, qSample);
      return {
        ctrlPlayTime: clamped,
        q: [...qSample],
        directMatrix: s.transformMode === 'robot' ? mat4Clone(fk.endEffector) : s.directMatrix,
        ...(clamped >= sim.duration ? { ctrlPlaying: false } : {}),
      };
    }),

  resetControlDefaults: () =>
    set((s) => ({
      ctrlGains: getDefaultJointGains(s.dhRows),
      ctrlGravityComp: true,
      ctrlEnforceLimits: true,
      ctrlDuration: 2.5,
      ctrlSimResult: null,
      ctrlPlaying: false,
      ctrlPlayTime: 0,
      statusMessage: 'Restored default per-joint PID gains and effort limits.',
    })),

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
        fkVerified: false,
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
      const nextDH = cloneDHRows(parsed.dhRows);
      const nextQ = Array.isArray(parsed.q) ? [...parsed.q] : [...preset.readyPose];
      set((s) => ({
        robotId: parsed.robotId,
        dhRows: nextDH,
        isCustomDH: Boolean(parsed.isCustomDH),
        q: nextQ,
        baseHeight: Number.isFinite(parsed.baseHeight) ? parsed.baseHeight : preset.visualMountHeight,
        baseRadius: Number.isFinite(parsed.baseRadius) ? parsed.baseRadius : 0.16,
        selectedFrameIndex: nextDH.length,
        matrixViewSelection: 'ee',
        ...buildLabDefaults(nextDH, nextQ, parsed.robotId),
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

  enterGuidedDemo: () => {
    const s = get();
    const snapshot = s.guidedDemoActive
      ? s.demoSnapshot
      : {
          robotId: s.robotId,
          dhRows: cloneDHRows(s.dhRows),
          isCustomDH: s.isCustomDH,
          q: [...s.q],
          baseHeight: s.baseHeight,
          baseRadius: s.baseRadius,
          transformMode: s.transformMode,
          directMatrix: mat4Clone(s.directMatrix),
          selectedFrameIndex: s.selectedFrameIndex,
          matrixViewSelection: s.matrixViewSelection,
          activeInspectorTab: s.activeInspectorTab,
          leftPanelOpen: s.leftPanelOpen,
          rightPanelOpen: s.rightPanelOpen,
          showIKTarget: s.showIKTarget,
          ikTarget: { ...s.ikTarget },
          showWorkspace: s.showWorkspace,
          showAxis: s.showAxis,
          showLabels: s.showLabels,
        };

    const bundle = computeGuidedDemoBundle();
    const puma = ROBOT_PRESETS['puma-560'];
    const dhRows = cloneDHRows(puma.dh);
    const q = [...bundle.readyQ];
    const fk = computeForwardKinematics(dhRows, q);

    set({
      guidedDemoActive: true,
      guidedDemoStage: 0,
      guidedDemoBundle: bundle,
      demoSnapshot: snapshot,
      robotId: 'puma-560',
      dhRows,
      isCustomDH: false,
      q,
      baseHeight: puma.visualMountHeight,
      baseRadius: 0.16,
      selectedFrameIndex: dhRows.length,
      matrixViewSelection: 'ee',
      transformMode: 'robot',
      directMatrix: mat4Clone(fk.endEffector),
      activeInspectorTab: 'inspector',
      leftPanelOpen: true,
      rightPanelOpen: true,
      showAxis: true,
      showLabels: true,
      showIKTarget: false,
      ...buildLabDefaults(dhRows, q, 'puma-560'),
      showWorkspace: false,
      isAnimatingDemo: false,
      trajPlaying: false,
      ctrlPlaying: false,
      cameraPreset: 'iso',
      cameraResetNonce: s.cameraResetNonce + 1,
      trailNonce: s.trailNonce + 1,
      statusMessage: 'Entered Guided Engineering Demonstration (PUMA 560).',
    });
  },

  setGuidedDemoStage: (stageIndex) => {
    const s = get();
    const clamped = Math.max(0, Math.min(GUIDED_DEMO_STAGES.length - 1, stageIndex));
    const bundle = s.guidedDemoBundle ?? computeGuidedDemoBundle();
    const stageSpec = GUIDED_DEMO_STAGES[clamped];
    const puma = ROBOT_PRESETS['puma-560'];
    const dhRows = s.robotId === 'puma-560' && !s.isCustomDH ? s.dhRows : cloneDHRows(puma.dh);

    let nextQ = [...bundle.readyQ];
    let showIKTarget = false;
    let ikTarget = s.ikTarget;
    let ikReport = s.ikReport;
    let qDot = new Array(6).fill(0);
    let trajResult = s.trajResult;
    let trajPlaying = false;
    let trajTime = 0;
    let ctrlSimResult = s.ctrlSimResult;
    let ctrlPlaying = false;
    let ctrlPlayTime = 0;

    if (clamped === 0) {
      nextQ = [...bundle.readyQ];
    } else if (clamped === 1 || clamped === 2) {
      nextQ = [...bundle.stage2Q];
    } else if (clamped === 3) {
      showIKTarget = true;
      ikReport = bundle.ikReport;
      ikTarget = {
        x: Number(bundle.ikTargetPos[0].toFixed(4)),
        y: Number(bundle.ikTargetPos[1].toFixed(4)),
        z: Number(bundle.ikTargetPos[2].toFixed(4)),
        roll: bundle.ikTargetRpy.roll,
        pitch: bundle.ikTargetRpy.pitch,
        yaw: bundle.ikTargetRpy.yaw,
        useOrientation: true,
      };
      nextQ = bundle.ikReport.solutions[0]?.q ? [...bundle.ikReport.solutions[0].q] : [...DEMO_TARGET_REF_Q];
    } else if (clamped === 4) {
      nextQ = [...bundle.stage2Q];
      qDot = [...DEMO_JOINT_VELOCITIES];
    } else if (clamped === 5) {
      trajResult = bundle.trajectory;
      trajTime = 0;
      trajPlaying = true;
      nextQ = [...bundle.readyQ];
    } else if (clamped === 6) {
      ctrlSimResult = bundle.controlSim;
      ctrlPlayTime = 0;
      ctrlPlaying = true;
      nextQ = bundle.controlSim.samples[0]?.q ? [...bundle.controlSim.samples[0].q] : [...bundle.readyQ];
    } else if (clamped === 7) {
      nextQ = [...DEMO_TARGET_REF_Q];
      ikReport = bundle.ikReport;
      trajResult = bundle.trajectory;
      ctrlSimResult = bundle.controlSim;
    }

    const fk = computeForwardKinematics(dhRows, nextQ);
    set({
      guidedDemoActive: true,
      guidedDemoStage: clamped,
      guidedDemoBundle: bundle,
      robotId: 'puma-560',
      dhRows,
      isCustomDH: false,
      q: nextQ,
      directMatrix: mat4Clone(fk.endEffector),
      transformMode: 'robot',
      matrixViewSelection: 'ee',
      activeInspectorTab: stageSpec.inspectorTab,
      showIKTarget,
      ikTarget,
      ikReport,
      selectedIKIndex: 0,
      qDot,
      trajMethod: 'quintic',
      trajStartQ: [...bundle.readyQ],
      trajTargetQ: [...DEMO_TARGET_REF_Q],
      trajDuration: 2.5,
      trajResult,
      trajPlaying,
      trajTime,
      ctrlGains: getDemoPumaGains(dhRows),
      ctrlGravityComp: true,
      ctrlEnforceLimits: true,
      ctrlDuration: 2.5,
      ctrlSimResult,
      ctrlPlaying,
      ctrlPlayTime,
      isAnimatingDemo: false,
    });
  },

  exitGuidedDemo: () => {
    const s = get();
    const snap = s.demoSnapshot;
    if (!snap) {
      set({
        guidedDemoActive: false,
        guidedDemoStage: 0,
        guidedDemoBundle: null,
        trajPlaying: false,
        ctrlPlaying: false,
      });
      return;
    }

    set({
      guidedDemoActive: false,
      guidedDemoStage: 0,
      guidedDemoBundle: null,
      demoSnapshot: null,
      robotId: snap.robotId,
      dhRows: cloneDHRows(snap.dhRows),
      isCustomDH: snap.isCustomDH,
      q: [...snap.q],
      baseHeight: snap.baseHeight,
      baseRadius: snap.baseRadius,
      transformMode: snap.transformMode,
      directMatrix: mat4Clone(snap.directMatrix),
      selectedFrameIndex: snap.selectedFrameIndex,
      matrixViewSelection: snap.matrixViewSelection,
      activeInspectorTab: snap.activeInspectorTab,
      leftPanelOpen: snap.leftPanelOpen,
      rightPanelOpen: snap.rightPanelOpen,
      ...buildLabDefaults(snap.dhRows, snap.q, snap.robotId),
      showIKTarget: snap.showIKTarget,
      ikTarget: { ...snap.ikTarget },
      showWorkspace: snap.showWorkspace,
      showAxis: snap.showAxis,
      showLabels: snap.showLabels,
      trajPlaying: false,
      ctrlPlaying: false,
      isAnimatingDemo: false,
      cameraPreset: 'iso',
      cameraResetNonce: s.cameraResetNonce + 1,
      trailNonce: s.trailNonce + 1,
      statusMessage: 'Exited Guided Demonstration and restored previous workbench configuration.',
    });
  },
}));
