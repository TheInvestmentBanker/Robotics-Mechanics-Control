import { useEffect, useMemo, useRef, useState } from 'react';
import {
  AlertTriangle,
  Check,
  CheckCircle2,
  ChevronDown,
  ChevronRight,
  Copy,
  Crosshair,
  RefreshCw,
} from 'lucide-react';
import { computeForwardKinematics } from '../math/dh';
import {
  cleanZero,
  DEG2RAD,
  extractRPY,
  Mat4,
  mat4ExtractP,
  mat4Identity,
  mat4InvertGeneral,
  mat4InvertRigid,
  mat4Multiply,
  RAD2DEG,
  rotationToAxisAngle,
  validateSE3,
} from '../math/matrix';
import { InspectorTab, MatrixViewSelection, useLabStore } from '../store/useLabStore';
import {
  CalibrationLabPanel,
  ImpedanceControlPanel,
  SamplingPlannerPanel,
  SensorsLabPanel,
} from './CalibrationSensorPlannerTabs';
import { CartesianLabPanel, CollisionLabPanel } from './CartesianCollisionTabs';
import { GraspLabPanel, MultiRobotLabPanel } from './MultiRobotCollabTabs';
import {
  DynamicsLabPanel,
  MotionControlLabPanel,
  TrajectoryLabPanel,
} from './DynamicsControlTabs';
import { IKLabPanel, JacobianLabPanel, WorkspaceLabPanel } from './KinematicsLabTabs';
import { EquationBlock, MathTex } from './MathTex';
import {
  LidarMappingLabPanel,
  MobileRobotLabPanel,
} from './MobileRobotLabTabs';
import {
  MobileLocalizationPanel,
  MobileManipulationPanel,
  MobileNavPlanningPanel,
} from './MobileNavigationManipTabs';
import {
  CameraLabPanel,
  VisionPosePanel,
  VisualServoPanel,
} from './VisionCameraTabs';
import {
  AssemblyMissionPanel,
  TaskPlannerPanel,
} from './AutomationMissionTabs';

const CELL_MEANINGS: string[][] = [
  [
    'r₁₁: projection of frame x̂ onto world X',
    'r₁₂: projection of frame ŷ onto world X',
    'r₁₃: projection of frame ẑ onto world X',
    'pₓ: origin X position in World {0} (m)',
  ],
  [
    'r₂₁: projection of frame x̂ onto world Y',
    'r₂₂: projection of frame ŷ onto world Y',
    'r₂₃: projection of frame ẑ onto world Y',
    'pᵧ: origin Y position in World {0} (m)',
  ],
  [
    'r₃₁: projection of frame x̂ onto world Z',
    'r₃₂: projection of frame ŷ onto world Z',
    'r₃₃: projection of frame ẑ onto world Z',
    'p_z: origin Z position in World {0} (m)',
  ],
  [
    'Perspective element (must be 0)',
    'Perspective element (must be 0)',
    'Perspective element (must be 0)',
    'Homogeneous scale (must be 1)',
  ],
];

function fmt(n: number, digits = 3): string {
  if (!Number.isFinite(n)) return 'NaN';
  return cleanZero(n, 1e-8).toFixed(digits);
}

function formatMatrixForClipboard(T: Mat4): string {
  return T.map((row) => `[ ${row.map((v) => fmt(v, 4).padStart(8)).join(', ')} ]`).join('\n');
}

interface ToggleRowProps {
  label: string;
  checked: boolean;
  onChange: (checked: boolean) => void;
  disabled?: boolean;
  indent?: boolean;
  accent?: 'cyan' | 'amber';
}

function ToggleRow({
  label,
  checked,
  onChange,
  disabled = false,
  indent = false,
  accent = 'cyan',
}: ToggleRowProps) {
  return (
    <button
      type="button"
      role="switch"
      aria-checked={checked}
      disabled={disabled}
      onClick={() => onChange(!checked)}
      className={`w-full flex items-center justify-between gap-2 py-1.5 text-left transition-colors ${
        indent ? 'pl-3.5' : ''
      } ${disabled ? 'opacity-45 cursor-not-allowed' : 'cursor-pointer hover:text-slate-100'}`}
    >
      <span className={`text-xs ${checked && !disabled ? 'text-slate-200' : 'text-slate-400'}`}>
        {label}
      </span>
      <span
        className={`relative inline-flex h-4 w-7 shrink-0 items-center rounded-full border transition-colors ${
          checked && !disabled
            ? accent === 'amber'
              ? 'bg-[#B2C1C5] border-[#E8E9E2]'
              : 'bg-[#71899B] border-[#B2C1C5]'
            : 'bg-[#141E2B] border-[#71899B]/45'
        }`}
      >
        <span
          className={`inline-block h-2.5 w-2.5 rounded-full transition-transform ${
            checked && !disabled ? 'translate-x-3.5 bg-[#141E2B]' : 'translate-x-0.5 bg-[#B2C1C5]'
          }`}
        />
      </span>
    </button>
  );
}

function parseMatrixCellDraft(raw: string): number | null {
  const trimmed = raw.trim();
  if (
    trimmed === '' ||
    trimmed === '-' ||
    trimmed === '+' ||
    trimmed === '.' ||
    trimmed === '-.' ||
    trimmed === '+.' ||
    trimmed.endsWith('.') ||
    /[eE][+-]?$/.test(trimmed)
  ) {
    return null;
  }
  const parsed = Number(trimmed);
  return Number.isFinite(parsed) ? parsed : null;
}

function formatCellValue(value: number): string {
  return Number.isFinite(value) ? Number(cleanZero(value, 1e-8).toFixed(4)).toString() : 'NaN';
}

function MatrixCellInput({
  value,
  row,
  col,
  isBottomRow,
  isPositionCol,
  isSelected,
  inputRef,
  onSelect,
  onNavigate,
  onChange,
}: {
  value: number;
  row: number;
  col: number;
  isBottomRow: boolean;
  isPositionCol: boolean;
  isSelected: boolean;
  inputRef: (el: HTMLInputElement | null) => void;
  onSelect: () => void;
  onNavigate: (nextRow: number, nextCol: number) => void;
  onChange: (val: number) => void;
}) {
  const formatted = formatCellValue(value);
  const [draft, setDraft] = useState(formatted);
  const [focused, setFocused] = useState(false);
  const originalValueRef = useRef<number>(value);
  const cancelledRef = useRef<boolean>(false);

  useEffect(() => {
    if (!focused) setDraft(formatted);
  }, [formatted, focused]);

  const commitDraft = () => {
    const parsed = parseMatrixCellDraft(draft);
    if (parsed !== null) {
      onChange(parsed);
      setDraft(formatCellValue(parsed));
    } else {
      setDraft(formatted);
    }
  };

  return (
    <input
      ref={inputRef}
      type="text"
      inputMode="decimal"
      aria-label={`Matrix row ${row + 1} col ${col + 1}`}
      value={draft}
      onFocus={(e) => {
        originalValueRef.current = value;
        cancelledRef.current = false;
        setFocused(true);
        onSelect();
        e.currentTarget.select();
      }}
      onChange={(e) => {
        const next = e.target.value;
        setDraft(next);
        const parsed = parseMatrixCellDraft(next);
        if (parsed !== null) {
          onChange(parsed);
        }
      }}
      onBlur={() => {
        setFocused(false);
        if (cancelledRef.current) {
          cancelledRef.current = false;
          return;
        }
        commitDraft();
      }}
      onKeyDown={(e) => {
        if (e.key === 'Enter') {
          e.preventDefault();
          commitDraft();
          e.currentTarget.blur();
          return;
        }
        if (e.key === 'Escape') {
          e.preventDefault();
          cancelledRef.current = true;
          const orig = originalValueRef.current;
          onChange(orig);
          setDraft(formatCellValue(orig));
          e.currentTarget.blur();
          return;
        }
        if (e.key === 'ArrowUp' && row > 0) {
          e.preventDefault();
          onNavigate(row - 1, col);
          return;
        }
        if (e.key === 'ArrowDown' && row < 3) {
          e.preventDefault();
          onNavigate(row + 1, col);
          return;
        }
        const start = e.currentTarget.selectionStart;
        const end = e.currentTarget.selectionEnd;
        const allSelected = start === 0 && end === draft.length;
        if (e.key === 'ArrowLeft' && col > 0 && ((start === 0 && end === 0) || allSelected)) {
          e.preventDefault();
          onNavigate(row, col - 1);
          return;
        }
        if (
          e.key === 'ArrowRight' &&
          col < 3 &&
          ((start === draft.length && end === draft.length) || allSelected)
        ) {
          e.preventDefault();
          onNavigate(row, col + 1);
        }
      }}
      className={`w-full px-1 py-1 text-right font-mono tabular-nums text-[11px] rounded border focus:outline-none focus:border-[#E8E9E2] focus:ring-1 focus:ring-[#B2C1C5]/50 transition-colors ${
        isSelected
          ? 'border-[#E8E9E2] ring-1 ring-[#B2C1C5]/50 bg-[#71899B] text-[#141E2B] font-semibold'
          : isBottomRow
          ? 'bg-[#141E2B] border-slate-800 text-[#B2C1C5]/75'
          : isPositionCol
          ? 'bg-[#405B72] border-[#71899B] text-[#E8E9E2]'
          : 'bg-[#26394D] border-[#71899B]/45 text-[#E8E9E2]'
      }`}
    />
  );
}

function ReadOnlyMatrix4({
  M,
  title,
  selectedCell,
  onSelectCell,
}: {
  M: Mat4;
  title?: string;
  selectedCell?: [number, number] | null;
  onSelectCell?: (r: number, c: number) => void;
}) {
  return (
    <div>
      {title && <div className="text-[11px] font-medium text-slate-400 mb-1">{title}</div>}
      <div className="grid grid-cols-4 gap-1 p-1.5 bg-[#141E2B] border border-slate-800/90 rounded-md">
        {M.map((row, r) =>
          row.map((val, c) => {
            const isPos = c === 3 && r < 3;
            const isBot = r === 3;
            const isSel = selectedCell && selectedCell[0] === r && selectedCell[1] === c;
            return (
              <button
                key={`${r}-${c}`}
                type="button"
                onClick={() => onSelectCell?.(r, c)}
                className={`px-1 py-1 font-mono tabular-nums text-[11px] text-right rounded transition-colors ${
                  onSelectCell ? 'cursor-pointer' : 'cursor-default'
                } ${
                  isSel
                    ? 'bg-[#71899B] text-[#141E2B] border border-[#E8E9E2] font-semibold'
                    : isBot
                    ? 'bg-[#141E2B] text-[#B2C1C5]/70 border border-transparent'
                    : isPos
                    ? 'bg-[#405B72] text-[#E8E9E2] border border-[#71899B]'
                    : 'bg-[#26394D] text-[#E8E9E2] border border-[#71899B]/45 hover:border-[#B2C1C5]'
                }`}
              >
                {fmt(val, 3)}
              </button>
            );
          })
        )}
      </div>
    </div>
  );
}

function SectionHeader({
  title,
  meta,
  open,
  onToggle,
}: {
  title: string;
  meta?: string;
  open: boolean;
  onToggle: () => void;
}) {
  return (
    <button
      type="button"
      onClick={onToggle}
      aria-expanded={open}
      className="w-full flex items-center justify-between gap-2 py-1 text-left group cursor-pointer"
    >
      <div className="flex items-center gap-1.5">
        {open ? (
          <ChevronDown className="w-3.5 h-3.5 text-[#B2C1C5] group-hover:text-[#E8E9E2]" />
        ) : (
          <ChevronRight className="w-3.5 h-3.5 text-[#B2C1C5] group-hover:text-[#E8E9E2]" />
        )}
        <span className="text-xs font-semibold text-[#E8E9E2] group-hover:text-[#B2C1C5] transition-colors">
          {title}
        </span>
      </div>
      {meta && <span className="text-[11px] font-mono text-slate-400">{meta}</span>}
    </button>
  );
}

export function MathInspectorPanel() {
  const robotId = useLabStore((s) => s.robotId);
  const dhRows = useLabStore((s) => s.dhRows);
  const q = useLabStore((s) => s.q);
  const transformMode = useLabStore((s) => s.transformMode);
  const directMatrix = useLabStore((s) => s.directMatrix);
  const selectedFrameIndex = useLabStore((s) => s.selectedFrameIndex);
  const matrixViewSelection = useLabStore((s) => s.matrixViewSelection);
  const guideSectionOpen = useLabStore((s) => s.guideSectionOpen);

  const showAxis = useLabStore((s) => s.showAxis);
  const showWorldFrame = useLabStore((s) => s.showWorldFrame);
  const showJointFrames = useLabStore((s) => s.showJointFrames);
  const showEEFrame = useLabStore((s) => s.showEEFrame);
  const showGroundGrid = useLabStore((s) => s.showGroundGrid);
  const showLabels = useLabStore((s) => s.showLabels);
  const showWorkspace = useLabStore((s) => s.showWorkspace);
  const showTrail = useLabStore((s) => s.showTrail);
  const showCollisionProxies = useLabStore((s) => s.showCollisionProxies);
  const showObstacles = useLabStore((s) => s.showObstacles);
  const showComMarkers = useLabStore((s) => s.showComMarkers);
  const showEEVelocityVectors = useLabStore((s) => s.showEEVelocityVectors);
  const showTorqueIndicators = useLabStore((s) => s.showTorqueIndicators);
  const showDesiredVsActualPath = useLabStore((s) => s.showDesiredVsActualPath);
  const showSingularityIndicator = useLabStore((s) => s.showSingularityIndicator);

  const setShowCollisionProxies = useLabStore((s) => s.setShowCollisionProxies);
  const setShowObstacles = useLabStore((s) => s.setShowObstacles);
  const setShowComMarkers = useLabStore((s) => s.setShowComMarkers);
  const setShowEEVelocityVectors = useLabStore((s) => s.setShowEEVelocityVectors);
  const setShowTorqueIndicators = useLabStore((s) => s.setShowTorqueIndicators);
  const setShowDesiredVsActualPath = useLabStore((s) => s.setShowDesiredVsActualPath);
  const setShowSingularityIndicator = useLabStore((s) => s.setShowSingularityIndicator);

  const setTransformMode = useLabStore((s) => s.setTransformMode);
  const setMatrixViewSelection = useLabStore((s) => s.setMatrixViewSelection);
  const setDirectMatrixCell = useLabStore((s) => s.setDirectMatrixCell);
  const resetDirectMatrixIdentity = useLabStore((s) => s.resetDirectMatrixIdentity);
  const syncDirectMatrixFromFK = useLabStore((s) => s.syncDirectMatrixFromFK);
  const projectDirectMatrixToSE3 = useLabStore((s) => s.projectDirectMatrixToSE3);
  const perturbDirectMatrixShear = useLabStore((s) => s.perturbDirectMatrixShear);
  const applyDirectMatrixViaIK = useLabStore((s) => s.applyDirectMatrixViaIK);
  const setGuideSectionOpen = useLabStore((s) => s.setGuideSectionOpen);
  const selectRobot = useLabStore((s) => s.selectRobot);
  const setJointValue = useLabStore((s) => s.setJointValue);

  const setShowAxis = useLabStore((s) => s.setShowAxis);
  const setShowWorldFrame = useLabStore((s) => s.setShowWorldFrame);
  const setShowJointFrames = useLabStore((s) => s.setShowJointFrames);
  const setShowEEFrame = useLabStore((s) => s.setShowEEFrame);
  const setShowGroundGrid = useLabStore((s) => s.setShowGroundGrid);
  const setShowLabels = useLabStore((s) => s.setShowLabels);
  const setShowWorkspace = useLabStore((s) => s.setShowWorkspace);
  const setShowTrail = useLabStore((s) => s.setShowTrail);
  const activeInspectorTab = useLabStore((s) => s.activeInspectorTab);
  const setActiveInspectorTab = useLabStore((s) => s.setActiveInspectorTab);

  // Collapsible section states
  const [poseOpen, setPoseOpen] = useState(true);
  const [matrixOpen, setMatrixOpen] = useState(true);
  const [vizOpen, setVizOpen] = useState(true);
  const [calcOpen, setCalcOpen] = useState(false);

  const [selectedCell, setSelectedCell] = useState<[number, number] | null>(null);
  const cellRefs = useRef<Array<Array<HTMLInputElement | null>>>([
    [null, null, null, null],
    [null, null, null, null],
    [null, null, null, null],
    [null, null, null, null],
  ]);
  const [showInverse, setShowInverse] = useState(false);
  const [copied, setCopied] = useState(false);
  const [mulLeftKey, setMulLeftKey] = useState('A1');
  const [mulRightKey, setMulRightKey] = useState('A2');

  const fk = useMemo(() => computeForwardKinematics(dhRows, q), [dhRows, q]);
  const safeFrameIdx = Math.min(selectedFrameIndex, dhRows.length);

  // Resolve matrix shown in Section B
  const { displayedMatrix, matrixLabel } = useMemo(() => {
    if (transformMode === 'direct-matrix') {
      return { displayedMatrix: directMatrix, matrixLabel: 'Direct {M}' };
    }
    if (matrixViewSelection === 'ee') {
      return {
        displayedMatrix: fk.endEffector,
        matrixLabel: `T₀${dhRows.length} (EE)`,
      };
    }
    if (matrixViewSelection === 'selected-local') {
      const idx = Math.max(0, Math.min(dhRows.length - 1, safeFrameIdx - 1));
      return {
        displayedMatrix: fk.linkTransforms[idx] ?? fk.endEffector,
        matrixLabel: `T${idx}${idx + 1} (A${idx + 1})`,
      };
    }
    if (matrixViewSelection === 'selected-cumulative') {
      return {
        displayedMatrix: fk.cumulativeTransforms[safeFrameIdx] ?? fk.endEffector,
        matrixLabel: `T₀${safeFrameIdx}`,
      };
    }
    if (matrixViewSelection.startsWith('frame-')) {
      const idx = Math.max(0, Math.min(dhRows.length, Number(matrixViewSelection.replace('frame-', ''))));
      return {
        displayedMatrix: fk.cumulativeTransforms[idx] ?? fk.endEffector,
        matrixLabel: idx === 0 ? 'T₀⁰ (World)' : `T₀${idx}`,
      };
    }
    return { displayedMatrix: fk.endEffector, matrixLabel: `T₀${dhRows.length}` };
  }, [transformMode, directMatrix, matrixViewSelection, fk, dhRows.length, safeFrameIdx]);

  const se3Validation = useMemo(() => validateSE3(displayedMatrix), [displayedMatrix]);
  const isDirectMode = transformMode === 'direct-matrix';
  const eePos = isDirectMode ? mat4ExtractP(directMatrix) : fk.position;
  const eeRPY = useMemo(() => {
    if (!isDirectMode) return fk.rpy;
    return se3Validation.isValidSE3 ? extractRPY(directMatrix) : null;
  }, [isDirectMode, fk.rpy, se3Validation.isValidSE3, directMatrix]);
  const eeAxisAngle = useMemo(() => rotationToAxisAngle(fk.endEffector), [fk.endEffector]);

  const inverseMatrix = useMemo(() => {
    if (!showInverse) return null;
    if (transformMode === 'robot') return mat4InvertRigid(displayedMatrix);
    return mat4InvertGeneral(displayedMatrix);
  }, [showInverse, transformMode, displayedMatrix]);

  const matrixPool = useMemo(() => {
    const map: Record<string, { label: string; M: Mat4 }> = {
      I: { label: 'I₄ (Identity)', M: mat4Identity() },
    };
    fk.linkTransforms.forEach((A, idx) => {
      map[`A${idx + 1}`] = { label: `T${idx}${idx + 1} (A${idx + 1})`, M: A };
    });
    fk.cumulativeTransforms.forEach((T, idx) => {
      if (idx > 0) map[`T0${idx}`] = { label: `T₀${idx}`, M: T };
    });
    map['Tinv'] = { label: `T₀${dhRows.length}⁻¹`, M: mat4InvertRigid(fk.endEffector) };
    map['Direct'] = { label: 'Direct {M}', M: directMatrix };
    return map;
  }, [fk, dhRows.length, directMatrix]);

  const safeLeftKey = matrixPool[mulLeftKey] ? mulLeftKey : 'A1';
  const safeRightKey = matrixPool[mulRightKey] ? mulRightKey : dhRows.length >= 2 ? 'A2' : 'I';
  const productMatrix = useMemo(
    () => mat4Multiply(matrixPool[safeLeftKey].M, matrixPool[safeRightKey].M),
    [matrixPool, safeLeftKey, safeRightKey]
  );

  const handleCopyMatrix = async () => {
    try {
      await navigator.clipboard.writeText(formatMatrixForClipboard(displayedMatrix));
      setCopied(true);
      window.setTimeout(() => setCopied(false), 1500);
    } catch {
      setCopied(false);
    }
  };

  return (
    <aside className="w-full lg:w-[308px] xl:w-[324px] shrink-0 bg-[#26394D] border-l border-slate-800/90 flex flex-col h-full overflow-hidden">
      {/* Compact Lab Switcher */}
      <div className="px-3 pt-2.5 pb-2 border-b border-slate-800/90 bg-[#141E2B] space-y-1">
        <div className="grid grid-cols-5 gap-1 p-1 bg-[#141E2B] border border-[#405B72] rounded-md">
          {(
            [
              ['inspector', 'Inspector'],
              ['ik', 'IK Lab'],
              ['cartesian', 'Cartesian'],
              ['jacobian', 'Jacobian'],
              ['workspace', 'Worksp.'],
            ] as Array<[InspectorTab, string]>
          ).map(([tabId, label]) => {
            const active = activeInspectorTab === tabId;
            return (
              <button
                key={tabId}
                type="button"
                onClick={() => setActiveInspectorTab(tabId)}
                className={`px-1 py-1 text-[9.5px] font-medium rounded transition-colors whitespace-nowrap cursor-pointer ${
                  active
                    ? 'bg-[#71899B] text-[#141E2B] border border-[#B2C1C5]/80 font-semibold'
                    : 'text-[#B2C1C5] hover:text-[#E8E9E2] hover:bg-[#405B72]/50 border border-transparent'
                }`}
              >
                {label}
              </button>
            );
          })}
        </div>
        <div className="grid grid-cols-4 gap-1 p-1 bg-[#141E2B] border border-[#405B72] rounded-md">
          {(
            [
              ['dynamics', 'Dynamics'],
              ['trajectory', 'Trajectory'],
              ['control', 'Control'],
              ['collision', 'Collision'],
            ] as Array<[InspectorTab, string]>
          ).map(([tabId, label]) => {
            const active = activeInspectorTab === tabId;
            return (
              <button
                key={tabId}
                type="button"
                onClick={() => setActiveInspectorTab(tabId)}
                className={`px-1 py-1 text-[9.5px] font-medium rounded transition-colors whitespace-nowrap cursor-pointer ${
                  active
                    ? 'bg-[#71899B] text-[#141E2B] border border-[#B2C1C5]/80 font-semibold'
                    : 'text-[#B2C1C5] hover:text-[#E8E9E2] hover:bg-[#405B72]/50 border border-transparent'
                }`}
              >
                {label}
              </button>
            );
          })}
        </div>
        <div className="grid grid-cols-6 gap-1 p-1 bg-[#141E2B] border border-[#405B72] rounded-md">
          {(
            [
              ['multi-robot', '2-Rob'],
              ['grasp', 'Grasp'],
              ['calibration', 'Calib'],
              ['impedance', 'Imped'],
              ['sensors', 'Sens'],
              ['planners', 'RRT'],
            ] as Array<[InspectorTab, string]>
          ).map(([tabId, label]) => {
            const active = activeInspectorTab === tabId;
            return (
              <button
                key={tabId}
                type="button"
                onClick={() => setActiveInspectorTab(tabId)}
                className={`px-0.5 py-1 text-[9px] font-medium rounded transition-colors whitespace-nowrap cursor-pointer ${
                  active
                    ? 'bg-[#71899B] text-[#141E2B] border border-[#B2C1C5]/80 font-semibold'
                    : 'text-[#B2C1C5] hover:text-[#E8E9E2] hover:bg-[#405B72]/50 border border-transparent'
                }`}
              >
                {label}
              </button>
            );
          })}
        </div>
        <div className="grid grid-cols-5 gap-1 p-1 bg-[#141E2B] border border-[#405B72] rounded-md">
          {(
            [
              ['mobile-base', 'Mob'],
              ['mobile-lidar', 'LiDAR'],
              ['mobile-nav', 'Nav/A*'],
              ['mobile-ekf', 'EKF'],
              ['mobile-manip', 'MobArm'],
            ] as Array<[InspectorTab, string]>
          ).map(([tabId, label]) => {
            const active = activeInspectorTab === tabId;
            return (
              <button
                key={tabId}
                type="button"
                onClick={() => setActiveInspectorTab(tabId)}
                className={`px-0.5 py-1 text-[9px] font-medium rounded transition-colors whitespace-nowrap cursor-pointer ${
                  active
                    ? 'bg-[#71899B] text-[#141E2B] border border-[#B2C1C5]/80 font-semibold'
                    : 'text-[#B2C1C5] hover:text-[#E8E9E2] hover:bg-[#405B72]/50 border border-transparent'
                }`}
              >
                {label}
              </button>
            );
          })}
        </div>
        <div className="grid grid-cols-5 gap-1 p-1 bg-[#141E2B] border border-[#405B72] rounded-md">
          {(
            [
              ['vision-cam', 'Cam'],
              ['vision-cv', 'CV/Pose'],
              ['vision-servo', 'Servo'],
              ['vision-bt', 'BT'],
              ['vision-mission', 'Mission'],
            ] as Array<[InspectorTab, string]>
          ).map(([tabId, label]) => {
            const active = activeInspectorTab === tabId;
            return (
              <button
                key={tabId}
                type="button"
                onClick={() => setActiveInspectorTab(tabId)}
                className={`px-0.5 py-1 text-[9px] font-medium rounded transition-colors whitespace-nowrap cursor-pointer ${
                  active
                    ? 'bg-[#71899B] text-[#141E2B] border border-[#B2C1C5]/80 font-semibold'
                    : 'text-[#B2C1C5] hover:text-[#E8E9E2] hover:bg-[#405B72]/50 border border-transparent'
                }`}
              >
                {label}
              </button>
            );
          })}
        </div>
      </div>

      <div className="flex-1 overflow-y-auto px-3.5 py-3.5 space-y-3.5">
        {activeInspectorTab === 'ik' && <IKLabPanel />}
        {activeInspectorTab === 'cartesian' && <CartesianLabPanel />}
        {activeInspectorTab === 'jacobian' && <JacobianLabPanel />}
        {activeInspectorTab === 'workspace' && <WorkspaceLabPanel />}
        {activeInspectorTab === 'dynamics' && <DynamicsLabPanel />}
        {activeInspectorTab === 'trajectory' && <TrajectoryLabPanel />}
        {activeInspectorTab === 'control' && <MotionControlLabPanel />}
        {activeInspectorTab === 'collision' && <CollisionLabPanel />}
        {activeInspectorTab === 'multi-robot' && <MultiRobotLabPanel />}
        {activeInspectorTab === 'grasp' && <GraspLabPanel />}
        {activeInspectorTab === 'calibration' && <CalibrationLabPanel />}
        {activeInspectorTab === 'impedance' && <ImpedanceControlPanel />}
        {activeInspectorTab === 'sensors' && <SensorsLabPanel />}
        {activeInspectorTab === 'planners' && <SamplingPlannerPanel />}
        {activeInspectorTab === 'mobile-base' && <MobileRobotLabPanel />}
        {activeInspectorTab === 'mobile-lidar' && <LidarMappingLabPanel />}
        {activeInspectorTab === 'mobile-nav' && <MobileNavPlanningPanel />}
        {activeInspectorTab === 'mobile-ekf' && <MobileLocalizationPanel />}
        {activeInspectorTab === 'mobile-manip' && <MobileManipulationPanel />}
        {activeInspectorTab === 'vision-cam' && <CameraLabPanel />}
        {activeInspectorTab === 'vision-cv' && <VisionPosePanel />}
        {activeInspectorTab === 'vision-servo' && <VisualServoPanel />}
        {activeInspectorTab === 'vision-bt' && <TaskPlannerPanel />}
        {activeInspectorTab === 'vision-mission' && <AssemblyMissionPanel />}
        {activeInspectorTab === 'inspector' && (
          <>
        {/* ======================== A. END-EFFECTOR POSITION & ORIENTATION ======================== */}
        <section>
          <SectionHeader
            title={isDirectMode ? 'Direct Transform Pose' : 'End-Effector Pose'}
            meta={isDirectMode ? 'Direct {M}' : `Frame {${dhRows.length}}`}
            open={poseOpen}
            onToggle={() => setPoseOpen((v) => !v)}
          />
          {poseOpen && (
            <div className="mt-2 grid grid-cols-2 gap-2">
              <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1 font-mono tabular-nums text-[11px]">
                <div className="text-[10px] text-slate-400 mb-1">Position (m)</div>
                <div className="flex justify-between">
                  <span className="text-red-400">X</span>
                  <span className="text-slate-100">{fmt(eePos[0], 4)}</span>
                </div>
                <div className="flex justify-between">
                  <span className="text-emerald-400">Y</span>
                  <span className="text-slate-100">{fmt(eePos[1], 4)}</span>
                </div>
                <div className="flex justify-between">
                  <span className="text-blue-400">Z</span>
                  <span className="text-slate-100">{fmt(eePos[2], 4)}</span>
                </div>
              </div>

              <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1 font-mono tabular-nums text-[11px]">
                <div className="text-[10px] text-slate-500 mb-1">Orientation RPY</div>
                {eeRPY ? (
                  <>
                    <div className="flex justify-between">
                      <span className="text-slate-400">Roll</span>
                      <span className="text-slate-100">{(eeRPY.roll * RAD2DEG).toFixed(1)}°</span>
                    </div>
                    <div className="flex justify-between">
                      <span className="text-slate-400">Pitch</span>
                      <span className="text-slate-100">{(eeRPY.pitch * RAD2DEG).toFixed(1)}°</span>
                    </div>
                    <div className="flex justify-between">
                      <span className="text-slate-400">Yaw</span>
                      <span className="text-slate-100">{(eeRPY.yaw * RAD2DEG).toFixed(1)}°</span>
                    </div>
                  </>
                ) : (
                  <div className="text-[10px] text-rose-400 leading-snug pt-1">
                    Invalid SE(3): orientation undefined
                  </div>
                )}
              </div>
            </div>
          )}
        </section>

        <div className="border-t border-slate-800/80" />

        {/* ======================== B. TRANSFORMATION MATRIX & DIRECT MODE ======================== */}
        <section>
          <SectionHeader
            title="Transformation Matrix"
            meta={matrixLabel}
            open={matrixOpen}
            onToggle={() => setMatrixOpen((v) => !v)}
          />

          {matrixOpen && (
            <div className="mt-2.5 space-y-2.5">
              {/* Mode Toggle */}
              <div className="grid grid-cols-2 gap-1 p-1 bg-[#141E2B] border border-[#405B72] rounded-md">
                <button
                  type="button"
                  onClick={() => setTransformMode('robot')}
                  className={`px-2 py-1 text-[11px] font-medium rounded transition-colors whitespace-nowrap cursor-pointer ${
                    transformMode === 'robot'
                      ? 'bg-[#71899B] text-[#141E2B] border border-[#B2C1C5]/80 font-semibold'
                      : 'text-[#B2C1C5] hover:text-[#E8E9E2] border border-transparent'
                  }`}
                >
                  Robot Mode
                </button>
                <button
                  type="button"
                  onClick={() => setTransformMode('direct-matrix')}
                  className={`px-2 py-1 text-[11px] font-medium rounded transition-colors whitespace-nowrap cursor-pointer ${
                    transformMode === 'direct-matrix'
                      ? 'bg-[#71899B] text-[#141E2B] border border-[#B2C1C5]/80 font-semibold'
                      : 'text-[#B2C1C5] hover:text-[#E8E9E2] border border-transparent'
                  }`}
                >
                  Direct Matrix
                </button>
              </div>

              {/* Frame Selector Dropdown (Robot Mode) */}
              {transformMode === 'robot' && (
                <div className="flex items-center gap-1.5">
                  <select
                    aria-label="Select frame transformation"
                    value={matrixViewSelection}
                    onChange={(e) => setMatrixViewSelection(e.target.value as MatrixViewSelection)}
                    className="flex-1 bg-[#141E2B] border border-[#71899B]/50 focus:border-[#E8E9E2] rounded px-2 py-1.5 text-[11px] font-mono text-[#E8E9E2] focus:outline-none"
                  >
                    <option value="ee">End-Effector (Base → Frame {dhRows.length})</option>
                    {dhRows.map((row, idx) => (
                      <option key={row.id} value={`frame-${idx + 1}`}>
                        Base → Joint {idx + 1} (T₀{idx + 1})
                      </option>
                    ))}
                    <option value="selected-local">
                      Selected Joint Local (A{Math.max(1, safeFrameIdx)})
                    </option>
                  </select>
                </div>
              )}

              {/* 4x4 Matrix Display or Editable Grid */}
              {transformMode === 'robot' ? (
                <>
                  <ReadOnlyMatrix4
                    M={displayedMatrix}
                    selectedCell={selectedCell}
                    onSelectCell={(r, c) => setSelectedCell([r, c])}
                  />
                  {selectedCell && (
                    <div className="px-2 py-1.5 rounded bg-[#141E2B] border border-slate-800/80 text-[10px] text-slate-300 leading-snug">
                      <span className="font-mono text-[#E8E9E2] font-semibold mr-1">
                        T[{selectedCell[0] + 1},{selectedCell[1] + 1}] ={' '}
                        {fmt(displayedMatrix[selectedCell[0]][selectedCell[1]], 4)}
                      </span>
                      · {CELL_MEANINGS[selectedCell[0]][selectedCell[1]]}
                    </div>
                  )}
                </>
              ) : (
                <div className="space-y-2">
                  <div className="grid grid-cols-4 gap-1 p-1.5 bg-[#141E2B] border border-[#71899B]/60 rounded-md">
                    {directMatrix.map((row, r) =>
                      row.map((val, c) => (
                        <MatrixCellInput
                          key={`${r}-${c}`}
                          value={val}
                          row={r}
                          col={c}
                          isBottomRow={r === 3}
                          isPositionCol={c === 3 && r < 3}
                          isSelected={
                            selectedCell !== null && selectedCell[0] === r && selectedCell[1] === c
                          }
                          inputRef={(el) => {
                            cellRefs.current[r][c] = el;
                          }}
                          onSelect={() => setSelectedCell([r, c])}
                          onNavigate={(nr, nc) => {
                            setSelectedCell([nr, nc]);
                            cellRefs.current[nr]?.[nc]?.focus();
                          }}
                          onChange={(v) => setDirectMatrixCell(r, c, v)}
                        />
                      ))
                    )}
                  </div>
                  {selectedCell && (
                    <div className="px-2 py-1.5 rounded bg-[#141E2B] border border-[#71899B]/50 text-[10px] text-slate-300 leading-snug">
                      <span className="font-mono text-[#E8E9E2] font-semibold mr-1">
                        M[{selectedCell[0] + 1},{selectedCell[1] + 1}] ={' '}
                        {fmt(directMatrix[selectedCell[0]][selectedCell[1]], 4)}
                      </span>
                      · {CELL_MEANINGS[selectedCell[0]][selectedCell[1]]}
                    </div>
                  )}

                  <div className="flex flex-wrap gap-1">
                    <button
                      type="button"
                      onClick={resetDirectMatrixIdentity}
                      className="px-2 py-1 text-[10px] text-[#E8E9E2] bg-[#405B72] hover:bg-[#71899B]/55 border border-[#71899B]/60 rounded cursor-pointer"
                    >
                      Identity
                    </button>
                    <button
                      type="button"
                      onClick={syncDirectMatrixFromFK}
                      className="px-2 py-1 text-[10px] text-[#E8E9E2] bg-[#405B72] hover:bg-[#71899B]/55 border border-[#71899B]/60 rounded cursor-pointer"
                    >
                      From Robot
                    </button>
                    <button
                      type="button"
                      onClick={perturbDirectMatrixShear}
                      className="px-2 py-1 text-[10px] text-amber-200 bg-[#405B72] hover:bg-amber-950/50 border border-amber-500/45 rounded cursor-pointer"
                    >
                      Test Shear
                    </button>
                    {!se3Validation.isValidSE3 && (
                      <button
                        type="button"
                        onClick={projectDirectMatrixToSE3}
                        className="flex items-center gap-1 px-2 py-1 text-[10px] font-medium text-[#E8E9E2] bg-[#405B72] hover:bg-[#71899B]/60 border border-[#B2C1C5]/60 rounded cursor-pointer"
                      >
                        <RefreshCw className="w-2.5 h-2.5" />
                        <span>Project SE(3)</span>
                      </button>
                    )}
                    <button
                      type="button"
                      onClick={() => applyDirectMatrixViaIK()}
                      className="flex items-center gap-1 px-2 py-1 text-[10px] font-semibold text-[#141E2B] bg-[#71899B] hover:bg-[#B2C1C5] rounded cursor-pointer"
                    >
                      <Crosshair className="w-2.5 h-2.5" />
                      <span>Solve IK</span>
                    </button>
                  </div>
                </div>
              )}

              {/* Copy & Inverse actions + SE(3) Rigid Validation Strip */}
              <div className="flex items-center justify-between gap-2">
                <div className="flex items-center gap-1.5 text-[11px] min-w-0">
                  {se3Validation.isValidSE3 ? (
                    <>
                      <CheckCircle2 className="w-3.5 h-3.5 text-emerald-400 shrink-0" />
                      <span className="text-emerald-300 truncate">
                        Valid SE(3) · det {fmt(se3Validation.determinant, 2)}
                      </span>
                    </>
                  ) : (
                    <>
                      <AlertTriangle className="w-3.5 h-3.5 text-rose-400 shrink-0" />
                      <span className="text-rose-300 font-medium truncate">
                        Invalid Rigid Transform
                      </span>
                    </>
                  )}
                </div>

                <div className="flex items-center gap-1 shrink-0">
                  <button
                    type="button"
                    onClick={handleCopyMatrix}
                    className="flex items-center gap-1 px-2 py-1 text-[10px] text-[#E8E9E2] bg-[#405B72] hover:bg-[#71899B]/55 border border-[#71899B]/60 rounded cursor-pointer"
                  >
                    {copied ? <Check className="w-2.5 h-2.5 text-emerald-400" /> : <Copy className="w-2.5 h-2.5" />}
                    <span>{copied ? 'Copied' : 'Copy'}</span>
                  </button>
                  <button
                    type="button"
                    onClick={() => setShowInverse((v) => !v)}
                    className={`px-2 py-1 text-[10px] font-mono rounded border cursor-pointer ${
                      showInverse
                        ? 'bg-[#71899B] text-[#141E2B] border-[#B2C1C5] font-semibold'
                        : 'text-[#E8E9E2] bg-[#405B72] hover:bg-[#71899B]/55 border-[#71899B]/60'
                    }`}
                  >
                    T⁻¹
                  </button>
                </div>
              </div>

              {/* Detailed rigid-transform violation diagnostics (never silently altered) */}
              {!se3Validation.isValidSE3 && (
                <div className="p-2.5 rounded-md bg-rose-950/35 border border-rose-500/45 space-y-1.5">
                  <div className="grid grid-cols-3 gap-1 text-[10px] font-mono tabular-nums">
                    <div>
                      <span className="text-slate-400 block">det(R)</span>
                      <span className="text-rose-300">{fmt(se3Validation.determinant, 3)}</span>
                    </div>
                    <div>
                      <span className="text-slate-400 block">‖RᵀR−I‖</span>
                      <span className="text-rose-300">
                        {Number.isFinite(se3Validation.orthogonalityError)
                          ? se3Validation.orthogonalityError.toExponential(1)
                          : 'NaN'}
                      </span>
                    </div>
                    <div>
                      <span className="text-slate-400 block">Row 4</span>
                      <span className="text-rose-300">
                        {Number.isFinite(se3Validation.bottomRowError)
                          ? se3Validation.bottomRowError.toExponential(1)
                          : 'NaN'}
                      </span>
                    </div>
                  </div>
                  <ul className="text-[10px] text-rose-200 space-y-0.5 leading-snug">
                    {se3Validation.issues.map((issue, idx) => (
                      <li key={idx}>• {issue}</li>
                    ))}
                  </ul>
                </div>
              )}

              {showInverse && (
                <div className="pt-1">
                  {inverseMatrix ? (
                    <ReadOnlyMatrix4 M={inverseMatrix} title="Inverse Matrix T⁻¹" />
                  ) : (
                    <div className="p-2 rounded bg-rose-950/35 border border-rose-500/40 text-[11px] text-rose-200">
                      Singular matrix (det ≈ 0) — inverse does not exist.
                    </div>
                  )}
                </div>
              )}
            </div>
          )}
        </section>

        <div className="border-t border-slate-800/80" />

        {/* ======================== C. VISUALIZATION CONTROLS (REAL 3D SWITCHES) ======================== */}
        <section>
          <SectionHeader
            title="Visualization Controls"
            meta={showAxis ? 'Axes On' : 'Axes Off'}
            open={vizOpen}
            onToggle={() => setVizOpen((v) => !v)}
          />

          {vizOpen && (
            <div className="mt-2 p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 divide-y divide-slate-800/60">
              <div className="pb-1">
                <ToggleRow
                  label="Enable to show Axis"
                  checked={showAxis}
                  onChange={setShowAxis}
                  accent="cyan"
                />
                <ToggleRow
                  label="Show world coordinate frame"
                  checked={showWorldFrame}
                  onChange={setShowWorldFrame}
                  disabled={!showAxis}
                  indent
                />
                <ToggleRow
                  label="Show individual joint frames"
                  checked={showJointFrames}
                  onChange={setShowJointFrames}
                  disabled={!showAxis}
                  indent
                />
                <ToggleRow
                  label="Show end-effector frame"
                  checked={showEEFrame}
                  onChange={setShowEEFrame}
                  disabled={!showAxis}
                  indent
                />
              </div>

              <div className="pt-1">
                <ToggleRow
                  label="Show ground grid"
                  checked={showGroundGrid}
                  onChange={setShowGroundGrid}
                />
                <ToggleRow
                  label="Show joint labels"
                  checked={showLabels}
                  onChange={setShowLabels}
                />
                <ToggleRow
                  label="Show workspace"
                  checked={showWorkspace}
                  onChange={setShowWorkspace}
                />
                <ToggleRow
                  label="Show trajectory"
                  checked={showTrail}
                  onChange={setShowTrail}
                />
                <ToggleRow
                  label="Show desired vs FK path"
                  checked={showDesiredVsActualPath}
                  onChange={setShowDesiredVsActualPath}
                />
                <ToggleRow
                  label="Show EE velocity & angular twist"
                  checked={showEEVelocityVectors}
                  onChange={setShowEEVelocityVectors}
                  accent="cyan"
                />
                <ToggleRow
                  label="Show singularity halo"
                  checked={showSingularityIndicator}
                  onChange={setShowSingularityIndicator}
                  accent="amber"
                />
                <ToggleRow
                  label="Show link centers of mass"
                  checked={showComMarkers}
                  onChange={setShowComMarkers}
                  accent="amber"
                />
                <ToggleRow
                  label="Show joint torque indicators"
                  checked={showTorqueIndicators}
                  onChange={setShowTorqueIndicators}
                />
                <ToggleRow
                  label="Show collision proxies"
                  checked={showCollisionProxies}
                  onChange={setShowCollisionProxies}
                />
                <ToggleRow
                  label="Show environment obstacles"
                  checked={showObstacles}
                  onChange={setShowObstacles}
                  accent="amber"
                />
              </div>
            </div>
          )}
        </section>

        <div className="border-t border-slate-800/80" />

        {/* ======================== D. MATRIX CALCULATION & MULTIPLICATION ======================== */}
        <section>
          <SectionHeader
            title="Matrix Calculation"
            meta={`T₀${dhRows.length} Chain`}
            open={calcOpen}
            onToggle={() => setCalcOpen((v) => !v)}
          />

          {calcOpen && (
            <div className="mt-2.5 space-y-3">
              <EquationBlock
                compact
                variant="matrix"
                title="Forward Kinematics Chain"
                math={String.raw`T_0^{${dhRows.length}} = ${dhRows
                  .map((_, i) => `T_${i}^{${i + 1}}`)
                  .join(' \\, ')}`}
                notation={[
                  { symbol: String.raw`T_{i-1}^{i}`, meaning: 'Standard DH link transform from frame i-1 to i', unit: 'SE(3)' },
                  { symbol: String.raw`T_0^{${dhRows.length}}`, meaning: 'End-effector pose expressed in base frame {0}', unit: 'SE(3)' },
                ]}
              />

              {/* Step-by-step link transforms */}
              <div className="space-y-2.5">
                {fk.linkTransforms.map((A, idx) => (
                  <ReadOnlyMatrix4
                    key={idx}
                    M={A}
                    title={`Step ${idx + 1}: T_${idx}_${idx + 1} (Link ${idx + 1} DH Matrix)`}
                  />
                ))}
              </div>

              {/* Interactive A x B multiplier */}
              <div className="pt-2 border-t border-slate-800/80 space-y-2">
                <div className="text-[11px] font-medium text-slate-300">
                  Interactive Product (M₁ × M₂)
                </div>
                <div className="grid grid-cols-[1fr_auto_1fr] items-center gap-1.5">
                  <select
                    aria-label="Left matrix operand"
                    value={safeLeftKey}
                    onChange={(e) => setMulLeftKey(e.target.value)}
                    className="bg-[#141E2B] border border-[#71899B]/50 rounded px-1.5 py-1 text-[11px] font-mono text-[#E8E9E2] focus:outline-none focus:border-[#E8E9E2]"
                  >
                    {Object.entries(matrixPool).map(([k, v]) => (
                      <option key={k} value={k}>
                        {v.label}
                      </option>
                    ))}
                  </select>
                  <span className="font-mono text-xs text-[#B2C1C5]">×</span>
                  <select
                    aria-label="Right matrix operand"
                    value={safeRightKey}
                    onChange={(e) => setMulRightKey(e.target.value)}
                    className="bg-[#141E2B] border border-[#71899B]/50 rounded px-1.5 py-1 text-[11px] font-mono text-[#E8E9E2] focus:outline-none focus:border-[#E8E9E2]"
                  >
                    {Object.entries(matrixPool).map(([k, v]) => (
                      <option key={k} value={k}>
                        {v.label}
                      </option>
                    ))}
                  </select>
                </div>
                <ReadOnlyMatrix4 M={productMatrix} />
              </div>

              <div className="text-[10px] font-mono tabular-nums text-slate-400">
                Axis-Angle: θ = {(eeAxisAngle.angle * RAD2DEG).toFixed(1)}°, k̂ = [
                {eeAxisAngle.axis.map((v) => v.toFixed(2)).join(', ')}]
              </div>
            </div>
          )}
        </section>

        <div className="border-t border-slate-800/80" />

        {/* ======================== E. CONCEPT GUIDE ======================== */}
        <section>
          <SectionHeader
            title="Kinematics Guide"
            meta="DH · SE(3)"
            open={guideSectionOpen}
            onToggle={() => setGuideSectionOpen(!guideSectionOpen)}
          />

          {guideSectionOpen && (
            <div className="mt-2.5 space-y-2.5 text-[11px] text-slate-300 leading-relaxed">
              <div className="p-2.5 rounded bg-[#141E2B] border border-slate-800/80 space-y-1.5">
                <div className="font-semibold text-[#E8E9E2]">Revolute (R) vs Prismatic (P)</div>
                <p>
                  Revolute joints rotate about <MathTex math="z_{i-1}" /> by{' '}
                  <MathTex math="\theta_i" />. Prismatic joints translate linearly along{' '}
                  <MathTex math="z_{i-1}" /> by <MathTex math="d_i" />.
                </p>
                <div className="flex gap-1.5 pt-0.5">
                  <button
                    type="button"
                    onClick={() => {
                      if (robotId !== 'planar-2r') selectRobot('planar-2r');
                      const cur = useLabStore.getState().q[0] ?? 0;
                      setJointValue(0, cur + 25 * DEG2RAD > 2.7 ? -0.4 : cur + 25 * DEG2RAD);
                    }}
                    className="px-2 py-1 text-[10px] text-[#E8E9E2] bg-[#405B72] hover:bg-[#71899B]/55 border border-[#71899B]/60 rounded cursor-pointer"
                  >
                    Rotate θ₁ +25°
                  </button>
                  <button
                    type="button"
                    onClick={() => selectRobot('rrp-spherical', [35 * DEG2RAD, 55 * DEG2RAD, 0.62])}
                    className="px-2 py-1 text-[10px] text-[#E8E9E2] bg-[#405B72] hover:bg-[#71899B]/55 border border-[#71899B]/60 rounded cursor-pointer"
                  >
                    Demo Prismatic (RRP)
                  </button>
                </div>
              </div>

              <div className="p-2.5 rounded bg-[#141E2B] border border-slate-800/80 space-y-1">
                <div className="font-semibold text-slate-100">Standard DH Convention</div>
                <div className="overflow-x-auto">
                  <MathTex
                    display
                    math={String.raw`A_i = R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i)`}
                  />
                </div>
                <p className="text-slate-400">
                  <span className="text-red-400 font-mono">X</span> Red ·{' '}
                  <span className="text-emerald-400 font-mono">Y</span> Green ·{' '}
                  <span className="text-blue-400 font-mono">Z</span> Blue follow the right-hand rule.
                </p>
              </div>

              <div className="p-2.5 rounded bg-[#141E2B] border border-slate-800/80 space-y-1.5">
                <div className="font-semibold text-slate-100">Rigid Transforms SE(3)</div>
                <p>
                  Valid rigid transforms require <MathTex math="R^T R = I" />,{' '}
                  <MathTex math="\det(R) = +1" />, and bottom row <MathTex math="[0,0,0,1]" />.
                </p>
                <button
                  type="button"
                  onClick={() => {
                    setMatrixOpen(true);
                    perturbDirectMatrixShear();
                  }}
                  className="px-2 py-1 text-[10px] text-amber-200 bg-[#405B72] hover:bg-amber-950/50 border border-amber-500/45 rounded cursor-pointer"
                >
                  Test Non-Rigid Shear in 3D
                </button>
              </div>
            </div>
          )}
        </section>
          </>
        )}
      </div>
    </aside>
  );
}
