import { useMemo, useState } from 'react';
import { ExternalLink } from 'lucide-react';
import type { VisualizerKind } from '../academy/types';
import { computeForwardKinematics } from '../math/dh';
import { evaluateManipulatorDynamics, getDefaultInertialParams } from '../math/dynamics';
import {
  analyzeJacobian,
  computeGeometricJacobian,
  mapJointVelocities,
  solveAllInverseKinematics,
} from '../math/kinematics';
import {
  cleanZero,
  DEG2RAD,
  mat4Multiply,
  mat4RotX,
  mat4RotY,
  mat4RotZ,
  mat4Trans,
  RAD2DEG,
  validateSE3,
} from '../math/matrix';
import { ROBOT_PRESETS, type RobotId } from '../math/robots';
import {
  cubicTrajectory,
  quinticTrajectory,
  trapezoidalTrajectory,
} from '../math/trajectory';
import { MILESTONE_ROBOT_IDS, useLabStore } from '../store/useLabStore';

function fmt(n: number, digits = 3): string {
  if (!Number.isFinite(n)) return 'NaN';
  return cleanZero(n, 1e-8).toFixed(digits);
}

function TransformVisualizer() {
  const [tx, setTx] = useState(0.4);
  const [ty, setTy] = useState(0.25);
  const [tz, setTz] = useState(0.0);
  const [axis, setAxis] = useState<'X' | 'Y' | 'Z'>('Z');
  const [angleDeg, setAngleDeg] = useState(45);
  const [order, setOrder] = useState<'local' | 'global'>('local');

  const { T, val } = useMemo(() => {
    const Ttrans = mat4Trans(tx, ty, tz);
    const rad = angleDeg * DEG2RAD;
    const Trot = axis === 'X' ? mat4RotX(rad) : axis === 'Y' ? mat4RotY(rad) : mat4RotZ(rad);
    const composed = order === 'local' ? mat4Multiply(Ttrans, Trot) : mat4Multiply(Trot, Ttrans);
    return { T: composed, val: validateSE3(composed) };
  }, [tx, ty, tz, axis, angleDeg, order]);

  // 2D XY projection of transformed frame vs World {0}
  const ox = 110 + T[0][3] * 60;
  const oy = 90 - T[1][3] * 60;
  const xx = ox + T[0][0] * 34;
  const xy = oy - T[1][0] * 34;
  const yx = ox + T[0][1] * 34;
  const yy = oy - T[1][1] * 34;

  return (
    <div className="p-3 rounded-lg bg-[#141E2B] border border-slate-800 space-y-3">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <span className="text-xs font-semibold text-[#E8E9E2]">
          Interactive Visualizer · SE(3) Rigid Composition
        </span>
        <div className="flex items-center gap-1 text-[10px]">
          <button
            type="button"
            onClick={() => setOrder('local')}
            className={`px-2 py-0.5 rounded border cursor-pointer ${
              order === 'local'
                ? 'bg-[#71899B]/30 text-[#E8E9E2] border-[#71899B]'
                : 'bg-[#26394D] text-slate-400 border-slate-800'
            }`}
          >
            Local: Trans · Rot
          </button>
          <button
            type="button"
            onClick={() => setOrder('global')}
            className={`px-2 py-0.5 rounded border cursor-pointer ${
              order === 'global'
                ? 'bg-amber-500/20 text-amber-200 border-amber-500/45'
                : 'bg-[#26394D] text-slate-400 border-slate-800'
            }`}
          >
            Global: Rot · Trans
          </button>
        </div>
      </div>

      <div className="grid grid-cols-1 md:grid-cols-2 gap-3">
        <div className="space-y-2 text-[11px]">
          <div className="grid grid-cols-3 gap-2">
            {(
              [
                ['tx (m)', tx, setTx],
                ['ty (m)', ty, setTy],
                ['tz (m)', tz, setTz],
              ] as Array<[string, number, (v: number) => void]>
            ).map(([lbl, valNum, setter]) => (
              <label key={lbl} className="block">
                <span className="text-[10px] font-mono text-slate-400">{lbl}</span>
                <input
                  type="number"
                  step={0.05}
                  value={valNum}
                  onChange={(e) => {
                    const n = Number(e.target.value);
                    if (Number.isFinite(n)) setter(n);
                  }}
                  className="w-full px-1.5 py-1 font-mono text-[11px] bg-[#26394D] border border-slate-700 rounded text-slate-100"
                />
              </label>
            ))}
          </div>

          <div className="flex items-center gap-2">
            <span className="text-[10px] text-slate-400">Axis:</span>
            {(['X', 'Y', 'Z'] as const).map((ax) => (
              <button
                key={ax}
                type="button"
                onClick={() => setAxis(ax)}
                className={`px-2 py-0.5 text-[10px] font-mono rounded border cursor-pointer ${
                  axis === ax
                    ? 'bg-[#71899B]/30 text-[#E8E9E2] border-[#71899B]'
                    : 'bg-[#26394D] text-slate-400 border-slate-800'
                }`}
              >
                Rot_{ax}
              </button>
            ))}
            <span className="ml-auto font-mono text-amber-300">{angleDeg}°</span>
          </div>
          <input
            type="range"
            min={-180}
            max={180}
            step={5}
            value={angleDeg}
            onChange={(e) => setAngleDeg(Number(e.target.value))}
            className="eng-slider"
          />

          {/* 2D Frame SVG Preview */}
          <svg viewBox="0 0 220 150" className="w-full h-32 rounded bg-[#141E2B] border border-slate-800">
            <line x1="110" y1="90" x2="144" y2="90" stroke="#EF4444" strokeOpacity="0.4" strokeWidth="1.5" />
            <line x1="110" y1="90" x2="110" y2="56" stroke="#10B981" strokeOpacity="0.4" strokeWidth="1.5" />
            <text x="114" y="102" fontSize="9" fill="#B2C1C5" fontFamily="monospace">{'{0}'}</text>
            <line x1={ox} y1={oy} x2={xx} y2={xy} stroke="#EF4444" strokeWidth="2.2" />
            <line x1={ox} y1={oy} x2={yx} y2={yy} stroke="#10B981" strokeWidth="2.2" />
            <circle cx={ox} cy={oy} r="3.2" fill="#22D3EE" />
            <text x={ox + 5} y={oy - 5} fontSize="9" fill="#22D3EE" fontFamily="monospace">{'{B}'}</text>
          </svg>
        </div>

        <div className="space-y-2">
          <div className="text-[10px] font-mono text-emerald-300">
            {val.classification} · det(R) = {fmt(val.determinant, 2)}
          </div>
          <div className="grid grid-cols-4 gap-1 p-2 rounded bg-[#26394D] border border-slate-800 font-mono tabular-nums text-[11px]">
            {T.flatMap((row, r) =>
              row.map((cell, c) => (
                <div
                  key={`${r}-${c}`}
                  className={`px-1 py-1 text-right rounded ${
                    c === 3 && r < 3
                      ? 'bg-[#405B72] text-[#E8E9E2]'
                      : r === 3
                      ? 'text-slate-500'
                      : 'bg-[#141E2B] text-slate-200'
                  }`}
                >
                  {fmt(cell, 3)}
                </div>
              ))
            )}
          </div>
          <p className="text-[10px] text-slate-400 leading-relaxed">
            In <strong className="text-slate-200">Local</strong> mode, translation occurs along Frame {'{0}'} and rotation occurs about the translated origin. In <strong className="text-slate-200">Global</strong> mode, rotation about {'{0}'} swings the translation vector!
          </p>
        </div>
      </div>
    </div>
  );
}

function DHVisualizer({ onOpenWorkbench }: { onOpenWorkbench?: () => void }) {
  const [robotId, setRobotId] = useState<RobotId>('planar-2r');
  const [selectedJoint, setSelectedJoint] = useState(0);
  const preset = ROBOT_PRESETS[robotId];
  const [q, setQ] = useState<number[]>(preset.readyPose);

  const selectRobotLocal = (id: RobotId) => {
    setRobotId(id);
    setQ([...ROBOT_PRESETS[id].readyPose]);
    setSelectedJoint(0);
  };

  const fk = useMemo(() => computeForwardKinematics(preset.dh, q), [preset.dh, q]);
  const safeIdx = Math.min(selectedJoint, preset.dh.length - 1);
  const Ai = fk.linkTransforms[safeIdx];
  const T0i = fk.cumulativeTransforms[safeIdx + 1];

  const selectRobotInStore = useLabStore((s) => s.selectRobot);
  const setSelectedFrameIndex = useLabStore((s) => s.setSelectedFrameIndex);

  return (
    <div className="p-3 rounded-lg bg-[#141E2B] border border-slate-800 space-y-3">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <span className="text-xs font-semibold text-[#E8E9E2]">
          Interactive Visualizer · Standard DH Chain &amp; Frames
        </span>
        <div className="flex flex-wrap gap-1">
          {MILESTONE_ROBOT_IDS.map((id) => (
            <button
              key={id}
              type="button"
              onClick={() => selectRobotLocal(id)}
              className={`px-2 py-0.5 text-[10px] rounded border cursor-pointer ${
                robotId === id
                  ? 'bg-[#71899B]/30 text-[#E8E9E2] border-[#71899B]'
                  : 'bg-[#26394D] text-slate-400 border-slate-800'
              }`}
            >
              {ROBOT_PRESETS[id].shortName}
            </button>
          ))}
        </div>
      </div>

      <div className="grid grid-cols-1 md:grid-cols-2 gap-3 text-[11px]">
        <div className="space-y-1.5">
          {preset.dh.map((row, idx) => {
            const isRev = row.jointType === 'R';
            const val = q[idx] ?? row.home;
            return (
              <div
                key={row.id}
                onClick={() => setSelectedJoint(idx)}
                className={`p-2 rounded border cursor-pointer ${
                  safeIdx === idx ? 'bg-[#405B72] border-[#71899B]' : 'bg-[#26394D] border-slate-800'
                }`}
              >
                <div className="flex justify-between text-[10px] font-mono mb-1">
                  <span className="text-slate-200">
                    J{idx + 1} ({row.jointType}) · a={row.a.toFixed(2)}m, α={(row.alpha * RAD2DEG).toFixed(0)}°
                  </span>
                  <span className="text-[#E8E9E2]">
                    {isRev ? `${(val * RAD2DEG).toFixed(1)}°` : `${val.toFixed(3)}m`}
                  </span>
                </div>
                <input
                  type="range"
                  min={row.min}
                  max={row.max}
                  step={isRev ? 0.02 : 0.005}
                  value={val}
                  onChange={(e) => {
                    const next = [...q];
                    next[idx] = Number(e.target.value);
                    setQ(next);
                  }}
                  className={`eng-slider ${isRev ? '' : 'eng-slider-amber'}`}
                />
              </div>
            );
          })}
          {onOpenWorkbench && (
            <button
              type="button"
              onClick={() => {
                selectRobotInStore(robotId, q);
                setSelectedFrameIndex(safeIdx + 1);
                onOpenWorkbench();
              }}
              className="flex items-center gap-1.5 px-2.5 py-1 text-[11px] font-medium text-slate-950 bg-[#71899B] hover:bg-[#B2C1C5] rounded cursor-pointer"
            >
              <ExternalLink className="w-3 h-3" />
              <span>Highlight Frame {'{'}{safeIdx + 1}{'}'} in 3D Workbench</span>
            </button>
          )}
        </div>

        <div className="space-y-2 font-mono text-[10px]">
          <div className="text-slate-300">
            Local Link Transform A{safeIdx + 1} &amp; Cumulative T₀^{safeIdx + 1}
          </div>
          {Ai && (
            <div className="p-2 rounded bg-[#26394D] border border-slate-800 grid grid-cols-4 gap-1 text-right">
              {Ai.flat().map((v, k) => (
                <span key={k} className="text-slate-200">{fmt(v, 3)}</span>
              ))}
            </div>
          )}
          {T0i && (
            <div className="p-2 rounded bg-[#26394D] border border-slate-800 space-y-1">
              <div className="text-[#E8E9E2]">Origin {'{'}{safeIdx + 1}{'}'} in Base {'{0}'}:</div>
              <div>
                x = {fmt(T0i[0][3], 4)} m · y = {fmt(T0i[1][3], 4)} m · z = {fmt(T0i[2][3], 4)} m
              </div>
            </div>
          )}
        </div>
      </div>
    </div>
  );
}

function IKVisualizer() {
  const [robotId, setRobotId] = useState<RobotId>('planar-2r');
  const preset = ROBOT_PRESETS[robotId];
  const initFK = computeForwardKinematics(preset.dh, preset.readyPose);
  const [tx, setTx] = useState(Number(initFK.position[0].toFixed(3)));
  const [ty, setTy] = useState(Number(initFK.position[1].toFixed(3)));
  const [tz, setTz] = useState(Number(initFK.position[2].toFixed(3)));

  const switchRobot = (id: RobotId) => {
    setRobotId(id);
    const fk = computeForwardKinematics(ROBOT_PRESETS[id].dh, ROBOT_PRESETS[id].readyPose);
    setTx(Number(fk.position[0].toFixed(3)));
    setTy(Number(fk.position[1].toFixed(3)));
    setTz(Number(fk.position[2].toFixed(3)));
  };

  const report = useMemo(
    () =>
      solveAllInverseKinematics(
        robotId,
        preset.dh,
        { position: [tx, ty, tz] },
        preset.readyPose
      ),
    [robotId, preset, tx, ty, tz]
  );

  return (
    <div className="p-3 rounded-lg bg-[#141E2B] border border-slate-800 space-y-3">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <span className="text-xs font-semibold text-[#E8E9E2]">
          Interactive Visualizer · Real IK Solver &amp; FK Verification
        </span>
        <div className="flex flex-wrap gap-1">
          {MILESTONE_ROBOT_IDS.map((id) => (
            <button
              key={id}
              type="button"
              onClick={() => switchRobot(id)}
              className={`px-2 py-0.5 text-[10px] rounded border cursor-pointer ${
                robotId === id
                  ? 'bg-[#71899B]/30 text-[#E8E9E2] border-[#71899B]'
                  : 'bg-[#26394D] text-slate-400 border-slate-800'
              }`}
            >
              {ROBOT_PRESETS[id].shortName}
            </button>
          ))}
        </div>
      </div>

      <div className="grid grid-cols-3 gap-2 text-[11px] font-mono">
        {(
          [
            ['Target X (m)', tx, setTx],
            ['Target Y (m)', ty, setTy],
            ['Target Z (m)', tz, setTz],
          ] as Array<[string, number, (v: number) => void]>
        ).map(([lbl, val, setter]) => (
          <label key={lbl}>
            <span className="text-[10px] text-slate-400 block">{lbl}</span>
            <input
              type="number"
              step={0.04}
              value={val}
              onChange={(e) => {
                const n = Number(e.target.value);
                if (Number.isFinite(n)) setter(n);
              }}
              className="w-full px-2 py-1 bg-[#26394D] border border-slate-700 rounded text-slate-100"
            />
          </label>
        ))}
      </div>

      <div className={`p-2 rounded border text-[11px] ${report.reachable ? 'bg-emerald-950/30 border-emerald-500/40 text-emerald-200' : 'bg-rose-950/35 border-rose-500/40 text-rose-200'}`}>
        {report.summary}
      </div>

      <div className="grid grid-cols-1 sm:grid-cols-2 gap-2 max-h-48 overflow-y-auto">
        {report.solutions.map((sol, idx) => (
          <div key={idx} className="p-2 rounded bg-[#26394D] border border-slate-800 text-[10px] font-mono space-y-0.5">
            <div className="flex justify-between">
              <span className="text-slate-200 font-sans font-medium">{sol.branchLabel}</span>
              <span className={sol.success ? 'text-emerald-300' : 'text-rose-300'}>
                {sol.fkVerified && sol.withinLimits ? 'Verified' : !sol.withinLimits ? 'Limit Exceeded' : 'Failed'}
              </span>
            </div>
            <div className="text-slate-400">pos err: {(sol.positionError * 1000).toFixed(2)} mm</div>
            <div className="text-[#E8E9E2] break-words">
              q = [{sol.q.map((v, j) => preset.dh[j].jointType === 'R' ? `${(v * RAD2DEG).toFixed(1)}°` : `${v.toFixed(3)}m`).join(', ')}]
            </div>
          </div>
        ))}
      </div>
    </div>
  );
}

function JacobianVisualizer() {
  const [robotId, setRobotId] = useState<RobotId>('planar-2r');
  const preset = ROBOT_PRESETS[robotId];
  const [q, setQ] = useState<number[]>(preset.readyPose);
  const [qDot, setQDot] = useState<number[]>(preset.dh.map(() => 0.5));
  const [highlightCol, setHighlightCol] = useState(0);

  const switchRobot = (id: RobotId) => {
    setRobotId(id);
    setQ([...ROBOT_PRESETS[id].readyPose]);
    setQDot(ROBOT_PRESETS[id].dh.map(() => 0.5));
    setHighlightCol(0);
  };

  const J = useMemo(() => computeGeometricJacobian(preset.dh, q), [preset.dh, q]);
  const twist = useMemo(() => mapJointVelocities(J, qDot), [J, qDot]);
  const analysis = useMemo(() => analyzeJacobian(preset.dh, q, robotId), [preset.dh, q, robotId]);
  const safeCol = Math.min(highlightCol, preset.dh.length - 1);

  return (
    <div className="p-3 rounded-lg bg-[#141E2B] border border-slate-800 space-y-3">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <span className="text-xs font-semibold text-[#E8E9E2]">
          Interactive Visualizer · 6×{preset.dof} Geometric Jacobian &amp; Singularity
        </span>
        <div className="flex flex-wrap gap-1">
          {MILESTONE_ROBOT_IDS.map((id) => (
            <button
              key={id}
              type="button"
              onClick={() => switchRobot(id)}
              className={`px-2 py-0.5 text-[10px] rounded border cursor-pointer ${
                robotId === id
                  ? 'bg-[#71899B]/30 text-[#E8E9E2] border-[#71899B]'
                  : 'bg-[#26394D] text-slate-400 border-slate-800'
              }`}
            >
              {ROBOT_PRESETS[id].shortName}
            </button>
          ))}
        </div>
      </div>

      <div className="grid grid-cols-1 md:grid-cols-2 gap-3 text-[10px] font-mono">
        <div className="space-y-1.5">
          {preset.dh.map((row, idx) => (
            <div key={row.id} className="p-1.5 rounded bg-[#26394D] border border-slate-800">
              <div className="flex justify-between text-slate-300">
                <span>J{idx + 1} ({row.jointType})</span>
                <span>q̇={qDot[idx]?.toFixed(2)} {row.jointType === 'R' ? 'rad/s' : 'm/s'}</span>
              </div>
              <input
                type="range"
                min={-2}
                max={2}
                step={0.1}
                value={qDot[idx] ?? 0}
                onChange={(e) => {
                  const next = [...qDot];
                  next[idx] = Number(e.target.value);
                  setQDot(next);
                }}
                className="eng-slider"
              />
            </div>
          ))}
          <div className="p-2 rounded bg-[#26394D] border border-slate-800 space-y-0.5">
            <div className="text-[#E8E9E2]">v = [{twist.linear.map((v) => fmt(v, 3)).join(', ')}] m/s</div>
            <div className="text-amber-300">ω = [{twist.angular.map((v) => fmt(v, 3)).join(', ')}] rad/s</div>
            <div className="text-slate-300">Status: {analysis.status} · Rank {analysis.rank}/{analysis.maxRank} · κ = {fmt(analysis.conditionNumber, 2)}</div>
          </div>
        </div>

        <div className="overflow-x-auto p-2 rounded bg-[#26394D] border border-slate-800">
          <table className="w-full text-right border-collapse">
            <thead>
              <tr className="border-b border-slate-800 text-slate-400">
                <th className="text-left py-0.5">Row</th>
                {preset.dh.map((r, c) => (
                  <th key={r.id} className="py-0.5">
                    <button
                      type="button"
                      onClick={() => setHighlightCol(c)}
                      className={`px-1 rounded cursor-pointer ${safeCol === c ? 'bg-[#71899B]/30 text-[#E8E9E2]' : ''}`}
                    >
                      J{c + 1}({r.jointType})
                    </button>
                  </th>
                ))}
              </tr>
            </thead>
            <tbody>
              {['vx', 'vy', 'vz', 'ωx', 'ωy', 'ωz'].map((lbl, r) => (
                <tr key={lbl} className={r === 3 ? 'border-t border-slate-700' : ''}>
                  <td className="text-left text-slate-400 py-0.5">{lbl}</td>
                  {preset.dh.map((_, c) => (
                    <td key={c} className={safeCol === c ? 'text-[#E8E9E2] bg-[#405B72]/45' : 'text-slate-300'}>
                      {fmt(J[r][c], 2)}
                    </td>
                  ))}
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      </div>
    </div>
  );
}

function DynamicsVisualizer() {
  const [robotId, setRobotId] = useState<RobotId>('planar-2r');
  const [massScale, setMassScale] = useState(1.0);
  const [gravityY, setGravityY] = useState(-9.80665);
  const preset = ROBOT_PRESETS[robotId];
  const links = useMemo(
    () =>
      getDefaultInertialParams(preset.dh, robotId).map((l) => ({
        ...l,
        mass: l.mass * massScale,
      })),
    [preset.dh, robotId, massScale]
  );
  const zero = preset.dh.map(() => 0);
  const qDot = preset.dh.map((_, i) => (i === 0 ? 1.0 : 0));
  const qDDot = preset.dh.map((_, i) => (i === 0 ? 1.5 : 0));
  const dyn = useMemo(
    () => evaluateManipulatorDynamics(preset.dh, preset.readyPose, qDot, qDDot, links, [0, gravityY, -9.80665], true),
    [preset.dh, preset.readyPose, qDot, qDDot, links, gravityY]
  );

  return (
    <div className="p-3 rounded-lg bg-[#141E2B] border border-slate-800 space-y-3">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <span className="text-xs font-semibold text-[#E8E9E2]">
          Interactive Visualizer · Live RNEA Effort Decomposition
        </span>
        <select
          aria-label="Dynamics visualizer robot"
          value={robotId}
          onChange={(e) => setRobotId(e.target.value as RobotId)}
          className="px-2 py-0.5 text-[11px] bg-[#26394D] border border-slate-700 rounded text-slate-200"
        >
          {MILESTONE_ROBOT_IDS.map((id) => (
            <option key={id} value={id}>{ROBOT_PRESETS[id].shortName}</option>
          ))}
        </select>
      </div>

      <div className="grid grid-cols-2 gap-3 text-[11px]">
        <label>
          <span className="text-slate-400">Mass Scale: {massScale.toFixed(1)}×</span>
          <input
            type="range"
            min={0.5}
            max={3.0}
            step={0.25}
            value={massScale}
            onChange={(e) => setMassScale(Number(e.target.value))}
            className="eng-slider"
          />
        </label>
        <label>
          <span className="text-slate-400">Planar Gravity gy: {gravityY.toFixed(2)} m/s²</span>
          <input
            type="range"
            min={-9.81}
            max={0}
            step={0.5}
            value={gravityY}
            onChange={(e) => setGravityY(Number(e.target.value))}
            className="eng-slider eng-slider-amber"
          />
        </label>
      </div>

      <div className="overflow-x-auto text-[10px] font-mono">
        <table className="w-full text-right border-collapse">
          <thead>
            <tr className="border-b border-slate-800 text-slate-400">
              <th className="text-left py-1">Joint</th>
              <th className="py-1">Total τ</th>
              <th className="py-1">G(q)</th>
              <th className="py-1">C(q,q̇)q̇</th>
              <th className="py-1">Friction</th>
            </tr>
          </thead>
          <tbody>
            {preset.dh.map((r, i) => (
              <tr key={r.id} className="border-b border-slate-800/60">
                <td className="text-left py-1 text-slate-300">J{i + 1} ({r.jointType === 'R' ? 'N·m' : 'N'})</td>
                <td className="text-[#E8E9E2] font-semibold">{fmt(dyn.totalEffort[i], 3)}</td>
                <td className="text-amber-200">{fmt(dyn.gravityVec[i], 3)}</td>
                <td className="text-slate-300">{fmt(dyn.coriolisVec[i], 3)}</td>
                <td className="text-slate-400">{fmt(dyn.frictionVec[i], 3)}</td>
              </tr>
            ))}
          </tbody>
        </table>
      </div>
      {void zero}
    </div>
  );
}

function TrajectoryVisualizer() {
  const [q0, setQ0] = useState(0);
  const [qf, setQf] = useState(1.2);
  const [dur, setDur] = useState(2.5);

  const curves = useMemo(() => {
    const N = 60;
    const tArr: number[] = [];
    const cubP: number[] = [], quiP: number[] = [], trpP: number[] = [];
    const cubV: number[] = [], quiV: number[] = [], trpV: number[] = [];
    for (let i = 0; i <= N; i++) {
      const t = (i / N) * dur;
      tArr.push(t);
      const c = cubicTrajectory(q0, qf, 0, 0, dur, t);
      const qu = quinticTrajectory(q0, qf, 0, 0, 0, 0, dur, t);
      const tr = trapezoidalTrajectory(q0, qf, 1.5, 3.0, dur, t);
      cubP.push(c.position); quiP.push(qu.position); trpP.push(tr.position);
      cubV.push(c.velocity); quiV.push(qu.velocity); trpV.push(tr.velocity);
    }
    return { tArr, cubP, quiP, trpP, cubV, quiV, trpV };
  }, [q0, qf, dur]);

  const toPoints = (vals: number[], minV: number, maxV: number) => {
    const span = Math.max(1e-4, maxV - minV);
    return vals
      .map((v, i) => `${(10 + (i / (vals.length - 1)) * 220).toFixed(1)},${(75 - ((v - minV) / span) * 60).toFixed(1)}`)
      .join(' ');
  };

  const allP = [...curves.cubP, ...curves.quiP, ...curves.trpP];
  const minP = Math.min(...allP);
  const maxP = Math.max(...allP);
  const allV = [...curves.cubV, ...curves.quiV, ...curves.trpV];
  const minV = Math.min(...allV);
  const maxV = Math.max(...allV);

  return (
    <div className="p-3 rounded-lg bg-[#141E2B] border border-slate-800 space-y-3">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <span className="text-xs font-semibold text-[#E8E9E2]">
          Interactive Visualizer · Cubic vs Quintic vs Trapezoidal
        </span>
        <div className="flex items-center gap-3 text-[10px] font-mono">
          <span className="text-cyan-300">— Cubic</span>
          <span className="text-emerald-300">— Quintic</span>
          <span className="text-amber-300">— Trapezoidal</span>
        </div>
      </div>

      <div className="grid grid-cols-3 gap-2 text-[11px] font-mono">
        <label>
          <span className="text-slate-400 block">q0 (rad)</span>
          <input type="number" step={0.2} value={q0} onChange={(e) => setQ0(Number(e.target.value) || 0)} className="w-full px-1.5 py-1 bg-[#26394D] border border-slate-700 rounded text-slate-100" />
        </label>
        <label>
          <span className="text-slate-400 block">qf (rad)</span>
          <input type="number" step={0.2} value={qf} onChange={(e) => setQf(Number(e.target.value) || 0)} className="w-full px-1.5 py-1 bg-[#26394D] border border-slate-700 rounded text-slate-100" />
        </label>
        <label>
          <span className="text-slate-400 block">Duration T (s)</span>
          <input type="number" step={0.2} min={0.5} max={8} value={dur} onChange={(e) => setDur(Math.max(0.5, Number(e.target.value) || 2))} className="w-full px-1.5 py-1 bg-[#26394D] border border-slate-700 rounded text-slate-100" />
        </label>
      </div>

      <div className="grid grid-cols-1 sm:grid-cols-2 gap-2">
        <div className="p-2 rounded bg-[#26394D] border border-slate-800">
          <div className="text-[10px] text-slate-400 mb-1">Position q(t) (rad)</div>
          <svg viewBox="0 0 240 85" className="w-full h-24">
            <polyline fill="none" stroke="#22D3EE" strokeWidth="1.5" points={toPoints(curves.cubP, minP, maxP)} />
            <polyline fill="none" stroke="#34D399" strokeWidth="1.5" points={toPoints(curves.quiP, minP, maxP)} />
            <polyline fill="none" stroke="#F59E0B" strokeWidth="1.5" points={toPoints(curves.trpP, minP, maxP)} />
          </svg>
        </div>
        <div className="p-2 rounded bg-[#26394D] border border-slate-800">
          <div className="text-[10px] text-slate-400 mb-1">Velocity q̇(t) (rad/s)</div>
          <svg viewBox="0 0 240 85" className="w-full h-24">
            <polyline fill="none" stroke="#22D3EE" strokeWidth="1.5" points={toPoints(curves.cubV, minV, maxV)} />
            <polyline fill="none" stroke="#34D399" strokeWidth="1.5" points={toPoints(curves.quiV, minV, maxV)} />
            <polyline fill="none" stroke="#F59E0B" strokeWidth="1.5" points={toPoints(curves.trpV, minV, maxV)} />
          </svg>
        </div>
      </div>
    </div>
  );
}

export function LessonVisualizer({
  kind,
  onOpenWorkbench,
}: {
  kind: VisualizerKind;
  onOpenWorkbench?: () => void;
}) {
  switch (kind) {
    case 'transforms':
      return <TransformVisualizer />;
    case 'dh':
      return <DHVisualizer onOpenWorkbench={onOpenWorkbench} />;
    case 'ik':
      return <IKVisualizer />;
    case 'jacobian':
      return <JacobianVisualizer />;
    case 'dynamics':
      return <DynamicsVisualizer />;
    case 'trajectory':
      return <TrajectoryVisualizer />;
  }
}
