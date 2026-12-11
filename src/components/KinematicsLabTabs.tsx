import { useMemo, useState } from 'react';
import {
  AlertTriangle,
  CheckCircle2,
  Compass,
  Crosshair,
  Eye,
  EyeOff,
  RotateCcw,
} from 'lucide-react';
import {
  analyzeJacobian,
  mapJointVelocities,
  sampleWorkspaceMetrics,
} from '../math/kinematics';
import { cleanZero, DEG2RAD, RAD2DEG, vec3Norm } from '../math/matrix';
import { ROBOT_PRESETS } from '../math/robots';
import { useLabStore } from '../store/useLabStore';
import { MathTex } from './MathTex';

function fmt(n: number, digits = 3): string {
  if (!Number.isFinite(n)) return '∞';
  return cleanZero(n, 1e-8).toFixed(digits);
}

export function IKLabPanel() {
  const robotId = useLabStore((s) => s.robotId);
  const dhRows = useLabStore((s) => s.dhRows);
  const ikTarget = useLabStore((s) => s.ikTarget);
  const ikReport = useLabStore((s) => s.ikReport);
  const selectedIKIndex = useLabStore((s) => s.selectedIKIndex);
  const showIKTarget = useLabStore((s) => s.showIKTarget);

  const setIKTargetField = useLabStore((s) => s.setIKTargetField);
  const syncIKTargetFromEE = useLabStore((s) => s.syncIKTargetFromEE);
  const solveIKTarget = useLabStore((s) => s.solveIKTarget);
  const selectIKSolution = useLabStore((s) => s.selectIKSolution);
  const setShowIKTarget = useLabStore((s) => s.setShowIKTarget);

  const preset = ROBOT_PRESETS[robotId];
  const supportsOrientation = robotId === 'puma-560' || robotId === 'scara';

  const commitNum = (field: 'x' | 'y' | 'z', raw: string) => {
    const v = Number(raw);
    if (Number.isFinite(v)) setIKTargetField(field, v);
  };

  const commitDeg = (field: 'roll' | 'pitch' | 'yaw', raw: string) => {
    const v = Number(raw);
    if (Number.isFinite(v)) setIKTargetField(field, v * DEG2RAD);
  };

  return (
    <div className="space-y-3">
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="flex items-center justify-between gap-2">
          <span className="text-[11px] font-semibold text-slate-200">Target Pose (World {'{0}'})</span>
          <div className="flex items-center gap-1">
            <button
              type="button"
              onClick={() => setShowIKTarget(!showIKTarget)}
              title="Toggle 3D IK target marker"
              className={`flex items-center gap-1 px-1.5 py-0.5 text-[10px] rounded border cursor-pointer ${
                showIKTarget
                  ? 'bg-[#71899B]/30 text-[#E8E9E2] border-[#71899B]'
                  : 'bg-[#26394D] text-slate-400 border-slate-700'
              }`}
            >
              {showIKTarget ? <Eye className="w-2.5 h-2.5" /> : <EyeOff className="w-2.5 h-2.5" />}
              <span>Marker</span>
            </button>
            <button
              type="button"
              onClick={syncIKTargetFromEE}
              className="px-1.5 py-0.5 text-[10px] text-slate-300 bg-[#405B72] hover:bg-[#71899B]/50 border border-slate-700/80 rounded cursor-pointer"
            >
              Sync EE
            </button>
          </div>
        </div>

        {/* Position inputs (m) */}
        <div className="grid grid-cols-3 gap-1.5">
          {(['x', 'y', 'z'] as const).map((axis) => (
            <label key={axis} className="block">
              <span className="block text-[10px] font-mono text-slate-400 mb-0.5">
                {axis.toUpperCase()} (m)
              </span>
              <input
                type="number"
                step={0.02}
                aria-label={`Target ${axis.toUpperCase()}`}
                value={Number(ikTarget[axis].toFixed(4))}
                onChange={(e) => commitNum(axis, e.target.value)}
                className="w-full px-1.5 py-1 text-[11px] font-mono tabular-nums text-slate-100 bg-[#26394D] border border-slate-700/80 focus:border-[#71899B] rounded focus:outline-none"
              />
            </label>
          ))}
        </div>

        {/* Orientation RPY */}
        <div className="pt-1 border-t border-slate-800/70 space-y-1.5">
          <div className="flex items-center justify-between">
            <span className="text-[10px] text-slate-400">
              Orientation RPY (°) {robotId === 'scara' ? '· Yaw only (4-DOF)' : ''}
            </span>
            <label className="flex items-center gap-1.5 text-[10px] text-slate-300 cursor-pointer">
              <input
                type="checkbox"
                checked={ikTarget.useOrientation}
                onChange={(e) => setIKTargetField('useOrientation', e.target.checked)}
                className="accent-[#71899B]"
              />
              <span>Enforce Ori</span>
            </label>
          </div>

          <div className="grid grid-cols-3 gap-1.5">
            {(['roll', 'pitch', 'yaw'] as const).map((ang) => {
              const deg = Number((ikTarget[ang] * RAD2DEG).toFixed(1));
              const disabled = !ikTarget.useOrientation;
              return (
                <label key={ang} className="block">
                  <span className="block text-[10px] font-mono text-slate-400 mb-0.5 capitalize">
                    {ang}
                  </span>
                  <input
                    type="number"
                    step={5}
                    disabled={disabled}
                    aria-label={`Target ${ang}`}
                    value={deg}
                    onChange={(e) => commitDeg(ang, e.target.value)}
                    className={`w-full px-1.5 py-1 text-[11px] font-mono tabular-nums rounded border focus:outline-none ${
                      disabled
                        ? 'bg-[#141E2B] border-slate-800 text-slate-600 cursor-not-allowed'
                        : 'bg-[#26394D] border-slate-700/80 focus:border-[#71899B] text-slate-100'
                    }`}
                  />
                </label>
              );
            })}
          </div>
          {!supportsOrientation && ikTarget.useOrientation && (
            <p className="text-[10px] text-amber-300 leading-snug">
              {preset.shortName} has {preset.dof} DOF (position-only analytical IK; numerical DLS solves position).
            </p>
          )}
        </div>

        <button
          type="button"
          onClick={() => solveIKTarget()}
          className="w-full flex items-center justify-center gap-1.5 px-3 py-1.5 text-xs font-semibold text-slate-950 bg-[#71899B] hover:bg-[#B2C1C5] rounded-md transition-colors cursor-pointer"
        >
          <Crosshair className="w-3.5 h-3.5" />
          <span>Solve Inverse Kinematics</span>
        </button>
      </div>

      {/* Solver Report & Multi-Solution Selector */}
      {ikReport && (
        <div className="space-y-2">
          <div
            className={`p-2.5 rounded-md border text-[11px] ${
              ikReport.reachable
                ? 'bg-emerald-950/30 border-emerald-500/40 text-emerald-200'
                : 'bg-rose-950/35 border-rose-500/45 text-rose-200'
            }`}
          >
            <div className="flex items-center gap-1.5 font-medium">
              {ikReport.reachable ? (
                <CheckCircle2 className="w-3.5 h-3.5 text-emerald-400 shrink-0" />
              ) : (
                <AlertTriangle className="w-3.5 h-3.5 text-rose-400 shrink-0" />
              )}
              <span>{ikReport.reachable ? `${ikReport.validCount} Valid Solution(s)` : 'Unreachable / Failed'}</span>
            </div>
            <p className="mt-1 text-[10px] leading-snug opacity-90">{ikReport.summary}</p>
          </div>

          <div className="space-y-1.5">
            {ikReport.solutions.map((sol, idx) => {
              const selected = idx === selectedIKIndex;
              return (
                <button
                  key={`${sol.branchLabel}-${idx}`}
                  type="button"
                  onClick={() => selectIKSolution(idx)}
                  className={`w-full text-left p-2 rounded-md border transition-colors cursor-pointer ${
                    selected
                      ? 'bg-[#405B72] border-[#71899B]'
                      : 'bg-[#141E2B] border-slate-800/85 hover:border-slate-700'
                  }`}
                >
                  <div className="flex items-center justify-between gap-1.5">
                    <span className="text-[11px] font-medium text-slate-100 truncate">
                      {sol.branchLabel}
                    </span>
                    <span
                      className={`text-[10px] font-mono px-1.5 py-0.5 rounded shrink-0 ${
                        sol.success
                          ? 'bg-emerald-500/15 text-emerald-300'
                          : 'bg-rose-500/15 text-rose-300'
                      }`}
                    >
                      {sol.fkVerified && sol.withinLimits ? 'FK Verified' : !sol.withinLimits ? 'Limit Exceeded' : 'Failed'}
                    </span>
                  </div>

                  <div className="mt-1 text-[10px] font-mono tabular-nums text-slate-400 flex flex-wrap gap-x-2">
                    <span>pos {(sol.positionError * 1000).toFixed(2)} mm</span>
                    {(ikTarget.useOrientation || sol.orientationError > 1e-4) && (
                      <span>ori {(sol.orientationError * RAD2DEG).toFixed(2)}°</span>
                    )}
                    <span>{sol.method}</span>
                  </div>

                  <div className="mt-1 text-[10px] font-mono tabular-nums text-[#E8E9E2] break-words">
                    q = [
                    {sol.q
                      .map((v, j) =>
                        dhRows[j]?.jointType === 'R'
                          ? `${(v * RAD2DEG).toFixed(1)}°`
                          : `${v.toFixed(3)}m`
                      )
                      .join(', ')}
                    ]
                  </div>
                </button>
              );
            })}
          </div>
        </div>
      )}
    </div>
  );
}

export function JacobianLabPanel() {
  const robotId = useLabStore((s) => s.robotId);
  const dhRows = useLabStore((s) => s.dhRows);
  const q = useLabStore((s) => s.q);
  const qDot = useLabStore((s) => s.qDot);
  const setJointVelocity = useLabStore((s) => s.setJointVelocity);
  const resetJointVelocities = useLabStore((s) => s.resetJointVelocities);

  const [selectedCol, setSelectedCol] = useState<number>(0);

  const analysis = useMemo(() => analyzeJacobian(dhRows, q, robotId), [dhRows, q, robotId]);
  const safeDot = useMemo(
    () => dhRows.map((_, i) => qDot[i] ?? 0),
    [dhRows, qDot]
  );
  const twist = useMemo(() => mapJointVelocities(analysis.J, safeDot), [analysis.J, safeDot]);
  const safeCol = Math.min(selectedCol, dhRows.length - 1);
  const colRow = dhRows[safeCol];

  const statusBadge =
    analysis.status === 'Nominal'
      ? 'bg-emerald-500/15 text-emerald-300 border-emerald-500/40'
      : analysis.status === 'Near Singularity'
      ? 'bg-amber-500/15 text-amber-300 border-amber-500/45'
      : 'bg-rose-500/15 text-rose-300 border-rose-500/45';

  return (
    <div className="space-y-3">
      {/* Equation & Frame Convention */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1.5">
        <div className="flex items-center justify-between">
          <span className="text-[11px] font-semibold text-slate-200">
            Geometric Jacobian (World {'{0}'})
          </span>
          <span className={`text-[10px] font-medium px-1.5 py-0.5 rounded border ${statusBadge}`}>
            {analysis.status}
          </span>
        </div>
        <div className="overflow-x-auto text-slate-200">
          <MathTex
            display
            math={String.raw`\mathcal{V} = \begin{bmatrix} v \\ \omega \end{bmatrix} = \begin{bmatrix} J_v(q) \\ J_\omega(q) \end{bmatrix} \dot{q} \in \mathbb{R}^{6 \times ${dhRows.length}}`}
          />
        </div>
        <p className="text-[10px] text-slate-400 leading-snug">
          Rows 1–3: linear velocity <span className="font-mono text-slate-300">v (m/s)</span>. Rows 4–6: angular velocity <span className="font-mono text-slate-300">ω (rad/s)</span>.
        </p>
      </div>

      {/* 6 x n Jacobian Matrix Grid */}
      <div className="p-2 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="flex items-center justify-between text-[10px] text-slate-400">
          <span>6 × {dhRows.length} Matrix (click column for derivation)</span>
          <span className="font-mono text-[#E8E9E2]">J{safeCol + 1}</span>
        </div>

        <div className="overflow-x-auto">
          <table className="w-full font-mono tabular-nums text-[10px] border-collapse">
            <thead>
              <tr className="border-b border-slate-800 text-slate-400">
                <th className="py-1 px-1 text-left">Row</th>
                {dhRows.map((row, j) => (
                  <th key={row.id} className="py-1 px-1 text-right">
                    <button
                      type="button"
                      onClick={() => setSelectedCol(j)}
                      className={`px-1 py-0.5 rounded cursor-pointer ${
                        safeCol === j ? 'bg-[#71899B]/30 text-[#E8E9E2]' : 'hover:text-slate-200'
                      }`}
                    >
                      J{j + 1}({row.jointType})
                    </button>
                  </th>
                ))}
              </tr>
            </thead>
            <tbody className="divide-y divide-slate-800/60">
              {['vx', 'vy', 'vz', 'ωx', 'ωy', 'ωz'].map((rowLabel, r) => (
                <tr key={rowLabel} className={r === 3 ? 'border-t-2 border-slate-700' : ''}>
                  <td className="py-0.5 px-1 text-slate-400">{rowLabel}</td>
                  {dhRows.map((_, c) => (
                    <td
                      key={c}
                      onClick={() => setSelectedCol(c)}
                      className={`py-0.5 px-1 text-right cursor-pointer ${
                        safeCol === c ? 'bg-[#71899B]/30 text-[#E8E9E2]' : 'text-slate-200'
                      }`}
                    >
                      {fmt(analysis.J[r][c], 3)}
                    </td>
                  ))}
                </tr>
              ))}
            </tbody>
          </table>
        </div>

        {colRow && (
          <div className="p-2 rounded bg-[#26394D] border border-slate-800 text-[10px] text-slate-300 leading-snug">
            <span className="font-mono text-[#E8E9E2]">Column {safeCol + 1} ({colRow.jointType === 'R' ? 'Revolute' : 'Prismatic'}): </span>
            {colRow.jointType === 'R'
              ? `Jᵥ = z${safeCol} × (oₙ − o${safeCol}), Jω = z${safeCol}`
              : `Jᵥ = z${safeCol}, Jω = 0 (pure translation, zero angular contribution)`}
          </div>
        )}
      </div>

      {/* Joint Velocity Controls & Twist Output */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="flex items-center justify-between">
          <span className="text-[11px] font-semibold text-slate-200">Joint Velocities (q̇)</span>
          <button
            type="button"
            onClick={resetJointVelocities}
            className="flex items-center gap-1 px-1.5 py-0.5 text-[10px] text-slate-300 bg-[#405B72] hover:bg-[#71899B]/50 border border-slate-700/80 rounded cursor-pointer"
          >
            <RotateCcw className="w-2.5 h-2.5" />
            <span>Zero</span>
          </button>
        </div>

        <div className="space-y-1.5">
          {dhRows.map((row, idx) => {
            const isRev = row.jointType === 'R';
            const val = safeDot[idx] ?? 0;
            return (
              <div key={row.id} className="space-y-0.5">
                <div className="flex items-center justify-between text-[10px] font-mono">
                  <span className="text-slate-300">
                    q̇{idx + 1} ({row.jointType})
                  </span>
                  <span className="text-[#E8E9E2] tabular-nums">
                    {val.toFixed(2)} {isRev ? 'rad/s' : 'm/s'}
                  </span>
                </div>
                <input
                  type="range"
                  aria-label={`Joint ${idx + 1} velocity`}
                  min={-2}
                  max={2}
                  step={0.05}
                  value={val}
                  onChange={(e) => setJointVelocity(idx, Number(e.target.value))}
                  className={`eng-slider ${isRev ? '' : 'eng-slider-amber'}`}
                />
              </div>
            );
          })}
        </div>

        <div className="pt-2 border-t border-slate-800/70 grid grid-cols-2 gap-2 font-mono tabular-nums text-[10px]">
          <div className="p-2 rounded bg-[#26394D] border border-slate-800">
            <div className="text-slate-400 mb-1">Linear v (m/s)</div>
            <div>vx: {fmt(twist.linear[0], 3)}</div>
            <div>vy: {fmt(twist.linear[1], 3)}</div>
            <div>vz: {fmt(twist.linear[2], 3)}</div>
            <div className="text-[#E8E9E2] mt-1">‖v‖: {fmt(vec3Norm(twist.linear), 3)}</div>
          </div>
          <div className="p-2 rounded bg-[#26394D] border border-slate-800">
            <div className="text-slate-400 mb-1">Angular ω (rad/s)</div>
            <div>ωx: {fmt(twist.angular[0], 3)}</div>
            <div>ωy: {fmt(twist.angular[1], 3)}</div>
            <div>ωz: {fmt(twist.angular[2], 3)}</div>
            <div className="text-amber-300 mt-1">‖ω‖: {fmt(vec3Norm(twist.angular), 3)}</div>
          </div>
        </div>
      </div>

      {/* Singularity & SVD Diagnostics */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1.5 text-[10px]">
        <div className="font-semibold text-slate-200 text-[11px]">
          Singularity Analysis · {analysis.taskRowsLabel}
        </div>
        <div className="grid grid-cols-3 gap-1.5 font-mono tabular-nums">
          <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
            <span className="text-slate-400 block">Rank</span>
            <span className="text-slate-100">{analysis.rank} / {analysis.maxRank}</span>
          </div>
          <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
            <span className="text-slate-400 block">Manipulability</span>
            <span className="text-slate-100">{fmt(analysis.manipulability, 4)}</span>
          </div>
          <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
            <span className="text-slate-400 block">Cond κ(J)</span>
            <span className="text-slate-100">{fmt(analysis.conditionNumber, 2)}</span>
          </div>
        </div>
        <div className="font-mono tabular-nums text-slate-300">
          σ = [{analysis.singularValues.map((s) => fmt(s, 3)).join(', ')}]
        </div>
        <p className="text-slate-400 leading-snug">
          Thresholds: Singular if <MathTex math={`\\operatorname{rank} < ${analysis.maxRank}`} />,{' '}
          <MathTex math="\sigma_{\min} < 10^{-3}" />, or <MathTex math="\kappa > 200" />; Near-Singular if{' '}
          <MathTex math="\kappa > 35" /> or <MathTex math="\sigma_{\min} < 0.03" />.{' '}
          {ROBOT_PRESETS[robotId].singularDescription}
        </p>
      </div>
    </div>
  );
}

export function WorkspaceLabPanel() {
  const dhRows = useLabStore((s) => s.dhRows);
  const showWorkspace = useLabStore((s) => s.showWorkspace);
  const workspaceDensity = useLabStore((s) => s.workspaceDensity);
  const setShowWorkspace = useLabStore((s) => s.setShowWorkspace);
  const setWorkspaceDensity = useLabStore((s) => s.setWorkspaceDensity);

  const metrics = useMemo(
    () => sampleWorkspaceMetrics(dhRows, workspaceDensity),
    [dhRows, workspaceDensity]
  );

  return (
    <div className="space-y-3">
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2.5">
        <div className="flex items-center justify-between">
          <div className="flex items-center gap-1.5">
            <Compass className="w-3.5 h-3.5 text-[#B2C1C5]" />
            <span className="text-[11px] font-semibold text-slate-200">Reachable Workspace Cloud</span>
          </div>
          <button
            type="button"
            onClick={() => setShowWorkspace(!showWorkspace)}
            className={`px-2 py-1 text-[10px] font-medium rounded border cursor-pointer ${
              showWorkspace
                ? 'bg-[#71899B]/30 text-[#E8E9E2] border-[#71899B]'
                : 'bg-[#26394D] text-slate-300 border-slate-700'
            }`}
          >
            {showWorkspace ? 'Visible in 3D' : 'Show in 3D'}
          </button>
        </div>

        <div>
          <div className="flex items-center justify-between text-[10px] text-slate-400 mb-1">
            <span>Halton FK Sample Density (bounded ≤ 3000)</span>
            <span className="font-mono text-[#E8E9E2]">{metrics.sampleCount} pts</span>
          </div>
          <div className="grid grid-cols-4 gap-1">
            {[300, 700, 1500, 3000].map((d) => (
              <button
                key={d}
                type="button"
                onClick={() => setWorkspaceDensity(d)}
                className={`py-1 text-[10px] font-mono rounded border cursor-pointer ${
                  workspaceDensity === d
                    ? 'bg-[#71899B]/30 text-[#E8E9E2] border-[#71899B]'
                    : 'bg-[#26394D] text-slate-400 border-slate-800 hover:text-slate-200'
                }`}
              >
                {d}
              </button>
            ))}
          </div>
        </div>
      </div>

      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2 text-[10px] font-mono tabular-nums">
        <div className="font-sans text-[11px] font-semibold text-slate-200">
          FK-Sampled Spatial Envelope (m)
        </div>
        <div className="space-y-1 text-slate-300">
          <div className="flex justify-between">
            <span className="text-red-400">X range</span>
            <span>[{fmt(metrics.minBounds[0], 3)}, {fmt(metrics.maxBounds[0], 3)}]</span>
          </div>
          <div className="flex justify-between">
            <span className="text-emerald-400">Y range</span>
            <span>[{fmt(metrics.minBounds[1], 3)}, {fmt(metrics.maxBounds[1], 3)}]</span>
          </div>
          <div className="flex justify-between">
            <span className="text-blue-400">Z range</span>
            <span>[{fmt(metrics.minBounds[2], 3)}, {fmt(metrics.maxBounds[2], 3)}]</span>
          </div>
        </div>
        <div className="pt-1.5 border-t border-slate-800/70 grid grid-cols-3 gap-1">
          <div>
            <span className="text-slate-400 block">r_min</span>
            <span className="text-slate-100">{fmt(metrics.minRadius, 3)}m</span>
          </div>
          <div>
            <span className="text-slate-400 block">r_mean</span>
            <span className="text-slate-100">{fmt(metrics.meanRadius, 3)}m</span>
          </div>
          <div>
            <span className="text-slate-400 block">r_max</span>
            <span className="text-[#E8E9E2]">{fmt(metrics.maxRadius, 3)}m</span>
          </div>
        </div>
      </div>

      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 text-[10px] text-slate-400 leading-relaxed">
        All points are computed by evaluating Forward Kinematics on deterministic low-discrepancy Halton joint configurations strictly inside joint limits. Sampled point clouds approximate the reachable volume and do not represent an exact analytical boundary surface.
      </div>
    </div>
  );
}
