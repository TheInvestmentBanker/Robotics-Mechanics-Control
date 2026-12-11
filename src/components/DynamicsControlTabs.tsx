import { useMemo, useState } from 'react';
import {
  Activity,
  AlertTriangle,
  CheckCircle2,
  Pause,
  Play,
  RotateCcw,
  Sliders,
} from 'lucide-react';
import {
  analyzeOperationalSpaceInertia,
  ControllerArchitecture,
} from '../math/advancedControl';
import {
  compareDynamicsScenarios,
  computeEnergyAndPower,
  computeTorqueDecomposition,
  DEFAULT_EARTH_GRAVITY,
  DynamicsScenarioComparison,
  evaluateManipulatorDynamics,
  validateLinkInertialParams,
} from '../math/dynamics';
import { cleanZero, RAD2DEG, Vec3 } from '../math/matrix';
import { ROBOT_PRESETS } from '../math/robots';
import { TrajectoryMethod } from '../math/trajectory';
import { useLabStore } from '../store/useLabStore';
import { EquationBlock, MathTex } from './MathTex';

function fmt(n: number, digits = 3): string {
  if (!Number.isFinite(n)) return 'NaN';
  return cleanZero(n, 1e-8).toFixed(digits);
}

interface PlotSeries {
  label: string;
  color: string;
  values: number[];
}

function MiniSVGChart({
  title,
  unit,
  times,
  series,
  cursorTime,
}: {
  title: string;
  unit: string;
  times: number[];
  series: PlotSeries[];
  cursorTime?: number;
}) {
  const width = 260;
  const height = 84;
  const padL = 32;
  const padR = 8;
  const padT = 8;
  const padB = 14;
  const plotW = width - padL - padR;
  const plotH = height - padT - padB;

  const { minY, maxY, maxT } = useMemo(() => {
    let mn = Infinity;
    let mx = -Infinity;
    for (const s of series) {
      for (const v of s.values) {
        if (Number.isFinite(v)) {
          if (v < mn) mn = v;
          if (v > mx) mx = v;
        }
      }
    }
    if (!Number.isFinite(mn) || !Number.isFinite(mx)) {
      mn = -1;
      mx = 1;
    }
    if (Math.abs(mx - mn) < 1e-6) {
      mn -= 0.5;
      mx += 0.5;
    }
    return {
      minY: mn,
      maxY: mx,
      maxT: Math.max(1e-4, times[times.length - 1] ?? 1),
    };
  }, [series, times]);

  const mapX = (t: number) => padL + (t / maxT) * plotW;
  const mapY = (v: number) => padT + plotH - ((v - minY) / (maxY - minY)) * plotH;

  return (
    <div className="p-2 rounded bg-[#141E2B] border border-slate-800/85 space-y-1">
      <div className="flex items-center justify-between text-[10px]">
        <span className="font-medium text-slate-300">
          {title} ({unit})
        </span>
        <div className="flex items-center gap-2">
          {series.map((s) => (
            <span key={s.label} className="flex items-center gap-1 text-[9px] font-mono text-slate-400">
              <span className="inline-block w-2 h-0.5" style={{ backgroundColor: s.color }} />
              {s.label}
            </span>
          ))}
        </div>
      </div>

      <svg viewBox={`0 0 ${width} ${height}`} className="w-full h-[84px] overflow-visible">
        {/* Zero line if inside range */}
        {minY < 0 && maxY > 0 && (
          <line
            x1={padL}
            x2={width - padR}
            y1={mapY(0)}
            y2={mapY(0)}
            stroke="#71899B"
            strokeDasharray="2 2"
            strokeWidth={0.8}
          />
        )}
        <rect
          x={padL}
          y={padT}
          width={plotW}
          height={plotH}
          fill="none"
          stroke="#405B72"
          strokeWidth={1}
        />
        <text x={padL - 3} y={padT + 6} textAnchor="end" fontSize="8" fill="#B2C1C5" fontFamily="monospace">
          {fmt(maxY, 2)}
        </text>
        <text x={padL - 3} y={padT + plotH} textAnchor="end" fontSize="8" fill="#B2C1C5" fontFamily="monospace">
          {fmt(minY, 2)}
        </text>
        <text x={width - padR} y={height - 2} textAnchor="end" fontSize="8" fill="#B2C1C5" fontFamily="monospace">
          {maxT.toFixed(1)}s
        </text>

        {series.map((s) => {
          const pts = times
            .map((t, idx) => `${mapX(t).toFixed(1)},${mapY(s.values[idx] ?? 0).toFixed(1)}`)
            .join(' ');
          return (
            <polyline
              key={s.label}
              fill="none"
              stroke={s.color}
              strokeWidth={1.4}
              points={pts}
            />
          );
        })}

        {cursorTime !== undefined && (
          <line
            x1={mapX(cursorTime)}
            x2={mapX(cursorTime)}
            y1={padT}
            y2={padT + plotH}
            stroke="#F59E0B"
            strokeWidth={1}
            strokeDasharray="2 2"
          />
        )}
      </svg>
    </div>
  );
}

export function DynamicsLabPanel() {
  const robotId = useLabStore((s) => s.robotId);
  const dhRows = useLabStore((s) => s.dhRows);
  const q = useLabStore((s) => s.q);
  const linkInertialParams = useLabStore((s) => s.linkInertialParams);
  const gravityVec = useLabStore((s) => s.gravityVec);
  const dynamicsIncludeFriction = useLabStore((s) => s.dynamicsIncludeFriction);
  const dynQDot = useLabStore((s) => s.dynQDot);
  const dynQDDot = useLabStore((s) => s.dynQDDot);

  const setLinkMass = useLabStore((s) => s.setLinkMass);
  const setLinkFriction = useLabStore((s) => s.setLinkFriction);
  const setGravityVec = useLabStore((s) => s.setGravityVec);
  const setDynamicsIncludeFriction = useLabStore((s) => s.setDynamicsIncludeFriction);
  const setDynQDot = useLabStore((s) => s.setDynQDot);
  const setDynQDDot = useLabStore((s) => s.setDynQDDot);
  const resetInertialDefaults = useLabStore((s) => s.resetInertialDefaults);
  const showComMarkers = useLabStore((s) => s.showComMarkers);
  const setShowComMarkers = useLabStore((s) => s.setShowComMarkers);
  const showTorqueIndicators = useLabStore((s) => s.showTorqueIndicators);
  const setShowTorqueIndicators = useLabStore((s) => s.setShowTorqueIndicators);
  const ctrlSimResult = useLabStore((s) => s.ctrlSimResult);

  const [equationOpen, setEquationOpen] = useState(false);
  const [dynCompResult, setDynCompResult] = useState<DynamicsScenarioComparison | null>(null);

  const preset = ROBOT_PRESETS[robotId];
  const validation = useMemo(
    () => validateLinkInertialParams(linkInertialParams, dhRows.length),
    [linkInertialParams, dhRows.length]
  );

  const breakdown = useMemo(() => {
    if (!validation.valid) return null;
    return evaluateManipulatorDynamics(
      dhRows,
      q,
      dynQDot,
      dynQDDot,
      linkInertialParams,
      gravityVec,
      dynamicsIncludeFriction
    );
  }, [
    validation.valid,
    dhRows,
    q,
    dynQDot,
    dynQDDot,
    linkInertialParams,
    gravityVec,
    dynamicsIncludeFriction,
  ]);

  const decomp = useMemo(() => {
    if (!validation.valid) return null;
    return computeTorqueDecomposition(dhRows, q, dynQDot, dynQDDot, linkInertialParams, {
      gravity: gravityVec,
      includeFriction: dynamicsIncludeFriction,
    });
  }, [
    validation.valid,
    dhRows,
    q,
    dynQDot,
    dynQDDot,
    linkInertialParams,
    gravityVec,
    dynamicsIncludeFriction,
  ]);

  const energyReport = useMemo(() => {
    if (!validation.valid || !decomp) return null;
    return computeEnergyAndPower(dhRows, q, dynQDot, decomp.totalEffort, linkInertialParams, {
      gravity: gravityVec,
      includeFriction: dynamicsIncludeFriction,
    });
  }, [
    validation.valid,
    decomp,
    dhRows,
    q,
    dynQDot,
    linkInertialParams,
    gravityVec,
    dynamicsIncludeFriction,
  ]);

  const simDeltaE = useMemo(() => {
    if (!ctrlSimResult || ctrlSimResult.samples.length < 2) return null;
    const first = ctrlSimResult.samples[0];
    const last = ctrlSimResult.samples[ctrlSimResult.samples.length - 1];
    return {
      dKE: last.kineticEnergy - first.kineticEnergy,
      dPE: last.potentialEnergy - first.potentialEnergy,
      dE: last.totalEnergy - first.totalEnergy,
    };
  }, [ctrlSimResult]);

  const runDynExperiment = (kind: 'static-grav' | 'friction' | 'inertia' | 'zero-g' | 'pose') => {
    if (!validation.valid) return;
    const zero = dhRows.map(() => 0);
    if (kind === 'static-grav') {
      setDynCompResult(
        compareDynamicsScenarios(
          dhRows,
          { label: 'Zero-G Static', q, qDot: zero, qDDot: zero, links: linkInertialParams, gravity: [0, 0, 0], includeFriction: false },
          { label: 'Earth Gravity Holding', q, qDot: zero, qDDot: zero, links: linkInertialParams, gravity: [...DEFAULT_EARTH_GRAVITY], includeFriction: false }
        )
      );
    } else if (kind === 'friction') {
      const testVel = dhRows.map((_, i) => (i === 0 ? 1.2 : 0.6));
      setDynCompResult(
        compareDynamicsScenarios(
          dhRows,
          { label: 'Frictionless', q, qDot: testVel, qDDot: zero, links: linkInertialParams, gravity: gravityVec, includeFriction: false },
          { label: 'Viscous + Coulomb Friction', q, qDot: testVel, qDDot: zero, links: linkInertialParams, gravity: gravityVec, includeFriction: true }
        )
      );
    } else if (kind === 'inertia') {
      const highInertiaLinks = linkInertialParams.map((l) => ({
        ...l,
        mass: l.mass * 2,
        inertia: l.inertia.map((r) => r.map((v) => v * 2)) as typeof l.inertia,
      }));
      const testAcc = dhRows.map((_, i) => (i === 0 ? 3.0 : 1.5));
      setDynCompResult(
        compareDynamicsScenarios(
          dhRows,
          { label: '1× Nominal Inertia', q, qDot: dynQDot, qDDot: testAcc, links: linkInertialParams, gravity: gravityVec, includeFriction: dynamicsIncludeFriction },
          { label: '2× High Link Inertia', q, qDot: dynQDot, qDDot: testAcc, links: highInertiaLinks, gravity: gravityVec, includeFriction: dynamicsIncludeFriction }
        )
      );
    } else if (kind === 'zero-g') {
      setDynCompResult(
        compareDynamicsScenarios(
          dhRows,
          { label: 'Zero-Gravity (0 m/s²)', q, qDot: dynQDot, qDDot: dynQDDot, links: linkInertialParams, gravity: [0, 0, 0], includeFriction: dynamicsIncludeFriction },
          { label: 'Earth -Z (-9.81 m/s²)', q, qDot: dynQDot, qDDot: dynQDDot, links: linkInertialParams, gravity: [0, 0, -9.80665], includeFriction: dynamicsIncludeFriction }
        )
      );
    } else {
      const bentQ = dhRows.map((row) => Math.max(row.min, Math.min(row.max, row.home + 0.6)));
      setDynCompResult(
        compareDynamicsScenarios(
          dhRows,
          { label: 'Current Config q', q, qDot: zero, qDDot: zero, links: linkInertialParams, gravity: gravityVec, includeFriction: false },
          { label: 'Extended/Shifted Config q′', q: bentQ, qDot: zero, qDDot: zero, links: linkInertialParams, gravity: gravityVec, includeFriction: false }
        )
      );
    }
  };

  return (
    <div className="space-y-3">
      {/* Header & Equation */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1.5">
        <div className="flex items-center justify-between gap-2">
          <span className="text-[11px] font-semibold text-slate-200">
            RNEA Inverse Dynamics · {preset.shortName}
          </span>
          <button
            type="button"
            onClick={resetInertialDefaults}
            className="flex items-center gap-1 px-1.5 py-0.5 text-[10px] text-slate-300 bg-[#405B72] hover:bg-[#71899B]/50 border border-slate-700/80 rounded cursor-pointer"
          >
            <RotateCcw className="w-2.5 h-2.5" />
            <span>Defaults</span>
          </button>
        </div>
        <div className="overflow-x-auto text-slate-200">
          <MathTex
            display
            math={String.raw`\tau = M(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q) + \tau_f(\dot{q})`}
          />
        </div>
        <p className="text-[10px] text-amber-200/85 leading-snug">
          Note: Default masses &amp; inertias are illustrative educational values aligned to SDH frames, not commercial CAD specifications.
        </p>

        <button
          type="button"
          onClick={() => setEquationOpen(!equationOpen)}
          className="text-[10px] text-[#E8E9E2] hover:text-[#E8E9E2] underline cursor-pointer"
        >
          {equationOpen ? 'Hide Dynamic Equation Guide' : 'Explain Equation Terms & RNEA Scope'}
        </button>

        {equationOpen && (
          <div className="p-2.5 rounded bg-[#26394D] border border-slate-800 text-[10.5px] text-slate-300 space-y-1.5">
            <div>
              • <span className="text-[#E8E9E2]"><MathTex math={String.raw`M(q)\ddot{q}`} /></span>: Inertial coupling torque from joint accelerations.
            </div>
            <div>
              • <span className="text-slate-100"><MathTex math={String.raw`C(q,\dot{q})\dot{q}`} /></span>: Generalized velocity-dependent Coriolis &amp; centrifugal torque vector computed directly via RNEA (a unique torque vector, without factorizing a non-unique matrix <MathTex math={String.raw`C(q,\dot{q})`} />).
            </div>
            <div>
              • <span className="text-amber-200"><MathTex math={String.raw`G(q)`} /></span>: Static gravitational wrench holding torque against <MathTex math={String.raw`g_0`} />.
            </div>
            <div>
              • <span className="text-slate-200"><MathTex math={String.raw`\tau_f(\dot{q})`} /></span>: Viscous damping <MathTex math={String.raw`b\,\dot{q}`} /> plus Coulomb friction.
            </div>
          </div>
        )}

        <div className="pt-1 border-t border-slate-800/70 space-y-1 text-[10px]">
          <label className="flex items-center justify-between text-slate-300 cursor-pointer">
            <span>Show Link Center-of-Mass (COM) in 3D</span>
            <input
              type="checkbox"
              checked={showComMarkers}
              onChange={(e) => setShowComMarkers(e.target.checked)}
              className="accent-amber-400"
            />
          </label>
          <label className="flex items-center justify-between text-slate-300 cursor-pointer">
            <span>Show Joint Torque &amp; Twist Arrows in 3D</span>
            <input
              type="checkbox"
              checked={showTorqueIndicators}
              onChange={(e) => setShowTorqueIndicators(e.target.checked)}
              className="accent-[#71899B]"
            />
          </label>
        </div>
      </div>

      {/* Validation Error Banner if invalid */}
      {!validation.valid && (
        <div className="p-2.5 rounded-md bg-rose-950/35 border border-rose-500/45 text-[10px] text-rose-200 space-y-1">
          <div className="flex items-center gap-1.5 font-semibold">
            <AlertTriangle className="w-3.5 h-3.5 text-rose-400 shrink-0" />
            <span>Invalid Inertial Parameters</span>
          </div>
          {validation.issues.map((iss, i) => (
            <div key={i}>• {iss}</div>
          ))}
        </div>
      )}

      {/* Gravity & Friction Controls */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="flex items-center justify-between">
          <span className="text-[11px] font-semibold text-slate-200">Gravity Vector g₀ (m/s²)</span>
          <div className="flex gap-1">
            {(
              [
                ['Earth -Z', [0, 0, -9.80665] as Vec3],
                ['Planar -Y', [0, -9.80665, 0] as Vec3],
                ['Zero-G', [0, 0, 0] as Vec3],
              ] as Array<[string, Vec3]>
            ).map(([lbl, vec]) => (
              <button
                key={lbl}
                type="button"
                onClick={() => setGravityVec(vec)}
                className="px-1.5 py-0.5 text-[9px] font-mono text-slate-300 bg-[#26394D] hover:bg-[#405B72] border border-slate-700/80 rounded cursor-pointer"
              >
                {lbl}
              </button>
            ))}
          </div>
        </div>
        <div className="grid grid-cols-3 gap-1.5">
          {(['gx', 'gy', 'gz'] as const).map((lbl, idx) => (
            <label key={lbl} className="block">
              <span className="block text-[9px] font-mono text-slate-400">{lbl}</span>
              <input
                type="number"
                step={0.5}
                aria-label={`Gravity ${lbl}`}
                value={Number(gravityVec[idx].toFixed(3))}
                onChange={(e) => {
                  const v = Number(e.target.value);
                  if (!Number.isFinite(v)) return;
                  const next: Vec3 = [...gravityVec];
                  next[idx] = v;
                  setGravityVec(next);
                }}
                className="w-full px-1.5 py-1 text-[10px] font-mono tabular-nums text-slate-100 bg-[#26394D] border border-slate-700/80 focus:border-[#71899B] rounded focus:outline-none"
              />
            </label>
          ))}
        </div>
        <label className="flex items-center justify-between text-[11px] text-slate-300 pt-1 cursor-pointer">
          <span>Include Viscous &amp; Coulomb Friction</span>
          <input
            type="checkbox"
            checked={dynamicsIncludeFriction}
            onChange={(e) => setDynamicsIncludeFriction(e.target.checked)}
            className="accent-[#71899B]"
          />
        </label>
      </div>

      {/* Link Inertial & Dynamic State Table */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="text-[11px] font-semibold text-slate-200">
          Link Masses, Friction &amp; Motion State (q̇, q̈)
        </div>
        <div className="space-y-2">
          {dhRows.map((row, i) => {
            const isRev = row.jointType === 'R';
            const link = linkInertialParams[i];
            if (!link) return null;
            return (
              <div key={row.id} className="p-2 rounded bg-[#26394D] border border-slate-800/90 space-y-1.5">
                <div className="flex items-center justify-between text-[10px]">
                  <span className="font-medium text-slate-200">
                    Link {i + 1} ({row.jointType})
                  </span>
                  <span className="font-mono text-slate-400">
                    q = {isRev ? `${((q[i] ?? 0) * RAD2DEG).toFixed(1)}°` : `${(q[i] ?? 0).toFixed(3)}m`}
                  </span>
                </div>
                <div className="grid grid-cols-4 gap-1">
                  <label className="block">
                    <span className="block text-[9px] text-slate-400">m (kg)</span>
                    <input
                      type="number"
                      step={0.2}
                      min={0.05}
                      aria-label={`Link ${i + 1} mass`}
                      value={Number(link.mass.toFixed(2))}
                      onChange={(e) => {
                        const v = Number(e.target.value);
                        if (Number.isFinite(v)) setLinkMass(i, v);
                      }}
                      className="w-full px-1 py-0.5 text-[10px] font-mono tabular-nums text-slate-100 bg-[#141E2B] border border-slate-700 rounded"
                    />
                  </label>
                  <label className="block">
                    <span className="block text-[9px] text-slate-400">b (visc)</span>
                    <input
                      type="number"
                      step={0.05}
                      min={0}
                      aria-label={`Link ${i + 1} viscous friction`}
                      value={Number(link.viscousFriction.toFixed(2))}
                      onChange={(e) => {
                        const v = Number(e.target.value);
                        if (Number.isFinite(v)) setLinkFriction(i, 'viscous', v);
                      }}
                      className="w-full px-1 py-0.5 text-[10px] font-mono tabular-nums text-slate-100 bg-[#141E2B] border border-slate-700 rounded"
                    />
                  </label>
                  <label className="block">
                    <span className="block text-[9px] text-slate-400">
                      q̇ ({isRev ? 'rad/s' : 'm/s'})
                    </span>
                    <input
                      type="number"
                      step={0.2}
                      aria-label={`Dynamics qDot ${i + 1}`}
                      value={Number((dynQDot[i] ?? 0).toFixed(2))}
                      onChange={(e) => setDynQDot(i, Number(e.target.value))}
                      className="w-full px-1 py-0.5 text-[10px] font-mono tabular-nums text-[#E8E9E2] bg-[#141E2B] border border-slate-700 rounded"
                    />
                  </label>
                  <label className="block">
                    <span className="block text-[9px] text-slate-400">
                      q̈ ({isRev ? 'rad/s²' : 'm/s²'})
                    </span>
                    <input
                      type="number"
                      step={0.5}
                      aria-label={`Dynamics qDDot ${i + 1}`}
                      value={Number((dynQDDot[i] ?? 0).toFixed(2))}
                      onChange={(e) => setDynQDDot(i, Number(e.target.value))}
                      className="w-full px-1 py-0.5 text-[10px] font-mono tabular-nums text-amber-200 bg-[#141E2B] border border-slate-700 rounded"
                    />
                  </label>
                </div>
              </div>
            );
          })}
        </div>
      </div>

      {/* Torque / Force Decomposition & Energy */}
      {breakdown && decomp && (
        <>
          <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
            <div className="flex items-center justify-between">
              <span className="text-[11px] font-semibold text-slate-200">
                5-Term Effort Decomposition
              </span>
              <span className="text-[9px] font-mono text-emerald-300">
                res={decomp.decompositionResidual.toExponential(1)}
              </span>
            </div>
            <div className="overflow-x-auto">
              <table className="w-full font-mono tabular-nums text-[9.5px] border-collapse">
                <thead>
                  <tr className="border-b border-slate-800 text-slate-400">
                    <th className="py-1 text-left">J</th>
                    <th className="py-1 text-right">M·q̈</th>
                    <th className="py-1 text-right">C·q̇</th>
                    <th className="py-1 text-right">G(q)</th>
                    <th className="py-1 text-right">Vis</th>
                    <th className="py-1 text-right">Coul</th>
                    <th className="py-1 text-right">τ Tot</th>
                  </tr>
                </thead>
                <tbody className="divide-y divide-slate-800/60">
                  {dhRows.map((row, i) => (
                    <tr key={row.id}>
                      <td className="py-1 text-slate-300">J{i + 1}</td>
                      <td className="py-1 text-right text-[#B2C1C5]">{fmt(decomp.inertialVec[i], 2)}</td>
                      <td className="py-1 text-right text-slate-300">{fmt(decomp.velocityVec[i], 2)}</td>
                      <td className="py-1 text-right text-amber-200">{fmt(decomp.gravityVec[i], 2)}</td>
                      <td className="py-1 text-right text-slate-400">{fmt(decomp.viscousFrictionVec[i], 2)}</td>
                      <td className="py-1 text-right text-slate-400">{fmt(decomp.coulombFrictionVec[i], 2)}</td>
                      <td className="py-1 text-right text-[#E8E9E2] font-semibold">
                        {fmt(decomp.totalEffort[i], 2)}
                      </td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>

            <div className="pt-1.5 border-t border-slate-800/70 grid grid-cols-3 gap-1.5 font-mono tabular-nums text-[10px]">
              <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
                <span className="text-slate-400 block">Kinetic K</span>
                <span className="text-[#E8E9E2]">{fmt(breakdown.kineticEnergy, 3)} J</span>
              </div>
              <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
                <span className="text-slate-400 block">Potential U</span>
                <span className="text-amber-200">{fmt(breakdown.potentialEnergy, 3)} J</span>
              </div>
              <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
                <span className="text-slate-400 block">Total E</span>
                <span className="text-slate-100">{fmt(breakdown.totalEnergy, 3)} J</span>
              </div>
            </div>

            {energyReport && (
              <div className="grid grid-cols-2 gap-1.5 font-mono tabular-nums text-[9.5px] text-slate-300">
                <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
                  <span className="text-slate-400 block">Actuator Power Στq̇</span>
                  <span className="text-[#E8E9E2]">{fmt(energyReport.totalActuatorPower, 3)} W</span>
                </div>
                <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
                  <span className="text-slate-400 block">Friction Heat Power</span>
                  <span className="text-amber-200">{fmt(energyReport.frictionDissipationPower, 3)} W</span>
                </div>
              </div>
            )}
            {simDeltaE && (
              <div className="text-[9.5px] font-mono text-slate-400">
                Last Control Sim ΔE: {fmt(simDeltaE.dE, 3)} J (ΔK {fmt(simDeltaE.dKE, 3)} J, ΔU {fmt(simDeltaE.dPE, 3)} J)
              </div>
            )}
          </div>

          {/* Comparative Dynamics Experiments */}
          <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
            <div className="text-[11px] font-semibold text-slate-200">
              Comparative Dynamics Experiments
            </div>
            <div className="flex flex-wrap gap-1">
              {(
                [
                  ['static-grav', 'Static Gravity'],
                  ['friction', 'Friction On/Off'],
                  ['inertia', '1× vs 2× Inertia'],
                  ['zero-g', 'Zero-G vs Earth'],
                  ['pose', 'Config q vs q′'],
                ] as const
              ).map(([id, lbl]) => (
                <button
                  key={id}
                  type="button"
                  onClick={() => runDynExperiment(id)}
                  className="px-2 py-0.5 text-[9.5px] font-medium text-amber-200 bg-[#405B72] hover:bg-[#71899B]/50 border border-amber-500/40 rounded cursor-pointer"
                >
                  {lbl}
                </button>
              ))}
            </div>
            {dynCompResult && (
              <div className="p-2 rounded bg-[#26394D] border border-slate-800 font-mono text-[9.5px] space-y-1">
                <div className="text-slate-300 font-sans font-medium">
                  {dynCompResult.baselineLabel} vs {dynCompResult.variantLabel}
                </div>
                {dhRows.map((_, i) => (
                  <div key={i} className="flex justify-between text-slate-400">
                    <span>J{i + 1}:</span>
                    <span>
                      {fmt(dynCompResult.baseline.totalEffort[i], 2)} →{' '}
                      <span className="text-[#E8E9E2]">{fmt(dynCompResult.variant.totalEffort[i], 2)}</span>{' '}
                      (Δ {fmt(dynCompResult.effortDelta[i], 2)})
                    </span>
                  </div>
                ))}
              </div>
            )}
          </div>

          {/* Mass Matrix M(q) */}
          <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1.5">
            <div className="flex items-center justify-between text-[10px]">
              <span className="font-semibold text-slate-200 text-[11px]">
                Inertia Matrix M(q) ({dhRows.length}×{dhRows.length})
              </span>
              <span
                className={
                  breakdown.isMassPositiveDefinite ? 'text-emerald-300' : 'text-rose-300'
                }
              >
                {breakdown.isMassPositiveDefinite ? 'SPD Verified' : 'Non-SPD!'}
              </span>
            </div>
            <div className="overflow-x-auto">
              <table className="w-full font-mono tabular-nums text-[10px] border-collapse">
                <tbody>
                  {breakdown.M.map((row, r) => (
                    <tr key={r} className="border-b border-slate-800/50">
                      {row.map((val, c) => (
                        <td
                          key={c}
                          className={`py-0.5 px-1 text-right ${
                            r === c ? 'text-[#E8E9E2] font-semibold' : 'text-slate-400'
                          }`}
                        >
                          {fmt(val, 3)}
                        </td>
                      ))}
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>
            <div className="text-[9px] font-mono text-slate-400">
              Symmetry err: {breakdown.massSymmetryError.toExponential(1)} · λ_min(M):{' '}
              {breakdown.massMinEigenvalue.toExponential(2)}
            </div>
          </div>
        </>
      )}
    </div>
  );
}

export function TrajectoryLabPanel() {
  const dhRows = useLabStore((s) => s.dhRows);
  const trajMethod = useLabStore((s) => s.trajMethod);
  const trajStartQ = useLabStore((s) => s.trajStartQ);
  const trajTargetQ = useLabStore((s) => s.trajTargetQ);
  const trajDuration = useLabStore((s) => s.trajDuration);
  const trajVMax = useLabStore((s) => s.trajVMax);
  const trajAMax = useLabStore((s) => s.trajAMax);
  const trajResult = useLabStore((s) => s.trajResult);
  const trajPlaying = useLabStore((s) => s.trajPlaying);
  const trajTime = useLabStore((s) => s.trajTime);
  const trajSpeed = useLabStore((s) => s.trajSpeed);

  const setTrajMethod = useLabStore((s) => s.setTrajMethod);
  const setTrajStartQ = useLabStore((s) => s.setTrajStartQ);
  const setTrajTargetQ = useLabStore((s) => s.setTrajTargetQ);
  const setTrajDuration = useLabStore((s) => s.setTrajDuration);
  const setTrajVMax = useLabStore((s) => s.setTrajVMax);
  const setTrajAMax = useLabStore((s) => s.setTrajAMax);
  const generateTrajectory = useLabStore((s) => s.generateTrajectory);
  const setTrajPlaying = useLabStore((s) => s.setTrajPlaying);
  const setTrajTime = useLabStore((s) => s.setTrajTime);
  const setTrajSpeed = useLabStore((s) => s.setTrajSpeed);
  const resetTrajectoryPlayback = useLabStore((s) => s.resetTrajectoryPlayback);

  const [selectedJoint, setSelectedJoint] = useState(0);
  const safeJ = Math.min(selectedJoint, dhRows.length - 1);
  const rowJ = dhRows[safeJ];
  const isRevJ = rowJ?.jointType === 'R';

  const plotData = useMemo(() => {
    if (!trajResult) return null;
    const scale = isRevJ ? RAD2DEG : 1;
    return {
      times: trajResult.samples.map((s) => s.t),
      pos: trajResult.samples.map((s) => (s.q[safeJ] ?? 0) * scale),
      vel: trajResult.samples.map((s) => (s.qDot[safeJ] ?? 0) * scale),
      acc: trajResult.samples.map((s) => (s.qDDot[safeJ] ?? 0) * scale),
    };
  }, [trajResult, safeJ, isRevJ]);

  return (
    <div className="space-y-3">
      {/* Method Selector */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="text-[11px] font-semibold text-slate-200">
          Joint-Space Trajectory Generator
        </div>
        <div className="grid grid-cols-3 gap-1 p-1 bg-[#26394D] border border-slate-800 rounded">
          {(
            [
              ['cubic', 'Cubic'],
              ['quintic', 'Quintic'],
              ['trapezoidal', 'Trapezoidal'],
            ] as Array<[TrajectoryMethod, string]>
          ).map(([id, label]) => (
            <button
              key={id}
              type="button"
              onClick={() => setTrajMethod(id)}
              className={`py-1 text-[10px] font-medium rounded cursor-pointer ${
                trajMethod === id
                  ? 'bg-[#71899B]/30 text-[#E8E9E2] border border-[#71899B]'
                  : 'text-slate-400 hover:text-slate-200 border border-transparent'
              }`}
            >
              {label}
            </button>
          ))}
        </div>

        <div className="flex items-center justify-between gap-2 text-[11px]">
          <span className="text-slate-300">Requested Duration (s)</span>
          <input
            type="number"
            step={0.2}
            min={0.2}
            max={10}
            aria-label="Trajectory duration"
            value={trajDuration}
            onChange={(e) => setTrajDuration(Number(e.target.value))}
            className="w-20 px-1.5 py-0.5 text-right font-mono text-[11px] text-slate-100 bg-[#26394D] border border-slate-700 rounded"
          />
        </div>

        {/* Joint Waypoints */}
        <div className="space-y-1.5">
          {dhRows.map((row, idx) => {
            const isRev = row.jointType === 'R';
            const scale = isRev ? RAD2DEG : 1;
            const unit = isRev ? '°' : 'm';
            return (
              <div key={row.id} className="p-1.5 rounded bg-[#26394D] border border-slate-800/90 space-y-1">
                <div className="flex items-center justify-between text-[10px]">
                  <span className="font-mono text-slate-200">
                    J{idx + 1} ({row.jointType})
                  </span>
                  <span className="font-mono text-slate-400">
                    v_max {(trajVMax[idx] ?? 2).toFixed(1)} · a_max {(trajAMax[idx] ?? 4).toFixed(1)}
                  </span>
                </div>
                <div className="grid grid-cols-4 gap-1 text-[9px] font-mono">
                  <label>
                    <span className="text-slate-400 block">Start({unit})</span>
                    <input
                      type="number"
                      step={isRev ? 5 : 0.02}
                      aria-label={`Traj start ${idx + 1}`}
                      value={Number(((trajStartQ[idx] ?? 0) * scale).toFixed(isRev ? 1 : 3))}
                      onChange={(e) => {
                        const v = Number(e.target.value);
                        if (Number.isFinite(v)) setTrajStartQ(idx, v / scale);
                      }}
                      className="w-full px-1 py-0.5 text-slate-100 bg-[#141E2B] border border-slate-700 rounded"
                    />
                  </label>
                  <label>
                    <span className="text-slate-400 block">Goal({unit})</span>
                    <input
                      type="number"
                      step={isRev ? 5 : 0.02}
                      aria-label={`Traj target ${idx + 1}`}
                      value={Number(((trajTargetQ[idx] ?? 0) * scale).toFixed(isRev ? 1 : 3))}
                      onChange={(e) => {
                        const v = Number(e.target.value);
                        if (Number.isFinite(v)) setTrajTargetQ(idx, v / scale);
                      }}
                      className="w-full px-1 py-0.5 text-[#E8E9E2] bg-[#141E2B] border border-slate-700 rounded"
                    />
                  </label>
                  <label>
                    <span className="text-slate-400 block">v_max</span>
                    <input
                      type="number"
                      step={0.2}
                      min={0.1}
                      aria-label={`Traj vMax ${idx + 1}`}
                      value={Number((trajVMax[idx] ?? 2).toFixed(2))}
                      onChange={(e) => setTrajVMax(idx, Number(e.target.value))}
                      className="w-full px-1 py-0.5 text-slate-200 bg-[#141E2B] border border-slate-700 rounded"
                    />
                  </label>
                  <label>
                    <span className="text-slate-400 block">a_max</span>
                    <input
                      type="number"
                      step={0.5}
                      min={0.1}
                      aria-label={`Traj aMax ${idx + 1}`}
                      value={Number((trajAMax[idx] ?? 4).toFixed(2))}
                      onChange={(e) => setTrajAMax(idx, Number(e.target.value))}
                      className="w-full px-1 py-0.5 text-slate-200 bg-[#141E2B] border border-slate-700 rounded"
                    />
                  </label>
                </div>
              </div>
            );
          })}
        </div>

        <button
          type="button"
          onClick={() => generateTrajectory()}
          className="w-full flex items-center justify-center gap-1.5 px-3 py-1.5 text-xs font-semibold text-slate-950 bg-[#71899B] hover:bg-[#B2C1C5] rounded-md transition-colors cursor-pointer"
        >
          <Activity className="w-3.5 h-3.5" />
          <span>Generate Synchronized Trajectory</span>
        </button>
      </div>

      {/* Playback & Graphs */}
      {trajResult && plotData && (
        <div className="space-y-2.5">
          <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
            <div className="flex items-center justify-between text-[10px]">
              <span className="font-medium text-slate-200">
                Playback · t = {trajTime.toFixed(2)} / {trajResult.duration.toFixed(2)} s
              </span>
              <span className="font-mono text-amber-300">
                {trajSpeed}×
              </span>
            </div>

            <input
              type="range"
              aria-label="Trajectory timeline"
              min={0}
              max={trajResult.duration}
              step={0.01}
              value={trajTime}
              onChange={(e) => setTrajTime(Number(e.target.value))}
              className="eng-slider"
            />

            <div className="flex items-center justify-between gap-1.5">
              <div className="flex items-center gap-1">
                <button
                  type="button"
                  onClick={() => setTrajPlaying(!trajPlaying)}
                  className="flex items-center gap-1 px-2.5 py-1 text-[10px] font-semibold text-slate-950 bg-amber-400 hover:bg-amber-300 rounded cursor-pointer"
                >
                  {trajPlaying ? <Pause className="w-3 h-3" /> : <Play className="w-3 h-3" />}
                  <span>{trajPlaying ? 'Pause' : trajTime > 0 && trajTime < trajResult.duration ? 'Resume' : 'Play'}</span>
                </button>
                <button
                  type="button"
                  onClick={resetTrajectoryPlayback}
                  className="flex items-center gap-1 px-2 py-1 text-[10px] text-slate-200 bg-[#405B72] hover:bg-[#71899B]/50 border border-slate-700 rounded cursor-pointer"
                >
                  <RotateCcw className="w-3 h-3" />
                  <span>Reset</span>
                </button>
              </div>
              <div className="flex items-center gap-1">
                {[0.5, 1, 2].map((sp) => (
                  <button
                    key={sp}
                    type="button"
                    onClick={() => setTrajSpeed(sp)}
                    className={`px-1.5 py-0.5 text-[9px] font-mono rounded border cursor-pointer ${
                      trajSpeed === sp
                        ? 'bg-[#71899B]/30 text-[#E8E9E2] border-[#71899B]'
                        : 'bg-[#26394D] text-slate-400 border-slate-800'
                    }`}
                  >
                    {sp}×
                  </button>
                ))}
              </div>
            </div>
          </div>

          {/* Joint selector for plots */}
          <div className="flex items-center gap-1 flex-wrap">
            {dhRows.map((row, idx) => (
              <button
                key={row.id}
                type="button"
                onClick={() => setSelectedJoint(idx)}
                className={`px-2 py-0.5 text-[10px] font-mono rounded border cursor-pointer ${
                  safeJ === idx
                    ? 'bg-[#71899B]/30 text-[#E8E9E2] border-[#71899B]'
                    : 'bg-[#141E2B] text-slate-400 border-slate-800'
                }`}
              >
                J{idx + 1}
              </button>
            ))}
          </div>

          <MiniSVGChart
            title={`J${safeJ + 1} Position q(t)`}
            unit={isRevJ ? 'deg' : 'm'}
            times={plotData.times}
            series={[{ label: 'q', color: '#22D3EE', values: plotData.pos }]}
            cursorTime={trajTime}
          />
          <MiniSVGChart
            title={`J${safeJ + 1} Velocity q̇(t)`}
            unit={isRevJ ? 'deg/s' : 'm/s'}
            times={plotData.times}
            series={[{ label: 'q̇', color: '#34D399', values: plotData.vel }]}
            cursorTime={trajTime}
          />
          <MiniSVGChart
            title={`J${safeJ + 1} Acceleration q̈(t)`}
            unit={isRevJ ? 'deg/s²' : 'm/s²'}
            times={plotData.times}
            series={[{ label: 'q̈', color: '#F59E0B', values: plotData.acc }]}
            cursorTime={trajTime}
          />
        </div>
      )}
    </div>
  );
}

export function MotionControlLabPanel() {
  const robotId = useLabStore((s) => s.robotId);
  const dhRows = useLabStore((s) => s.dhRows);
  const q = useLabStore((s) => s.q);
  const linkInertialParams = useLabStore((s) => s.linkInertialParams);
  const ctrlGains = useLabStore((s) => s.ctrlGains);
  const ctrlGravityComp = useLabStore((s) => s.ctrlGravityComp);
  const ctrlEnforceLimits = useLabStore((s) => s.ctrlEnforceLimits);
  const ctrlDuration = useLabStore((s) => s.ctrlDuration);
  const ctrlSimResult = useLabStore((s) => s.ctrlSimResult);
  const ctrlPlaying = useLabStore((s) => s.ctrlPlaying);
  const ctrlPlayTime = useLabStore((s) => s.ctrlPlayTime);
  const ctrlArchitecture = useLabStore((s) => s.ctrlArchitecture);
  const ctrlMismatchScale = useLabStore((s) => s.ctrlMismatchScale);
  const ctrlComparisonReport = useLabStore((s) => s.ctrlComparisonReport);

  const setCtrlGain = useLabStore((s) => s.setCtrlGain);
  const setCtrlGravityComp = useLabStore((s) => s.setCtrlGravityComp);
  const setCtrlEnforceLimits = useLabStore((s) => s.setCtrlEnforceLimits);
  const setCtrlDuration = useLabStore((s) => s.setCtrlDuration);
  const runClosedLoopSimulation = useLabStore((s) => s.runClosedLoopSimulation);
  const setCtrlPlaying = useLabStore((s) => s.setCtrlPlaying);
  const setCtrlPlayTime = useLabStore((s) => s.setCtrlPlayTime);
  const resetControlDefaults = useLabStore((s) => s.resetControlDefaults);
  const setCtrlArchitecture = useLabStore((s) => s.setCtrlArchitecture);
  const setCtrlMismatchScale = useLabStore((s) => s.setCtrlMismatchScale);
  const runControllerComparison = useLabStore((s) => s.runControllerComparison);

  const [selectedJoint, setSelectedJoint] = useState(0);
  const [eduOpen, setEduOpen] = useState(false);
  const safeJ = Math.min(selectedJoint, dhRows.length - 1);
  const rowJ = dhRows[safeJ];
  const isRevJ = rowJ?.jointType === 'R';
  const gainsJ = ctrlGains[safeJ] ?? { kp: 50, ki: 10, kd: 10, effortLimit: 40 };

  const opSpace = useMemo(
    () => analyzeOperationalSpaceInertia(dhRows, q, linkInertialParams, robotId),
    [dhRows, q, linkInertialParams, robotId]
  );

  const plotData = useMemo(() => {
    if (!ctrlSimResult || ctrlSimResult.samples.length === 0) return null;
    const scale = isRevJ ? RAD2DEG : 1;
    return {
      times: ctrlSimResult.samples.map((s) => s.t),
      qRef: ctrlSimResult.samples.map((s) => (s.qRef[safeJ] ?? 0) * scale),
      qAct: ctrlSimResult.samples.map((s) => (s.q[safeJ] ?? 0) * scale),
      err: ctrlSimResult.samples.map((s) => (s.error[safeJ] ?? 0) * scale),
      effort: ctrlSimResult.samples.map((s) => s.effort[safeJ] ?? 0),
    };
  }, [ctrlSimResult, safeJ, isRevJ]);

  const metricJ = ctrlSimResult?.jointMetrics[safeJ];

  return (
    <div className="space-y-3">
      {/* Controller Architecture & Options */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="flex items-center justify-between">
          <div className="flex items-center gap-1.5">
            <Sliders className="w-3.5 h-3.5 text-[#B2C1C5]" />
            <span className="text-[11px] font-semibold text-slate-200">
              Closed-Loop RNEA + PID Servo
            </span>
          </div>
          <button
            type="button"
            onClick={resetControlDefaults}
            className="flex items-center gap-1 px-1.5 py-0.5 text-[10px] text-slate-300 bg-[#405B72] hover:bg-[#71899B]/50 border border-slate-700/80 rounded cursor-pointer"
          >
            <RotateCcw className="w-2.5 h-2.5" />
            <span>Defaults</span>
          </button>
        </div>

        <div className="grid grid-cols-3 gap-1">
          {(
            [
              ['pid', 'PID'],
              ['pid-gravity', 'PID + G(q)'],
              ['computed-torque', 'Computed-τ'],
            ] as Array<[ControllerArchitecture, string]>
          ).map(([arch, lbl]) => (
            <button
              key={arch}
              type="button"
              onClick={() => setCtrlArchitecture(arch)}
              className={`px-1.5 py-1 text-[10px] font-medium rounded border cursor-pointer ${
                ctrlArchitecture === arch
                  ? 'bg-amber-500/20 text-amber-200 border-amber-500/50'
                  : 'bg-[#26394D] text-slate-400 border-slate-800 hover:text-slate-200'
              }`}
            >
              {lbl}
            </button>
          ))}
        </div>

        <EquationBlock
          compact
          variant="governing"
          math={
            ctrlArchitecture === 'computed-torque'
              ? String.raw`\tau = \hat{M}(q)\big(\ddot{q}_d + K_d \dot{e} + K_p e\big) + \hat{C}(q,\dot{q})\dot{q} + \hat{G}(q) + \hat{F}(\dot{q})`
              : String.raw`\tau_{\mathrm{cmd}} = K_p e + K_i \!\int e\,dt - K_d \dot{q} + G(q)`
          }
          notation={[
            { symbol: String.raw`e,\,\dot{e}`, meaning: 'Tracking error q_d - q and velocity error', unit: 'rad or m' },
          ]}
        />

        <div className="space-y-1.5 text-[11px]">
          <label className="flex items-center justify-between text-slate-300 cursor-pointer">
            <span>Gravity Compensation +G(q)</span>
            <input
              type="checkbox"
              checked={ctrlGravityComp}
              disabled={ctrlArchitecture === 'computed-torque'}
              onChange={(e) => setCtrlGravityComp(e.target.checked)}
              className="accent-[#71899B]"
            />
          </label>
          <div className="space-y-0.5">
            <div className="flex justify-between text-[10px] text-slate-300">
              <span>Controller Model Mass Scale (Mismatch)</span>
              <span className="font-mono text-amber-300">{(ctrlMismatchScale * 100).toFixed(0)}%</span>
            </div>
            <input
              type="range"
              aria-label="Controller model mass mismatch scale"
              min={0.5}
              max={1.5}
              step={0.05}
              value={ctrlMismatchScale}
              onChange={(e) => setCtrlMismatchScale(Number(e.target.value))}
              className="eng-slider"
            />
          </div>
          <label className="flex items-center justify-between text-slate-300 cursor-pointer">
            <span>Enforce Motor Effort Limits</span>
            <input
              type="checkbox"
              checked={ctrlEnforceLimits}
              onChange={(e) => setCtrlEnforceLimits(e.target.checked)}
              className="accent-amber-400"
            />
          </label>
          {!ctrlEnforceLimits && (
            <p className="text-[10px] text-amber-300 leading-snug">
              Idealized unlimited actuator effort active (unbounded torque/force).
            </p>
          )}
          <div className="flex items-center justify-between">
            <span className="text-slate-300">Simulation Duration (s)</span>
            <input
              type="number"
              step={0.5}
              min={0.4}
              max={8}
              aria-label="Control simulation duration"
              value={ctrlDuration}
              onChange={(e) => setCtrlDuration(Number(e.target.value))}
              className="w-20 px-1.5 py-0.5 text-right font-mono text-[11px] text-slate-100 bg-[#26394D] border border-slate-700 rounded"
            />
          </div>
        </div>

        {/* Per-Joint Gain Editor */}
        <div className="pt-1 border-t border-slate-800/70 space-y-1.5">
          <div className="flex items-center gap-1 flex-wrap">
            {dhRows.map((row, idx) => (
              <button
                key={row.id}
                type="button"
                onClick={() => setSelectedJoint(idx)}
                className={`px-2 py-0.5 text-[10px] font-mono rounded border cursor-pointer ${
                  safeJ === idx
                    ? 'bg-[#71899B]/30 text-[#E8E9E2] border-[#71899B]'
                    : 'bg-[#26394D] text-slate-400 border-slate-800'
                }`}
              >
                J{idx + 1}({row.jointType})
              </button>
            ))}
          </div>

          <div className="grid grid-cols-4 gap-1 font-mono text-[10px]">
            {(
              [
                ['kp', 'Kp'],
                ['ki', 'Ki'],
                ['kd', 'Kd'],
                ['effortLimit', isRevJ ? 'τmax(N·m)' : 'Fmax(N)'],
              ] as const
            ).map(([field, lbl]) => (
              <label key={field}>
                <span className="text-[9px] text-slate-400 block truncate">{lbl}</span>
                <input
                  type="number"
                  step={field === 'effortLimit' ? 5 : 2}
                  min={field === 'effortLimit' ? 0.5 : 0}
                  aria-label={`Joint ${safeJ + 1} ${field}`}
                  value={gainsJ[field]}
                  onChange={(e) => setCtrlGain(safeJ, field, Number(e.target.value))}
                  className="w-full px-1 py-0.5 text-slate-100 bg-[#26394D] border border-slate-700 rounded"
                />
              </label>
            ))}
          </div>
        </div>

        <div className="grid grid-cols-2 gap-1.5">
          <button
            type="button"
            onClick={() => runClosedLoopSimulation()}
            className="flex items-center justify-center gap-1.5 px-2.5 py-1.5 text-[11px] font-semibold text-slate-950 bg-[#71899B] hover:bg-[#B2C1C5] rounded-md transition-colors cursor-pointer"
          >
            <Play className="w-3.5 h-3.5" />
            <span>Run Active</span>
          </button>
          <button
            type="button"
            onClick={() => runControllerComparison()}
            className="flex items-center justify-center gap-1 px-2.5 py-1.5 text-[11px] font-semibold text-amber-200 bg-[#405B72] hover:bg-[#71899B]/50 border border-amber-500/45 rounded-md transition-colors cursor-pointer"
          >
            <Activity className="w-3.5 h-3.5" />
            <span>Compare All 3</span>
          </button>
        </div>
      </div>

      {/* Side-by-Side Controller Comparison */}
      {ctrlComparisonReport && (
        <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
          <div className="text-[11px] font-semibold text-slate-200">
            Controller Architecture Comparison (Same Reference &amp; Initial State)
          </div>
          <p className="text-[9.5px] text-slate-400">{ctrlComparisonReport.controllerMassScaleNote}</p>
          <div className="overflow-x-auto">
            <table className="w-full font-mono tabular-nums text-[9.5px] border-collapse">
              <thead>
                <tr className="border-b border-slate-800 text-slate-400">
                  <th className="py-1 text-left">Controller</th>
                  <th className="py-1 text-right">RMS</th>
                  <th className="py-1 text-right">Max</th>
                  <th className="py-1 text-right">Peak τ</th>
                  <th className="py-1 text-right">Sat</th>
                </tr>
              </thead>
              <tbody className="divide-y divide-slate-800/60">
                {[ctrlComparisonReport.pid, ctrlComparisonReport.pidGravity, ctrlComparisonReport.computedTorque].map(
                  (run) => (
                    <tr key={run.architecture}>
                      <td className="py-1 text-slate-200 font-sans truncate max-w-[100px]">
                        {run.architecture === 'pid'
                          ? 'PID'
                          : run.architecture === 'pid-gravity'
                          ? 'PID + G'
                          : 'Computed-τ'}
                      </td>
                      <td className="py-1 text-right text-[#E8E9E2]">
                        {Number.isFinite(run.overallRmsPosError) ? fmt(run.overallRmsPosError, 4) : 'Div'}
                      </td>
                      <td className="py-1 text-right text-amber-200">
                        {Number.isFinite(run.overallMaxPosError) ? fmt(run.overallMaxPosError, 4) : 'Div'}
                      </td>
                      <td className="py-1 text-right text-slate-300">{fmt(run.peakEffortAllJoints, 1)}</td>
                      <td className="py-1 text-right text-slate-400">{run.totalSaturationEvents}</td>
                    </tr>
                  )
                )}
              </tbody>
            </table>
          </div>

          {ctrlComparisonReport.pid.samples.length > 0 &&
            ctrlComparisonReport.computedTorque.samples.length > 0 && (
              <MiniSVGChart
                title={`J${safeJ + 1} Error: PID vs PID+G vs Computed-τ`}
                unit={isRevJ ? 'deg' : 'm'}
                times={ctrlComparisonReport.computedTorque.samples.map((s) => s.t)}
                series={[
                  {
                    label: 'PID',
                    color: '#F43F5E',
                    values: ctrlComparisonReport.pid.samples.map(
                      (s) => (s.error[safeJ] ?? 0) * (isRevJ ? RAD2DEG : 1)
                    ),
                  },
                  {
                    label: 'PID+G',
                    color: '#F59E0B',
                    values: ctrlComparisonReport.pidGravity.samples.map(
                      (s) => (s.error[safeJ] ?? 0) * (isRevJ ? RAD2DEG : 1)
                    ),
                  },
                  {
                    label: 'CTC',
                    color: '#22D3EE',
                    values: ctrlComparisonReport.computedTorque.samples.map(
                      (s) => (s.error[safeJ] ?? 0) * (isRevJ ? RAD2DEG : 1)
                    ),
                  },
                ]}
              />
            )}
        </div>
      )}

      {/* Operational-Space Inertia Analysis Λ(q) */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1.5">
        <div className="flex items-center justify-between text-[10.5px]">
          <span className="font-semibold text-slate-200">Operational-Space Inertia Λ(q)</span>
          <span
            className={`px-1.5 py-0.5 rounded font-mono text-[9px] ${
              opSpace.isSingular
                ? 'bg-rose-500/20 text-rose-300 border border-rose-500/40'
                : 'bg-emerald-500/15 text-emerald-300 border border-emerald-500/35'
            }`}
          >
            {opSpace.isSingular ? 'Damped (Singular)' : 'Full Rank'}
          </span>
        </div>
        <EquationBlock
          compact
          variant="matrix"
          math={String.raw`\Lambda(q) = \big[\,J(q)\,M(q)^{-1} J(q)^T\,\big]^{-1}`}
        />
        <div className="text-[10px] font-mono text-slate-300">{opSpace.taskLabel}</div>
        <div className="text-[9.5px] font-mono text-slate-400">{opSpace.statusMessage}</div>
        {opSpace.valid && opSpace.lambdaMatrix.length > 0 && (
          <div className="overflow-x-auto">
            <table className="w-full font-mono tabular-nums text-[9.5px] border-collapse">
              <tbody>
                {opSpace.lambdaMatrix.map((row, r) => (
                  <tr key={r} className="border-b border-slate-800/50">
                    {row.map((val, c) => (
                      <td
                        key={c}
                        className={`py-0.5 px-1 text-right ${
                          r === c ? 'text-[#E8E9E2] font-semibold' : 'text-slate-400'
                        }`}
                      >
                        {fmt(val, 3)}
                      </td>
                    ))}
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
        )}
        <p className="text-[9.5px] text-slate-400 leading-snug">{opSpace.controlLawNote}</p>
      </div>

      {/* Educational Guide Accordion */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1.5">
        <button
          type="button"
          onClick={() => setEduOpen(!eduOpen)}
          className="text-[10.5px] font-semibold text-[#E8E9E2] hover:text-[#E8E9E2] cursor-pointer"
        >
          {eduOpen ? 'Hide Control Theory & Hardware Notes' : 'Show Control Theory & Hardware Notes'}
        </button>
        {eduOpen && (
          <div className="text-[10px] text-slate-300 space-y-1 leading-relaxed">
            <div>• <strong>Feedback vs Model Compensation:</strong> Pure PID reacts after errors occur; adding G(q) or full inverse dynamics M(q)q̈_d+C+G linearizes nonlinear coupling before errors grow.</div>
            <div>• <strong>Model Mismatch Sensitivity:</strong> Computed-Torque requires accurate masses/inertias; scaling controller mass away from 100% leaves residual acceleration errors that feedback gains Kp, Kd must absorb.</div>
            <div>• <strong>Saturation, Singularities &amp; Hardware:</strong> Effort clamping induces overshoot and phase lag; kinematic singularities blow up J⁻ᵀ and Λ(q); real manipulators also exhibit gear backlash, unmodeled flexibilities, sensor quantization, and communication latency absent from ideal continuous models.</div>
          </div>
        )}
      </div>

      {/* Simulation Output, Warnings, Playback & Plots */}
      {ctrlSimResult && (
        <div className="space-y-2.5">
          <div
            className={`p-2 rounded-md border text-[10px] ${
              ctrlSimResult.status === 'completed'
                ? 'bg-emerald-950/30 border-emerald-500/40 text-emerald-200'
                : 'bg-rose-950/35 border-rose-500/45 text-rose-200'
            }`}
          >
            <div className="flex items-center gap-1.5 font-medium">
              {ctrlSimResult.status === 'completed' ? (
                <CheckCircle2 className="w-3.5 h-3.5 text-emerald-400 shrink-0" />
              ) : (
                <AlertTriangle className="w-3.5 h-3.5 text-rose-400 shrink-0" />
              )}
              <span>{ctrlSimResult.statusMessage}</span>
            </div>
            {ctrlSimResult.warnings.length > 0 && (
              <ul className="mt-1 space-y-0.5 text-amber-200">
                {ctrlSimResult.warnings.slice(0, 4).map((w, i) => (
                  <li key={i}>• {w}</li>
                ))}
              </ul>
            )}
          </div>

          {ctrlSimResult.samples.length > 0 && (
            <div className="p-2 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1.5">
              <div className="flex items-center justify-between text-[10px]">
                <span className="text-slate-200">
                  3D Replay · t = {ctrlPlayTime.toFixed(2)} / {ctrlSimResult.duration.toFixed(2)} s
                </span>
                <button
                  type="button"
                  onClick={() => setCtrlPlaying(!ctrlPlaying)}
                  className="flex items-center gap-1 px-2 py-0.5 text-[10px] font-semibold text-slate-950 bg-amber-400 hover:bg-amber-300 rounded cursor-pointer"
                >
                  {ctrlPlaying ? <Pause className="w-2.5 h-2.5" /> : <Play className="w-2.5 h-2.5" />}
                  <span>{ctrlPlaying ? 'Pause' : 'Play'}</span>
                </button>
              </div>
              <input
                type="range"
                aria-label="Control replay timeline"
                min={0}
                max={ctrlSimResult.duration}
                step={0.01}
                value={ctrlPlayTime}
                onChange={(e) => setCtrlPlayTime(Number(e.target.value))}
                className="eng-slider"
              />
            </div>
          )}

          {metricJ && (
            <div className="p-2 rounded-md bg-[#141E2B] border border-slate-800/85 grid grid-cols-3 gap-1.5 font-mono tabular-nums text-[10px]">
              <div>
                <span className="text-slate-400 block">RMS Err</span>
                <span className="text-[#E8E9E2]">
                  {fmt(metricJ.rmsError * (isRevJ ? RAD2DEG : 1), 3)} {isRevJ ? '°' : 'm'}
                </span>
              </div>
              <div>
                <span className="text-slate-400 block">Max Err</span>
                <span className="text-amber-200">
                  {fmt(metricJ.maxAbsError * (isRevJ ? RAD2DEG : 1), 3)} {isRevJ ? '°' : 'm'}
                </span>
              </div>
              <div>
                <span className="text-slate-400 block">Sat Time</span>
                <span className={metricJ.saturationDurationS > 0 ? 'text-rose-300' : 'text-emerald-300'}>
                  {metricJ.saturationDurationS.toFixed(2)}s ({metricJ.saturationPct.toFixed(0)}%)
                </span>
              </div>
            </div>
          )}

          {plotData && (
            <>
              <MiniSVGChart
                title={`J${safeJ + 1} Tracking (Ref vs Actual)`}
                unit={isRevJ ? 'deg' : 'm'}
                times={plotData.times}
                series={[
                  { label: 'ref', color: '#64748B', values: plotData.qRef },
                  { label: 'act', color: '#22D3EE', values: plotData.qAct },
                ]}
                cursorTime={ctrlPlayTime}
              />
              <MiniSVGChart
                title={`J${safeJ + 1} Tracking Error`}
                unit={isRevJ ? 'deg' : 'm'}
                times={plotData.times}
                series={[{ label: 'err', color: '#F43F5E', values: plotData.err }]}
                cursorTime={ctrlPlayTime}
              />
              <MiniSVGChart
                title={`J${safeJ + 1} Effort Output`}
                unit={isRevJ ? 'N·m' : 'N'}
                times={plotData.times}
                series={[{ label: 'τ', color: '#F59E0B', values: plotData.effort }]}
                cursorTime={ctrlPlayTime}
              />
            </>
          )}
        </div>
      )}
    </div>
  );
}
