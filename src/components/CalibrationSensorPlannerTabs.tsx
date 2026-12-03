import { useMemo } from 'react';
import {
  Activity,
  AlertTriangle,
  CheckCircle2,
  Compass,
  Pause,
  Play,
  Sliders,
  Waypoints,
} from 'lucide-react';
import { formatJointOffset } from '../math/calibration';
import { cleanZero, RAD2DEG } from '../math/matrix';
import { ROBOT_PRESETS } from '../math/robots';
import { useLabStore } from '../store/useLabStore';
import { MathTex } from './MathTex';

function fmt(n: number, d = 3): string {
  return Number.isFinite(n) ? cleanZero(n, 1e-8).toFixed(d) : 'NaN';
}

function SimpleChart({
  title,
  unit,
  times,
  series,
}: {
  title: string;
  unit: string;
  times: number[];
  series: Array<{ label: string; color: string; values: number[] }>;
}) {
  const w = 260;
  const h = 86;
  const padL = 28;
  const padR = 8;
  const padT = 8;
  const padB = 12;
  const pw = w - padL - padR;
  const ph = h - padT - padB;

  const { minY, maxY, maxT } = useMemo(() => {
    let mn = Infinity;
    let mx = -Infinity;
    for (const s of series) {
      for (const v of s.values) {
        if (Number.isFinite(v)) {
          mn = Math.min(mn, v);
          mx = Math.max(mx, v);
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
    return { minY: mn, maxY: mx, maxT: Math.max(1e-4, times[times.length - 1] ?? 1) };
  }, [series, times]);

  const mapX = (t: number) => padL + (t / maxT) * pw;
  const mapY = (v: number) => padT + ph - ((v - minY) / (maxY - minY)) * ph;

  return (
    <div className="p-2 rounded bg-[#080B11] border border-slate-800/85 space-y-1">
      <div className="flex items-center justify-between text-[9.5px]">
        <span className="font-medium text-slate-300">
          {title} ({unit})
        </span>
        <div className="flex gap-2">
          {series.map((s) => (
            <span key={s.label} className="flex items-center gap-1 font-mono text-slate-400">
              <span className="w-2 h-0.5 inline-block" style={{ backgroundColor: s.color }} />
              {s.label}
            </span>
          ))}
        </div>
      </div>
      <svg viewBox={`0 0 ${w} ${h}`} className="w-full h-[84px] overflow-visible">
        <rect x={padL} y={padT} width={pw} height={ph} fill="none" stroke="#1E293B" strokeWidth={1} />
        <text x={2} y={padT + 8} fontSize={7} fill="#64748B" className="font-mono">
          {fmt(maxY, 2)}
        </text>
        <text x={2} y={padT + ph} fontSize={7} fill="#64748B" className="font-mono">
          {fmt(minY, 2)}
        </text>
        {series.map((s) => {
          const pts = s.values
            .map((v, idx) =>
              Number.isFinite(v) ? `${mapX(times[idx] ?? 0).toFixed(1)},${mapY(v).toFixed(1)}` : ''
            )
            .filter(Boolean)
            .join(' ');
          return <polyline key={s.label} fill="none" stroke={s.color} strokeWidth={1.35} points={pts} />;
        })}
      </svg>
    </div>
  );
}

export function CalibrationLabPanel() {
  const dhRows = useLabStore((s) => s.dhRows);
  const robotId = useLabStore((s) => s.robotId);
  const calibNoiseStdM = useLabStore((s) => s.calibNoiseStdM);
  const calibPoseCount = useLabStore((s) => s.calibPoseCount);
  const calibSeed = useLabStore((s) => s.calibSeed);
  const calibEstBase = useLabStore((s) => s.calibEstBase);
  const calibEstTool = useLabStore((s) => s.calibEstTool);
  const calibResult = useLabStore((s) => s.calibResult);

  const setCalibConfig = useLabStore((s) => s.setCalibConfig);
  const runCalibrationAction = useLabStore((s) => s.runCalibrationAction);

  return (
    <div className="space-y-3">
      <div className="p-2.5 rounded-md bg-[#080B11] border border-slate-800/85 space-y-1.5">
        <div className="flex items-center gap-1.5 text-[11px] font-semibold text-slate-200">
          <Compass className="w-3.5 h-3.5 text-cyan-400" />
          <span>Kinematic Calibration Lab · {ROBOT_PRESETS[robotId].shortName}</span>
        </div>
        <div className="overflow-x-auto text-slate-200">
          <MathTex
            display
            math={String.raw`\Delta\phi = \big(J_\phi^T J_\phi + \lambda I\big)^{-1} J_\phi^T \big(p_{\text{meas}} - p_{\text{FK}}(q,\phi)\big)`}
          />
        </div>
        <p className="text-[10px] text-amber-200/85 leading-snug">
          Uses damped Levenberg-Marquardt nonlinear least squares over synthetic seeded FK measurements (not physical metrology hardware).
        </p>
      </div>

      <div className="p-2.5 rounded-md bg-[#080B11] border border-slate-800/85 space-y-2 text-[10px]">
        <div className="grid grid-cols-3 gap-1.5 font-mono">
          <label>
            <span className="text-[9px] text-slate-400 block">Poses</span>
            <input
              type="number"
              min={6}
              max={60}
              value={calibPoseCount}
              onChange={(e) => setCalibConfig({ calibPoseCount: Number(e.target.value) })}
              className="w-full px-1 py-0.5 bg-[#0D111A] border border-slate-700 rounded text-slate-100"
            />
          </label>
          <label>
            <span className="text-[9px] text-slate-400 block">Noise (mm)</span>
            <input
              type="number"
              step={0.1}
              min={0}
              max={10}
              value={Number((calibNoiseStdM * 1000).toFixed(2))}
              onChange={(e) => setCalibConfig({ calibNoiseStdM: Math.max(0, Number(e.target.value)) / 1000 })}
              className="w-full px-1 py-0.5 bg-[#0D111A] border border-slate-700 rounded text-slate-100"
            />
          </label>
          <label>
            <span className="text-[9px] text-slate-400 block">Seed</span>
            <input
              type="number"
              value={calibSeed}
              onChange={(e) => setCalibConfig({ calibSeed: Number(e.target.value) || 1 })}
              className="w-full px-1 py-0.5 bg-[#0D111A] border border-slate-700 rounded text-slate-100"
            />
          </label>
        </div>

        <div className="flex items-center justify-between text-[10.5px]">
          <label className="flex items-center gap-1.5 text-slate-300 cursor-pointer">
            <input
              type="checkbox"
              checked={calibEstBase}
              onChange={(e) => setCalibConfig({ calibEstBase: e.target.checked })}
              className="accent-cyan-400"
            />
            Est. Base Offset
          </label>
          <label className="flex items-center gap-1.5 text-slate-300 cursor-pointer">
            <input
              type="checkbox"
              checked={calibEstTool}
              onChange={(e) => setCalibConfig({ calibEstTool: e.target.checked })}
              className="accent-amber-400"
            />
            Est. Tool Offset
          </label>
        </div>

        <button
          type="button"
          onClick={() => runCalibrationAction()}
          className="w-full py-1.5 px-3 rounded bg-cyan-400 hover:bg-cyan-300 text-slate-950 font-semibold text-xs cursor-pointer"
        >
          Run Synthetic Calibration
        </button>
      </div>

      {calibResult && (
        <div className="space-y-2">
          <div className="p-2 rounded bg-[#0B1E1A] border border-emerald-500/40 text-[10px] text-emerald-200 space-y-1">
            <div className="font-semibold">{calibResult.statusMessage}</div>
            <div className="font-mono text-[9.5px] text-slate-300">
              Identifiable modes: {calibResult.identifiableParamCount}/{calibResult.totalParamCount} · κ(J_φ):{' '}
              {Number.isFinite(calibResult.conditionNumber) ? calibResult.conditionNumber.toFixed(1) : '∞'}
            </div>
          </div>

          {calibResult.identifiabilityWarnings.map((w, i) => (
            <div key={i} className="p-2 rounded bg-[#231B0E] border border-amber-500/40 text-[9.5px] text-amber-200">
              • {w}
            </div>
          ))}

          <div className="p-2 rounded bg-[#080B11] border border-slate-800/85 overflow-x-auto">
            <table className="w-full font-mono text-[9.5px] border-collapse">
              <thead>
                <tr className="border-b border-slate-800 text-slate-400">
                  <th className="py-1 text-left">Param</th>
                  <th className="py-1 text-right">True</th>
                  <th className="py-1 text-right">Est.</th>
                </tr>
              </thead>
              <tbody className="divide-y divide-slate-800/60">
                {dhRows.map((r, i) => (
                  <tr key={r.id}>
                    <td className="py-0.5 text-slate-300">Δq{i + 1}</td>
                    <td className="py-0.5 text-right text-slate-400">
                      {formatJointOffset(calibResult.trueParams.jointOffsets[i] ?? 0, r.jointType)}
                    </td>
                    <td className="py-0.5 text-right text-cyan-300">
                      {formatJointOffset(calibResult.estimatedParams.jointOffsets[i] ?? 0, r.jointType)}
                    </td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>

          <SimpleChart
            title="LM RMS Residual Convergence"
            unit="mm"
            times={calibResult.convergenceHistory.map((h) => h.iteration)}
            series={[
              {
                label: 'RMS',
                color: '#22D3EE',
                values: calibResult.convergenceHistory.map((h) => h.rmsErrorM * 1000),
              },
            ]}
          />
        </div>
      )}
    </div>
  );
}

export function ImpedanceControlPanel() {
  const impWallEnabled = useLabStore((s) => s.impWallEnabled);
  const impWallZ = useLabStore((s) => s.impWallZ);
  const impMd = useLabStore((s) => s.impMd);
  const impBd = useLabStore((s) => s.impBd);
  const impKd = useLabStore((s) => s.impKd);
  const impEnvK = useLabStore((s) => s.impEnvK);
  const impEnvB = useLabStore((s) => s.impEnvB);
  const impResult = useLabStore((s) => s.impResult);

  const setImpedanceConfig = useLabStore((s) => s.setImpedanceConfig);
  const runImpedanceAction = useLabStore((s) => s.runImpedanceAction);

  return (
    <div className="space-y-3">
      <div className="p-2.5 rounded-md bg-[#080B11] border border-slate-800/85 space-y-1.5">
        <div className="flex items-center gap-1.5 text-[11px] font-semibold text-slate-200">
          <Sliders className="w-3.5 h-3.5 text-amber-400" />
          <span>Cartesian Impedance &amp; Contact Lab</span>
        </div>
        <div className="overflow-x-auto text-slate-200">
          <MathTex
            display
            math={String.raw`M_d \ddot{x} + B_d \dot{x} + K_d(x - x_d) = F_{\text{ext}}, \qquad \tau = J_v(q)^T F`}
          />
        </div>
        <p className="text-[10px] text-amber-200/85 leading-snug">
          Simulates fixed-step RK4 Cartesian spring-mass-damper compliance against a unilateral virtual contact wall (not full rigid-body impact mechanics).
        </p>
      </div>

      <div className="p-2.5 rounded-md bg-[#080B11] border border-slate-800/85 space-y-2 text-[10px]">
        <div className="grid grid-cols-3 gap-1.5 font-mono">
          <label>
            <span className="text-[9px] text-slate-400 block">Md (kg)</span>
            <input
              type="number"
              step={0.5}
              min={0.5}
              value={impMd}
              onChange={(e) => setImpedanceConfig({ impMd: Number(e.target.value) })}
              className="w-full px-1 py-0.5 bg-[#0D111A] border border-slate-700 rounded text-slate-100"
            />
          </label>
          <label>
            <span className="text-[9px] text-slate-400 block">Bd (N·s/m)</span>
            <input
              type="number"
              step={5}
              min={0}
              value={impBd}
              onChange={(e) => setImpedanceConfig({ impBd: Number(e.target.value) })}
              className="w-full px-1 py-0.5 bg-[#0D111A] border border-slate-700 rounded text-slate-100"
            />
          </label>
          <label>
            <span className="text-[9px] text-slate-400 block">Kd (N/m)</span>
            <input
              type="number"
              step={20}
              min={10}
              value={impKd}
              onChange={(e) => setImpedanceConfig({ impKd: Number(e.target.value) })}
              className="w-full px-1 py-0.5 bg-[#0D111A] border border-slate-700 rounded text-slate-100"
            />
          </label>
        </div>

        <label className="flex items-center justify-between text-[10.5px] text-slate-300 cursor-pointer">
          <span>Enable Virtual Surface Wall (Z ≤ Wall)</span>
          <input
            type="checkbox"
            checked={impWallEnabled}
            onChange={(e) => setImpedanceConfig({ impWallEnabled: e.target.checked })}
            className="accent-amber-400"
          />
        </label>

        {impWallEnabled && (
          <div className="grid grid-cols-3 gap-1.5 font-mono">
            <label>
              <span className="text-[9px] text-slate-400 block">Wall Z (m)</span>
              <input
                type="number"
                step={0.02}
                value={impWallZ}
                onChange={(e) => setImpedanceConfig({ impWallZ: Number(e.target.value) })}
                className="w-full px-1 py-0.5 bg-[#0D111A] border border-slate-700 rounded text-slate-100"
              />
            </label>
            <label>
              <span className="text-[9px] text-slate-400 block">K_env</span>
              <input
                type="number"
                step={100}
                min={50}
                value={impEnvK}
                onChange={(e) => setImpedanceConfig({ impEnvK: Number(e.target.value) })}
                className="w-full px-1 py-0.5 bg-[#0D111A] border border-slate-700 rounded text-slate-100"
              />
            </label>
            <label>
              <span className="text-[9px] text-slate-400 block">B_env</span>
              <input
                type="number"
                step={5}
                min={0}
                value={impEnvB}
                onChange={(e) => setImpedanceConfig({ impEnvB: Number(e.target.value) })}
                className="w-full px-1 py-0.5 bg-[#0D111A] border border-slate-700 rounded text-slate-100"
              />
            </label>
          </div>
        )}

        <button
          type="button"
          onClick={() => runImpedanceAction()}
          className="w-full py-1.5 px-3 rounded bg-cyan-400 hover:bg-cyan-300 text-slate-950 font-semibold text-xs cursor-pointer"
        >
          Simulate Impedance Interaction
        </button>
      </div>

      {impResult && (
        <div className="space-y-2">
          <div
            className={`p-2 rounded border text-[10px] ${
              impResult.status === 'completed'
                ? 'bg-[#0B1E1A] border-emerald-500/40 text-emerald-200'
                : 'bg-[#1D1014] border-rose-500/45 text-rose-200'
            }`}
          >
            {impResult.statusMessage}
          </div>
          {impResult.samples.length > 0 && (
            <>
              <SimpleChart
                title="Z Position Response"
                unit="m"
                times={impResult.samples.map((s) => s.t)}
                series={[
                  { label: 'z', color: '#22D3EE', values: impResult.samples.map((s) => s.position[2]) },
                  { label: 'zd', color: '#64748B', values: impResult.samples.map((s) => s.desiredPosition[2]) },
                ]}
              />
              <SimpleChart
                title="Normal Contact Force F_ext"
                unit="N"
                times={impResult.samples.map((s) => s.t)}
                series={[
                  { label: 'Fz', color: '#F59E0B', values: impResult.samples.map((s) => s.contactForce[2]) },
                ]}
              />
            </>
          )}
        </div>
      )}
    </div>
  );
}

export function SensorsLabPanel() {
  const sensorBias = useLabStore((s) => s.sensorBias);
  const sensorNoiseStd = useLabStore((s) => s.sensorNoiseStd);
  const sensorQuantStep = useLabStore((s) => s.sensorQuantStep);
  const sensorRateHz = useLabStore((s) => s.sensorRateHz);
  const sensorDelaySteps = useLabStore((s) => s.sensorDelaySteps);
  const sensorMaWin = useLabStore((s) => s.sensorMaWin);
  const sensorLpfAlpha = useLabStore((s) => s.sensorLpfAlpha);
  const sensorReport = useLabStore((s) => s.sensorReport);

  const setSensorConfig = useLabStore((s) => s.setSensorConfig);
  const runSensorAction = useLabStore((s) => s.runSensorAction);

  return (
    <div className="space-y-3">
      <div className="p-2.5 rounded-md bg-[#080B11] border border-slate-800/85 space-y-1.5">
        <div className="flex items-center gap-1.5 text-[11px] font-semibold text-slate-200">
          <Activity className="w-3.5 h-3.5 text-cyan-400" />
          <span>Sensor Simulation &amp; State Estimation</span>
        </div>
        <p className="text-[10px] text-slate-400 leading-snug">
          Deterministic seeded encoder measurements comparing finite-diff, moving-average, 1st-order LPF, and Constant-Velocity Kalman filter (state x=[θ, θ̇]ᵀ).
        </p>
      </div>

      <div className="p-2.5 rounded-md bg-[#080B11] border border-slate-800/85 space-y-2 text-[10px]">
        <div className="grid grid-cols-3 gap-1.5 font-mono">
          <label>
            <span className="text-[9px] text-slate-400 block">Bias (rad)</span>
            <input
              type="number"
              step={0.01}
              value={sensorBias}
              onChange={(e) => setSensorConfig({ sensorBias: Number(e.target.value) })}
              className="w-full px-1 py-0.5 bg-[#0D111A] border border-slate-700 rounded text-slate-100"
            />
          </label>
          <label>
            <span className="text-[9px] text-slate-400 block">Noise σ</span>
            <input
              type="number"
              step={0.002}
              min={0}
              value={sensorNoiseStd}
              onChange={(e) => setSensorConfig({ sensorNoiseStd: Math.max(0, Number(e.target.value)) })}
              className="w-full px-1 py-0.5 bg-[#0D111A] border border-slate-700 rounded text-slate-100"
            />
          </label>
          <label>
            <span className="text-[9px] text-slate-400 block">Rate (Hz)</span>
            <input
              type="number"
              step={20}
              min={10}
              max={500}
              value={sensorRateHz}
              onChange={(e) => setSensorConfig({ sensorRateHz: Number(e.target.value) })}
              className="w-full px-1 py-0.5 bg-[#0D111A] border border-slate-700 rounded text-slate-100"
            />
          </label>
          <label>
            <span className="text-[9px] text-slate-400 block">Quant</span>
            <input
              type="number"
              step={0.001}
              min={0}
              value={sensorQuantStep}
              onChange={(e) => setSensorConfig({ sensorQuantStep: Math.max(0, Number(e.target.value)) })}
              className="w-full px-1 py-0.5 bg-[#0D111A] border border-slate-700 rounded text-slate-100"
            />
          </label>
          <label>
            <span className="text-[9px] text-slate-400 block">MA Win</span>
            <input
              type="number"
              min={1}
              max={20}
              value={sensorMaWin}
              onChange={(e) => setSensorConfig({ sensorMaWin: Number(e.target.value) })}
              className="w-full px-1 py-0.5 bg-[#0D111A] border border-slate-700 rounded text-slate-100"
            />
          </label>
          <label>
            <span className="text-[9px] text-slate-400 block">LPF α</span>
            <input
              type="number"
              step={0.05}
              min={0.05}
              max={1}
              value={sensorLpfAlpha}
              onChange={(e) => setSensorConfig({ sensorLpfAlpha: Number(e.target.value) })}
              className="w-full px-1 py-0.5 bg-[#0D111A] border border-slate-700 rounded text-slate-100"
            />
          </label>
        </div>
        <label className="block font-mono">
          <span className="text-[9px] text-slate-400">Sample Delay Steps: {sensorDelaySteps}</span>
          <input
            type="range"
            min={0}
            max={8}
            step={1}
            value={sensorDelaySteps}
            onChange={(e) => setSensorConfig({ sensorDelaySteps: Number(e.target.value) })}
            className="eng-slider"
          />
        </label>

        <button
          type="button"
          onClick={() => runSensorAction()}
          className="w-full py-1.5 px-3 rounded bg-cyan-400 hover:bg-cyan-300 text-slate-950 font-semibold text-xs cursor-pointer"
        >
          Run Sensor &amp; Filter Comparison
        </button>
      </div>

      {sensorReport && (
        <div className="space-y-2">
          <div className="p-2 rounded bg-[#080B11] border border-slate-800/85 grid grid-cols-2 gap-1.5 font-mono text-[9.5px]">
            <div>
              <span className="text-slate-400 block">Raw Diff Vel RMS</span>
              <span className="text-rose-300">{fmt(sensorReport.rawFiniteDiffVelRms, 3)} rad/s</span>
            </div>
            <div>
              <span className="text-slate-400 block">Kalman Vel RMS</span>
              <span className="text-emerald-300">{fmt(sensorReport.kalmanVelRms, 3)} rad/s</span>
            </div>
            <div>
              <span className="text-slate-400 block">LPF Vel RMS</span>
              <span className="text-amber-300">{fmt(sensorReport.lowPassVelRms, 3)} rad/s</span>
            </div>
            <div>
              <span className="text-slate-400 block">Est. Filter Lag</span>
              <span className="text-cyan-300">{sensorReport.estimatedLagMs.toFixed(1)} ms</span>
            </div>
          </div>

          <SimpleChart
            title="Position: True vs Noisy vs Kalman"
            unit="rad"
            times={sensorReport.samples.map((s) => s.t)}
            series={[
              { label: 'true', color: '#64748B', values: sensorReport.samples.map((s) => s.truePos) },
              { label: 'meas', color: '#F59E0B', values: sensorReport.samples.map((s) => s.measuredPos) },
              { label: 'kf', color: '#22D3EE', values: sensorReport.samples.map((s) => s.kalmanPos) },
            ]}
          />
          <SimpleChart
            title="Velocity: Raw Diff vs Kalman"
            unit="rad/s"
            times={sensorReport.samples.map((s) => s.t)}
            series={[
              { label: 'diff', color: '#F43F5E', values: sensorReport.samples.map((s) => s.rawFiniteDiffVel) },
              { label: 'kf', color: '#34D399', values: sensorReport.samples.map((s) => s.kalmanVel) },
              { label: 'true', color: '#94A3B8', values: sensorReport.samples.map((s) => s.trueVel) },
            ]}
          />
        </div>
      )}
    </div>
  );
}

export function SamplingPlannerPanel() {
  const dhRows = useLabStore((s) => s.dhRows);
  const plannerType = useLabStore((s) => s.plannerType);
  const plannerGoalQ = useLabStore((s) => s.plannerGoalQ);
  const plannerSeed = useLabStore((s) => s.plannerSeed);
  const plannerMaxIter = useLabStore((s) => s.plannerMaxIter);
  const plannerSmoothing = useLabStore((s) => s.plannerSmoothing);
  const plannerResult = useLabStore((s) => s.plannerResult);
  const plannerPlaying = useLabStore((s) => s.plannerPlaying);
  const plannerPlayTime = useLabStore((s) => s.plannerPlayTime);
  const showPlannerOverlay = useLabStore((s) => s.showPlannerOverlay);

  const setPlannerConfig = useLabStore((s) => s.setPlannerConfig);
  const setPlannerGoalJoint = useLabStore((s) => s.setPlannerGoalJoint);
  const runSamplingPlannerAction = useLabStore((s) => s.runSamplingPlannerAction);
  const setPlannerPlaying = useLabStore((s) => s.setPlannerPlaying);
  const setPlannerPlayTime = useLabStore((s) => s.setPlannerPlayTime);

  return (
    <div className="space-y-3">
      <div className="p-2.5 rounded-md bg-[#080B11] border border-slate-800/85 space-y-1.5">
        <div className="flex items-center gap-1.5 text-[11px] font-semibold text-slate-200">
          <Waypoints className="w-3.5 h-3.5 text-emerald-400" />
          <span>Sampling-Based Planners (RRT &amp; PRM)</span>
        </div>
        <p className="text-[10px] text-amber-200/85 leading-snug">
          Explores joint space against active Collision Lab obstacles with seeded randomness. Probabilistically complete (not globally optimal).
        </p>
      </div>

      <div className="p-2.5 rounded-md bg-[#080B11] border border-slate-800/85 space-y-2 text-[10px]">
        <div className="grid grid-cols-2 gap-1">
          {(['RRT', 'PRM'] as const).map((pt) => (
            <button
              key={pt}
              type="button"
              onClick={() =>
                setPlannerConfig({
                  plannerType: pt,
                  plannerMaxIter: pt === 'RRT' ? 350 : 80,
                })
              }
              className={`py-1 rounded border font-semibold cursor-pointer ${
                plannerType === pt
                  ? 'bg-emerald-500/20 text-emerald-200 border-emerald-500/50'
                  : 'bg-[#0D111A] text-slate-400 border-slate-800'
              }`}
            >
              {pt}
            </button>
          ))}
        </div>

        <div className="grid grid-cols-2 gap-1.5 font-mono">
          <label>
            <span className="text-[9px] text-slate-400 block">
              {plannerType === 'RRT' ? 'Max Iterations' : 'Roadmap Samples'}
            </span>
            <input
              type="number"
              min={20}
              max={1000}
              value={plannerMaxIter}
              onChange={(e) => setPlannerConfig({ plannerMaxIter: Number(e.target.value) })}
              className="w-full px-1 py-0.5 bg-[#0D111A] border border-slate-700 rounded text-slate-100"
            />
          </label>
          <label>
            <span className="text-[9px] text-slate-400 block">PRNG Seed</span>
            <input
              type="number"
              value={plannerSeed}
              onChange={(e) => setPlannerConfig({ plannerSeed: Number(e.target.value) || 1 })}
              className="w-full px-1 py-0.5 bg-[#0D111A] border border-slate-700 rounded text-slate-100"
            />
          </label>
        </div>

        <div className="space-y-1">
          <div className="text-[10px] font-semibold text-slate-300">Goal Joint Target</div>
          {dhRows.map((row, idx) => {
            const isR = row.jointType === 'R';
            const gVal = plannerGoalQ[idx] ?? row.home;
            return (
              <div key={row.id} className="flex items-center gap-2 font-mono text-[9.5px]">
                <span className="w-7 text-slate-400">J{idx + 1}</span>
                <input
                  type="range"
                  min={row.min}
                  max={row.max}
                  step={(row.max - row.min) / 80}
                  value={gVal}
                  onChange={(e) => setPlannerGoalJoint(idx, Number(e.target.value))}
                  className="eng-slider flex-1"
                />
                <span className="w-12 text-right text-slate-200">
                  {isR ? `${(gVal * RAD2DEG).toFixed(0)}°` : `${gVal.toFixed(2)}m`}
                </span>
              </div>
            );
          })}
        </div>

        <div className="flex items-center justify-between text-[10.5px]">
          <label className="flex items-center gap-1.5 text-slate-300 cursor-pointer">
            <input
              type="checkbox"
              checked={plannerSmoothing}
              onChange={(e) => setPlannerConfig({ plannerSmoothing: e.target.checked })}
              className="accent-emerald-400"
            />
            Shortcut Smoothing
          </label>
          <label className="flex items-center gap-1.5 text-slate-300 cursor-pointer">
            <input
              type="checkbox"
              checked={showPlannerOverlay}
              onChange={(e) => setPlannerConfig({ showPlannerOverlay: e.target.checked })}
              className="accent-cyan-400"
            />
            3D Tree/Path
          </label>
        </div>

        <button
          type="button"
          onClick={() => runSamplingPlannerAction()}
          className="w-full py-1.5 px-3 rounded bg-emerald-400 hover:bg-emerald-300 text-slate-950 font-semibold text-xs cursor-pointer"
        >
          Plan Collision-Free Path ({plannerType})
        </button>
      </div>

      {plannerResult && (
        <div className="space-y-2">
          <div
            className={`p-2 rounded border text-[10px] space-y-1 ${
              plannerResult.success
                ? 'bg-[#0B1E1A] border-emerald-500/40 text-emerald-200'
                : 'bg-[#1D1014] border-rose-500/45 text-rose-200'
            }`}
          >
            <div className="flex items-center gap-1.5 font-semibold">
              {plannerResult.success ? (
                <CheckCircle2 className="w-3.5 h-3.5 text-emerald-400 shrink-0" />
              ) : (
                <AlertTriangle className="w-3.5 h-3.5 text-rose-400 shrink-0" />
              )}
              <span>{plannerResult.statusMessage}</span>
            </div>
            <div className="grid grid-cols-2 gap-1 font-mono text-[9.5px] text-slate-300">
              <span>Nodes: {plannerResult.exploredNodesCount}</span>
              <span>Edges: {plannerResult.roadmapEdgesCount}</span>
              <span>Col Checks: {plannerResult.collisionChecks}</span>
              <span>Time: {plannerResult.planningDurationMs.toFixed(1)} ms</span>
              <span>Raw Len: {fmt(plannerResult.rawPathLength, 2)}</span>
              <span>Final Len: {fmt(plannerResult.finalPathLength, 2)}</span>
            </div>
          </div>

          {plannerResult.success && plannerResult.finalPathQ.length >= 2 && (
            <div className="p-2 rounded bg-[#080B11] border border-slate-800/85 space-y-1.5">
              <div className="flex items-center justify-between text-[10px]">
                <span className="font-mono text-slate-300">
                  Playback t = {plannerPlayTime.toFixed(2)} / 2.50 s
                </span>
                <button
                  type="button"
                  onClick={() => setPlannerPlaying(!plannerPlaying)}
                  className="flex items-center gap-1 px-2 py-0.5 rounded bg-emerald-400 hover:bg-emerald-300 text-slate-950 font-semibold cursor-pointer"
                >
                  {plannerPlaying ? <Pause className="w-2.5 h-2.5" /> : <Play className="w-2.5 h-2.5" />}
                  <span>{plannerPlaying ? 'Pause' : 'Animate'}</span>
                </button>
              </div>
              <input
                type="range"
                aria-label="Sampling planner path timeline"
                min={0}
                max={2.5}
                step={0.02}
                value={plannerPlayTime}
                onChange={(e) => setPlannerPlayTime(Number(e.target.value))}
                className="eng-slider"
              />
            </div>
          )}
        </div>
      )}
    </div>
  );
}
