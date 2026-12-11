import React from 'react';
import {
  AlertTriangle,
  BarChart3,
  CheckCircle2,
  Play,
  Target,
} from 'lucide-react';
import { OptimizerMethodKind } from '../../math/research/optimization';
import { DistributionKind } from '../../math/research/uncertaintyAndSensitivity';
import { useResearchStore } from '../../store/useResearchStore';

export const OptimizationPanel: React.FC = () => {
  const {
    optProblemKind,
    optMethod,
    optTorqueLimit,
    optResult,
    setOptimizationConfig,
    runOptimizationStudy,
  } = useResearchStore();

  const hist = optResult?.history ?? [];
  const costs = hist.map((h) => h.cost);
  const lo = Math.min(...costs, 0);
  const hi = Math.max(...costs, 1);
  const span = Math.max(1e-6, hi - lo);
  const convPath = hist
    .map((h, i) => {
      const x = (i / Math.max(1, hist.length - 1)) * 560 + 10;
      const y = 135 - ((h.cost - lo) / span) * 115;
      return `${i === 0 ? 'M' : 'L'}${x.toFixed(1)},${y.toFixed(1)}`;
    })
    .join(' ');

  return (
    <div className="space-y-4">
      <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-3">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <h3 className="text-sm font-semibold text-[#E8E9E2] flex items-center gap-2">
            <Target className="w-4 h-4" />
            Constrained Engineering Optimization Laboratory
          </h3>
          <div className="flex flex-wrap items-center gap-2 text-xs">
            <select
              aria-label="Optimization Objective"
              value={optProblemKind}
              onChange={(e) =>
                setOptimizationConfig(e.target.value as 'trajectory-torque' | 'pid-control', optMethod)
              }
              className="px-2.5 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100"
            >
              <option value="trajectory-torque">Trajectory Duration &amp; RNEA Effort</option>
              <option value="pid-control">Closed-Loop RK4 PID Gain Tuning</option>
            </select>
            <select
              aria-label="Optimization Algorithm"
              value={optMethod}
              onChange={(e) => setOptimizationConfig(optProblemKind, e.target.value as OptimizerMethodKind)}
              className="px-2.5 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100"
            >
              <option value="nelder-mead">Nelder-Mead Simplex</option>
              <option value="gradient-descent">Gradient Descent (Projected)</option>
              <option value="damped-newton">Damped Newton</option>
              <option value="coordinate-descent">Coordinate Descent</option>
              <option value="bounded-1d">Bounded 1D Golden-Section</option>
            </select>
            <label className="flex items-center gap-1">
              <span className="text-slate-400">τ_max (N·m)</span>
              <input
                type="number"
                min={2}
                max={120}
                step={2}
                value={optTorqueLimit}
                onChange={(e) =>
                  setOptimizationConfig(optProblemKind, optMethod, Number(e.target.value) || 28)
                }
                className="w-20 px-2 py-1.5 rounded bg-slate-950 border border-slate-700 font-mono text-slate-100"
              />
            </label>
            <button
              type="button"
              onClick={runOptimizationStudy}
              className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded bg-amber-500 hover:bg-amber-400 text-slate-950 font-semibold"
            >
              <Play className="w-3.5 h-3.5" /> Run Optimizer
            </button>
          </div>
        </div>
        <p className="text-xs text-slate-400">
          Evaluates candidates using validated `planMultiJointTrajectory` + `evaluateManipulatorDynamics` or `simulateClosedLoopControl`. Strictly rejects infeasible solutions exceeding torque/overshoot bounds.
        </p>

        {optResult && (
          <div className="space-y-3">
            <div className="grid grid-cols-2 sm:grid-cols-4 gap-2 text-xs">
              <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
                <div className="text-slate-400">Status / Feasible</div>
                <div
                  className={`text-sm font-mono font-semibold ${
                    optResult.bestFeasible ? 'text-emerald-300' : 'text-rose-300'
                  }`}
                >
                  {optResult.status.toUpperCase()} ({optResult.bestFeasible ? 'FEASIBLE' : 'INFEASIBLE'})
                </div>
              </div>
              <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
                <div className="text-slate-400">Initial → Best Cost</div>
                <div className="text-sm font-mono text-[#E8E9E2]">
                  {optResult.initialCost.toFixed(3)} → {optResult.bestCost.toFixed(3)}
                </div>
              </div>
              <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
                <div className="text-slate-400">Best Candidate Vector</div>
                <div className="text-sm font-mono text-amber-300">
                  [{optResult.bestCandidate.map((v) => v.toFixed(3)).join(', ')}]
                </div>
              </div>
              <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
                <div className="text-slate-400">Iterations</div>
                <div className="text-sm font-mono text-slate-100">{optResult.iterations}</div>
              </div>
            </div>

            {optResult.constraintViolations.length > 0 ? (
              <div className="rounded border border-rose-500/40 bg-rose-500/10 p-3 text-xs text-rose-200 flex items-start gap-2">
                <AlertTriangle className="w-4 h-4 shrink-0 mt-0.5" />
                <div>
                  <div className="font-semibold">Hard Constraint Violation Blocked Invalid Optimum:</div>
                  <div>{optResult.constraintViolations.join(' | ')}</div>
                </div>
              </div>
            ) : (
              <div className="rounded border border-emerald-500/40 bg-emerald-500/10 p-2.5 text-xs text-emerald-200 flex items-center gap-2">
                <CheckCircle2 className="w-4 h-4 shrink-0" />
                <span>{optResult.terminationReason} — Caveat: {optResult.algorithmCaveat}</span>
              </div>
            )}

            <div className="rounded border border-slate-800 bg-slate-950 p-3 space-y-1">
              <div className="text-[11px] text-slate-300">Objective Convergence Trajectory</div>
              <svg viewBox="0 0 580 150" className="w-full h-36">
                {convPath && <path d={convPath} fill="none" stroke="#f59e0b" strokeWidth={2} />}
              </svg>
            </div>
          </div>
        )}
      </div>
    </div>
  );
};

export const MonteCarloPanel: React.FC = () => {
  const {
    mcStudyKind,
    mcSamples,
    mcDistKind,
    mcMean,
    mcStdDev,
    mcMin,
    mcMax,
    mcResult,
    setMonteCarloConfig,
    runMonteCarlo,
  } = useResearchStore();

  const bins = mcResult?.stats.histogramBins ?? [];
  const maxCount = Math.max(...bins.map((b) => b.count), 1);

  return (
    <div className="space-y-4">
      <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-3">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <h3 className="text-sm font-semibold text-[#E8E9E2] flex items-center gap-2">
            <BarChart3 className="w-4 h-4" />
            Uncertainty Propagation &amp; Seeded Monte Carlo Analysis
          </h3>
          <button
            type="button"
            onClick={runMonteCarlo}
            className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] text-xs font-semibold"
          >
            <Play className="w-3.5 h-3.5" /> Run Monte Carlo (N={mcSamples})
          </button>
        </div>

        <div className="grid grid-cols-2 sm:grid-cols-6 gap-2 text-xs">
          <label className="space-y-1">
            <span className="text-slate-400 block">Target System</span>
            <select
              value={mcStudyKind}
              onChange={(e) =>
                setMonteCarloConfig({
                  studyKind: e.target.value as 'ee-pose' | 'trajectory-torque' | 'sensor-noise' | 'mobile-odometry',
                })
              }
              className="w-full px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100"
            >
              <option value="ee-pose">EE Pose Tolerance (m)</option>
              <option value="trajectory-torque">Payload Mass Torque (N·m)</option>
              <option value="sensor-noise">Kalman Vel Noise (rad/s)</option>
              <option value="mobile-odometry">Mobile Lateral Drift (m)</option>
            </select>
          </label>
          <label className="space-y-1">
            <span className="text-slate-400 block">Distribution</span>
            <select
              value={mcDistKind}
              onChange={(e) => setMonteCarloConfig({ distKind: e.target.value as DistributionKind })}
              className="w-full px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100"
            >
              <option value="normal">Normal (Gaussian)</option>
              <option value="uniform">Uniform [min, max]</option>
              <option value="triangular">Triangular</option>
            </select>
          </label>
          <label className="space-y-1">
            <span className="text-slate-400 block">Samples (20–500)</span>
            <input
              type="number"
              min={20}
              max={500}
              step={10}
              value={mcSamples}
              onChange={(e) => setMonteCarloConfig({ samples: Number(e.target.value) || 100 })}
              className="w-full px-2 py-1.5 rounded bg-slate-950 border border-slate-700 font-mono text-slate-100"
            />
          </label>
          <label className="space-y-1">
            <span className="text-slate-400 block">Mean / Mode</span>
            <input
              type="number"
              step={0.01}
              value={mcMean}
              onChange={(e) => setMonteCarloConfig({ mean: Number(e.target.value) || 0 })}
              className="w-full px-2 py-1.5 rounded bg-slate-950 border border-slate-700 font-mono text-slate-100"
            />
          </label>
          <label className="space-y-1">
            <span className="text-slate-400 block">Std Dev σ</span>
            <input
              type="number"
              step={0.005}
              value={mcStdDev}
              onChange={(e) => setMonteCarloConfig({ stdDev: Number(e.target.value) || 0.01 })}
              className="w-full px-2 py-1.5 rounded bg-slate-950 border border-slate-700 font-mono text-slate-100"
            />
          </label>
          <label className="space-y-1">
            <span className="text-slate-400 block">Support [Min, Max]</span>
            <div className="flex gap-1">
              <input
                type="number"
                step={0.02}
                value={mcMin}
                onChange={(e) => setMonteCarloConfig({ min: Number(e.target.value) })}
                className="w-1/2 px-1.5 py-1.5 rounded bg-slate-950 border border-slate-700 font-mono text-slate-100"
              />
              <input
                type="number"
                step={0.02}
                value={mcMax}
                onChange={(e) => setMonteCarloConfig({ max: Number(e.target.value) })}
                className="w-1/2 px-1.5 py-1.5 rounded bg-slate-950 border border-slate-700 font-mono text-slate-100"
              />
            </div>
          </label>
        </div>

        {mcResult && (
          <div className="space-y-3">
            <div className="grid grid-cols-2 sm:grid-cols-6 gap-2 text-xs">
              <div className="rounded bg-slate-950/80 border border-slate-800 p-2">
                <div className="text-slate-400">Mean</div>
                <div className="font-mono text-[#E8E9E2]">{mcResult.stats.mean.toFixed(4)}</div>
              </div>
              <div className="rounded bg-slate-950/80 border border-slate-800 p-2">
                <div className="text-slate-400">Std Dev</div>
                <div className="font-mono text-amber-300">{mcResult.stats.stdDev.toFixed(4)}</div>
              </div>
              <div className="rounded bg-slate-950/80 border border-slate-800 p-2">
                <div className="text-slate-400">Median</div>
                <div className="font-mono text-slate-100">{mcResult.stats.median.toFixed(4)}</div>
              </div>
              <div className="rounded bg-slate-950/80 border border-slate-800 p-2">
                <div className="text-slate-400">5th–95th Pct</div>
                <div className="font-mono text-emerald-300">
                  [{mcResult.stats.p05.toFixed(3)}, {mcResult.stats.p95.toFixed(3)}]
                </div>
              </div>
              <div className="rounded bg-slate-950/80 border border-slate-800 p-2 col-span-2">
                <div className="text-slate-400">Mean 95% Confidence Interval</div>
                <div className="font-mono text-[#B2C1C5]">
                  [{mcResult.stats.ci95Low.toFixed(4)}, {mcResult.stats.ci95High.toFixed(4)}]
                </div>
              </div>
            </div>

            <div className="grid grid-cols-1 lg:grid-cols-2 gap-4">
              {/* Histogram SVG */}
              <div className="rounded border border-slate-800 bg-slate-950 p-3 space-y-1">
                <div className="text-[11px] text-slate-300">Output Distribution Histogram</div>
                <svg viewBox="0 0 400 140" className="w-full h-36">
                  {bins.map((b, i) => {
                    const barW = 360 / bins.length - 3;
                    const barH = (b.count / maxCount) * 110;
                    const x = 20 + i * (360 / bins.length);
                    const y = 125 - barH;
                    return (
                      <rect
                        key={i}
                        x={x}
                        y={y}
                        width={Math.max(4, barW)}
                        height={barH}
                        fill="#22d3ee"
                        fillOpacity={0.75}
                        rx={2}
                      />
                    );
                  })}
                </svg>
              </div>

              {/* Parameter Scatter SVG */}
              <div className="rounded border border-slate-800 bg-slate-950 p-3 space-y-1">
                <div className="text-[11px] text-slate-300">Input Perturbation vs Output Scatter</div>
                <svg viewBox="0 0 400 140" className="w-full h-36">
                  {(() => {
                    const xs = mcResult.paramSamples;
                    const ys = mcResult.values;
                    const xLo = Math.min(...xs);
                    const xHi = Math.max(...xs);
                    const yLo = Math.min(...ys);
                    const yHi = Math.max(...ys);
                    const xSpan = Math.max(1e-9, xHi - xLo);
                    const ySpan = Math.max(1e-9, yHi - yLo);
                    return xs.map((xv, i) => {
                      const cx = 20 + ((xv - xLo) / xSpan) * 360;
                      const cy = 125 - ((ys[i] - yLo) / ySpan) * 105;
                      return <circle key={i} cx={cx} cy={cy} r={2.2} fill="#fbbf24" fillOpacity={0.65} />;
                    });
                  })()}
                </svg>
              </div>
            </div>
            <p className="text-[11px] text-slate-400">
              {mcResult.assumptionsNote} {mcResult.stats.assumptionsNote}
            </p>
          </div>
        )}
      </div>
    </div>
  );
};
