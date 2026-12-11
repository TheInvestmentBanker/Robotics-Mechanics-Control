import React from 'react';
import { AlertTriangle, Compass, Play, SlidersHorizontal } from 'lucide-react';
import { ExcitationKind } from '../../math/research/uncertaintyAndSensitivity';
import { useResearchStore } from '../../store/useResearchStore';

export const SensitivityPanel: React.FC = () => {
  const {
    sensMethod,
    sensDeltaFrac,
    sensBaseOutput,
    sensResults,
    sensIllCondWarning,
    sensSweepData,
    setSensitivityConfig,
    runSensitivityAnalysis,
  } = useResearchStore();

  return (
    <div className="space-y-4">
      <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-3">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <h3 className="text-sm font-semibold text-[#E8E9E2] flex items-center gap-2">
            <SlidersHorizontal className="w-4 h-4" />
            Parameter Sensitivity &amp; Finite-Difference Sweep Lab
          </h3>
          <div className="flex flex-wrap items-center gap-2 text-xs">
            <select
              value={sensMethod}
              onChange={(e) => setSensitivityConfig(e.target.value as 'forward' | 'central', sensDeltaFrac)}
              className="px-2.5 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100"
            >
              <option value="central">Central Finite Difference</option>
              <option value="forward">Forward Finite Difference</option>
            </select>
            <input
              type="number"
              step={0.01}
              value={sensDeltaFrac}
              onChange={(e) => setSensitivityConfig(sensMethod, Number(e.target.value))}
              className="w-24 px-2 py-1.5 rounded bg-slate-950 border border-slate-700 font-mono text-slate-100"
              title="Fractional perturbation δ"
            />
            <button
              type="button"
              onClick={runSensitivityAnalysis}
              className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] font-semibold"
            >
              <Play className="w-3.5 h-3.5" /> Run Sensitivity Sweep
            </button>
          </div>
        </div>

        {sensIllCondWarning && (
          <div className="rounded border border-amber-500/40 bg-amber-500/10 p-2.5 text-xs text-amber-200 flex items-center gap-2">
            <AlertTriangle className="w-4 h-4 shrink-0" />
            <span>{sensIllCondWarning}</span>
          </div>
        )}

        {sensResults.length > 0 && (
          <div className="space-y-3">
            <div className="text-xs text-slate-300">
              Baseline Objective Value: <span className="font-mono text-[#E8E9E2]">{sensBaseOutput.toFixed(4)}</span>
            </div>
            <div className="overflow-x-auto">
              <table className="w-full text-left text-xs font-mono">
                <thead className="text-slate-400 border-b border-slate-800">
                  <tr>
                    <th className="py-1.5 px-2">Parameter</th>
                    <th className="py-1.5 px-2">Base</th>
                    <th className="py-1.5 px-2">Step δ</th>
                    <th className="py-1.5 px-2">Abs ∂y/∂p</th>
                    <th className="py-1.5 px-2">Relative S</th>
                    <th className="py-1.5 px-2">Warning</th>
                  </tr>
                </thead>
                <tbody className="divide-y divide-slate-800/70">
                  {sensResults.map((r) => (
                    <tr key={r.paramName}>
                      <td className="py-1.5 px-2 text-slate-200">{r.paramName}</td>
                      <td className="py-1.5 px-2 text-slate-300">{r.baseValue}</td>
                      <td className="py-1.5 px-2 text-slate-400">{r.deltaUsed.toExponential(2)}</td>
                      <td className="py-1.5 px-2 text-[#E8E9E2]">{r.absoluteSensitivity.toFixed(4)}</td>
                      <td className="py-1.5 px-2 text-amber-300">{r.relativeSensitivity.toFixed(4)}</td>
                      <td className="py-1.5 px-2 text-rose-300">{r.warning ?? 'OK'}</td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>

            {sensSweepData.length > 0 && (
              <div className="rounded border border-slate-800 bg-slate-950 p-3 space-y-1">
                <div className="text-[11px] text-slate-300">
                  One-at-a-Time Parameter Sweep: Duration T (s) vs Combined Effort Cost
                </div>
                <div className="flex flex-wrap gap-2 text-[11px] font-mono pt-1">
                  {sensSweepData.map((pt) => (
                    <span
                      key={pt.paramValue}
                      className="px-2 py-1 rounded bg-slate-900 border border-slate-800 text-[#E8E9E2]"
                    >
                      T={pt.paramValue.toFixed(1)}s → {pt.outputValue.toFixed(2)}
                    </span>
                  ))}
                </div>
              </div>
            )}
          </div>
        )}
      </div>
    </div>
  );
};

export const ExperimentDesignPanel: React.FC = () => {
  const {
    designExcitation,
    designFreqHz,
    designSignal,
    designInfoMetrics,
    setExperimentDesignConfig,
    runExperimentDesignAnalysis,
  } = useResearchStore();

  const uVals = designSignal?.u ?? [];
  const lo = Math.min(...uVals, -1);
  const hi = Math.max(...uVals, 1);
  const span = Math.max(1e-6, hi - lo);
  const uPath = uVals
    .map((v, i) => {
      const x = (i / Math.max(1, uVals.length - 1)) * 560 + 10;
      const y = 125 - ((v - lo) / span) * 105;
      return `${i === 0 ? 'M' : 'L'}${x.toFixed(1)},${y.toFixed(1)}`;
    })
    .join(' ');

  return (
    <div className="space-y-4">
      <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-3">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <h3 className="text-sm font-semibold text-[#E8E9E2] flex items-center gap-2">
            <Compass className="w-4 h-4" />
            Experiment Design &amp; Persistent Excitation Lab
          </h3>
          <div className="flex flex-wrap items-center gap-2 text-xs">
            <select
              aria-label="Excitation Signal Kind"
              value={designExcitation}
              onChange={(e) => setExperimentDesignConfig(e.target.value as ExcitationKind, designFreqHz)}
              className="px-2.5 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100"
            >
              <option value="multi-sine">Multi-Frequency Sine</option>
              <option value="prbs">PRBS (Pseudo-Random Binary)</option>
              <option value="sine">Single-Tone Sine</option>
              <option value="step">Unit Step</option>
              <option value="ramp">Linear Ramp</option>
            </select>
            <input
              type="number"
              step={0.1}
              min={0.1}
              max={10}
              value={designFreqHz}
              onChange={(e) => setExperimentDesignConfig(designExcitation, Number(e.target.value) || 0.8)}
              className="w-20 px-2 py-1.5 rounded bg-slate-950 border border-slate-700 font-mono text-slate-100"
              title="Base frequency (Hz)"
            />
            <button
              type="button"
              onClick={runExperimentDesignAnalysis}
              className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] font-semibold"
            >
              <Play className="w-3.5 h-3.5" /> Evaluate Excitation Richness
            </button>
          </div>
        </div>

        {designInfoMetrics && (
          <div className="grid grid-cols-2 sm:grid-cols-4 gap-2 text-xs">
            <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
              <div className="text-slate-400">Regressor Rank</div>
              <div className="text-base font-mono text-[#E8E9E2]">{designInfoMetrics.rank} / 3</div>
            </div>
            <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
              <div className="text-slate-400">Condition Number κ</div>
              <div className="text-base font-mono text-amber-300">
                {Number.isFinite(designInfoMetrics.conditionNumber)
                  ? designInfoMetrics.conditionNumber.toFixed(2)
                  : '∞'}
              </div>
            </div>
            <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
              <div className="text-slate-400">D-Optimality log det</div>
              <div className="text-base font-mono text-emerald-300">
                {Number.isFinite(designInfoMetrics.dOptimalityLogDet)
                  ? designInfoMetrics.dOptimalityLogDet.toFixed(2)
                  : '-∞'}
              </div>
            </div>
            <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
              <div className="text-slate-400">Persistent Excitation</div>
              <div
                className={`text-base font-mono ${
                  designInfoMetrics.persistentlyExciting ? 'text-emerald-300' : 'text-rose-300'
                }`}
              >
                {designInfoMetrics.persistentlyExciting ? 'SUFFICIENT' : 'WEAK'}
              </div>
            </div>
          </div>
        )}

        {designSignal && (
          <div className="space-y-2">
            <div className="rounded border border-slate-800 bg-slate-950 p-3">
              <svg viewBox="0 0 580 140" className="w-full h-36">
                {uPath && <path d={uPath} fill="none" stroke="#34d399" strokeWidth={1.8} />}
              </svg>
            </div>
            <p className="text-xs text-slate-300">{designSignal.persistentExcitationNote}</p>
            {designInfoMetrics && (
              <p className="text-xs text-amber-200">{designInfoMetrics.diagnosticNote}</p>
            )}
          </div>
        )}
      </div>
    </div>
  );
};
