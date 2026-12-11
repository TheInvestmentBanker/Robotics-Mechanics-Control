import React, { useState } from 'react';
import {
  AlertTriangle,
  CheckCircle2,
  GitCompare,
  Play,
  Sliders,
} from 'lucide-react';
import { getModelMetadata, SysIdModelKind } from '../../math/research/systemIdentification';
import { useResearchStore } from '../../store/useResearchStore';

function scalePolyline(vals: number[], lo: number, hi: number, w = 580, h = 160): string {
  if (vals.length < 2) return '';
  const span = Math.max(1e-6, hi - lo);
  return vals
    .map((v, i) => {
      const x = (i / Math.max(1, vals.length - 1)) * (w - 16) + 8;
      const y = h - 14 - ((v - lo) / span) * (h - 28);
      return `${i === 0 ? 'M' : 'L'}${x.toFixed(1)},${y.toFixed(1)}`;
    })
    .join(' ');
}

export const SystemIdPanel: React.FC = () => {
  const {
    sysIdModel,
    sysIdInitialGuess,
    sysIdReport,
    primarySeries,
    setSysIdConfig,
    runSystemIdentification,
  } = useResearchStore();

  const meta = getModelMetadata(sysIdModel);
  const allVals = sysIdReport
    ? [...primarySeries.y, ...sysIdReport.predictedOutput]
    : primarySeries.y;
  const lo = Math.min(...allVals, 0);
  const hi = Math.max(...allVals, 1);

  return (
    <div className="space-y-4">
      <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-3">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <h3 className="text-sm font-semibold text-[#E8E9E2] flex items-center gap-2">
            <Sliders className="w-4 h-4" />
            System Identification &amp; Identifiability Laboratory
          </h3>
          <div className="flex flex-wrap items-center gap-2 text-xs">
            <select
              aria-label="System Identification Model"
              value={sysIdModel}
              onChange={(e) => setSysIdConfig(e.target.value as SysIdModelKind)}
              className="px-2.5 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100"
            >
              <option value="rotational-damping">Rotational Inertia + Damping</option>
              <option value="first-order">1st-Order Linear (K, τ)</option>
              <option value="second-order-msd">2nd-Order Mass-Spring-Damper</option>
              <option value="dc-motor">DC Motor (R, Kt, J, b)</option>
            </select>
            <button
              type="button"
              onClick={runSystemIdentification}
              className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] font-semibold"
            >
              <Play className="w-3.5 h-3.5" /> Estimate Parameters (LM)
            </button>
          </div>
        </div>

        {/* Initial Guesses & Bounds */}
        <div className="grid grid-cols-2 sm:grid-cols-4 gap-2 text-xs">
          {meta.paramNames.map((pName, idx) => (
            <label key={pName} className="rounded bg-slate-950/70 border border-slate-800 p-2 space-y-1">
              <span className="text-slate-400 block truncate">Guess: {pName}</span>
              <input
                type="number"
                step="0.05"
                value={sysIdInitialGuess[idx] ?? meta.defaultGuess[idx]}
                onChange={(e) => {
                  const next = [...sysIdInitialGuess];
                  next[idx] = Number(e.target.value);
                  setSysIdConfig(sysIdModel, next);
                }}
                className="w-full px-2 py-1 rounded bg-slate-900 border border-slate-700 text-slate-100 font-mono"
              />
            </label>
          ))}
        </div>

        {sysIdReport && (
          <div className="space-y-4">
            {/* Validation & Identifiability Metrics */}
            <div className="grid grid-cols-2 sm:grid-cols-5 gap-2 text-xs">
              <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
                <div className="text-slate-400">Fit Quality</div>
                <div className="text-base font-mono text-emerald-300">
                  {sysIdReport.validation.fitPercent.toFixed(1)}%
                </div>
              </div>
              <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
                <div className="text-slate-400">RMSE / MAE</div>
                <div className="text-base font-mono text-[#E8E9E2]">
                  {sysIdReport.validation.rmse.toFixed(4)} / {sysIdReport.validation.mae.toFixed(4)}
                </div>
              </div>
              <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
                <div className="text-slate-400">Convergence</div>
                <div className="text-base font-mono text-slate-100">
                  {sysIdReport.converged ? 'YES' : 'MAX ITER'} ({sysIdReport.iterations})
                </div>
              </div>
              <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
                <div className="text-slate-400">Jacobian Rank</div>
                <div className="text-base font-mono text-amber-300">
                  {sysIdReport.identifiability.rank} / {sysIdReport.identifiability.parameterCount}
                </div>
              </div>
              <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
                <div className="text-slate-400">Cond # (κ)</div>
                <div className="text-base font-mono text-[#B2C1C5]">
                  {Number.isFinite(sysIdReport.identifiability.conditionNumber)
                    ? sysIdReport.identifiability.conditionNumber.toFixed(1)
                    : '∞'}
                </div>
              </div>
            </div>

            {sysIdReport.identifiability.warnings.length > 0 && (
              <div className="rounded border border-amber-500/40 bg-amber-500/10 p-3 text-xs text-amber-200 space-y-1">
                {sysIdReport.identifiability.warnings.map((w, i) => (
                  <div key={i} className="flex items-start gap-1.5">
                    <AlertTriangle className="w-4 h-4 shrink-0 mt-0.5" />
                    <span>{w}</span>
                  </div>
                ))}
              </div>
            )}

            {/* Estimated vs Reference Table */}
            <div className="overflow-x-auto">
              <table className="w-full text-left text-xs font-mono">
                <thead className="text-slate-400 border-b border-slate-800">
                  <tr>
                    <th className="py-1.5 px-2">Parameter</th>
                    <th className="py-1.5 px-2">Estimated</th>
                    <th className="py-1.5 px-2">Known Reference</th>
                    <th className="py-1.5 px-2">Recovery Error</th>
                  </tr>
                </thead>
                <tbody className="divide-y divide-slate-800/70">
                  {sysIdReport.parameterNames.map((name, i) => (
                    <tr key={name}>
                      <td className="py-1.5 px-2 text-slate-200">{name}</td>
                      <td className="py-1.5 px-2 text-[#E8E9E2]">
                        {sysIdReport.estimatedParams[i].toFixed(4)}
                      </td>
                      <td className="py-1.5 px-2 text-slate-400">
                        {sysIdReport.referenceParams?.[i] !== undefined
                          ? sysIdReport.referenceParams[i].toFixed(4)
                          : 'N/A (Unknown)'}
                      </td>
                      <td className="py-1.5 px-2 text-amber-300">
                        {sysIdReport.parameterErrors?.[i] !== undefined
                          ? `${sysIdReport.parameterErrors[i] >= 0 ? '+' : ''}${sysIdReport.parameterErrors[i].toFixed(4)}`
                          : '—'}
                      </td>
                    </tr>
                  ))}
                </tbody>
              </table>
            </div>

            {/* Overlay Plot */}
            <div className="rounded border border-slate-800 bg-slate-950 p-3 space-y-1">
              <div className="text-[11px] text-slate-300 flex justify-between">
                <span>Measured Data (slate) vs Identified Model Prediction (cyan)</span>
                <span className="text-slate-400">{sysIdReport.validation.caveatNote}</span>
              </div>
              <svg viewBox="0 0 580 160" className="w-full h-40">
                <path d={scalePolyline(primarySeries.y, lo, hi)} fill="none" stroke="#94a3b8" strokeWidth={1.6} strokeDasharray="4,3" />
                <path d={scalePolyline(sysIdReport.predictedOutput, lo, hi)} fill="none" stroke="#22d3ee" strokeWidth={2} />
              </svg>
            </div>
          </div>
        )}
      </div>
    </div>
  );
};

export const ModelComparisonPanel: React.FC = () => {
  const {
    compareStartS,
    compareEndS,
    comparisonResult,
    primarySeries,
    setCompareWindow,
    recomputeComparison,
  } = useResearchStore();

  const [inspectIdx, setInspectIdx] = useState(0);
  const comp = comparisonResult;
  const maxT = primarySeries.t[primarySeries.t.length - 1] ?? 4;

  const allY = comp?.valid
    ? [...comp.measuredOrEngine, ...comp.analyticalPrediction, ...(comp.identifiedPrediction ?? [])]
    : primarySeries.y;
  const lo = Math.min(...allY, 0);
  const hi = Math.max(...allY, 1);

  return (
    <div className="space-y-4">
      <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-3">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <h3 className="text-sm font-semibold text-[#E8E9E2] flex items-center gap-2">
            <GitCompare className="w-4 h-4" />
            Mathematical Model Comparison Studio
          </h3>
          <div className="flex flex-wrap items-center gap-2 text-xs">
            <label className="flex items-center gap-1">
              <span className="text-slate-400">t_start</span>
              <input
                type="number"
                step={0.2}
                min={0}
                max={maxT}
                value={compareStartS}
                onChange={(e) => setCompareWindow(Number(e.target.value) || 0, compareEndS)}
                className="w-16 px-2 py-1 rounded bg-slate-950 border border-slate-700 font-mono text-slate-100"
              />
            </label>
            <label className="flex items-center gap-1">
              <span className="text-slate-400">t_end</span>
              <input
                type="number"
                step={0.2}
                min={0.2}
                value={compareEndS}
                onChange={(e) => setCompareWindow(compareStartS, Number(e.target.value) || maxT)}
                className="w-16 px-2 py-1 rounded bg-slate-950 border border-slate-700 font-mono text-slate-100"
              />
            </label>
            <button
              type="button"
              onClick={recomputeComparison}
              className="px-3 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] font-medium"
            >
              Compute Window Comparison
            </button>
          </div>
        </div>

        {comp?.valid ? (
          <div className="space-y-3">
            <div className="text-xs text-slate-300 flex items-center gap-1.5">
              <CheckCircle2 className="w-4 h-4 text-emerald-400" />
              <span>{comp.datasetProvenanceSummary}</span>
            </div>

            <div className="grid grid-cols-1 md:grid-cols-2 gap-3 text-xs">
              <div className="rounded bg-slate-950/80 border border-slate-800 p-3">
                <div className="text-slate-400">Simulated vs Analytical Model</div>
                <div className="font-mono text-[#E8E9E2] mt-1">
                  RMSE={comp.engineVsAnalyticalMetrics.rmse.toFixed(4)} | MAE={comp.engineVsAnalyticalMetrics.mae.toFixed(4)} | Fit={comp.engineVsAnalyticalMetrics.fitPercent.toFixed(1)}%
                </div>
              </div>
              {comp.engineVsIdentifiedMetrics && (
                <div className="rounded bg-slate-950/80 border border-slate-800 p-3">
                  <div className="text-slate-400">Simulated vs Identified Model</div>
                  <div className="font-mono text-amber-300 mt-1">
                    RMSE={comp.engineVsIdentifiedMetrics.rmse.toFixed(4)} | MAE={comp.engineVsIdentifiedMetrics.mae.toFixed(4)} | Fit={comp.engineVsIdentifiedMetrics.fitPercent.toFixed(1)}%
                  </div>
                </div>
              )}
            </div>

            <div className="rounded border border-slate-800 bg-slate-950 p-3 space-y-1">
              <div className="text-[11px] text-slate-300">
                Overlay: Measured/Sim (cyan) | Analytical (emerald dashed) | Identified (amber)
              </div>
              <svg viewBox="0 0 580 160" className="w-full h-40">
                <path d={scalePolyline(comp.analyticalPrediction, lo, hi)} fill="none" stroke="#34d399" strokeWidth={1.6} strokeDasharray="4,3" />
                <path d={scalePolyline(comp.measuredOrEngine, lo, hi)} fill="none" stroke="#22d3ee" strokeWidth={2} />
                {comp.identifiedPrediction && (
                  <path d={scalePolyline(comp.identifiedPrediction, lo, hi)} fill="none" stroke="#fbbf24" strokeWidth={1.8} />
                )}
              </svg>
            </div>

            {/* Individual Sample Inspector */}
            <div className="flex flex-wrap items-center gap-3 text-xs bg-slate-950/70 p-3 rounded border border-slate-800">
              <span>Inspect Sample Index:</span>
              <input
                type="range"
                min={0}
                max={Math.max(0, comp.tWindow.length - 1)}
                value={Math.min(inspectIdx, Math.max(0, comp.tWindow.length - 1))}
                onChange={(e) => setInspectIdx(Number(e.target.value))}
                className="w-48 accent-[#71899B]"
              />
              {comp.tWindow[inspectIdx] !== undefined && (
                <span className="font-mono text-[#E8E9E2]">
                  t={comp.tWindow[inspectIdx].toFixed(3)}s | Meas={comp.measuredOrEngine[inspectIdx].toFixed(4)} | Ana={comp.analyticalPrediction[inspectIdx].toFixed(4)}
                  {comp.identifiedPrediction ? ` | Id=${comp.identifiedPrediction[inspectIdx].toFixed(4)}` : ''}
                </span>
              )}
            </div>
          </div>
        ) : (
          <div className="text-xs text-slate-400 py-6 text-center">
            Click `Compute Window Comparison` to align Analytical, Simulated, Identified, and Imported waveforms inside `[{compareStartS}s, {compareEndS}s]`.
          </div>
        )}
      </div>
    </div>
  );
};
