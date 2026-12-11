import React, { useState } from 'react';
import {
  Activity,
  Database,
  Download,
  Play,
  Radio,
  Upload,
  Waves,
} from 'lucide-react';
import { DaqTriggerMode, RESEARCH_CHANNELS, ResearchChannelId } from '../../simulation/research/dataAcquisition';
import { SignalFilterMode, useResearchStore } from '../../store/useResearchStore';
import { WindowKind } from '../../math/research/fourier';

function buildPolylinePath(vals: number[], w = 580, h = 150): string {
  if (vals.length < 2) return '';
  let lo = Infinity;
  let hi = -Infinity;
  for (const v of vals) {
    if (v < lo) lo = v;
    if (v > hi) hi = v;
  }
  const span = Math.max(1e-6, hi - lo);
  return vals
    .map((v, i) => {
      const x = (i / Math.max(1, vals.length - 1)) * (w - 16) + 8;
      const y = h - 14 - ((v - lo) / span) * (h - 28);
      return `${i === 0 ? 'M' : 'L'}${x.toFixed(1)},${y.toFixed(1)}`;
    })
    .join(' ');
}

export const DataAcquisitionPanel: React.FC = () => {
  const {
    dataset,
    importedDataset,
    daqTriggerMode,
    daqTriggerThreshold,
    setDaqTriggerConfig,
    stepManualDaqTriggerSample,
    importCsvData,
    importJsonData,
    exportCurrentData,
  } = useResearchStore();

  const [manualT, setManualT] = useState('5.0');
  const [manualVal, setManualVal] = useState('1.25');
  const [manualCh, setManualCh] = useState<ResearchChannelId>(dataset.channels[0] ?? 'joint-pos');
  const [importText, setImportText] = useState(
    'SimTimeS,ChannelID,Value,Unit\n0.00,joint-vel,0.10,rad/s\n0.02,joint-vel,0.42,rad/s\n0.04,joint-vel,0.78,rad/s'
  );
  const [exportPreview, setExportPreview] = useState('');

  const handleExport = (fmt: 'csv' | 'json') => {
    const out = exportCurrentData(fmt);
    setExportPreview(out.slice(0, 1400));
    try {
      const blob = new Blob([out], { type: fmt === 'csv' ? 'text/csv' : 'application/json' });
      const url = URL.createObjectURL(blob);
      const a = document.createElement('a');
      a.href = url;
      a.download = `${dataset.id}.${fmt}`;
      a.click();
      URL.revokeObjectURL(url);
    } catch {
      // Headless fallback preserves preview safely
    }
  };

  return (
    <div className="space-y-4">
      <div className="grid grid-cols-1 lg:grid-cols-2 gap-4">
        {/* DAQ Channel Stream & Trigger */}
        <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-3">
          <div className="flex items-center justify-between">
            <h3 className="text-sm font-semibold text-[#E8E9E2] flex items-center gap-2">
              <Database className="w-4 h-4" />
              Experiment Data Acquisition (DAQ)
            </h3>
            <span className="text-[11px] font-mono px-2 py-0.5 rounded bg-emerald-500/15 text-emerald-300">
              {dataset.sourceKind.toUpperCase()}
            </span>
          </div>
          <p className="text-xs text-slate-400">
            Captures simulated physical telemetry strictly separated from browser wall-clock rendering (`MAX_DAQ_SAMPLES = 4000`). Rejects non-finite values & preserves simulated vs imported provenance.
          </p>

          <div className="grid grid-cols-2 gap-2 text-xs">
            <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
              <div className="text-slate-400">Sample Rate / Count</div>
              <div className="text-base font-mono text-[#E8E9E2]">
                {dataset.sampleRateHz} Hz / {dataset.samples.length} pts
              </div>
            </div>
            <div className="rounded bg-slate-950/80 border border-slate-800 p-2.5">
              <div className="text-slate-400">Rejected Invalid Samples</div>
              <div className="text-base font-mono text-amber-300">{dataset.rejectedCount}</div>
            </div>
          </div>

          {/* Trigger & Manual Integrity Check */}
          <div className="rounded border border-slate-800 bg-slate-950/70 p-3 space-y-2 text-xs">
            <div className="font-semibold text-slate-300 flex items-center gap-1.5">
              <Radio className="w-3.5 h-3.5 text-[#B2C1C5]" />
              Trigger Configuration &amp; Sample Validation Test
            </div>
            <div className="grid grid-cols-3 gap-2">
              <select
                value={daqTriggerMode}
                onChange={(e) => setDaqTriggerConfig(e.target.value as DaqTriggerMode, daqTriggerThreshold)}
                className="px-2 py-1.5 rounded bg-slate-900 border border-slate-700 text-slate-100"
              >
                <option value="immediate">Immediate</option>
                <option value="threshold-rising">Rising Threshold</option>
                <option value="time-window">Time Window (t ≥ 0.5s)</option>
              </select>
              <input
                type="number"
                step={0.1}
                value={daqTriggerThreshold}
                onChange={(e) => setDaqTriggerConfig(daqTriggerMode, Number(e.target.value) || 0)}
                className="px-2 py-1.5 rounded bg-slate-900 border border-slate-700 text-slate-100 font-mono"
                title="Trigger threshold"
              />
              <select
                value={manualCh}
                onChange={(e) => setManualCh(e.target.value as ResearchChannelId)}
                className="px-2 py-1.5 rounded bg-slate-900 border border-slate-700 text-slate-100"
              >
                {RESEARCH_CHANNELS.map((c) => (
                  <option key={c.id} value={c.id}>
                    {c.id} ({c.unit})
                  </option>
                ))}
              </select>
            </div>
            <div className="flex flex-wrap items-center gap-2">
              <input
                type="text"
                value={manualT}
                onChange={(e) => setManualT(e.target.value)}
                className="w-20 px-2 py-1 rounded bg-slate-900 border border-slate-700 text-slate-100 font-mono"
                placeholder="t(s)"
              />
              <input
                type="text"
                value={manualVal}
                onChange={(e) => setManualVal(e.target.value)}
                className="w-24 px-2 py-1 rounded bg-slate-900 border border-slate-700 text-slate-100 font-mono"
                placeholder="val"
              />
              <button
                type="button"
                onClick={() => stepManualDaqTriggerSample(Number(manualT), Number(manualVal), manualCh)}
                className="px-2.5 py-1 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] font-medium"
              >
                Acquire Point
              </button>
              <button
                type="button"
                onClick={() => stepManualDaqTriggerSample(Number(manualT), Number.NaN, manualCh)}
                className="px-2.5 py-1 rounded bg-rose-700/80 hover:bg-rose-600 text-white font-medium"
              >
                Test NaN Rejection
              </button>
            </div>
          </div>

          <div className="flex flex-wrap gap-2">
            <button
              type="button"
              onClick={() => handleExport('csv')}
              className="px-3 py-1.5 rounded bg-emerald-600 hover:bg-emerald-500 text-white text-xs font-medium inline-flex items-center gap-1"
            >
              <Download className="w-3.5 h-3.5" /> Export DAQ CSV
            </button>
            <button
              type="button"
              onClick={() => handleExport('json')}
              className="px-3 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] text-xs font-medium inline-flex items-center gap-1"
            >
              <Download className="w-3.5 h-3.5" /> Export DAQ JSON
            </button>
          </div>
        </div>

        {/* Strict CSV / JSON Import (Distinguishable Provenance) */}
        <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-3">
          <div className="flex items-center justify-between">
            <h3 className="text-sm font-semibold text-amber-300 flex items-center gap-2">
              <Upload className="w-4 h-4" />
              Import External Dataset (CSV / JSON)
            </h3>
            {importedDataset && (
              <span className="text-[11px] font-mono px-2 py-0.5 rounded bg-amber-500/20 text-amber-300">
                IMPORTED: {importedDataset.samples.length} pts
              </span>
            )}
          </div>
          <p className="text-xs text-slate-400">
            Validates headers (`SimTimeS,ChannelID,Value,Unit`), monotonic timestamps, and strict unit compatibility (no silent unit conversion).
          </p>
          <textarea
            rows={5}
            value={importText}
            onChange={(e) => setImportText(e.target.value)}
            className="w-full rounded bg-slate-950 border border-slate-700 p-2 text-[11px] font-mono text-slate-200"
          />
          <div className="flex flex-wrap gap-2">
            <button
              type="button"
              onClick={() => importCsvData(importText, 'User CSV Upload')}
              className="px-3 py-1.5 rounded bg-amber-600 hover:bg-amber-500 text-white text-xs font-medium"
            >
              Validate &amp; Import CSV
            </button>
            <button
              type="button"
              onClick={() => importJsonData(importText)}
              className="px-3 py-1.5 rounded bg-slate-800 hover:bg-slate-700 border border-slate-600 text-slate-200 text-xs font-medium"
            >
              Validate &amp; Import JSON
            </button>
          </div>
          {exportPreview && (
            <pre className="rounded bg-slate-950 border border-slate-800 p-2 text-[10px] font-mono text-slate-300 max-h-28 overflow-auto">
              {exportPreview}
            </pre>
          )}
        </div>
      </div>

      {/* Live DAQ Sample Table */}
      <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-2">
        <div className="text-xs font-semibold text-slate-300 uppercase tracking-wider">
          Acquired Time-Series Preview (Latest 20 of {dataset.samples.length})
        </div>
        <div className="overflow-x-auto max-h-56 overflow-y-auto">
          <table className="w-full text-left text-[11px] font-mono">
            <thead className="text-slate-400 border-b border-slate-800">
              <tr>
                <th className="py-1.5 px-2">Seq</th>
                <th className="py-1.5 px-2">SimTime (s)</th>
                <th className="py-1.5 px-2">Channel</th>
                <th className="py-1.5 px-2">Value</th>
                <th className="py-1.5 px-2">Unit</th>
                <th className="py-1.5 px-2">Provenance</th>
              </tr>
            </thead>
            <tbody className="divide-y divide-slate-800/70">
              {dataset.samples.slice(-20).reverse().map((s) => (
                <tr key={s.seq}>
                  <td className="py-1 px-2 text-[#E8E9E2]">#{s.seq}</td>
                  <td className="py-1 px-2 text-slate-300">{s.simTimeS.toFixed(3)}</td>
                  <td className="py-1 px-2 text-slate-200">{s.channelId}</td>
                  <td className="py-1 px-2 text-emerald-300">{s.value.toFixed(4)}</td>
                  <td className="py-1 px-2 text-slate-400">{s.unit}</td>
                  <td className="py-1 px-2 text-slate-400">{s.sourceKind}</td>
                </tr>
              ))}
            </tbody>
          </table>
        </div>
      </div>
    </div>
  );
};

export const SignalProcessingAndFftPanel: React.FC = () => {
  const {
    primarySeries,
    filterMode,
    filterWindowOrParam,
    fftWindow,
    processedSeries,
    processedStats,
    peaks,
    zeroCrossings,
    spectrum,
    setSignalConfig,
  } = useResearchStore();

  const rawPath = buildPolylinePath(primarySeries.y);
  const procPath = buildPolylinePath(processedSeries);
  const specPath = spectrum?.valid ? buildPolylinePath(spectrum.magnitudes) : '';

  return (
    <div className="space-y-4">
      <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-3">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <h3 className="text-sm font-semibold text-[#E8E9E2] flex items-center gap-2">
            <Waves className="w-4 h-4" />
            Signal Processing &amp; Fourier Spectrum Laboratory
          </h3>
          <div className="flex flex-wrap items-center gap-2 text-xs">
            <select
              aria-label="Signal Filter Operation"
              value={filterMode}
              onChange={(e) => setSignalConfig(e.target.value as SignalFilterMode, filterWindowOrParam, fftWindow)}
              className="px-2.5 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100"
            >
              <option value="raw">Raw Unfiltered</option>
              <option value="moving-avg">Moving Average FIR</option>
              <option value="ema">Exponential Moving Avg (EMA)</option>
              <option value="lpf-1st">1st-Order Low-Pass (RC)</option>
              <option value="hpf-1st">1st-Order High-Pass</option>
              <option value="butterworth-2nd">2nd-Order Butterworth LPF</option>
              <option value="median">Median Spike Filter</option>
              <option value="differentiate">Numerical Differentiation (d/dt)</option>
              <option value="integrate">Numerical Integration (∫ dt)</option>
              <option value="detrend">Linear Detrend</option>
              <option value="normalize-z">Z-Score Normalize</option>
            </select>
            <input
              type="number"
              step={0.5}
              value={filterWindowOrParam}
              onChange={(e) => setSignalConfig(filterMode, Number(e.target.value) || 1, fftWindow)}
              className="w-24 px-2 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100 font-mono"
              title="Window length or cutoff Hz"
            />
            <select
              aria-label="FFT Window Function"
              value={fftWindow}
              onChange={(e) => setSignalConfig(filterMode, filterWindowOrParam, e.target.value as WindowKind)}
              className="px-2.5 py-1.5 rounded bg-slate-950 border border-slate-700 text-slate-100"
            >
              <option value="hann">Hann Window</option>
              <option value="rectangular">Rectangular Window</option>
            </select>
          </div>
        </div>

        {/* Summary Stats */}
        {processedStats && (
          <div className="grid grid-cols-2 sm:grid-cols-6 gap-2 text-xs">
            <div className="rounded bg-slate-950/80 border border-slate-800 p-2">
              <div className="text-slate-400">Mean</div>
              <div className="font-mono text-slate-100">{processedStats.mean.toFixed(4)}</div>
            </div>
            <div className="rounded bg-slate-950/80 border border-slate-800 p-2">
              <div className="text-slate-400">RMS</div>
              <div className="font-mono text-[#E8E9E2]">{processedStats.rms.toFixed(4)}</div>
            </div>
            <div className="rounded bg-slate-950/80 border border-slate-800 p-2">
              <div className="text-slate-400">Std Dev</div>
              <div className="font-mono text-amber-300">{processedStats.stdDev.toFixed(4)}</div>
            </div>
            <div className="rounded bg-slate-950/80 border border-slate-800 p-2">
              <div className="text-slate-400">Peak-to-Peak</div>
              <div className="font-mono text-emerald-300">{processedStats.peakToPeak.toFixed(4)}</div>
            </div>
            <div className="rounded bg-slate-950/80 border border-slate-800 p-2">
              <div className="text-slate-400">Local Peaks</div>
              <div className="font-mono text-slate-100">{peaks.length}</div>
            </div>
            <div className="rounded bg-slate-950/80 border border-slate-800 p-2">
              <div className="text-slate-400">Zero Crossings</div>
              <div className="font-mono text-slate-100">{zeroCrossings.length}</div>
            </div>
          </div>
        )}

        {/* Dual Plots: Time Domain Overlay + FFT Magnitude */}
        <div className="grid grid-cols-1 xl:grid-cols-2 gap-4">
          <div className="rounded border border-slate-800 bg-slate-950 p-3 space-y-1">
            <div className="flex items-center justify-between text-[11px]">
              <span className="font-semibold text-slate-300">Time Domain: Raw (slate) vs Filtered (cyan)</span>
              <span className="font-mono text-slate-400">{processedSeries.length} pts</span>
            </div>
            <svg viewBox="0 0 580 150" className="w-full h-36">
              {rawPath && <path d={rawPath} fill="none" stroke="#64748b" strokeWidth={1.5} strokeDasharray="3,3" />}
              {procPath && <path d={procPath} fill="none" stroke="#22d3ee" strokeWidth={2} />}
            </svg>
          </div>

          <div className="rounded border border-slate-800 bg-slate-950 p-3 space-y-1">
            <div className="flex items-center justify-between text-[11px]">
              <span className="font-semibold text-slate-300 flex items-center gap-1">
                <Activity className="w-3.5 h-3.5 text-amber-300" />
                Single-Sided FFT Spectrum ({fftWindow})
              </span>
              {spectrum?.valid && (
                <span className="font-mono text-amber-300">
                  Dominant: {spectrum.dominantFreqHz.toFixed(2)} Hz | f_nyq={spectrum.nyquistHz.toFixed(1)} Hz
                </span>
              )}
            </div>
            <svg viewBox="0 0 580 150" className="w-full h-36">
              {specPath && <path d={specPath} fill="none" stroke="#fbbf24" strokeWidth={2} />}
            </svg>
            {spectrum?.valid && (
              <div className="text-[11px] text-slate-400 space-y-0.5">
                <div>
                  Δf = {spectrum.freqResolutionHz.toFixed(3)} Hz | DC = {spectrum.dcComponent.toFixed(3)}
                </div>
                <div>{spectrum.aliasingRiskNote}</div>
                <div className="text-slate-500">{spectrum.spectralLeakageNote}</div>
              </div>
            )}
          </div>
        </div>
      </div>
    </div>
  );
};
