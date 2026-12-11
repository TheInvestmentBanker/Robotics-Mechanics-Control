import React from 'react';
import {
  BarChart3,
  BookText,
  Compass,
  Database,
  FileText,
  FlaskConical,
  GitCompare,
  Microscope,
  Play,
  Sliders,
  SlidersHorizontal,
  Target,
  Waves,
  X,
} from 'lucide-react';
import { RESEARCH_CASE_STUDIES } from '../../simulation/research/experimentRunner';
import { ResearchSubTab, useResearchStore } from '../../store/useResearchStore';
import { EquationBlock } from '../MathTex';
import { DataAcquisitionPanel, SignalProcessingAndFftPanel } from './DaqAndSignalPanels';
import { ResearchNotebookPanel, TechnicalReportPanel } from './NotebookAndReportPanels';
import { MonteCarloPanel, OptimizationPanel } from './OptimizationAndUncertaintyPanels';
import { ExperimentDesignPanel, SensitivityPanel } from './SensitivityAndDesignPanels';
import { ModelComparisonPanel, SystemIdPanel } from './SystemIdAndComparePanels';

const TABS: Array<{ id: ResearchSubTab; label: string; icon: React.ComponentType<{ className?: string }> }> = [
  { id: 'experiments', label: 'Experiments & Setup', icon: FlaskConical },
  { id: 'daq', label: 'Data Acquisition', icon: Database },
  { id: 'signal', label: 'Signal & FFT', icon: Waves },
  { id: 'sysid', label: 'System ID', icon: Sliders },
  { id: 'compare', label: 'Model Compare', icon: GitCompare },
  { id: 'optimize', label: 'Optimization', icon: Target },
  { id: 'montecarlo', label: 'Monte Carlo', icon: BarChart3 },
  { id: 'sensitivity', label: 'Sensitivity', icon: SlidersHorizontal },
  { id: 'design', label: 'Exp Design', icon: Compass },
  { id: 'notebook', label: 'Notebook', icon: BookText },
  { id: 'report', label: 'Tech Report', icon: FileText },
];

export const ResearchStudioView: React.FC = () => {
  const {
    activeSubTab,
    selectedCaseStudyId,
    paramValues,
    seed,
    dataset,
    primarySeries,
    summaryNotes,
    experimentHistory,
    statusBanner,
    setActiveSubTab,
    selectCaseStudy,
    setParamValue,
    setSeed,
    runSelectedExperiment,
    clearStatusBanner,
  } = useResearchStore();

  const activeCase =
    RESEARCH_CASE_STUDIES.find((c) => c.id === selectedCaseStudyId) ?? RESEARCH_CASE_STUDIES[0];

  return (
    <div className="flex flex-col h-full bg-slate-950 text-slate-100 overflow-hidden">
      {/* Studio Header */}
      <div className="shrink-0 border-b border-slate-800 bg-slate-900/95 px-4 py-2.5 flex flex-wrap items-center justify-between gap-3">
        <div>
          <div className="flex items-center gap-2">
            <Microscope className="w-4 h-4 text-[#B2C1C5]" />
            <h2 className="text-sm font-bold text-slate-100">
              Robotics Research, System Identification &amp; Engineering Optimization Studio
            </h2>
          </div>
          <p className="text-[11px] text-slate-400">
            Active Study #{activeCase.number}: {activeCase.title} | Seed: {seed} | Dataset: {dataset.samples.length} pts ({dataset.sourceKind})
          </p>
        </div>

        <div className="flex flex-wrap items-center gap-2 text-xs">
          <label className="flex items-center gap-1.5">
            <span className="text-slate-400">Seed</span>
            <input
              type="number"
              min={1}
              value={seed}
              onChange={(e) => setSeed(Number(e.target.value) || 2026)}
              className="w-20 px-2 py-1 rounded bg-slate-950 border border-slate-700 font-mono text-slate-100"
            />
          </label>
          <button
            type="button"
            onClick={runSelectedExperiment}
            className="inline-flex items-center gap-1.5 px-3 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] font-semibold"
          >
            <Play className="w-3.5 h-3.5" /> Run Experiment &amp; Acquire Data
          </button>
        </div>
      </div>

      {/* Sub-navigation Tabs */}
      <div className="shrink-0 border-b border-slate-800 bg-slate-900/70 px-4 py-1.5 flex flex-wrap gap-1">
        {TABS.map((t) => {
          const Icon = t.icon;
          const active = activeSubTab === t.id;
          return (
            <button
              key={t.id}
              type="button"
              onClick={() => setActiveSubTab(t.id)}
              className={`inline-flex items-center gap-1.5 px-2.5 py-1.5 rounded-md text-xs font-medium transition ${
                active
                  ? 'bg-[#71899B]/35 text-[#E8E9E2] border border-[#71899B]'
                  : 'text-slate-400 hover:text-slate-200 hover:bg-slate-800/70 border border-transparent'
              }`}
            >
              <Icon className="w-3.5 h-3.5" />
              {t.label}
            </button>
          );
        })}
      </div>

      {statusBanner && (
        <div className="shrink-0 bg-[#405B72]/80 border-b border-[#71899B] px-4 py-1.5 flex items-center justify-between text-xs text-[#E8E9E2]">
          <span>{statusBanner}</span>
          <button type="button" onClick={clearStatusBanner} className="text-[#B2C1C5] hover:text-white p-0.5">
            <X className="w-3.5 h-3.5" />
          </button>
        </div>
      )}

      {/* Workspace Body */}
      <div className="flex-1 min-h-0 overflow-y-auto p-4">
        {activeSubTab === 'experiments' && (
          <div className="grid grid-cols-1 xl:grid-cols-12 gap-4">
            {/* Case Study Library */}
            <div className="xl:col-span-4 rounded-lg border border-slate-700/70 bg-slate-900/70 p-3 space-y-2 max-h-[600px] overflow-y-auto">
              <div className="text-xs font-semibold text-slate-300 uppercase tracking-wider px-1">
                12 Engineering Case Studies
              </div>
              {RESEARCH_CASE_STUDIES.map((cs) => {
                const selected = cs.id === selectedCaseStudyId;
                return (
                  <button
                    key={cs.id}
                    type="button"
                    onClick={() => selectCaseStudy(cs.id)}
                    className={`w-full text-left p-2.5 rounded-lg border transition text-xs ${
                      selected
                        ? 'bg-[#405B72] border-[#B2C1C5] text-[#E8E9E2]'
                        : 'bg-slate-950/60 border-slate-800 text-slate-300 hover:border-slate-700'
                    }`}
                  >
                    <div className="font-semibold">
                      #{cs.number} · {cs.title}
                    </div>
                    <div className="text-[11px] text-slate-400 mt-0.5 line-clamp-2">{cs.description}</div>
                  </button>
                );
              })}
            </div>

            {/* Active Experiment Design & Parameter Workbench */}
            <div className="xl:col-span-8 space-y-4">
              <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-3">
                <div className="flex flex-wrap items-start justify-between gap-2">
                  <div>
                    <h3 className="text-base font-bold text-white">
                      Case Study #{activeCase.number}: {activeCase.title}
                    </h3>
                    <p className="text-xs text-slate-300 mt-1">{activeCase.description}</p>
                  </div>
                </div>

                <div className="grid grid-cols-1 md:grid-cols-2 gap-3 text-xs">
                  <div className="rounded bg-slate-950/70 border border-slate-800 p-3">
                    <div className="text-[#E8E9E2] font-semibold">Research Question</div>
                    <div className="text-slate-200 mt-1">{activeCase.researchQuestion}</div>
                  </div>
                  <div className="rounded bg-slate-950/70 border border-slate-800 p-3">
                    <div className="text-[#E8E9E2] font-semibold">Working Hypothesis</div>
                    <div className="text-slate-200 mt-1">{activeCase.hypothesis}</div>
                  </div>
                </div>

                <EquationBlock
                  math={activeCase.mathFormulaLatex}
                  label="Governing Physical Model"
                  variant="equation"
                />

                {/* Parameter Sliders / Inputs */}
                <div className="space-y-2">
                  <div className="text-xs font-semibold text-slate-300">Configurable Independent Parameters</div>
                  <div className="grid grid-cols-1 sm:grid-cols-3 gap-3 text-xs">
                    {activeCase.paramSpecs.map((p) => {
                      const val = paramValues[p.key] ?? p.defaultValue;
                      return (
                        <label key={p.key} className="rounded bg-slate-950/80 border border-slate-800 p-2.5 space-y-1">
                          <div className="flex justify-between">
                            <span className="text-slate-300">{p.label}</span>
                            <span className="font-mono text-[#E8E9E2]">
                              {val} {p.unit}
                            </span>
                          </div>
                          <input
                            type="range"
                            min={p.min}
                            max={p.max}
                            step={p.step}
                            value={val}
                            onChange={(e) => setParamValue(p.key, Number(e.target.value))}
                            className="w-full accent-[#71899B]"
                          />
                        </label>
                      );
                    })}
                  </div>
                </div>

                <div className="grid grid-cols-1 sm:grid-cols-3 gap-2 text-[11px] bg-slate-950/70 border border-slate-800 p-2.5 rounded">
                  <div>
                    <span className="text-slate-400">Independent:</span>{' '}
                    <span className="text-slate-200">{activeCase.independentVars.join(', ')}</span>
                  </div>
                  <div>
                    <span className="text-slate-400">Dependent:</span>{' '}
                    <span className="text-slate-200">{activeCase.dependentVars.join(', ')}</span>
                  </div>
                  <div>
                    <span className="text-slate-400">Controlled:</span>{' '}
                    <span className="text-slate-200">{activeCase.controlledParams.join(', ')}</span>
                  </div>
                </div>

                {/* Quick Result Summary & Session Timeline */}
                <div className="rounded border border-emerald-500/30 bg-emerald-500/5 p-3 text-xs space-y-1">
                  <div className="font-semibold text-emerald-300">Latest Execution Observations ({primarySeries.y.length} samples)</div>
                  {summaryNotes.map((n, i) => (
                    <div key={i} className="text-slate-200">{n}</div>
                  ))}
                </div>
              </div>

              {/* Experiment Timeline History */}
              <div className="rounded-lg border border-slate-700/70 bg-slate-900/70 p-4 space-y-2">
                <div className="text-xs font-semibold text-slate-300 uppercase tracking-wider">
                  Experiment Session Timeline ({experimentHistory.length} runs)
                </div>
                <div className="max-h-40 overflow-y-auto space-y-1.5 text-[11px] font-mono">
                  {experimentHistory.map((h) => (
                    <div
                      key={h.runId}
                      className="flex flex-wrap items-center justify-between gap-2 bg-slate-950/70 px-3 py-1.5 rounded border border-slate-800"
                    >
                      <span className="text-[#E8E9E2]">
                        {h.experimentId} (seed={h.seed}, n={h.sampleCount})
                      </span>
                      <span className="text-slate-300 truncate max-w-md">{h.summary}</span>
                    </div>
                  ))}
                </div>
              </div>
            </div>
          </div>
        )}

        {activeSubTab === 'daq' && <DataAcquisitionPanel />}
        {activeSubTab === 'signal' && <SignalProcessingAndFftPanel />}
        {activeSubTab === 'sysid' && <SystemIdPanel />}
        {activeSubTab === 'compare' && <ModelComparisonPanel />}
        {activeSubTab === 'optimize' && <OptimizationPanel />}
        {activeSubTab === 'montecarlo' && <MonteCarloPanel />}
        {activeSubTab === 'sensitivity' && <SensitivityPanel />}
        {activeSubTab === 'design' && <ExperimentDesignPanel />}
        {activeSubTab === 'notebook' && <ResearchNotebookPanel />}
        {activeSubTab === 'report' && <TechnicalReportPanel />}
      </div>
    </div>
  );
};
