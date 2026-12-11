/**
 * Dedicated Zustand Store for Research, System Identification, Optimization & Reports (Milestone 16)
 * Preserves independent experiment sessions and Research Notebook persistence safely offline.
 */

import { create } from 'zustand';
import { analyzeSpectrum, SpectrumAnalysisResult, WindowKind } from '../math/research/fourier';
import {
  buildPidControlOptimizationProblem,
  buildTrajectoryTorqueOptimizationProblem,
  OptimizerMethodKind,
  OptimizationResult,
  runBoundedOptimization,
} from '../math/research/optimization';
import {
  butterworthLowPass2ndOrder,
  computeSignalStats,
  detrendLinear,
  detectPeaks,
  detectZeroCrossings,
  exponentialMovingAverage,
  firstOrderHighPass,
  firstOrderLowPass,
  medianFilter,
  movingAverage,
  normalizeSeries,
  numericalDifferentiate,
  numericalIntegrate,
  PeakPoint,
  SignalStats,
  ZeroCrossingEvent,
} from '../math/research/signalProcessing';
import {
  getModelMetadata,
  identifyParametersIterative,
  SysIdEstimateReport,
  SysIdModelKind,
} from '../math/research/systemIdentification';
import {
  computeFiniteDifferenceSensitivity,
  DistributionKind,
  evaluateExcitationInformation,
  ExcitationKind,
  ExcitationSignalResult,
  ExperimentDesignMetrics,
  generateExcitationSignal,
  runOneAtATimeSweep,
  SensitivityParameterResult,
} from '../math/research/uncertaintyAndSensitivity';
import {
  appendDaqSample,
  DaqDataset,
  DaqTriggerMode,
  exportDaqDatasetCSV,
  exportDaqDatasetJSON,
  importDaqDatasetCSV,
  importDaqDatasetJSON,
  ResearchChannelId,
  shouldTriggerAcquisition,
} from '../simulation/research/dataAcquisition';
import {
  buildModelComparison,
  ModelComparisonResult,
  MonteCarloRunResult,
  RESEARCH_CASE_STUDIES,
  ResearchCaseStudySpec,
  runMonteCarloStudy,
  runResearchCaseStudy,
} from '../simulation/research/experimentRunner';
import {
  generateTechnicalReport,
  ResearchNotebookEntry,
  TechnicalReportDocument,
} from '../simulation/research/reportGenerator';

export type ResearchSubTab =
  | 'experiments'
  | 'daq'
  | 'signal'
  | 'sysid'
  | 'compare'
  | 'optimize'
  | 'montecarlo'
  | 'sensitivity'
  | 'design'
  | 'notebook'
  | 'report';

export type SignalFilterMode =
  | 'raw'
  | 'moving-avg'
  | 'ema'
  | 'lpf-1st'
  | 'hpf-1st'
  | 'butterworth-2nd'
  | 'median'
  | 'differentiate'
  | 'integrate'
  | 'detrend'
  | 'normalize-z';

export interface ExperimentRunRecord {
  runId: string;
  experimentId: string;
  title: string;
  timestampIso: string;
  seed: number;
  sampleCount: number;
  summary: string;
}

const NOTEBOOK_STORAGE_KEY = 'rmc-research-notebook-v1';

function loadSavedNotebooks(): Record<string, ResearchNotebookEntry> {
  try {
    if (typeof window === 'undefined' || !window.localStorage) return {};
    const raw = window.localStorage.getItem(NOTEBOOK_STORAGE_KEY);
    if (!raw) return {};
    return JSON.parse(raw) as Record<string, ResearchNotebookEntry>;
  } catch {
    return {};
  }
}

function persistNotebooks(notes: Record<string, ResearchNotebookEntry>): void {
  try {
    if (typeof window === 'undefined' || !window.localStorage) return;
    window.localStorage.setItem(NOTEBOOK_STORAGE_KEY, JSON.stringify(notes));
  } catch {
    // Ignore storage quota errors in restricted sandboxes
  }
}

export interface ResearchStoreState {
  activeSubTab: ResearchSubTab;
  selectedCaseStudyId: string;
  paramValues: Record<string, number>;
  seed: number;

  // DAQ & Datasets
  daqRunning: boolean;
  daqTriggerMode: DaqTriggerMode;
  daqTriggerThreshold: number;
  dataset: DaqDataset;
  importedDataset: DaqDataset | null;
  primarySeries: { t: number[]; u: number[]; y: number[]; referenceModel?: number[] };
  referenceParams?: number[];
  summaryNotes: string[];
  experimentHistory: ExperimentRunRecord[];

  // Signal Processing & FFT
  filterMode: SignalFilterMode;
  filterWindowOrParam: number;
  fftWindow: WindowKind;
  processedSeries: number[];
  processedStats: SignalStats | null;
  peaks: PeakPoint[];
  zeroCrossings: ZeroCrossingEvent[];
  spectrum: SpectrumAnalysisResult | null;

  // System Identification
  sysIdModel: SysIdModelKind;
  sysIdInitialGuess: number[];
  sysIdReport: SysIdEstimateReport | null;

  // Model Comparison
  compareStartS: number;
  compareEndS: number;
  comparisonResult: ModelComparisonResult | null;

  // Optimization
  optProblemKind: 'trajectory-torque' | 'pid-control';
  optMethod: OptimizerMethodKind;
  optTorqueLimit: number;
  optResult: OptimizationResult | null;

  // Monte Carlo
  mcStudyKind: 'ee-pose' | 'trajectory-torque' | 'sensor-noise' | 'mobile-odometry';
  mcSamples: number;
  mcDistKind: DistributionKind;
  mcMean: number;
  mcStdDev: number;
  mcMin: number;
  mcMax: number;
  mcResult: MonteCarloRunResult | null;

  // Sensitivity Analysis
  sensMethod: 'forward' | 'central';
  sensDeltaFrac: number;
  sensBaseOutput: number;
  sensResults: SensitivityParameterResult[];
  sensIllCondWarning: string | null;
  sensSweepData: Array<{ paramValue: number; outputValue: number }>;

  // Experiment Design
  designExcitation: ExcitationKind;
  designFreqHz: number;
  designSignal: ExcitationSignalResult | null;
  designInfoMetrics: ExperimentDesignMetrics | null;

  // Notebook & Technical Report
  notebooks: Record<string, ResearchNotebookEntry>;
  technicalReport: TechnicalReportDocument | null;
  statusBanner: string | null;

  // Actions
  setActiveSubTab: (tab: ResearchSubTab) => void;
  selectCaseStudy: (id: string) => void;
  setParamValue: (key: string, val: number) => void;
  setSeed: (seed: number) => void;
  clearStatusBanner: () => void;

  runSelectedExperiment: () => void;
  setDaqTriggerConfig: (mode: DaqTriggerMode, threshold: number) => void;
  toggleDaqRecording: () => void;
  stepManualDaqTriggerSample: (simTimeS: number, val: number, channelId: ResearchChannelId) => void;
  importCsvData: (rawCsv: string, name?: string) => { ok: boolean; error?: string };
  importJsonData: (rawJson: string) => { ok: boolean; error?: string };
  exportCurrentData: (fmt: 'csv' | 'json') => string;

  setSignalConfig: (mode: SignalFilterMode, param: number, fftWindow: WindowKind) => void;
  recomputeSignalAndSpectrum: () => void;

  setSysIdConfig: (model: SysIdModelKind, guess?: number[]) => void;
  runSystemIdentification: () => void;

  setCompareWindow: (startS: number, endS: number) => void;
  recomputeComparison: () => void;

  setOptimizationConfig: (problem: 'trajectory-torque' | 'pid-control', method: OptimizerMethodKind, torqueLim?: number) => void;
  runOptimizationStudy: () => void;

  setMonteCarloConfig: (patch: {
    studyKind?: 'ee-pose' | 'trajectory-torque' | 'sensor-noise' | 'mobile-odometry';
    samples?: number;
    distKind?: DistributionKind;
    mean?: number;
    stdDev?: number;
    min?: number;
    max?: number;
  }) => void;
  runMonteCarlo: () => void;

  setSensitivityConfig: (method: 'forward' | 'central', deltaFrac: number) => void;
  runSensitivityAnalysis: () => void;

  setExperimentDesignConfig: (kind: ExcitationKind, freqHz: number) => void;
  runExperimentDesignAnalysis: () => void;

  updateNotebook: (patch: Partial<ResearchNotebookEntry>) => void;
  exportNotebooksJSON: () => string;
  importNotebooksJSON: (raw: string) => { ok: boolean; error?: string };
  buildReport: () => void;
}

function getDefaultParamsForCase(spec: ResearchCaseStudySpec): Record<string, number> {
  const out: Record<string, number> = {};
  for (const p of spec.paramSpecs) out[p.key] = p.defaultValue;
  return out;
}

const firstCase = RESEARCH_CASE_STUDIES[0];
const initParams = getDefaultParamsForCase(firstCase);
const initRun = runResearchCaseStudy({ caseStudyId: firstCase.id, paramValues: initParams, seed: 2026 });
const initDesignSig = generateExcitationSignal({ kind: 'multi-sine', amplitude: 6, baseFreqHz: 0.9, durationS: 4.0, sampleRateHz: 50, seed: 2026 });

function computeSignalOutputs(
  t: number[],
  y: number[],
  fs: number,
  mode: SignalFilterMode,
  param: number,
  fftWin: WindowKind
) {
  if (y.length === 0) {
    return { processed: [] as number[], stats: null, peaks: [] as PeakPoint[], zeros: [] as ZeroCrossingEvent[], spectrum: null };
  }
  let proc = [...y];
  try {
    switch (mode) {
      case 'moving-avg':
        proc = movingAverage(y, Math.max(1, Math.round(param)));
        break;
      case 'ema':
        proc = exponentialMovingAverage(y, Math.min(1, Math.max(0.02, param)));
        break;
      case 'lpf-1st':
        proc = firstOrderLowPass(y, Math.min(fs * 0.45, Math.max(0.2, param)), fs);
        break;
      case 'hpf-1st':
        proc = firstOrderHighPass(y, Math.min(fs * 0.45, Math.max(0.1, param)), fs);
        break;
      case 'butterworth-2nd':
        proc = butterworthLowPass2ndOrder(y, Math.min(fs * 0.45, Math.max(0.2, param)), fs);
        break;
      case 'median':
        proc = medianFilter(y, Math.max(1, Math.round(param) | 1));
        break;
      case 'differentiate':
        proc = numericalDifferentiate(y, t, 'central');
        break;
      case 'integrate':
        proc = numericalIntegrate(y, t);
        break;
      case 'detrend':
        proc = detrendLinear(y, t);
        break;
      case 'normalize-z':
        proc = normalizeSeries(y, 'zscore');
        break;
      default:
        proc = [...y];
    }
  } catch {
    proc = [...y];
  }
  const stats = proc.length > 0 ? computeSignalStats(proc) : null;
  const peaks = proc.length >= 3 && t.length === proc.length ? detectPeaks(proc, t) : [];
  const zeros = proc.length >= 2 && t.length === proc.length ? detectZeroCrossings(proc, t) : [];
  const spectrum = proc.length >= 4 ? analyzeSpectrum(proc, fs, fftWin) : null;
  return { processed: proc, stats, peaks, zeros, spectrum };
}

const initSigOut = computeSignalOutputs(
  initRun.primarySeries.t,
  initRun.primarySeries.y,
  firstCase.defaultSampleRateHz,
  'raw',
  5,
  'hann'
);

export const useResearchStore = create<ResearchStoreState>((set, get) => ({
  activeSubTab: 'experiments',
  selectedCaseStudyId: firstCase.id,
  paramValues: initParams,
  seed: 2026,

  daqRunning: false,
  daqTriggerMode: 'immediate',
  daqTriggerThreshold: 0.5,
  dataset: initRun.dataset,
  importedDataset: null,
  primarySeries: initRun.primarySeries,
  referenceParams: initRun.referenceParams,
  summaryNotes: initRun.summaryNotes,
  experimentHistory: [
    {
      runId: 'run-init-1',
      experimentId: firstCase.id,
      title: firstCase.title,
      timestampIso: '2026-12-04T00:00:00.000Z',
      seed: 2026,
      sampleCount: initRun.dataset.samples.length,
      summary: initRun.summaryNotes[0] ?? 'Initial deterministic run completed.',
    },
  ],

  filterMode: 'raw',
  filterWindowOrParam: 5,
  fftWindow: 'hann',
  processedSeries: initSigOut.processed,
  processedStats: initSigOut.stats,
  peaks: initSigOut.peaks,
  zeroCrossings: initSigOut.zeros,
  spectrum: initSigOut.spectrum,

  sysIdModel: firstCase.recommendedSysIdModel ?? 'rotational-damping',
  sysIdInitialGuess: getModelMetadata(firstCase.recommendedSysIdModel ?? 'rotational-damping').defaultGuess,
  sysIdReport: null,

  compareStartS: 0,
  compareEndS: firstCase.defaultDurationS,
  comparisonResult: null,

  optProblemKind: 'trajectory-torque',
  optMethod: 'nelder-mead',
  optTorqueLimit: 28,
  optResult: null,

  mcStudyKind: 'ee-pose',
  mcSamples: 150,
  mcDistKind: 'normal',
  mcMean: 0,
  mcStdDev: 0.025,
  mcMin: -0.06,
  mcMax: 0.06,
  mcResult: null,

  sensMethod: 'central',
  sensDeltaFrac: 0.05,
  sensBaseOutput: 0,
  sensResults: [],
  sensIllCondWarning: null,
  sensSweepData: [],

  designExcitation: 'multi-sine',
  designFreqHz: 0.9,
  designSignal: initDesignSig,
  designInfoMetrics: evaluateExcitationInformation(initDesignSig.u),

  notebooks: loadSavedNotebooks(),
  technicalReport: null,
  statusBanner: null,

  setActiveSubTab: (tab) => set({ activeSubTab: tab }),

  selectCaseStudy: (id) => {
    const spec = RESEARCH_CASE_STUDIES.find((c) => c.id === id) ?? RESEARCH_CASE_STUDIES[0];
    const params = getDefaultParamsForCase(spec);
    const seed = get().seed;
    const run = runResearchCaseStudy({ caseStudyId: spec.id, paramValues: params, seed });
    const sigOut = computeSignalOutputs(
      run.primarySeries.t,
      run.primarySeries.y,
      spec.defaultSampleRateHz,
      get().filterMode,
      get().filterWindowOrParam,
      get().fftWindow
    );
    const sysModel = spec.recommendedSysIdModel ?? get().sysIdModel;
    set({
      selectedCaseStudyId: spec.id,
      paramValues: params,
      dataset: run.dataset,
      primarySeries: run.primarySeries,
      referenceParams: run.referenceParams,
      summaryNotes: run.summaryNotes,
      processedSeries: sigOut.processed,
      processedStats: sigOut.stats,
      peaks: sigOut.peaks,
      zeroCrossings: sigOut.zeros,
      spectrum: sigOut.spectrum,
      sysIdModel: sysModel,
      sysIdInitialGuess: getModelMetadata(sysModel).defaultGuess,
      sysIdReport: null,
      compareStartS: 0,
      compareEndS: spec.defaultDurationS,
      comparisonResult: null,
      statusBanner: `Loaded Case Study ${spec.number}: ${spec.title} (${run.dataset.samples.length} simulated samples).`,
    });
  },

  setParamValue: (key, val) =>
    set((s) => ({ paramValues: { ...s.paramValues, [key]: val } })),

  setSeed: (seed) => set({ seed: Math.max(1, Math.round(seed)) }),
  clearStatusBanner: () => set({ statusBanner: null }),

  runSelectedExperiment: () => {
    const st = get();
    const spec = RESEARCH_CASE_STUDIES.find((c) => c.id === st.selectedCaseStudyId) ?? RESEARCH_CASE_STUDIES[0];
    const run = runResearchCaseStudy({
      caseStudyId: spec.id,
      paramValues: st.paramValues,
      seed: st.seed,
    });
    const sigOut = computeSignalOutputs(
      run.primarySeries.t,
      run.primarySeries.y,
      spec.defaultSampleRateHz,
      st.filterMode,
      st.filterWindowOrParam,
      st.fftWindow
    );
    const rec: ExperimentRunRecord = {
      runId: `run-${Date.now().toString(36)}`,
      experimentId: spec.id,
      title: spec.title,
      timestampIso: new Date().toISOString(),
      seed: st.seed,
      sampleCount: run.dataset.samples.length,
      summary: run.summaryNotes[0] ?? 'Experiment executed.',
    };
    set({
      dataset: run.dataset,
      primarySeries: run.primarySeries,
      referenceParams: run.referenceParams,
      summaryNotes: run.summaryNotes,
      processedSeries: sigOut.processed,
      processedStats: sigOut.stats,
      peaks: sigOut.peaks,
      zeroCrossings: sigOut.zeros,
      spectrum: sigOut.spectrum,
      experimentHistory: [rec, ...st.experimentHistory].slice(0, 30),
      statusBanner: `Executed Case Study ${spec.number} (seed=${st.seed}): acquired ${run.dataset.samples.length} valid simulated samples.`,
    });
  },

  setDaqTriggerConfig: (mode, threshold) =>
    set({ daqTriggerMode: mode, daqTriggerThreshold: threshold }),

  toggleDaqRecording: () =>
    set((s) => ({
      daqRunning: !s.daqRunning,
      statusBanner: !s.daqRunning ? 'DAQ trigger listener armed.' : 'DAQ recording stopped.',
    })),

  stepManualDaqTriggerSample: (simTimeS, val, channelId) =>
    set((s) => {
      const triggered = shouldTriggerAcquisition(
        {
          experimentId: s.selectedCaseStudyId,
          sampleRateHz: s.dataset.sampleRateHz,
          maxSamples: 4000,
          selectedChannels: s.dataset.channels,
          triggerMode: s.daqTriggerMode,
          triggerThreshold: s.daqTriggerThreshold,
          triggerStartS: 0.5,
        },
        simTimeS,
        val,
        s.daqTriggerMode === 'immediate'
      );
      if (!triggered) {
        return { statusBanner: `DAQ trigger hold (${s.daqTriggerMode}): val=${val.toFixed(3)} did not satisfy trigger.` };
      }
      const nextDs = { ...s.dataset, samples: [...s.dataset.samples], warnings: [...s.dataset.warnings] };
      const ok = appendDaqSample(nextDs, {
        experimentId: s.selectedCaseStudyId,
        simTimeS,
        channelId,
        value: val,
        unit: nextDs.unitsByChannel[channelId] ?? 'unit',
        quality: 'good',
      });
      return {
        dataset: nextDs,
        statusBanner: ok
          ? `DAQ acquired sample at t=${simTimeS.toFixed(3)}s (${nextDs.samples.length} total).`
          : `Rejected invalid DAQ value at t=${simTimeS}s.`,
      };
    }),

  importCsvData: (rawCsv, name) => {
    const res = importDaqDatasetCSV(rawCsv, name, get().selectedCaseStudyId);
    if (!res.ok) {
      set({ statusBanner: `CSV Import Error: ${res.error}` });
      return res;
    }
    set({
      importedDataset: res.dataset,
      statusBanner: `Imported ${res.dataset.samples.length} experimental CSV rows (strictly tagged sourceKind="imported").`,
    });
    return { ok: true };
  },

  importJsonData: (rawJson) => {
    const res = importDaqDatasetJSON(rawJson);
    if (!res.ok) {
      set({ statusBanner: `JSON Import Error: ${res.error}` });
      return res;
    }
    set({
      importedDataset: res.dataset,
      statusBanner: `Imported ${res.dataset.samples.length} JSON samples (tagged sourceKind="imported").`,
    });
    return { ok: true };
  },

  exportCurrentData: (fmt) =>
    fmt === 'csv' ? exportDaqDatasetCSV(get().dataset) : exportDaqDatasetJSON(get().dataset),

  setSignalConfig: (mode, param, fftWindow) => {
    set({ filterMode: mode, filterWindowOrParam: param, fftWindow });
    get().recomputeSignalAndSpectrum();
  },

  recomputeSignalAndSpectrum: () => {
    const st = get();
    const spec = RESEARCH_CASE_STUDIES.find((c) => c.id === st.selectedCaseStudyId) ?? RESEARCH_CASE_STUDIES[0];
    const sigOut = computeSignalOutputs(
      st.primarySeries.t,
      st.primarySeries.y,
      spec.defaultSampleRateHz,
      st.filterMode,
      st.filterWindowOrParam,
      st.fftWindow
    );
    set({
      processedSeries: sigOut.processed,
      processedStats: sigOut.stats,
      peaks: sigOut.peaks,
      zeroCrossings: sigOut.zeros,
      spectrum: sigOut.spectrum,
    });
  },

  setSysIdConfig: (model, guess) => {
    const meta = getModelMetadata(model);
    set({ sysIdModel: model, sysIdInitialGuess: guess ?? meta.defaultGuess });
  },

  runSystemIdentification: () => {
    const st = get();
    const t = st.primarySeries.t;
    const dt = t.length >= 2 ? Math.max(1e-4, t[1] - t[0]) : 0.02;
    const u = st.primarySeries.u.length === t.length ? st.primarySeries.u : t.map(() => 1.0);
    const report = identifyParametersIterative({
      modelKind: st.sysIdModel,
      u,
      yMeasured: st.primarySeries.y,
      dt,
      initialGuess: st.sysIdInitialGuess,
      referenceParams: st.referenceParams,
    });
    set({
      sysIdReport: report,
      statusBanner: `System ID (${report.modelKind}): converged=${report.converged}, Fit=${report.validation.fitPercent.toFixed(1)}%, RMSE=${report.validation.rmse.toFixed(4)}, κ=${
        Number.isFinite(report.identifiability.conditionNumber)
          ? report.identifiability.conditionNumber.toFixed(1)
          : '∞'
      }.`,
    });
    get().recomputeComparison();
  },

  setCompareWindow: (startS, endS) => {
    set({ compareStartS: startS, compareEndS: endS });
    get().recomputeComparison();
  },

  recomputeComparison: () => {
    const st = get();
    const spec = RESEARCH_CASE_STUDIES.find((c) => c.id === st.selectedCaseStudyId) ?? RESEARCH_CASE_STUDIES[0];
    const comp = buildModelComparison({
      t: st.primarySeries.t,
      u: st.primarySeries.u,
      measuredY: st.primarySeries.y,
      analyticalModelY: st.primarySeries.referenceModel ?? st.primarySeries.y,
      sysIdReport: st.sysIdReport,
      importedDataset: st.importedDataset,
      primaryChannel: spec.primaryChannel,
      timeStartS: st.compareStartS,
      timeEndS: st.compareEndS,
    });
    set({ comparisonResult: comp });
  },

  setOptimizationConfig: (problem, method, torqueLim) =>
    set((s) => ({
      optProblemKind: problem,
      optMethod: method,
      optTorqueLimit: torqueLim ?? s.optTorqueLimit,
    })),

  runOptimizationStudy: () => {
    const st = get();
    const problem =
      st.optProblemKind === 'trajectory-torque'
        ? buildTrajectoryTorqueOptimizationProblem({
            robotId: 'planar-2r',
            maxTorqueNm: st.optTorqueLimit,
            weightDuration: st.paramValues.weightDuration ?? 1.5,
          })
        : buildPidControlOptimizationProblem({
            robotId: 'planar-2r',
            maxTorqueLimit: st.optTorqueLimit,
          });
    const res = runBoundedOptimization(st.optMethod, problem);
    set({
      optResult: res,
      statusBanner: `Optimization (${res.method}): status=${res.status}, feasible=${res.bestFeasible}, cost=${res.bestCost.toFixed(3)}.`,
    });
  },

  setMonteCarloConfig: (patch) =>
    set((s) => ({
      mcStudyKind: patch.studyKind ?? s.mcStudyKind,
      mcSamples: patch.samples ?? s.mcSamples,
      mcDistKind: patch.distKind ?? s.mcDistKind,
      mcMean: patch.mean ?? s.mcMean,
      mcStdDev: patch.stdDev ?? s.mcStdDev,
      mcMin: patch.min ?? s.mcMin,
      mcMax: patch.max ?? s.mcMax,
    })),

  runMonteCarlo: () => {
    const st = get();
    const res = runMonteCarloStudy({
      studyKind: st.mcStudyKind,
      sampleCount: st.mcSamples,
      seed: st.seed,
      distCfg: {
        kind: st.mcDistKind,
        mean: st.mcMean,
        stdDev: st.mcStdDev,
        min: st.mcMin,
        max: st.mcMax,
      },
    });
    set({
      mcResult: res,
      statusBanner: `Monte Carlo (${res.studyKind}, N=${res.sampleCount}, seed=${res.seed}): mean=${res.stats.mean.toFixed(4)}, 95% CI=[${res.stats.ci95Low.toFixed(4)}, ${res.stats.ci95High.toFixed(4)}].`,
    });
  },

  setSensitivityConfig: (method, deltaFrac) =>
    set({ sensMethod: method, sensDeltaFrac: deltaFrac }),

  runSensitivityAnalysis: () => {
    const st = get();
    // Evaluate real Planar 2R 2nd-order step settling / RMS effort sensitivity across Mass, Damping, Kp
    const prob = buildTrajectoryTorqueOptimizationProblem({ robotId: 'planar-2r', maxTorqueNm: 100 });
    const base = [1.5, 0.35];
    const sens = computeFiniteDifferenceSensitivity({
      paramNames: ['Trajectory Duration T (s)', 'Smoothness Blend Factor'],
      baseValues: base,
      deltaFraction: st.sensDeltaFrac,
      method: st.sensMethod,
      evaluateScalar: (p) => prob.evaluate(p).cost,
    });
    const sweep = runOneAtATimeSweep(
      base,
      0,
      [0.6, 0.8, 1.0, 1.2, 1.5, 1.8, 2.2, 2.8, 3.5],
      (p) => prob.evaluate(p).cost
    );
    set({
      sensBaseOutput: sens.baseOutput,
      sensResults: sens.results,
      sensIllCondWarning: sens.illConditionedWarning,
      sensSweepData: sweep,
      statusBanner: `Sensitivity (${st.sensMethod}, δ=${st.sensDeltaFrac * 100}%) computed around base cost ${sens.baseOutput.toFixed(3)}.`,
    });
  },

  setExperimentDesignConfig: (kind, freqHz) =>
    set({ designExcitation: kind, designFreqHz: freqHz }),

  runExperimentDesignAnalysis: () => {
    const st = get();
    const sig = generateExcitationSignal({
      kind: st.designExcitation,
      amplitude: 6.0,
      baseFreqHz: st.designFreqHz,
      durationS: 4.0,
      sampleRateHz: 50,
      seed: st.seed,
    });
    const info = evaluateExcitationInformation(sig.u);
    set({
      designSignal: sig,
      designInfoMetrics: info,
      statusBanner: `Experiment Design (${st.designExcitation}): rank=${info.rank}/3, κ=${
        Number.isFinite(info.conditionNumber) ? info.conditionNumber.toFixed(1) : '∞'
      }.`,
    });
  },

  updateNotebook: (patch) =>
    set((s) => {
      const id = s.selectedCaseStudyId;
      const spec = RESEARCH_CASE_STUDIES.find((c) => c.id === id) ?? RESEARCH_CASE_STUDIES[0];
      const existing: ResearchNotebookEntry = s.notebooks[id] ?? {
        experimentId: id,
        updatedAtIso: new Date().toISOString(),
        researchQuestion: spec.researchQuestion,
        hypothesis: spec.hypothesis,
        observations: '',
        interpretation: '',
        limitations: '',
        conclusion: '',
        linkedDatasetId: s.dataset.id,
      };
      const updated = {
        ...existing,
        ...patch,
        updatedAtIso: new Date().toISOString(),
        linkedDatasetId: s.dataset.id,
      };
      const next = { ...s.notebooks, [id]: updated };
      persistNotebooks(next);
      return { notebooks: next };
    }),

  exportNotebooksJSON: () =>
    JSON.stringify({ schema: 'rmc-notebook-v1', entries: get().notebooks }, null, 2),

  importNotebooksJSON: (raw) => {
    try {
      const parsed = JSON.parse(raw) as { entries?: Record<string, ResearchNotebookEntry> };
      if (!parsed || typeof parsed.entries !== 'object' || !parsed.entries) {
        return { ok: false, error: 'Invalid notebook JSON format (expected entries object).' };
      }
      const merged = { ...get().notebooks, ...parsed.entries };
      persistNotebooks(merged);
      set({ notebooks: merged, statusBanner: `Imported ${Object.keys(parsed.entries).length} Research Notebook entries.` });
      return { ok: true };
    } catch (err) {
      return { ok: false, error: err instanceof Error ? err.message : 'Failed to parse JSON.' };
    }
  },

  buildReport: () => {
    const st = get();
    const spec = RESEARCH_CASE_STUDIES.find((c) => c.id === st.selectedCaseStudyId) ?? RESEARCH_CASE_STUDIES[0];
    const doc = generateTechnicalReport({
      caseStudy: spec,
      paramValues: st.paramValues,
      seed: st.seed,
      dataset: st.dataset,
      importedDataset: st.importedDataset,
      sysIdReport: st.sysIdReport,
      optReport: st.optResult,
      mcReport: st.mcResult,
      notebook: st.notebooks[spec.id] ?? null,
    });
    set({
      technicalReport: doc,
      statusBanner: `Generated 15-section Technical Report for Case Study ${spec.number}.`,
    });
  },
}));
