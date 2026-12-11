import { describe, expect, it } from 'vitest';
import { analyzeSpectrum } from '../research/fourier';
import {
  buildTrajectoryTorqueOptimizationProblem,
  runBoundedOptimization,
} from '../research/optimization';
import {
  butterworthLowPass2ndOrder,
  computeSignalStats,
  detrendLinear,
  detectPeaks,
  exponentialMovingAverage,
  firstOrderHighPass,
  firstOrderLowPass,
  medianFilter,
  movingAverage,
  normalizeSeries,
  numericalDifferentiate,
  numericalIntegrate,
} from '../research/signalProcessing';
import {
  analyzeIdentifiability,
  computeValidationMetrics,
  identifyParametersIterative,
  simulateModelResponse,
  solveLinearLeastSquares,
} from '../research/systemIdentification';
import {
  computeDistributionStats,
  computeFiniteDifferenceSensitivity,
  evaluateExcitationInformation,
  generateExcitationSignal,
  runOneAtATimeSweep,
} from '../research/uncertaintyAndSensitivity';
import { createSeededPrng } from '../../simulation/seedPrng';
import {
  appendDaqSample,
  createDaqDataset,
  exportDaqDatasetCSV,
  exportDaqDatasetJSON,
  importDaqDatasetCSV,
  importDaqDatasetJSON,
  MAX_DAQ_SAMPLES,
} from '../../simulation/research/dataAcquisition';
import {
  RESEARCH_CASE_STUDIES,
  runMonteCarloStudy,
  runResearchCaseStudy,
} from '../../simulation/research/experimentRunner';
import { generateTechnicalReport, serializeReportMarkdown } from '../../simulation/research/reportGenerator';
import { useResearchStore } from '../../store/useResearchStore';
import { useLabStore } from '../../store/useLabStore';

describe('Milestone 16 — Robotics Research, System Identification & Optimization Studio', () => {
  it('1. DAQ engine: sampling metadata, invalid NaN/Inf rejection, bounds & strict CSV/JSON round-trip', () => {
    const ds = createDaqDataset({
      id: 'ds-test',
      name: 'DAQ Unit Test',
      experimentId: 'exp-res-1',
      sampleRateHz: 50,
      channels: ['joint-vel', 'motor-cmd'],
    });

    expect(appendDaqSample(ds, { experimentId: 'exp-res-1', simTimeS: 0.0, channelId: 'joint-vel', value: 0.1, unit: 'rad/s', quality: 'good' })).toBe(true);
    expect(appendDaqSample(ds, { experimentId: 'exp-res-1', simTimeS: 0.02, channelId: 'joint-vel', value: Number.NaN, unit: 'rad/s', quality: 'bad' })).toBe(false);
    expect(appendDaqSample(ds, { experimentId: 'exp-res-1', simTimeS: 0.04, channelId: 'joint-vel', value: 0.5, unit: 'rad/s', quality: 'good' })).toBe(true);
    expect(ds.rejectedCount).toBe(1);
    expect(ds.samples.length).toBe(2);

    // Bounded capacity
    for (let i = 0; i < MAX_DAQ_SAMPLES + 20; i++) {
      appendDaqSample(ds, { experimentId: 'exp-res-1', simTimeS: 1 + i * 0.01, channelId: 'joint-vel', value: 1.0, unit: 'rad/s', quality: 'good' });
    }
    expect(ds.samples.length).toBe(MAX_DAQ_SAMPLES);

    // Round-trip small valid export & import + unit mismatch rejection
    const small = createDaqDataset({ id: 'ds-rt', name: 'RT', experimentId: 'exp-res-1', channels: ['joint-vel'] });
    appendDaqSample(small, { experimentId: 'exp-res-1', simTimeS: 0.0, channelId: 'joint-vel', value: 1.2, unit: 'rad/s', quality: 'good' });
    appendDaqSample(small, { experimentId: 'exp-res-1', simTimeS: 0.02, channelId: 'joint-vel', value: 1.5, unit: 'rad/s', quality: 'good' });

    const csv = exportDaqDatasetCSV(small);
    const impCsv = importDaqDatasetCSV(csv);
    expect(impCsv.ok).toBe(true);
    if (impCsv.ok) {
      expect(impCsv.dataset.sourceKind).toBe('imported');
      expect(impCsv.dataset.samples.length).toBe(2);
    }

    const badUnitCsv = 'SimTimeS,ChannelID,Value,Unit\n0.0,joint-vel,10,deg/s';
    const impBad = importDaqDatasetCSV(badUnitCsv);
    expect(impBad.ok).toBe(false);

    const impJson = importDaqDatasetJSON(exportDaqDatasetJSON(small));
    expect(impJson.ok).toBe(true);
    if (impJson.ok) expect(impJson.dataset.sourceKind).toBe('imported');
  });

  it('2. Signal processing: filters, calculus, RMS, peaks & normalization', () => {
    const t = Array.from({ length: 64 }, (_, i) => i * 0.02);
    // Ramp + high-freq oscillation + single spike
    const sig = t.map((tk) => Math.sin(2 * Math.PI * 1.0 * tk));
    const ma = movingAverage(sig, 5);
    const ema = exponentialMovingAverage(sig, 0.3);
    const lpf = firstOrderLowPass(sig, 3, 50);
    const hpf = firstOrderHighPass(sig, 0.5, 50);
    const bwf = butterworthLowPass2ndOrder(sig, 5, 50);
    expect(ma.length).toBe(64);
    expect(ema.length).toBe(64);
    expect(lpf.length).toBe(64);
    expect(hpf.length).toBe(64);
    expect(bwf.length).toBe(64);

    const spiked = [...sig];
    spiked[20] = 50;
    const med = medianFilter(spiked, 3);
    expect(Math.abs(med[20])).toBeLessThan(2);

    const deriv = numericalDifferentiate(sig, t, 'central');
    // d/dt sin(2pi t) at t=0 is ~2pi = 6.283
    expect(deriv[1]).toBeCloseTo(2 * Math.PI, 0);

    const integ = numericalIntegrate(t.map(() => 2.0), t);
    expect(integ[integ.length - 1]).toBeCloseTo(2.0 * t[t.length - 1], 4);

    const stats = computeSignalStats(sig);
    expect(stats.rms).toBeCloseTo(Math.SQRT1_2, 1);

    const peaks = detectPeaks(sig, t, 0.0);
    expect(peaks.length).toBeGreaterThanOrEqual(1);

    const norm = normalizeSeries(sig, 'zscore');
    expect(Math.abs(computeSignalStats(norm).mean)).toBeLessThan(1e-6);

    const trended = t.map((tk) => 3 * tk + 1.5);
    const det = detrendLinear(trended, t);
    expect(Math.max(...det.map(Math.abs))).toBeLessThan(1e-6);
  });

  it('3. Fourier analysis: known tone recovery, DC component, resolution, Nyquist & windowing', () => {
    const fs = 64;
    const N = 128; // Δf = 0.5 Hz, exact integer bins!
    const signal = Array.from({ length: N }, (_, n) => 1.5 + 2.0 * Math.sin(2 * Math.PI * 8.0 * (n / fs)));
    const specRect = analyzeSpectrum(signal, fs, 'rectangular');
    expect(specRect.valid).toBe(true);
    expect(specRect.freqResolutionHz).toBeCloseTo(0.5, 4);
    expect(specRect.nyquistHz).toBe(32);
    expect(specRect.dcComponent).toBeCloseTo(1.5, 2);
    expect(specRect.dominantFreqHz).toBeCloseTo(8.0, 2);
    expect(specRect.dominantMagnitude).toBeCloseTo(2.0, 2);

    const specHann = analyzeSpectrum(signal, fs, 'hann');
    expect(specHann.valid).toBe(true);
    expect(specHann.dominantFreqHz).toBeCloseTo(8.0, 2);

    // Invalid NaN rejection
    const badSpec = analyzeSpectrum([1, Number.NaN, 2, 3], fs, 'hann');
    expect(badSpec.valid).toBe(false);
  });

  it('4. System identification, linear least squares, rank deficiency & identifiability warnings', () => {
    // OLS linear recovery y = 2.5 x + 1.2
    const X = [[1, 1], [1, 2], [1, 3], [1, 4], [1, 5]];
    const y = [3.7, 6.2, 8.7, 11.2, 13.7];
    const ols = solveLinearLeastSquares(X, y);
    expect(ols.valid).toBe(true);
    expect(ols.coefficients[0]).toBeCloseTo(1.2, 4);
    expect(ols.coefficients[1]).toBeCloseTo(2.5, 4);

    // Identifiability check on rank-deficient matrix [col1, 2*col1]
    const Xbad = [[1, 2], [2, 4], [3, 6], [4, 8]];
    const idReport = analyzeIdentifiability(Xbad);
    expect(idReport.rank).toBeLessThan(2);
    expect(idReport.warnings.length).toBeGreaterThan(0);

    // 1st-order recovery (K=2.2, tau=0.45)
    const sig1 = generateExcitationSignal({ kind: 'multi-sine', amplitude: 5, durationS: 4, sampleRateHz: 50, seed: 7 });
    const yTrue1 = simulateModelResponse('first-order', [2.2, 0.45], sig1.u, sig1.dt);
    const est1 = identifyParametersIterative({
      modelKind: 'first-order',
      u: sig1.u,
      yMeasured: yTrue1,
      dt: sig1.dt,
      initialGuess: [1.0, 0.8],
      referenceParams: [2.2, 0.45],
    });
    expect(est1.converged).toBe(true);
    expect(est1.estimatedParams[0]).toBeCloseTo(2.2, 1);
    expect(est1.estimatedParams[1]).toBeCloseTo(0.45, 1);
    expect(est1.validation.rmse).toBeLessThan(0.05);

    // 2nd-order MSD recovery (m=1.2, c=1.5, k=28)
    const yTrue2 = simulateModelResponse('second-order-msd', [1.2, 1.5, 28], sig1.u, sig1.dt);
    const est2 = identifyParametersIterative({
      modelKind: 'second-order-msd',
      u: sig1.u,
      yMeasured: yTrue2,
      dt: sig1.dt,
      initialGuess: [1.0, 1.0, 20.0],
      referenceParams: [1.2, 1.5, 28],
    });
    expect(est2.validation.fitPercent).toBeGreaterThan(95);

    // Invalid dataset rejection in validation metrics
    const badVal = computeValidationMetrics([1, 2], [1]);
    expect(badVal.valid).toBe(false);
  });

  it('5. Engineering optimization: Nelder-Mead, Gradient Descent, bounds & strict infeasible rejection', () => {
    const feasibleProblem = buildTrajectoryTorqueOptimizationProblem({
      robotId: 'planar-2r',
      maxTorqueNm: 35,
      weightDuration: 1.5,
    });
    const nmRes = runBoundedOptimization('nelder-mead', feasibleProblem);
    expect(nmRes.bestFeasible).toBe(true);
    expect(nmRes.status).not.toBe('infeasible');
    expect(nmRes.bestCost).toBeLessThanOrEqual(nmRes.initialCost + 1e-6);

    const gdRes = runBoundedOptimization('gradient-descent', feasibleProblem);
    expect(gdRes.bestFeasible).toBe(true);

    // Impossible torque cap must report infeasible strictly!
    const impossibleProblem = buildTrajectoryTorqueOptimizationProblem({
      robotId: 'planar-2r',
      maxTorqueNm: 1.0,
    });
    const infRes = runBoundedOptimization('nelder-mead', impossibleProblem);
    expect(infRes.status).toBe('infeasible');
    expect(infRes.bestFeasible).toBe(false);
    expect(infRes.constraintViolations.length).toBeGreaterThan(0);
  });

  it('6. Uncertainty, finite-difference sensitivity, experiment design & seeded reproducibility', () => {
    const mcA = runMonteCarloStudy({
      studyKind: 'ee-pose',
      sampleCount: 60,
      seed: 1234,
      distCfg: { kind: 'normal', mean: 0, stdDev: 0.02, min: -0.05, max: 0.05 },
    });
    const mcB = runMonteCarloStudy({
      studyKind: 'ee-pose',
      sampleCount: 60,
      seed: 1234,
      distCfg: { kind: 'normal', mean: 0, stdDev: 0.02, min: -0.05, max: 0.05 },
    });
    expect(mcA.stats.mean).toBeCloseTo(mcB.stats.mean, 10);
    expect(mcA.stats.p95).toBeGreaterThanOrEqual(mcA.stats.p05);
    expect(mcA.stats.ci95High).toBeGreaterThanOrEqual(mcA.stats.ci95Low);

    const stats = computeDistributionStats([1, 2, 3, 4, 5]);
    expect(stats.median).toBe(3);

    // Sensitivity & tiny delta warning
    const sens = computeFiniteDifferenceSensitivity({
      paramNames: ['a', 'b'],
      baseValues: [2.0, 3.0],
      deltaFraction: 0.05,
      method: 'central',
      evaluateScalar: ([a, b]) => a * a + 2 * b,
    });
    expect(sens.results[0].absoluteSensitivity).toBeCloseTo(4.0, 2);
    expect(sens.results[1].absoluteSensitivity).toBeCloseTo(2.0, 2);

    const tinySens = computeFiniteDifferenceSensitivity({
      paramNames: ['a'],
      baseValues: [1.0],
      deltaFraction: 1e-12,
      method: 'forward',
      evaluateScalar: ([a]) => a,
    });
    expect(tinySens.results[0].warning).toBeDefined();

    const sweep = runOneAtATimeSweep([1, 2], 0, [1, 2, 3], ([a, b]) => a * b);
    expect(sweep.map((s) => s.outputValue)).toEqual([2, 4, 6]);

    // Experiment design persistent excitation comparison
    const stepSig = generateExcitationSignal({ kind: 'step', amplitude: 5, durationS: 3, sampleRateHz: 40 });
    const prbsSig = generateExcitationSignal({ kind: 'prbs', amplitude: 5, durationS: 3, sampleRateHz: 40, seed: 55 });
    const stepInfo = evaluateExcitationInformation(stepSig.u);
    const prbsInfo = evaluateExcitationInformation(prbsSig.u);
    expect(stepInfo.persistentlyExciting).toBe(false);
    expect(prbsInfo.rank).toBe(3);
    expect(prbsInfo.persistentlyExciting).toBe(true);
    void createSeededPrng;
  });

  it('7. All 12 Case Studies, Technical Report provenance, Store & Guided Demo regression', () => {
    expect(RESEARCH_CASE_STUDIES.length).toBe(12);
    for (const cs of RESEARCH_CASE_STUDIES) {
      const res = runResearchCaseStudy({ caseStudyId: cs.id, paramValues: {}, seed: 2026 });
      expect(res.dataset.samples.length).toBeGreaterThan(5);
      expect(res.dataset.sourceKind).toBe('simulated');
    }

    const st = useResearchStore.getState();
    st.selectCaseStudy('exp-res-1');
    st.runSelectedExperiment();
    st.runSystemIdentification();
    st.runOptimizationStudy();
    st.runMonteCarlo();
    st.buildReport();

    const latest = useResearchStore.getState();
    expect(latest.technicalReport).not.toBeNull();
    expect(latest.technicalReport!.sections.dataSource).toContain('SIMULATED');
    const md = serializeReportMarkdown(latest.technicalReport!);
    expect(md).toContain('Limitations');
    expect(md).toContain('estimated');

    const rep = generateTechnicalReport({
      caseStudy: RESEARCH_CASE_STUDIES[0],
      paramValues: {},
      seed: 1,
      dataset: latest.dataset,
    });
    expect(rep.sections.experimentTitle).toContain('Identify Damping Coefficient');

    // Guided Demo isolation remains untouched
    const lab = useLabStore.getState();
    lab.enterGuidedDemo();
    expect(useLabStore.getState().guidedDemoActive).toBe(true);
    lab.exitGuidedDemo();
    expect(useLabStore.getState().guidedDemoActive).toBe(false);
  });
});
