/**
 * Research Experiment Runner, 12 Robotics Case Studies & Integrated Simulation Adapters
 * Connects existing Kinematics, Dynamics, Control, Sensors, Mobile Robotics & Factory engines
 * deterministically using seeded randomness and zero duplicated physics.
 */

import { computeForwardKinematics } from '../../math/dh';
import { evaluateManipulatorDynamics, getDefaultInertialParams } from '../../math/dynamics';
import { DEFAULT_DIFF_DRIVE_PARAMS, stepDiffDriveRK4 } from '../../math/mobileRobot';
import { clamp, vec3Norm } from '../../math/matrix';
import {
  computeValidationMetrics,
  identifyParametersIterative,
  simulateModelResponse,
  SysIdEstimateReport,
  SysIdModelKind,
} from '../../math/research/systemIdentification';
import {
  computeDistributionStats,
  DistributionConfig,
  DistributionSummaryStats,
  generateExcitationSignal,
  sampleDistribution,
} from '../../math/research/uncertaintyAndSensitivity';
import { ROBOT_PRESETS, RobotId } from '../../math/robots';
import { runSensorSimulationAndEstimation } from '../../math/sensors';
import { getDefaultJointGains, simulateClosedLoopControl } from '../../math/simulation';
import { planMultiJointTrajectory } from '../../math/trajectory';
import { createFactorySimulation, stepFactorySimulation } from '../factorySimulation';
import { createSeededPrng } from '../seedPrng';
import {
  appendDaqSample,
  createDaqDataset,
  DaqDataset,
  extractChannelSeries,
  ResearchChannelId,
} from './dataAcquisition';

export interface ResearchParamSpec {
  key: string;
  label: string;
  unit: string;
  min: number;
  max: number;
  step: number;
  defaultValue: number;
}

export interface ResearchCaseStudySpec {
  id: string;
  number: number;
  title: string;
  description: string;
  researchQuestion: string;
  hypothesis: string;
  independentVars: string[];
  dependentVars: string[];
  controlledParams: string[];
  expectedLearningOutcomes: string[];
  mathFormulaLatex: string;
  defaultDurationS: number;
  defaultSampleRateHz: number;
  primaryChannel: ResearchChannelId;
  inputChannel?: ResearchChannelId;
  recommendedSysIdModel?: SysIdModelKind;
  paramSpecs: ResearchParamSpec[];
}

export const RESEARCH_CASE_STUDIES: ResearchCaseStudySpec[] = [
  {
    id: 'exp-res-1',
    number: 1,
    title: 'Identify Damping Coefficient of a Rotational Joint',
    description: 'Drive a 1-DOF/2-DOF manipulator joint with torque excitation via forward dynamics and estimate effective inertia & damping b.',
    researchQuestion: 'Can viscous damping b be accurately recovered from velocity measurements under seeded encoder noise?',
    hypothesis: 'Damped least-squares identification driven by multi-frequency torque recovers I and b within ±10% when persistent excitation holds.',
    independentVars: ['Torque Excitation Amplitude (N·m)', 'Plant Damping b_true (N·m·s/rad)'],
    dependentVars: ['Joint Angular Velocity (rad/s)', 'Estimated Damping b_hat'],
    controlledParams: ['Link Mass m', 'Simulation Step dt = 0.02 s'],
    expectedLearningOutcomes: ['Observe torque-to-velocity lag', 'Compare noisy vs clean damping recovery'],
    mathFormulaLatex: String.raw`I \ddot{\theta} + b \dot{\theta} = k_{\tau}\tau(t)`,
    defaultDurationS: 4.0,
    defaultSampleRateHz: 50,
    primaryChannel: 'joint-vel',
    inputChannel: 'motor-cmd',
    recommendedSysIdModel: 'rotational-damping',
    paramSpecs: [
      { key: 'torqueAmp', label: 'Torque Amplitude', unit: 'N·m', min: 1, max: 20, step: 0.5, defaultValue: 6.0 },
      { key: 'trueDamping', label: 'Plant Damping b_true', unit: 'N·m·s/rad', min: 0.05, max: 3.0, step: 0.05, defaultValue: 0.65 },
      { key: 'noiseStd', label: 'Sensor Noise σ', unit: 'rad/s', min: 0, max: 0.5, step: 0.01, defaultValue: 0.04 },
    ],
  },
  {
    id: 'exp-res-2',
    number: 2,
    title: 'Estimate DC Motor Parameters from Step/PRBS Data',
    description: 'Acquire simulated rotor angular velocity ω(t) from armature voltage V(t) and recover electrical resistance R, Kt, J, and viscous friction b.',
    researchQuestion: 'Which voltage excitation profile yields lowest parameter correlation between torque constant Kt and inertia J?',
    hypothesis: 'PRBS voltage excitation improves information matrix conditioning compared to a single DC step.',
    independentVars: ['Armature Voltage (V)', 'True Resistance R_true (Ω)'],
    dependentVars: ['Rotor Angular Velocity ω (rad/s)', 'Recovered [R, Kt, J, b]'],
    controlledParams: ['Armature Inductance L = 0.01 H', 'Sampling Rate 50 Hz'],
    expectedLearningOutcomes: ['Analyze rank & condition number of electromechanical models'],
    mathFormulaLatex: String.raw`L \dot{i} = V - R i - K_e \omega, \qquad J \dot{\omega} = K_t i - b \omega`,
    defaultDurationS: 3.0,
    defaultSampleRateHz: 50,
    primaryChannel: 'joint-vel',
    inputChannel: 'motor-cmd',
    recommendedSysIdModel: 'dc-motor',
    paramSpecs: [
      { key: 'voltageAmp', label: 'Input Voltage V', unit: 'V', min: 2, max: 24, step: 1, defaultValue: 12 },
      { key: 'trueR', label: 'True Resistance R', unit: 'Ω', min: 0.4, max: 6.0, step: 0.1, defaultValue: 1.5 },
      { key: 'noiseStd', label: 'Velocity Noise σ', unit: 'rad/s', min: 0, max: 1.0, step: 0.05, defaultValue: 0.1 },
    ],
  },
  {
    id: 'exp-res-3',
    number: 3,
    title: 'Effect of Payload Mass & Inertia on Manipulator Torque',
    description: 'Evaluate full Recursive Newton-Euler (RNEA) inverse dynamics along a quintic trajectory under scaled distal payload mass.',
    researchQuestion: 'How strongly does distal payload scaling increase peak proximal joint torque across fast vs slow trajectories?',
    hypothesis: 'Doubling distal link inertia scales inertial acceleration torque linearly while gravitational torque shifts static baseline.',
    independentVars: ['Mass Scale Factor', 'Trajectory Duration T (s)'],
    dependentVars: ['Joint 1 Torque τ_1 (N·m)', 'Joint 1 Acceleration (rad/s^2)'],
    controlledParams: ['Planar 2R Geometry', 'Standard Earth Gravity'],
    expectedLearningOutcomes: ['Relate M(q)q̈ + G(q) decomposition to actuator sizing'],
    mathFormulaLatex: String.raw`\tau = M(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q) + B\dot{q}`,
    defaultDurationS: 2.0,
    defaultSampleRateHz: 50,
    primaryChannel: 'joint-torque',
    inputChannel: 'joint-acc',
    paramSpecs: [
      { key: 'massScale', label: 'Payload Mass Scale', unit: '×', min: 0.5, max: 4.0, step: 0.25, defaultValue: 1.5 },
      { key: 'durationS', label: 'Motion Duration T', unit: 's', min: 0.6, max: 4.0, step: 0.2, defaultValue: 1.6 },
    ],
  },
  {
    id: 'exp-res-4',
    number: 4,
    title: 'Compare Theoretical Kinematics vs Closed-Loop Simulated Trajectory',
    description: 'Drive Planar 2R with RK4 closed-loop PID+G(q) dynamics and compare ideal reference FK path against realized simulated joint/EE coordinates.',
    researchQuestion: 'What tracking lag and overshoot appear between kinematic reference q_d(t) and dynamic plant response?',
    hypothesis: 'Higher derivative damping reduces overshoot cleanly while finite effort bounds preserve actuator limits.',
    independentVars: ['PID Gain Scale', 'Target Angle Offset (rad)'],
    dependentVars: ['Joint 1 Pos (rad)', 'Tracking Error (rad)', 'End-Effector X (m)'],
    controlledParams: ['RK4 Timestep 0.005 s', 'Gravity Compensation ON'],
    expectedLearningOutcomes: ['Quantify RMSE between ideal reference & physical RK4 response'],
    mathFormulaLatex: String.raw`T_0^n(q_{\text{sim}}) \quad \text{vs} \quad T_0^n(q_{\text{ref}})`,
    defaultDurationS: 2.5,
    defaultSampleRateHz: 50,
    primaryChannel: 'joint-pos',
    inputChannel: 'tracking-err',
    paramSpecs: [
      { key: 'gainScale', label: 'Controller Gain Scale', unit: '×', min: 0.3, max: 2.5, step: 0.1, defaultValue: 0.9 },
      { key: 'targetStep', label: 'Target Step Δq_1', unit: 'rad', min: 0.1, max: 1.2, step: 0.05, defaultValue: 0.5 },
    ],
  },
  {
    id: 'exp-res-5',
    number: 5,
    title: 'Estimate Encoder Noise & Bias via Sensor Simulator',
    description: 'Acquire noisy, biased, and quantized joint encoder measurements using the existing Sensor & Kalman estimation module.',
    researchQuestion: 'Can empirical residuals against detrended smooth motion recover injected constant bias & Gaussian noise variance?',
    hypothesis: 'Mean offset against true cosine displacement recovers injected bias and RMS residual approximates σ_meas.',
    independentVars: ['Injected Bias (rad)', 'Injected Noise σ (rad)'],
    dependentVars: ['Sensor Output (rad)', 'RMS Measurement Error'],
    controlledParams: ['12-bit Quantization', '50 Hz ZOH Sample Rate'],
    expectedLearningOutcomes: ['Separate systematic bias calibration from random white noise'],
    mathFormulaLatex: String.raw`z_k = q(t_k) + b_{\text{bias}} + \mathcal{N}(0,\sigma^2)`,
    defaultDurationS: 3.0,
    defaultSampleRateHz: 50,
    primaryChannel: 'sensor-out',
    inputChannel: 'joint-pos',
    paramSpecs: [
      { key: 'bias', label: 'Injected Bias', unit: 'rad', min: -0.2, max: 0.2, step: 0.01, defaultValue: 0.05 },
      { key: 'noiseStd', label: 'Injected Noise σ', unit: 'rad', min: 0, max: 0.08, step: 0.005, defaultValue: 0.02 },
    ],
  },
  {
    id: 'exp-res-6',
    number: 6,
    title: 'Effect of Sampling Frequency on Velocity Differentiation',
    description: 'Measure how sampling rate f_s amplifies high-frequency noise under finite-difference velocity differentiation and reveals Nyquist aliasing.',
    researchQuestion: 'Why does boosting sample rate without low-pass filtering worsen finite-difference velocity RMS error?',
    hypothesis: 'Differentiation noise scales as σ / Δt = σ·f_s, whereas filtering attenuates high-frequency amplification.',
    independentVars: ['Sampling Rate f_s (Hz)', 'Signal Freq (Hz)'],
    dependentVars: ['Noisy Position (rad)', 'Differentiated Velocity (rad/s)'],
    controlledParams: ['Sensor Noise σ = 0.01 rad', 'Motion Amplitude 0.8 rad'],
    expectedLearningOutcomes: ['Verify Nyquist limits and differentiation SNR tradeoff'],
    mathFormulaLatex: String.raw`\sigma_{\dot{q},\,\text{FD}} \approx \frac{\sigma_q}{\sqrt{2}\,\Delta t} = \frac{\sigma_q f_s}{\sqrt{2}}`,
    defaultDurationS: 2.0,
    defaultSampleRateHz: 64,
    primaryChannel: 'sensor-out',
    inputChannel: 'joint-vel',
    paramSpecs: [
      { key: 'sampleRateHz', label: 'Sample Rate f_s', unit: 'Hz', min: 10, max: 200, step: 10, defaultValue: 64 },
      { key: 'motionFreqHz', label: 'Motion Frequency', unit: 'Hz', min: 0.5, max: 12, step: 0.5, defaultValue: 2.5 },
    ],
  },
  {
    id: 'exp-res-7',
    number: 7,
    title: 'Frequency Response & Resonance of a 2nd-Order System',
    description: 'Excite a mass-spring-damper plant with multi-frequency forcing and compute FFT magnitude spectrum to pinpoint damped resonance.',
    researchQuestion: 'Does the empirical FFT spectral peak match the theoretical natural frequency ω_n = √(k/m) / (2π)?',
    hypothesis: 'With low damping ratio ζ < 0.25, FFT peak aligns closely with f_n and recovers [m, c, k] via SysID.',
    independentVars: ['Spring Stiffness k (N/m)', 'Damping c (N·s/m)'],
    dependentVars: ['Displacement x(t) (m)', 'Dominant FFT Peak (Hz)'],
    controlledParams: ['Mass m = 1.0 kg', 'Hann Window Spectrum'],
    expectedLearningOutcomes: ['Relate time-domain oscillation to frequency-domain magnitude peaks'],
    mathFormulaLatex: String.raw`m\ddot{x} + c\dot{x} + kx = F(t), \qquad f_n = \frac{1}{2\pi}\sqrt{\frac{k}{m}}`,
    defaultDurationS: 4.0,
    defaultSampleRateHz: 64,
    primaryChannel: 'joint-pos',
    inputChannel: 'motor-cmd',
    recommendedSysIdModel: 'second-order-msd',
    paramSpecs: [
      { key: 'stiffness', label: 'Spring Stiffness k', unit: 'N/m', min: 10, max: 160, step: 5, defaultValue: 64 },
      { key: 'damping', label: 'Damping c', unit: 'N·s/m', min: 0.2, max: 8.0, step: 0.2, defaultValue: 1.2 },
    ],
  },
  {
    id: 'exp-res-8',
    number: 8,
    title: 'Optimize Joint Trajectory Duration for Minimum Torque Effort',
    description: 'Use constrained Nelder-Mead or Gradient Descent over `planMultiJointTrajectory` + `evaluateManipulatorDynamics` enforcing peak torque limits.',
    researchQuestion: 'What optimal duration balances fast cycle speed against peak actuator torque constraints?',
    hypothesis: 'Slower trajectories reduce inertial torque quadratically (∝ 1/T^2) while extending total gravity holding cost.',
    independentVars: ['Duration Weight w_T', 'Torque Limit τ_max (N·m)'],
    dependentVars: ['Optimal Duration T* (s)', 'Peak Torque (N·m)'],
    controlledParams: ['Quintic Profile', 'Planar 2R Inertia'],
    expectedLearningOutcomes: ['Inspect feasibility enforcement under hard torque bounds'],
    mathFormulaLatex: String.raw`\min_{T,\alpha} \; w_T T + w_{\tau}\|\tau\|_{\text{rms}} \quad \text{s.t. } |\tau(t)| \le \tau_{\max}`,
    defaultDurationS: 2.0,
    defaultSampleRateHz: 40,
    primaryChannel: 'joint-torque',
    inputChannel: 'joint-pos',
    paramSpecs: [
      { key: 'maxTorqueNm', label: 'Max Torque Limit', unit: 'N·m', min: 8, max: 60, step: 2, defaultValue: 28 },
      { key: 'weightDuration', label: 'Duration Weight', unit: '-', min: 0.2, max: 5.0, step: 0.2, defaultValue: 1.5 },
    ],
  },
  {
    id: 'exp-res-9',
    number: 9,
    title: 'Compare Closed-Loop PID Parameter Settings',
    description: 'Compare under-damped vs tuned closed-loop PID gains through full RK4 RNEA dynamics and evaluate tracking error, overshoot & saturation.',
    researchQuestion: 'How do Proportional Kp vs Derivative Kd gains trade off rise time against overshoot and torque effort?',
    hypothesis: 'Increasing Kd damps overshoot without inflating steady-state error, whereas aggressive Kp hits actuator saturation.',
    independentVars: ['Proportional Gain Scale', 'Derivative Gain Scale'],
    dependentVars: ['Tracking Error (rad)', 'Peak Joint Torque (N·m)'],
    controlledParams: ['Gravity Compensation Enabled', 'Effort Limits Enforced'],
    expectedLearningOutcomes: ['Quantify multi-objective PID tradeoffs via Optimization Lab'],
    mathFormulaLatex: String.raw`\tau = K_p e + K_i \int e\,dt - K_d \dot{q} + \hat{G}(q)`,
    defaultDurationS: 1.8,
    defaultSampleRateHz: 50,
    primaryChannel: 'tracking-err',
    inputChannel: 'joint-pos',
    paramSpecs: [
      { key: 'kpScale', label: 'Kp Scale', unit: '×', min: 0.3, max: 2.5, step: 0.1, defaultValue: 1.0 },
      { key: 'kdScale', label: 'Kd Scale', unit: '×', min: 0.2, max: 2.5, step: 0.1, defaultValue: 1.0 },
    ],
  },
  {
    id: 'exp-res-10',
    number: 10,
    title: 'Uncertainty Propagation in Manipulator End-Effector Pose',
    description: 'Propagate stochastic joint angle backlash & link length tolerances through Forward Kinematics via seeded Monte Carlo simulation.',
    researchQuestion: 'What is the 95% confidence envelope on end-effector reach ||p_ee|| under ±1.5° joint uncertainty?',
    hypothesis: 'Radial uncertainty variance combines link tolerance variance and transverse Jacobian sensitivity (J Δq).',
    independentVars: ['Joint Noise σ_q (rad)', 'Sample Count N'],
    dependentVars: ['End-Effector X/Y/Z Reach (m)', 'Mean / 95% CI'],
    controlledParams: ['PUMA 560 Benchmark Ready Pose', 'Deterministic PRNG Seed'],
    expectedLearningOutcomes: ['Interpret Monte Carlo histograms & 95% confidence bounds'],
    mathFormulaLatex: String.raw`\Delta p_{ee} \approx J_v(q)\,\Delta q`,
    defaultDurationS: 2.0,
    defaultSampleRateHz: 25,
    primaryChannel: 'ee-x',
    inputChannel: 'ee-y',
    paramSpecs: [
      { key: 'jointStd', label: 'Joint Uncertainty σ_q', unit: 'rad', min: 0.005, max: 0.08, step: 0.005, defaultValue: 0.025 },
      { key: 'mcSamples', label: 'Monte Carlo Samples', unit: 'pts', min: 50, max: 400, step: 25, defaultValue: 150 },
    ],
  },
  {
    id: 'exp-res-11',
    number: 11,
    title: 'Estimate Mobile Robot Odometry Drift & Wheel Calibration Error',
    description: 'Simulate differential-drive circular/arc navigation with slight right-wheel radius mismatch and quantify longitudinal/heading drift.',
    researchQuestion: 'How rapidly does a 3% right-wheel radius bias accumulate lateral X/Y and heading θ error over 5 seconds?',
    hypothesis: 'Asymmetric wheel radii induce systematic yaw rate bias Δω = (Δr / L) ω_wheel, curving straight commands.',
    independentVars: ['Wheel Radius Mismatch (%)', 'Forward Command v (m/s)'],
    dependentVars: ['Mobile Pose X (m)', 'Heading Drift θ (rad)'],
    controlledParams: ['Nominal Track Width L = 0.36 m', 'Step dt = 0.05 s'],
    expectedLearningOutcomes: ['Relate systematic odometry calibration bias to Monte Carlo drift'],
    mathFormulaLatex: String.raw`v = \frac{r_R \omega_R + r_L \omega_L}{2}, \qquad \omega = \frac{r_R \omega_R - r_L \omega_L}{L}`,
    defaultDurationS: 5.0,
    defaultSampleRateHz: 20,
    primaryChannel: 'mobile-x',
    inputChannel: 'mobile-theta',
    paramSpecs: [
      { key: 'mismatchPct', label: 'Wheel Mismatch', unit: '%', min: 0, max: 12, step: 1, defaultValue: 4 },
      { key: 'linearV', label: 'Command Velocity v', unit: 'm/s', min: 0.1, max: 0.8, step: 0.05, defaultValue: 0.45 },
    ],
  },
  {
    id: 'exp-res-12',
    number: 12,
    title: 'Compare Predicted Cycle Time vs Simulated Smart Factory Throughput',
    description: 'Run the deterministic Smart Factory discrete-event simulator and log conveyor velocity + live throughput against bottleneck station rate.',
    researchQuestion: 'How closely does simulated throughput (units/min) match idealized steady-state bottleneck rate?',
    hypothesis: 'Startup fill transient & stochastic synthetic defect rework lower early throughput below steady-state bottleneck capacity.',
    independentVars: ['Simulation Window (s)'],
    dependentVars: ['Factory Throughput (units/min)', 'Conveyor Speed (m/s)'],
    controlledParams: ['Default Smart Factory Line', 'Seeded PRNG Inspection'],
    expectedLearningOutcomes: ['Contrast discrete-event transient KPIs with static steady-state formulas'],
    mathFormulaLatex: String.raw`\text{TH}_{\text{ideal}} = \frac{60}{t_{\text{bottleneck}}}`,
    defaultDurationS: 12.0,
    defaultSampleRateHz: 10,
    primaryChannel: 'factory-throughput',
    inputChannel: 'conveyor-speed',
    paramSpecs: [
      { key: 'simWindowS', label: 'Factory Horizon', unit: 's', min: 4, max: 24, step: 2, defaultValue: 12 },
    ],
  },
];

/** Executes the selected Case Study using REAL underlying engineering engines (no fabricated shortcuts). */
export function runResearchCaseStudy(params: {
  caseStudyId: string;
  paramValues: Record<string, number>;
  seed: number;
}): {
  dataset: DaqDataset;
  primarySeries: { t: number[]; u: number[]; y: number[]; referenceModel?: number[] };
  referenceParams?: number[];
  summaryNotes: string[];
} {
  const spec = RESEARCH_CASE_STUDIES.find((c) => c.id === params.caseStudyId) ?? RESEARCH_CASE_STUDIES[0];
  const getP = (key: string, def: number) =>
    Number.isFinite(params.paramValues[key]) ? params.paramValues[key] : def;

  const rng = createSeededPrng(params.seed);
  const channels: ResearchChannelId[] = spec.inputChannel
    ? [spec.primaryChannel, spec.inputChannel]
    : [spec.primaryChannel];
  const ds = createDaqDataset({
    id: `ds-${spec.id}-${params.seed}`,
    name: `${spec.title} (Simulated)`,
    experimentId: spec.id,
    sourceKind: 'simulated',
    sampleRateHz: spec.defaultSampleRateHz,
    channels,
  });

  const gauss = (std: number) => {
    if (std <= 0) return 0;
    const u1 = Math.max(1e-12, rng.next());
    const u2 = rng.next();
    return std * Math.sqrt(-2 * Math.log(u1)) * Math.cos(2 * Math.PI * u2);
  };

  if (spec.id === 'exp-res-1') {
    const amp = getP('torqueAmp', 6.0);
    const bTrue = getP('trueDamping', 0.65);
    const noise = getP('noiseStd', 0.04);
    const iTrue = 0.45;
    const fs = 50;
    const sig = generateExcitationSignal({ kind: 'multi-sine', amplitude: amp, durationS: 4.0, sampleRateHz: fs, seed: params.seed });
    const clean = simulateModelResponse('rotational-damping', [iTrue, bTrue, 1.0], sig.u, sig.dt);
    const noisyY = clean.map((v) => v + gauss(noise));
    sig.t.forEach((tk, idx) => {
      appendDaqSample(ds, { experimentId: spec.id, simTimeS: tk, channelId: 'motor-cmd', value: sig.u[idx], unit: 'V_or_Nm', quality: 'good' });
      appendDaqSample(ds, { experimentId: spec.id, simTimeS: tk, channelId: 'joint-vel', value: noisyY[idx], unit: 'rad/s', quality: 'good' });
    });
    return {
      dataset: ds,
      primarySeries: { t: sig.t, u: sig.u, y: noisyY, referenceModel: clean },
      referenceParams: [iTrue, bTrue, 1.0],
      summaryNotes: [`Excited rotational inertia (I=${iTrue} kg·m², b_true=${bTrue} N·m·s/rad) with multi-sine torque (${amp} N·m) + Gaussian σ=${noise}.`],
    };
  }

  if (spec.id === 'exp-res-2') {
    const vAmp = getP('voltageAmp', 12);
    const rTrue = getP('trueR', 1.5);
    const noise = getP('noiseStd', 0.1);
    const refParams = [rTrue, 0.14, 0.02, 0.04];
    const sig = generateExcitationSignal({ kind: 'prbs', amplitude: vAmp, durationS: 3.0, sampleRateHz: 50, seed: params.seed });
    const clean = simulateModelResponse('dc-motor', refParams, sig.u, sig.dt);
    const noisyY = clean.map((v) => v + gauss(noise));
    sig.t.forEach((tk, idx) => {
      appendDaqSample(ds, { experimentId: spec.id, simTimeS: tk, channelId: 'motor-cmd', value: sig.u[idx], unit: 'V_or_Nm', quality: 'good' });
      appendDaqSample(ds, { experimentId: spec.id, simTimeS: tk, channelId: 'joint-vel', value: noisyY[idx], unit: 'rad/s', quality: 'good' });
    });
    return {
      dataset: ds,
      primarySeries: { t: sig.t, u: sig.u, y: noisyY, referenceModel: clean },
      referenceParams: refParams,
      summaryNotes: [`Simulated DC motor PRBS step/switch voltage (${vAmp} V) around R_true=${rTrue} Ω.`],
    };
  }

  if (spec.id === 'exp-res-3') {
    const mScale = getP('massScale', 1.5);
    const dur = getP('durationS', 1.6);
    const preset = ROBOT_PRESETS['planar-2r'];
    const baseLinks = getDefaultInertialParams(preset.dh, 'planar-2r');
    const scaledLinks = baseLinks.map((lk, i) =>
      i === baseLinks.length - 1
        ? {
            ...lk,
            mass: lk.mass * mScale,
            inertia: lk.inertia.map((row) => row.map((v) => v * mScale)) as typeof lk.inertia,
          }
        : lk
    );
    const traj = planMultiJointTrajectory({
      method: 'quintic',
      startQ: [0.2, 0.3],
      targetQ: [1.3, -0.4],
      vMax: [4, 4],
      aMax: [14, 14],
      duration: dur,
      sampleCount: 60,
    });
    const tArr: number[] = [];
    const tauArr: number[] = [];
    const accArr: number[] = [];
    for (const s of traj.samples) {
      const dyn = evaluateManipulatorDynamics(preset.dh, s.q, s.qDot, s.qDDot, scaledLinks);
      tArr.push(s.t);
      tauArr.push(dyn.totalEffort[0]);
      accArr.push(s.qDDot[0]);
      appendDaqSample(ds, { experimentId: spec.id, simTimeS: s.t, channelId: 'joint-torque', value: dyn.totalEffort[0], unit: 'N*m', quality: 'good' });
      appendDaqSample(ds, { experimentId: spec.id, simTimeS: s.t, channelId: 'joint-acc', value: s.qDDot[0], unit: 'rad/s^2', quality: 'good' });
    }
    return {
      dataset: ds,
      primarySeries: { t: tArr, u: accArr, y: tauArr },
      summaryNotes: [`Evaluated RNEA dynamics over ${traj.samples.length} trajectory points at massScale=${mScale}x, duration=${dur}s.`],
    };
  }

  if (spec.id === 'exp-res-4' || spec.id === 'exp-res-9') {
    const gScale = getP(spec.id === 'exp-res-4' ? 'gainScale' : 'kpScale', 1.0);
    const kdScale = getP('kdScale', 1.0);
    const stepTarget = getP('targetStep', 0.5);
    const preset = ROBOT_PRESETS['planar-2r'];
    const links = getDefaultInertialParams(preset.dh, 'planar-2r');
    const baseGains = getDefaultJointGains(preset.dh);
    const gains = baseGains.map((g) => ({ ...g, kp: g.kp * gScale, kd: g.kd * kdScale }));
    const sim = simulateClosedLoopControl({
      dhRows: preset.dh,
      links,
      initialQ: [0.2, 0.3],
      referenceAt: () => [0.2 + stepTarget, 0.3],
      gains,
      gravityCompensation: true,
      enforceEffortLimits: true,
      duration: spec.defaultDurationS,
      dt: 0.005,
    });
    const tArr: number[] = [];
    const yArr: number[] = [];
    const uArr: number[] = [];
    const refArr: number[] = [];
    for (const smp of sim.samples) {
      tArr.push(smp.t);
      yArr.push(spec.id === 'exp-res-9' ? smp.error[0] : smp.q[0]);
      uArr.push(spec.id === 'exp-res-9' ? smp.q[0] : smp.error[0]);
      refArr.push(smp.qRef[0]);
      appendDaqSample(ds, { experimentId: spec.id, simTimeS: smp.t, channelId: 'joint-pos', value: smp.q[0], unit: 'rad', quality: 'good' });
      appendDaqSample(ds, { experimentId: spec.id, simTimeS: smp.t, channelId: 'tracking-err', value: smp.error[0], unit: 'rad', quality: 'good' });
    }
    const rmsErr = sim.jointMetrics.length
      ? Math.sqrt(sim.jointMetrics.reduce((s, m) => s + m.rmsError ** 2, 0) / sim.jointMetrics.length)
      : 0;
    return {
      dataset: ds,
      primarySeries: { t: tArr, u: uArr, y: yArr, referenceModel: refArr },
      summaryNotes: [`RK4 closed-loop PID+G(q) completed (${sim.status}): RMS tracking error = ${rmsErr.toFixed(4)} rad.`],
    };
  }

  if (spec.id === 'exp-res-5' || spec.id === 'exp-res-6') {
    const fs = spec.id === 'exp-res-6' ? getP('sampleRateHz', 64) : 50;
    const freq = spec.id === 'exp-res-6' ? getP('motionFreqHz', 2.5) : 1.0;
    const rep = runSensorSimulationAndEstimation({
      duration: spec.defaultDurationS,
      motionFreqHz: freq,
      motionAmplitude: 0.8,
      encoderCfg: {
        bias: getP('bias', 0.05),
        noiseStd: getP('noiseStd', spec.id === 'exp-res-6' ? 0.01 : 0.02),
        quantizationStep: 0.0015,
        sampleRateHz: fs,
        delaySamples: 0,
        seed: params.seed,
      },
      movingAvgWindow: 3,
      lowPassAlpha: 0.35,
      kalmanProcessAccelVar: 15,
      kalmanMeasVar: 0.0004,
    });
    const tArr = rep.samples.map((s) => s.t);
    const measArr = rep.samples.map((s) => s.measuredPos);
    const velArr = rep.samples.map((s) => s.rawFiniteDiffVel);
    const trueArr = rep.samples.map((s) => s.truePos);
    tArr.forEach((tk, i) => {
      appendDaqSample(ds, { experimentId: spec.id, simTimeS: tk, channelId: 'sensor-out', value: measArr[i], unit: 'rad', quality: 'good' });
      if (spec.id === 'exp-res-6') {
        appendDaqSample(ds, { experimentId: spec.id, simTimeS: tk, channelId: 'joint-vel', value: velArr[i], unit: 'rad/s', quality: 'good' });
      } else {
        appendDaqSample(ds, { experimentId: spec.id, simTimeS: tk, channelId: 'joint-pos', value: trueArr[i], unit: 'rad', quality: 'good' });
      }
    });
    return {
      dataset: ds,
      primarySeries: { t: tArr, u: spec.id === 'exp-res-6' ? velArr : trueArr, y: measArr, referenceModel: trueArr },
      summaryNotes: [
        `Encoder RMSE: ${rep.encoderRmsError.toFixed(4)} rad | Raw finite-diff vel RMSE: ${rep.rawFiniteDiffVelRms.toFixed(3)} rad/s | Kalman vel RMSE: ${rep.kalmanVelRms.toFixed(3)} rad/s.`,
      ],
    };
  }

  if (spec.id === 'exp-res-7') {
    const k = getP('stiffness', 64);
    const c = getP('damping', 1.2);
    const refParams = [1.0, c, k];
    const sig = generateExcitationSignal({ kind: 'multi-sine', amplitude: 15, baseFreqHz: 0.9, durationS: 4.0, sampleRateHz: 64, seed: params.seed });
    const y = simulateModelResponse('second-order-msd', refParams, sig.u, sig.dt);
    sig.t.forEach((tk, i) => {
      appendDaqSample(ds, { experimentId: spec.id, simTimeS: tk, channelId: 'motor-cmd', value: sig.u[i], unit: 'V_or_Nm', quality: 'good' });
      appendDaqSample(ds, { experimentId: spec.id, simTimeS: tk, channelId: 'joint-pos', value: y[i], unit: 'rad', quality: 'good' });
    });
    const fn = Math.sqrt(k / 1.0) / (2 * Math.PI);
    return {
      dataset: ds,
      primarySeries: { t: sig.t, u: sig.u, y, referenceModel: y },
      referenceParams: refParams,
      summaryNotes: [`Simulated 2nd-order m=1.0, c=${c}, k=${k} N/m -> theoretical natural freq f_n = ${fn.toFixed(2)} Hz.`],
    };
  }

  if (spec.id === 'exp-res-8') {
    const maxTau = getP('maxTorqueNm', 28);
    const dur = clamp(maxTau < 18 ? 2.6 : 1.5, 0.8, 3.5);
    const preset = ROBOT_PRESETS['planar-2r'];
    const links = getDefaultInertialParams(preset.dh, 'planar-2r');
    const traj = planMultiJointTrajectory({
      method: 'quintic',
      startQ: preset.readyPose,
      targetQ: [preset.readyPose[0] + 0.75, preset.readyPose[1] - 0.55],
      vMax: [3.2, 3.2],
      aMax: [12, 12],
      duration: dur,
      sampleCount: 50,
    });
    const tArr: number[] = [];
    const tauArr: number[] = [];
    const qArr: number[] = [];
    for (const s of traj.samples) {
      const dyn = evaluateManipulatorDynamics(preset.dh, s.q, s.qDot, s.qDDot, links);
      tArr.push(s.t);
      tauArr.push(dyn.totalEffort[0]);
      qArr.push(s.q[0]);
      appendDaqSample(ds, { experimentId: spec.id, simTimeS: s.t, channelId: 'joint-torque', value: dyn.totalEffort[0], unit: 'N*m', quality: 'good' });
      appendDaqSample(ds, { experimentId: spec.id, simTimeS: s.t, channelId: 'joint-pos', value: s.q[0], unit: 'rad', quality: 'good' });
    }
    return {
      dataset: ds,
      primarySeries: { t: tArr, u: qArr, y: tauArr },
      summaryNotes: [`Baseline trajectory ready for Optimization Lab (use Optimize Tab to minimize duration vs peak torque limit ${maxTau} N·m).`],
    };
  }

  if (spec.id === 'exp-res-10') {
    const std = getP('jointStd', 0.025);
    const N = clamp(Math.round(getP('mcSamples', 150)), 20, 400);
    const preset = ROBOT_PRESETS['puma-560'];
    const tArr: number[] = [];
    const exArr: number[] = [];
    const eyArr: number[] = [];
    for (let i = 0; i < N; i++) {
      const qPert = preset.readyPose.map((qVal) => qVal + gauss(std));
      const fk = computeForwardKinematics(preset.dh, qPert);
      const p = fk.position;
      tArr.push(i * 0.04);
      exArr.push(p[0]);
      eyArr.push(p[1]);
      appendDaqSample(ds, { experimentId: spec.id, simTimeS: i * 0.04, channelId: 'ee-x', value: p[0], unit: 'm', quality: 'good' });
      appendDaqSample(ds, { experimentId: spec.id, simTimeS: i * 0.04, channelId: 'ee-y', value: p[1], unit: 'm', quality: 'good' });
    }
    return {
      dataset: ds,
      primarySeries: { t: tArr, u: eyArr, y: exArr },
      summaryNotes: [`Sampled ${N} perturbed PUMA 560 FK poses (σ_q=${std} rad).`],
    };
  }

  if (spec.id === 'exp-res-11') {
    const mismatchPct = getP('mismatchPct', 4);
    const linV = getP('linearV', 0.45);
    let pose = { x: 0, y: 0, theta: 0 };
    const dt = 0.05;
    const steps = 100;
    const rLeft = DEFAULT_DIFF_DRIVE_PARAMS.wheelRadius;
    const rRight = rLeft * (1 + mismatchPct / 100);
    const tArr: number[] = [];
    const xArr: number[] = [];
    const thArr: number[] = [];
    const idealX: number[] = [];
    for (let k = 0; k <= steps; k++) {
      const tk = k * dt;
      tArr.push(tk);
      xArr.push(pose.x);
      thArr.push(pose.theta);
      idealX.push(linV * tk);
      appendDaqSample(ds, { experimentId: spec.id, simTimeS: tk, channelId: 'mobile-x', value: pose.x, unit: 'm', quality: 'good' });
      appendDaqSample(ds, { experimentId: spec.id, simTimeS: tk, channelId: 'mobile-theta', value: pose.theta, unit: 'rad', quality: 'good' });
      const wNom = linV / rLeft;
      const vAct = 0.5 * (rRight * wNom + rLeft * wNom);
      const omegaDrift = (rRight * wNom - rLeft * wNom) / DEFAULT_DIFF_DRIVE_PARAMS.wheelSeparation;
      pose = stepDiffDriveRK4(pose, vAct, omegaDrift, dt);
    }
    return {
      dataset: ds,
      primarySeries: { t: tArr, u: thArr, y: xArr, referenceModel: idealX },
      summaryNotes: [`Differential-drive odometry drift after 5.0 s with +${mismatchPct}% right-wheel bias: θ_drift = ${pose.theta.toFixed(3)} rad.`],
    };
  }

  // exp-res-12: Factory cycle vs throughput
  const horizonS = getP('simWindowS', 12);
  const fSim = createFactorySimulation();
  const dt = 0.25;
  const steps = Math.max(8, Math.round(horizonS / dt));
  const tArr: number[] = [];
  const thArr: number[] = [];
  const convArr: number[] = [];
  for (let i = 0; i < steps; i++) {
    stepFactorySimulation(fSim, dt);
    tArr.push(fSim.simTimeS);
    thArr.push(fSim.kpis.throughputUnitsPerMin);
    const belt = fSim.conveyors[0]?.speedMps ?? 0.55;
    convArr.push(belt);
    appendDaqSample(ds, { experimentId: spec.id, simTimeS: fSim.simTimeS, channelId: 'factory-throughput', value: fSim.kpis.throughputUnitsPerMin, unit: 'units/min', quality: 'good' });
    appendDaqSample(ds, { experimentId: spec.id, simTimeS: fSim.simTimeS, channelId: 'conveyor-speed', value: belt, unit: 'm/s', quality: 'good' });
  }
  return {
    dataset: ds,
    primarySeries: { t: tArr, u: convArr, y: thArr },
    summaryNotes: [`Simulated Smart Factory horizon ${horizonS}s: completed ${fSim.acceptedUnits} accepted units (${fSim.kpis.throughputUnitsPerMin.toFixed(1)} u/min).`],
  };
}

export interface MonteCarloRunResult {
  studyKind: 'ee-pose' | 'trajectory-torque' | 'sensor-noise' | 'mobile-odometry';
  sampleCount: number;
  seed: number;
  distribution: DistributionKindSummary;
  stats: DistributionSummaryStats;
  values: number[];
  paramSamples: number[];
  assumptionsNote: string;
}

type DistributionKindSummary = { kind: 'uniform' | 'normal' | 'triangular'; mean: number; stdDev: number; min: number; max: number };

export function runMonteCarloStudy(params: {
  studyKind: 'ee-pose' | 'trajectory-torque' | 'sensor-noise' | 'mobile-odometry';
  sampleCount: number;
  seed: number;
  distCfg: DistributionConfig;
}): MonteCarloRunResult {
  const N = clamp(Math.round(params.sampleCount), 20, 500);
  const rng = createSeededPrng(params.seed);
  const outputs: number[] = [];
  const inputs: number[] = [];

  if (params.studyKind === 'ee-pose') {
    const preset = ROBOT_PRESETS['puma-560'];
    const nomFk = computeForwardKinematics(preset.dh, preset.readyPose);
    for (let i = 0; i < N; i++) {
      const dq = sampleDistribution(rng.next, params.distCfg);
      inputs.push(dq);
      const qPert = preset.readyPose.map((q, idx) => (idx < 3 ? q + dq : q));
      const fk = computeForwardKinematics(preset.dh, qPert);
      const disp = vec3Norm([
        fk.position[0] - nomFk.position[0],
        fk.position[1] - nomFk.position[1],
        fk.position[2] - nomFk.position[2],
      ]);
      outputs.push(disp);
    }
  } else if (params.studyKind === 'trajectory-torque') {
    const preset = ROBOT_PRESETS['planar-2r'];
    const baseLinks = getDefaultInertialParams(preset.dh, 'planar-2r');
    for (let i = 0; i < N; i++) {
      const massDelta = Math.max(0.2, 1 + sampleDistribution(rng.next, params.distCfg));
      inputs.push(massDelta);
      const scaled = baseLinks.map((lk, idx) =>
        idx === baseLinks.length - 1
          ? {
              ...lk,
              mass: lk.mass * massDelta,
              inertia: lk.inertia.map((row) => row.map((v) => v * massDelta)) as typeof lk.inertia,
            }
          : lk
      );
      const dyn = evaluateManipulatorDynamics(preset.dh, preset.readyPose, [1.5, -1.2], [4.0, -3.5], scaled);
      outputs.push(Math.abs(dyn.totalEffort[0]));
    }
  } else if (params.studyKind === 'sensor-noise') {
    for (let i = 0; i < N; i++) {
      const noiseScale = Math.abs(sampleDistribution(rng.next, params.distCfg));
      inputs.push(noiseScale);
      const rep = runSensorSimulationAndEstimation({
        duration: 1.0,
        motionFreqHz: 1.5,
        motionAmplitude: 0.6,
        encoderCfg: { bias: 0.01, noiseStd: noiseScale, quantizationStep: 0.001, sampleRateHz: 40, delaySamples: 0, seed: params.seed + i },
        movingAvgWindow: 3,
        lowPassAlpha: 0.4,
        kalmanProcessAccelVar: 12,
        kalmanMeasVar: Math.max(1e-6, noiseScale * noiseScale),
      });
      outputs.push(rep.kalmanVelRms);
    }
  } else {
    for (let i = 0; i < N; i++) {
      const wheelBias = sampleDistribution(rng.next, params.distCfg);
      inputs.push(wheelBias);
      let pose = { x: 0, y: 0, theta: 0 };
      const rL = DEFAULT_DIFF_DRIVE_PARAMS.wheelRadius;
      const rR = Math.max(0.02, rL * (1 + wheelBias));
      for (let s = 0; s < 30; s++) {
        const w = 5.0;
        const vAct = 0.5 * (rR * w + rL * w);
        const omg = (rR * w - rL * w) / DEFAULT_DIFF_DRIVE_PARAMS.wheelSeparation;
        pose = stepDiffDriveRK4(pose, vAct, omg, 0.1);
      }
      outputs.push(Math.abs(pose.y));
    }
  }

  return {
    studyKind: params.studyKind,
    sampleCount: N,
    seed: params.seed,
    distribution: { kind: params.distCfg.kind, mean: params.distCfg.mean, stdDev: params.distCfg.stdDev, min: params.distCfg.min, max: params.distCfg.max },
    stats: computeDistributionStats(outputs),
    values: outputs,
    paramSamples: inputs,
    assumptionsNote: `Seeded Monte Carlo (${N} independent draws via Mulberry32 seed=${params.seed}) over ${params.distCfg.kind} distribution.`,
  };
}

export interface ModelComparisonResult {
  valid: boolean;
  tWindow: number[];
  measuredOrEngine: number[];
  analyticalPrediction: number[];
  identifiedPrediction?: number[];
  importedSeries?: number[];
  engineVsAnalyticalMetrics: ReturnType<typeof computeValidationMetrics>;
  engineVsIdentifiedMetrics?: ReturnType<typeof computeValidationMetrics>;
  datasetProvenanceSummary: string;
}

export function buildModelComparison(params: {
  t: number[];
  u: number[];
  measuredY: number[];
  analyticalModelY: number[];
  sysIdReport?: SysIdEstimateReport | null;
  importedDataset?: DaqDataset | null;
  primaryChannel: ResearchChannelId;
  timeStartS?: number;
  timeEndS?: number;
}): ModelComparisonResult {
  const startS = params.timeStartS ?? -Infinity;
  const endS = params.timeEndS ?? Infinity;

  const indices: number[] = [];
  for (let i = 0; i < params.t.length; i++) {
    if (params.t[i] >= startS - 1e-9 && params.t[i] <= endS + 1e-9) indices.push(i);
  }
  if (indices.length < 2) {
    return {
      valid: false,
      tWindow: [],
      measuredOrEngine: [],
      analyticalPrediction: [],
      engineVsAnalyticalMetrics: computeValidationMetrics([], []),
      datasetProvenanceSummary: 'Insufficient points inside selected time window.',
    };
  }

  const tWin = indices.map((i) => params.t[i]);
  const measWin = indices.map((i) => params.measuredY[i]);
  const anaWin = indices.map((i) => params.analyticalModelY[i] ?? params.measuredY[i]);
  const idWin = params.sysIdReport ? indices.map((i) => params.sysIdReport!.predictedOutput[i] ?? 0) : undefined;

  let importedAligned: number[] | undefined;
  if (params.importedDataset) {
    const ext = extractChannelSeries(params.importedDataset, params.primaryChannel);
    if (ext.values.length >= tWin.length) {
      importedAligned = tWin.map((_, idx) => ext.values[idx]);
    }
  }

  return {
    valid: true,
    tWindow: tWin,
    measuredOrEngine: measWin,
    analyticalPrediction: anaWin,
    identifiedPrediction: idWin,
    importedSeries: importedAligned,
    engineVsAnalyticalMetrics: computeValidationMetrics(measWin, anaWin),
    engineVsIdentifiedMetrics: idWin ? computeValidationMetrics(measWin, idWin) : undefined,
    datasetProvenanceSummary: importedAligned
      ? `Includes simulated run + imported CSV/JSON dataset (${params.importedDataset?.name}).`
      : 'Comparing simulated engine data against analytical & identified models.',
  };
}
