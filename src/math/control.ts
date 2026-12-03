/**
 * Control Systems, Sensors & Actuators Mathematical Models
 * - Analytical canonical 2nd-order step response & s-plane poles
 * - Closed-loop PID joint servo simulation (RK4, saturation, anti-windup, disturbance)
 * - Optical Encoder quantization & quadrature timing
 * - Armature-controlled DC Servomotor torque-speed & power curves
 */

import { clamp } from './matrix';

export interface SecondOrderParams {
  wn: number; // natural frequency rad/s
  zeta: number; // damping ratio
  stepAmplitude: number;
}

export interface SecondOrderMetrics {
  regime: 'Undamped' | 'Underdamped' | 'Critically Damped' | 'Overdamped';
  wd: number;
  poles: Array<{ re: number; im: number }>;
  riseTime: number | null; // 0-100% for underdamped or 10-90% approx
  peakTime: number | null;
  overshootPct: number;
  settlingTime2Pct: number | null;
  samples: Array<{ t: number; y: number }>;
}

export function evaluateSecondOrderStep(
  params: SecondOrderParams,
  duration = 5.0,
  numPoints = 240
): SecondOrderMetrics {
  const wn = Math.max(0.2, params.wn);
  const zeta = Math.max(0, params.zeta);
  const A = params.stepAmplitude;

  let regime: SecondOrderMetrics['regime'];
  let wd = 0;
  let poles: Array<{ re: number; im: number }> = [];
  let peakTime: number | null = null;
  let overshootPct = 0;
  let riseTime: number | null = null;
  let settlingTime2Pct: number | null = null;

  if (zeta < 1e-6) {
    regime = 'Undamped';
    wd = wn;
    poles = [
      { re: 0, im: wn },
      { re: 0, im: -wn },
    ];
    peakTime = Math.PI / wn;
    overshootPct = 100;
    riseTime = Math.PI / (2 * wn);
    settlingTime2Pct = null;
  } else if (zeta < 1 - 1e-5) {
    regime = 'Underdamped';
    wd = wn * Math.sqrt(1 - zeta * zeta);
    poles = [
      { re: -zeta * wn, im: wd },
      { re: -zeta * wn, im: -wd },
    ];
    peakTime = Math.PI / wd;
    overshootPct = 100 * Math.exp((-Math.PI * zeta) / Math.sqrt(1 - zeta * zeta));
    const phi = Math.atan2(Math.sqrt(1 - zeta * zeta), zeta);
    riseTime = (Math.PI - phi) / wd;
    settlingTime2Pct = 4 / (zeta * wn);
  } else if (Math.abs(zeta - 1) <= 1e-5) {
    regime = 'Critically Damped';
    poles = [
      { re: -wn, im: 0 },
      { re: -wn, im: 0 },
    ];
    overshootPct = 0;
    settlingTime2Pct = 5.83 / wn;
  } else {
    regime = 'Overdamped';
    const root = Math.sqrt(zeta * zeta - 1);
    const p1 = -wn * (zeta - root);
    const p2 = -wn * (zeta + root);
    poles = [
      { re: p1, im: 0 },
      { re: p2, im: 0 },
    ];
    overshootPct = 0;
    settlingTime2Pct = 4 / Math.abs(p1);
  }

  const samples: Array<{ t: number; y: number }> = [];
  let t10: number | null = null;
  let t90: number | null = null;

  for (let i = 0; i <= numPoints; i++) {
    const t = (i / numPoints) * duration;
    let yUnit: number;

    if (zeta < 1e-6) {
      yUnit = 1 - Math.cos(wn * t);
    } else if (zeta < 1 - 1e-5) {
      const sq = Math.sqrt(1 - zeta * zeta);
      const phi = Math.atan2(sq, zeta);
      yUnit = 1 - (Math.exp(-zeta * wn * t) / sq) * Math.sin(wd * t + phi);
    } else if (Math.abs(zeta - 1) <= 1e-5) {
      yUnit = 1 - Math.exp(-wn * t) * (1 + wn * t);
    } else {
      const sq = Math.sqrt(zeta * zeta - 1);
      const s1 = wn * (zeta - sq);
      const s2 = wn * (zeta + sq);
      yUnit = 1 - (s2 * Math.exp(-s1 * t) - s1 * Math.exp(-s2 * t)) / (s2 - s1);
    }

    if (t10 === null && yUnit >= 0.1) t10 = t;
    if (t90 === null && yUnit >= 0.9) t90 = t;
    samples.push({ t, y: A * yUnit });
  }

  if (riseTime === null && t10 !== null && t90 !== null) {
    riseTime = t90 - t10;
  }

  return {
    regime,
    wd,
    poles,
    riseTime,
    peakTime,
    overshootPct,
    settlingTime2Pct,
    samples,
  };
}

/**
 * Closed-loop PID Joint Servo Simulation:
 * Plant: J * theta_ddot + B * theta_dot = u_sat - tau_dist
 */
export interface PIDSimParams {
  J: number; // rotor + link reflected inertia (kg*m^2)
  B: number; // viscous damping (N*m*s/rad)
  Kp: number;
  Ki: number;
  Kd: number;
  setpoint: number; // rad (or deg converted by caller)
  torqueLimit: number; // N*m actuator saturation
  disturbanceTorque: number; // N*m applied at t = disturbanceTime
  disturbanceTime: number; // s
  duration: number; // s
}

export interface PIDSample {
  t: number;
  setpoint: number;
  position: number;
  velocity: number;
  controlTorque: number;
  error: number;
}

export interface PIDSimResult {
  samples: PIDSample[];
  overshootPct: number;
  settlingTime2Pct: number | null;
  steadyStateError: number;
  iae: number;
  peakTorque: number;
  saturatedPct: number;
}

export function simulatePIDJoint(params: PIDSimParams): PIDSimResult {
  const J = Math.max(0.005, params.J);
  const B = Math.max(0, params.B);
  const dt = 0.002;
  const steps = Math.max(10, Math.round(params.duration / dt));
  const stride = Math.max(1, Math.floor(steps / 250));

  let theta = 0;
  let omega = 0;
  let integral = 0;
  let satCount = 0;
  let peakVal = -Infinity;
  let peakTorque = 0;
  let iae = 0;

  const samples: PIDSample[] = [];

  for (let k = 0; k <= steps; k++) {
    const t = k * dt;
    const r = params.setpoint;
    const e = r - theta;
    // Derivative on measurement (-omega) avoids derivative kick on step setpoint
    const uRaw = params.Kp * e + params.Ki * integral - params.Kd * omega;
    const uSat = clamp(uRaw, -params.torqueLimit, params.torqueLimit);
    const isSat = Math.abs(uRaw - uSat) > 1e-6;
    if (isSat) satCount++;

    peakVal = Math.max(peakVal, theta);
    peakTorque = Math.max(peakTorque, Math.abs(uSat));
    iae += Math.abs(e) * dt;

    if (k % stride === 0 || k === steps) {
      samples.push({
        t,
        setpoint: r,
        position: theta,
        velocity: omega,
        controlTorque: uSat,
        error: e,
      });
    }

    if (k === steps) break;

    const tauDist = t >= params.disturbanceTime ? params.disturbanceTorque : 0;

    // Anti-windup conditional integration: only integrate if not saturating further in error direction
    if (!isSat || Math.sign(e) !== Math.sign(uRaw)) {
      integral += e * dt;
    }

    // RK4 for plant (theta, omega) with ZOH control uSat over dt = 2 ms
    const acc = (w: number) => (uSat - tauDist - B * w) / J;
    const k1Th = omega;
    const k1Om = acc(omega);
    const k2Th = omega + 0.5 * dt * k1Om;
    const k2Om = acc(omega + 0.5 * dt * k1Om);
    const k3Th = omega + 0.5 * dt * k2Om;
    const k3Om = acc(omega + 0.5 * dt * k2Om);
    const k4Th = omega + dt * k3Om;
    const k4Om = acc(omega + dt * k3Om);

    theta += (dt / 6) * (k1Th + 2 * k2Th + 2 * k3Th + k4Th);
    omega += (dt / 6) * (k1Om + 2 * k2Om + 2 * k3Om + k4Om);
  }

  const spMag = Math.abs(params.setpoint);
  const overshootPct = spMag > 1e-6 ? Math.max(0, ((peakVal - params.setpoint) / spMag) * 100) : 0;
  const steadyStateError = params.setpoint - theta;

  // Settling time (2% band prior to disturbance if disturbance is non-zero, else full window)
  const checkEndT = Math.abs(params.disturbanceTorque) > 1e-6 ? params.disturbanceTime : params.duration;
  const preDist = samples.filter((s) => s.t <= checkEndT);
  const band = Math.max(0.02 * spMag, 1e-4);
  let settlingTime2Pct: number | null = null;
  for (let i = preDist.length - 1; i >= 0; i--) {
    if (Math.abs(preDist[i].position - params.setpoint) > band) {
      settlingTime2Pct = i + 1 < preDist.length ? preDist[i + 1].t : null;
      break;
    }
    if (i === 0) settlingTime2Pct = 0;
  }

  return {
    samples,
    overshootPct,
    settlingTime2Pct,
    steadyStateError,
    iae,
    peakTorque,
    saturatedPct: (satCount / (steps + 1)) * 100,
  };
}

/**
 * Optical Encoder Model (Incremental Quadrature x1/x2/x4 & Absolute Gray/Binary)
 */
export interface EncoderResult {
  countsPerRev: number;
  resolutionDeg: number;
  resolutionRad: number;
  maxQuantizationErrorDeg: number;
  measuredAngleDeg: number;
  quantizationErrorDeg: number;
  pulseCount: number;
}

export function evaluateOpticalEncoder(
  ppr: number,
  quadratureMultiplier: 1 | 2 | 4,
  trueAngleDeg: number
): EncoderResult {
  const countsPerRev = Math.max(1, Math.round(ppr * quadratureMultiplier));
  const resolutionDeg = 360 / countsPerRev;
  const resolutionRad = (2 * Math.PI) / countsPerRev;
  const pulseCount = Math.round(trueAngleDeg / resolutionDeg);
  const measuredAngleDeg = pulseCount * resolutionDeg;
  const quantizationErrorDeg = measuredAngleDeg - trueAngleDeg;
  return {
    countsPerRev,
    resolutionDeg,
    resolutionRad,
    maxQuantizationErrorDeg: resolutionDeg / 2,
    measuredAngleDeg,
    quantizationErrorDeg,
    pulseCount,
  };
}

/**
 * Armature-Controlled DC Servomotor Characteristics
 * V_a = I_a R_a + K_e * omega,  tau = K_t * I_a
 */
export interface DCMotorParams {
  Va: number; // armature voltage (V)
  Ra: number; // armature resistance (Ohm)
  Kt: number; // torque constant (N*m/A)
  Ke: number; // back-EMF constant (V*s/rad)
  loadTorque: number; // N*m
}

export interface DCMotorResult {
  stallTorque: number; // N*m
  stallCurrent: number; // A
  noLoadSpeedRadS: number; // rad/s
  noLoadSpeedRPM: number;
  operatingSpeedRadS: number;
  operatingSpeedRPM: number;
  operatingCurrent: number;
  mechPowerW: number;
  elecPowerW: number;
  efficiencyPct: number;
  maxMechPowerW: number;
  curve: Array<{ torque: number; rpm: number; powerW: number; currentA: number }>;
}

export function evaluateDCMotor(params: DCMotorParams): DCMotorResult {
  const Va = Math.max(0.1, params.Va);
  const Ra = Math.max(0.05, params.Ra);
  const Kt = Math.max(0.005, params.Kt);
  const Ke = Math.max(0.005, params.Ke);

  const stallCurrent = Va / Ra;
  const stallTorque = Kt * stallCurrent;
  const noLoadSpeedRadS = Va / Ke;
  const noLoadSpeedRPM = (noLoadSpeedRadS * 60) / (2 * Math.PI);

  const tauOp = clamp(params.loadTorque, 0, stallTorque);
  const operatingCurrent = tauOp / Kt;
  const operatingSpeedRadS = Math.max(0, (Va - operatingCurrent * Ra) / Ke);
  const operatingSpeedRPM = (operatingSpeedRadS * 60) / (2 * Math.PI);
  const mechPowerW = tauOp * operatingSpeedRadS;
  const elecPowerW = Va * operatingCurrent;
  const efficiencyPct = elecPowerW > 1e-6 ? (mechPowerW / elecPowerW) * 100 : 0;
  const maxMechPowerW = 0.25 * stallTorque * noLoadSpeedRadS;

  const curve: DCMotorResult['curve'] = [];
  const N = 40;
  for (let i = 0; i <= N; i++) {
    const torque = (i / N) * stallTorque;
    const currentA = torque / Kt;
    const omega = Math.max(0, (Va - currentA * Ra) / Ke);
    const rpm = (omega * 60) / (2 * Math.PI);
    curve.push({ torque, rpm, powerW: torque * omega, currentA });
  }

  return {
    stallTorque,
    stallCurrent,
    noLoadSpeedRadS,
    noLoadSpeedRPM,
    operatingSpeedRadS,
    operatingSpeedRPM,
    operatingCurrent,
    mechPowerW,
    elecPowerW,
    efficiencyPct,
    maxMechPowerW,
    curve,
  };
}
