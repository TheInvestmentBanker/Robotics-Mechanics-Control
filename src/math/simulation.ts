/**
 * Fixed-Timestep RK4 Closed-Loop Motion Control & Dynamic Simulation Engine
 * Data flow:
 *   Reference trajectory q_d(t)
 *   -> Per-joint PID (derivative-on-measurement + conditional anti-windup) + optional G(q)
 *   -> Actuator effort saturation (+-tau_max / +-F_max)
 *   -> n-DOF RNEA Forward Dynamics: M(q) qDDot = tau - C(q, qDot)qDot - G(q) - tau_f(qDot)
 *   -> Fixed-timestep RK4 integration (dt independent of browser frame rate)
 */

import { DHRow } from './dh';
import {
  computeForwardDynamicsRNEA,
  computeGravityVectorRNEA,
  DEFAULT_EARTH_GRAVITY,
  evaluateManipulatorDynamics,
  LinkInertialParams,
  validateLinkInertialParams,
} from './dynamics';
import { clamp, Vec3 } from './matrix';

export interface JointPIDGains {
  kp: number;
  ki: number;
  kd: number;
  effortLimit: number; // N*m for R, N for P
}

export interface ClosedLoopSimParams {
  dhRows: DHRow[];
  links: LinkInertialParams[];
  initialQ: number[];
  initialQDot?: number[];
  /** Reference position function q_d(t) in rad (R) or m (P). */
  referenceAt: (t: number) => number[];
  gains: JointPIDGains[];
  gravity?: Vec3;
  gravityCompensation: boolean;
  enforceEffortLimits: boolean;
  includeFriction?: boolean;
  duration: number; // s (clamped [0.2, 10])
  dt?: number; // fixed integration timestep (s), default 0.004
}

export interface ClosedLoopSample {
  t: number;
  qRef: number[];
  q: number[];
  qDot: number[];
  qDDot: number[];
  error: number[];
  effort: number[];
  saturated: boolean[];
  kineticEnergy: number;
  potentialEnergy: number;
  totalEnergy: number;
}

export interface JointControlMetrics {
  jointIndex: number;
  jointType: 'R' | 'P';
  maxAbsError: number;
  rmsError: number;
  finalError: number;
  overshootPct: number;
  settlingTime2Pct: number | null;
  peakEffort: number;
  saturationDurationS: number;
  saturationPct: number;
  hitJointLimit: boolean;
}

export interface ClosedLoopSimResult {
  status: 'completed' | 'invalid-params' | 'singular-mass' | 'diverged';
  statusMessage: string;
  dt: number;
  duration: number;
  idealizedUnlimitedEffort: boolean;
  samples: ClosedLoopSample[];
  jointMetrics: JointControlMetrics[];
  warnings: string[];
}

export function getDefaultJointGains(dhRows: DHRow[]): JointPIDGains[] {
  return dhRows.map((row, idx) =>
    row.jointType === 'R'
      ? {
          kp: idx === 0 ? 75 : idx <= 2 ? 55 : 22,
          ki: idx === 0 ? 12 : idx <= 2 ? 10 : 4,
          kd: idx === 0 ? 14 : idx <= 2 ? 10 : 3.5,
          effortLimit: idx === 0 ? 60 : idx <= 2 ? 40 : 15,
        }
      : {
          kp: 160,
          ki: 30,
          kd: 24,
          effortLimit: 120,
        }
  );
}

export function simulateClosedLoopControl(params: ClosedLoopSimParams): ClosedLoopSimResult {
  const { dhRows, links, gains } = params;
  const n = dhRows.length;
  const gravity: Vec3 = params.gravity ?? DEFAULT_EARTH_GRAVITY;
  const includeFriction = params.includeFriction ?? true;
  const dt = clamp(params.dt ?? 0.004, 0.0005, 0.01);
  const duration = clamp(params.duration, 0.2, 10);
  const steps = Math.max(10, Math.round(duration / dt));
  const stride = Math.max(1, Math.floor(steps / 240));

  const validation = validateLinkInertialParams(links, n);
  if (!validation.valid) {
    return {
      status: 'invalid-params',
      statusMessage: validation.issues[0] ?? 'Invalid link inertial parameters.',
      dt,
      duration,
      idealizedUnlimitedEffort: !params.enforceEffortLimits,
      samples: [],
      jointMetrics: [],
      warnings: validation.issues,
    };
  }

  const gainIssues: string[] = [];
  for (let i = 0; i < n; i++) {
    const g = gains[i];
    if (!g) continue;
    if (!Number.isFinite(g.kp) || g.kp < 0 || !Number.isFinite(g.ki) || g.ki < 0 || !Number.isFinite(g.kd) || g.kd < 0) {
      gainIssues.push(`Joint ${i + 1}: PID gains (Kp, Ki, Kd) must be finite and >= 0.`);
    }
    if (!Number.isFinite(g.effortLimit) || g.effortLimit <= 0) {
      gainIssues.push(`Joint ${i + 1}: actuator effort limit must be finite and > 0.`);
    }
  }
  if (gainIssues.length > 0) {
    return {
      status: 'invalid-params',
      statusMessage: gainIssues[0],
      dt,
      duration,
      idealizedUnlimitedEffort: !params.enforceEffortLimits,
      samples: [],
      jointMetrics: [],
      warnings: gainIssues,
    };
  }

  let q = dhRows.map((r, i) => (Number.isFinite(params.initialQ[i]) ? params.initialQ[i] : r.home));
  let qDot = dhRows.map((_, i) =>
    Number.isFinite(params.initialQDot?.[i]) ? (params.initialQDot?.[i] as number) : 0
  );
  const integral = new Array<number>(n).fill(0);

  const sqErrSum = new Array<number>(n).fill(0);
  const maxAbsErr = new Array<number>(n).fill(0);
  const peakEffort = new Array<number>(n).fill(0);
  const satSteps = new Array<number>(n).fill(0);
  const hitLimit = new Array<boolean>(n).fill(false);

  const samples: ClosedLoopSample[] = [];
  const warnings: string[] = [];

  const rneaOpts = {
    gravity,
    includeFriction,
    smoothCoulombEps: 0.02,
  };

  let lastQDDot = new Array<number>(n).fill(0);

  for (let k = 0; k <= steps; k++) {
    const t = k * dt;
    const qRef = params.referenceAt(t);
    if (!qRef.slice(0, n).every(Number.isFinite)) {
      return {
        status: 'invalid-params',
        statusMessage: `Non-finite reference trajectory at t = ${t.toFixed(3)} s.`,
        dt,
        duration: t,
        idealizedUnlimitedEffort: !params.enforceEffortLimits,
        samples,
        jointMetrics: [],
        warnings: [...warnings, `Reference trajectory contained NaN/Infinity at t = ${t.toFixed(3)} s.`],
      };
    }
    const gComp = params.gravityCompensation
      ? computeGravityVectorRNEA(dhRows, q, links, gravity)
      : new Array<number>(n).fill(0);

    const effort = new Array<number>(n).fill(0);
    const saturated = new Array<boolean>(n).fill(false);
    const error = new Array<number>(n).fill(0);

    for (let i = 0; i < n; i++) {
      const g = gains[i] ?? { kp: 40, ki: 8, kd: 8, effortLimit: 40 };
      const e = (qRef[i] ?? q[i]) - q[i];
      error[i] = e;
      const uPid = g.kp * e + g.ki * integral[i] - g.kd * qDot[i];
      const uRaw = uPid + gComp[i];
      const lim = Math.max(0.1, g.effortLimit);
      const uApplied = params.enforceEffortLimits ? clamp(uRaw, -lim, lim) : uRaw;
      const isSat = params.enforceEffortLimits && Math.abs(uRaw - uApplied) > 1e-6;

      effort[i] = uApplied;
      saturated[i] = isSat;

      sqErrSum[i] += e * e;
      maxAbsErr[i] = Math.max(maxAbsErr[i], Math.abs(e));
      peakEffort[i] = Math.max(peakEffort[i], Math.abs(uApplied));
      if (isSat) satSteps[i]++;
      if (q[i] < dhRows[i].min - 1e-3 || q[i] > dhRows[i].max + 1e-3) {
        hitLimit[i] = true;
      }

      // Conditional-integration anti-windup
      if (k < steps && (!isSat || Math.sign(e) !== Math.sign(uRaw))) {
        integral[i] += e * dt;
      }
    }

    // Check forward dynamics at current state
    const fd0 = computeForwardDynamicsRNEA(dhRows, q, qDot, effort, links, rneaOpts);
    if (!fd0.qDDot) {
      return {
        status: 'singular-mass',
        statusMessage: `Singular mass matrix M(q) encountered at t = ${t.toFixed(3)} s.`,
        dt,
        duration: t,
        idealizedUnlimitedEffort: !params.enforceEffortLimits,
        samples,
        jointMetrics: [],
        warnings: [...warnings, `Mass matrix became singular at t = ${t.toFixed(3)} s.`],
      };
    }

    const maxAcc = Math.max(...fd0.qDDot.map(Math.abs));
    if (!fd0.qDDot.every(Number.isFinite) || maxAcc > 2500) {
      return {
        status: 'diverged',
        statusMessage: `Simulation diverged at t = ${t.toFixed(3)} s (max |q̈| = ${maxAcc.toFixed(1)}). Try lowering gains or timestep.`,
        dt,
        duration: t,
        idealizedUnlimitedEffort: !params.enforceEffortLimits,
        samples,
        jointMetrics: [],
        warnings: [...warnings, `Divergence detected at t = ${t.toFixed(3)} s.`],
      };
    }

    lastQDDot = fd0.qDDot;

    if (k % stride === 0 || k === steps) {
      const diag = evaluateManipulatorDynamics(
        dhRows,
        q,
        qDot,
        lastQDDot,
        links,
        gravity,
        includeFriction
      );
      samples.push({
        t,
        qRef: [...qRef],
        q: [...q],
        qDot: [...qDot],
        qDDot: [...lastQDDot],
        error,
        effort,
        saturated,
        kineticEnergy: diag.kineticEnergy,
        potentialEnergy: diag.potentialEnergy,
        totalEnergy: diag.totalEnergy,
      });
    }

    if (k === steps) break;

    // RK4 step with Zero-Order Hold (ZOH) effort
    const deriv = (qState: number[], qdState: number[]): { dq: number[]; ddq: number[] } | null => {
      const fd = computeForwardDynamicsRNEA(dhRows, qState, qdState, effort, links, rneaOpts);
      if (!fd.qDDot) return null;
      return { dq: [...qdState], ddq: fd.qDDot };
    };

    const k1 = { dq: [...qDot], ddq: lastQDDot };
    const k2 = deriv(
      q.map((v, i) => v + 0.5 * dt * k1.dq[i]),
      qDot.map((v, i) => v + 0.5 * dt * k1.ddq[i])
    );
    if (!k2) {
      return {
        status: 'singular-mass',
        statusMessage: `Singular mass matrix during RK4 stage 2 at t = ${t.toFixed(3)} s.`,
        dt,
        duration: t,
        idealizedUnlimitedEffort: !params.enforceEffortLimits,
        samples,
        jointMetrics: [],
        warnings,
      };
    }

    const k3 = deriv(
      q.map((v, i) => v + 0.5 * dt * k2.dq[i]),
      qDot.map((v, i) => v + 0.5 * dt * k2.ddq[i])
    );
    if (!k3) {
      return {
        status: 'singular-mass',
        statusMessage: `Singular mass matrix during RK4 stage 3 at t = ${t.toFixed(3)} s.`,
        dt,
        duration: t,
        idealizedUnlimitedEffort: !params.enforceEffortLimits,
        samples,
        jointMetrics: [],
        warnings,
      };
    }

    const k4 = deriv(
      q.map((v, i) => v + dt * k3.dq[i]),
      qDot.map((v, i) => v + dt * k3.ddq[i])
    );
    if (!k4) {
      return {
        status: 'singular-mass',
        statusMessage: `Singular mass matrix during RK4 stage 4 at t = ${t.toFixed(3)} s.`,
        dt,
        duration: t,
        idealizedUnlimitedEffort: !params.enforceEffortLimits,
        samples,
        jointMetrics: [],
        warnings,
      };
    }

    const nextQ = q.map(
      (v, i) => v + (dt / 6) * (k1.dq[i] + 2 * k2.dq[i] + 2 * k3.dq[i] + k4.dq[i])
    );
    const nextQDot = qDot.map(
      (v, i) => v + (dt / 6) * (k1.ddq[i] + 2 * k2.ddq[i] + 2 * k3.ddq[i] + k4.ddq[i])
    );

    if (!nextQ.every(Number.isFinite) || !nextQDot.every(Number.isFinite)) {
      return {
        status: 'diverged',
        statusMessage: `Non-finite state detected at t = ${t.toFixed(3)} s.`,
        dt,
        duration: t,
        idealizedUnlimitedEffort: !params.enforceEffortLimits,
        samples,
        jointMetrics: [],
        warnings,
      };
    }

    q = nextQ;
    qDot = nextQDot;
  }

  const totalSamples = steps + 1;
  const lastSample = samples[samples.length - 1];
  const firstSample = samples[0];

  const jointMetrics: JointControlMetrics[] = dhRows.map((row, i) => {
    const rmsError = Math.sqrt(sqErrSum[i] / totalSamples);
    const finalError = lastSample ? lastSample.error[i] : 0;

    // Overshoot relative to total reference displacement
    const refStart = firstSample?.qRef[i] ?? q[i];
    const refEnd = lastSample?.qRef[i] ?? q[i];
    const span = refEnd - refStart;
    let overshootPct = 0;
    if (Math.abs(span) > 1e-4) {
      const sgn = Math.sign(span);
      let maxExcursion = 0;
      for (const s of samples) {
        const ex = (s.q[i] - refEnd) * sgn;
        if (ex > maxExcursion) maxExcursion = ex;
      }
      overshootPct = Math.max(0, (maxExcursion / Math.abs(span)) * 100);
    }

    // Settling time into 2% band around final reference
    const band = Math.max(0.02 * Math.abs(span), 1e-3);
    let settlingTime2Pct: number | null = null;
    for (let k = samples.length - 1; k >= 0; k--) {
      if (Math.abs(samples[k].q[i] - refEnd) > band) {
        settlingTime2Pct = k + 1 < samples.length ? samples[k + 1].t : null;
        break;
      }
      if (k === 0) settlingTime2Pct = 0;
    }

    const satDur = satSteps[i] * dt;
    if (satSteps[i] > 0) {
      warnings.push(
        `Joint ${i + 1} saturated for ${satDur.toFixed(2)} s (${((satSteps[i] / totalSamples) * 100).toFixed(1)}%).`
      );
    }
    if (hitLimit[i]) {
      warnings.push(`Joint ${i + 1} exceeded nominal physical limit during transient.`);
    }

    return {
      jointIndex: i,
      jointType: row.jointType,
      maxAbsError: maxAbsErr[i],
      rmsError,
      finalError,
      overshootPct,
      settlingTime2Pct,
      peakEffort: peakEffort[i],
      saturationDurationS: satDur,
      saturationPct: (satSteps[i] / totalSamples) * 100,
      hitJointLimit: hitLimit[i],
    };
  });

  return {
    status: 'completed',
    statusMessage: `Simulated ${duration.toFixed(2)} s (${steps} RK4 steps, dt = ${(dt * 1000).toFixed(1)} ms).`,
    dt,
    duration,
    idealizedUnlimitedEffort: !params.enforceEffortLimits,
    samples,
    jointMetrics,
    warnings,
  };
}

/**
 * Pure conservative (zero-friction, zero-torque) RK4 simulation for energy-conservation validation.
 */
export function simulateConservativeFreeMotion(
  dhRows: DHRow[],
  links: LinkInertialParams[],
  initialQ: number[],
  initialQDot: number[],
  gravity: Vec3 = DEFAULT_EARTH_GRAVITY,
  duration = 1.0,
  dt = 0.002
): ClosedLoopSimResult {
  const zeroGains: JointPIDGains[] = dhRows.map(() => ({
    kp: 0,
    ki: 0,
    kd: 0,
    effortLimit: 1e6,
  }));
  return simulateClosedLoopControl({
    dhRows,
    links,
    initialQ,
    initialQDot,
    referenceAt: () => initialQ,
    gains: zeroGains,
    gravity,
    gravityCompensation: false,
    enforceEffortLimits: false,
    includeFriction: false,
    duration,
    dt,
  });
}
