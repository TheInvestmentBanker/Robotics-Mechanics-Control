/**
 * Pure TypeScript Engineering Optimization Engine
 * Supports Gradient Descent, Damped Newton, Coordinate Descent, Nelder-Mead Simplex & Bounded 1D.
 * Enforces hard parameter bounds & physical engineering constraints cleanly; never reports an infeasible
 * candidate as a valid engineering solution. Connects directly to validated trajectory & dynamics engines.
 */

import { evaluateManipulatorDynamics, getDefaultInertialParams } from '../dynamics';
import { clamp, solveLinearSystem } from '../matrix';
import { ROBOT_PRESETS, RobotId } from '../robots';
import { getDefaultJointGains, simulateClosedLoopControl } from '../simulation';
import { planMultiJointTrajectory } from '../trajectory';

export type OptimizerMethodKind =
  | 'gradient-descent'
  | 'damped-newton'
  | 'coordinate-descent'
  | 'nelder-mead'
  | 'bounded-1d';

export interface OptimizationProblem {
  paramNames: string[];
  initialGuess: number[];
  lowerBounds: number[];
  upperBounds: number[];
  maxIterations?: number;
  tol?: number;
  /** Must return objective scalar cost PLUS explicit constraint violation messages (empty = strictly feasible). */
  evaluate: (x: number[]) => {
    cost: number;
    violations: string[];
    metrics?: Record<string, number>;
  };
}

export interface OptimizationIterationPoint {
  iter: number;
  cost: number;
  feasible: boolean;
  params: number[];
}

export interface OptimizationResult {
  method: OptimizerMethodKind;
  status: 'converged' | 'max-iterations' | 'infeasible';
  terminationReason: string;
  initialCandidate: number[];
  initialCost: number;
  bestCandidate: number[];
  bestCost: number;
  bestFeasible: boolean;
  constraintViolations: string[];
  bestMetrics?: Record<string, number>;
  history: OptimizationIterationPoint[];
  iterations: number;
  algorithmCaveat: string;
}

const METHOD_CAVEATS: Record<OptimizerMethodKind, string> = {
  'gradient-descent': 'Assumes smooth objective; converges linearly and can stall near steep valleys without step-size tuning.',
  'damped-newton': 'Uses numerical central-difference Hessian with diagonal damping; sensitive to non-smooth limit switches.',
  'coordinate-descent': 'Optimizes one axis per cycle; can zigzag on strongly rotated coupled parameters.',
  'nelder-mead': 'Derivative-free simplex search; handles noisy/non-smooth simulation metrics well in low dimensions.',
  'bounded-1d': 'Golden-section interval bracketing assuming unimodal objective over the 1st active parameter.',
};

function clampToBounds(x: number[], lo: number[], hi: number[]): number[] {
  return x.map((v, i) => clamp(v, lo[i], hi[i]));
}

export function runBoundedOptimization(
  method: OptimizerMethodKind,
  problem: OptimizationProblem
): OptimizationResult {
  const maxIter = clamp(Math.round(problem.maxIterations ?? 45), 1, 200);
  const tol = problem.tol ?? 1e-4;
  const lo = problem.lowerBounds;
  const hi = problem.upperBounds;
  const dim = problem.initialGuess.length;
  const initX = clampToBounds(problem.initialGuess, lo, hi);

  const evalPenalized = (rawX: number[]) => {
    const x = clampToBounds(rawX, lo, hi);
    const res = problem.evaluate(x);
    const feasible = res.violations.length === 0 && Number.isFinite(res.cost);
    const effCost = Number.isFinite(res.cost) ? res.cost : 1e12;
    const penaltyCost = feasible ? effCost : effCost + 1e6 + res.violations.length * 1e4;
    return { x, rawCost: effCost, penaltyCost, feasible, violations: res.violations, metrics: res.metrics };
  };

  const initEval = evalPenalized(initX);
  let bestFeasibleX: number[] | null = initEval.feasible ? initEval.x : null;
  let bestFeasibleCost = initEval.feasible ? initEval.rawCost : Infinity;
  let bestFeasibleMetrics = initEval.feasible ? initEval.metrics : undefined;
  let lastEval = initEval;

  const history: OptimizationIterationPoint[] = [
    { iter: 0, cost: initEval.rawCost, feasible: initEval.feasible, params: initEval.x },
  ];

  const recordCandidate = (ev: ReturnType<typeof evalPenalized>, iter: number) => {
    lastEval = ev;
    if (ev.feasible && ev.rawCost < bestFeasibleCost) {
      bestFeasibleX = ev.x;
      bestFeasibleCost = ev.rawCost;
      bestFeasibleMetrics = ev.metrics;
    }
    history.push({ iter, cost: ev.rawCost, feasible: ev.feasible, params: ev.x });
  };

  let cur = initEval;
  let terminatedReason = `Reached max iteration limit (${maxIter}).`;
  let converged = false;

  if (method === 'bounded-1d') {
    // Golden-section search along coordinate 0 keeping other coordinates fixed
    let a = lo[0];
    let b = hi[0];
    const phi = (Math.sqrt(5) - 1) / 2;
    let c = b - phi * (b - a);
    let d = a + phi * (b - a);
    const makeVec = (v0: number) => {
      const vec = [...cur.x];
      vec[0] = v0;
      return vec;
    };
    let fc = evalPenalized(makeVec(c));
    let fd = evalPenalized(makeVec(d));
    recordCandidate(fc, 1);
    recordCandidate(fd, 1);

    for (let it = 1; it <= maxIter; it++) {
      if (fc.penaltyCost < fd.penaltyCost) {
        b = d;
        d = c;
        fd = fc;
        c = b - phi * (b - a);
        fc = evalPenalized(makeVec(c));
        recordCandidate(fc, it);
      } else {
        a = c;
        c = d;
        fc = fd;
        d = a + phi * (b - a);
        fd = evalPenalized(makeVec(d));
        recordCandidate(fd, it);
      }
      if (Math.abs(b - a) < tol * Math.max(1, Math.abs(lo[0]) + Math.abs(hi[0]))) {
        converged = true;
        terminatedReason = `1D bracket width converged below tolerance (${tol}).`;
        break;
      }
    }
  } else if (method === 'nelder-mead') {
    // Build initial simplex around initX
    const simplex: Array<ReturnType<typeof evalPenalized>> = [initEval];
    for (let j = 0; j < dim; j++) {
      const v = [...initEval.x];
      const span = Math.max(1e-3, (hi[j] - lo[j]) * 0.15);
      v[j] = v[j] + span <= hi[j] ? v[j] + span : v[j] - span;
      simplex.push(evalPenalized(v));
    }

    for (let it = 1; it <= maxIter; it++) {
      simplex.sort((a, b) => a.penaltyCost - b.penaltyCost);
      recordCandidate(simplex[0], it);
      const best = simplex[0];
      const worst = simplex[dim];
      const secondWorst = simplex[dim - 1];
      if (Math.abs(worst.penaltyCost - best.penaltyCost) < tol * 0.1 && best.feasible) {
        converged = true;
        terminatedReason = 'Nelder-Mead simplex cost spread converged.';
        break;
      }
      // Centroid of all points except worst
      const centroid = new Array<number>(dim).fill(0);
      for (let i = 0; i < dim; i++) {
        for (let j = 0; j < dim; j++) centroid[j] += simplex[i].x[j] / dim;
      }
      // Reflection
      const xr = centroid.map((c, j) => c + 1.0 * (c - worst.x[j]));
      const er = evalPenalized(xr);
      if (er.penaltyCost < best.penaltyCost) {
        const xe = centroid.map((c, j) => c + 2.0 * (er.x[j] - c));
        const ee = evalPenalized(xe);
        simplex[dim] = ee.penaltyCost < er.penaltyCost ? ee : er;
      } else if (er.penaltyCost < secondWorst.penaltyCost) {
        simplex[dim] = er;
      } else {
        const ref = er.penaltyCost < worst.penaltyCost ? er : worst;
        const xc = centroid.map((c, j) => c + 0.5 * (ref.x[j] - c));
        const ec = evalPenalized(xc);
        if (ec.penaltyCost < ref.penaltyCost) {
          simplex[dim] = ec;
        } else {
          for (let i = 1; i <= dim; i++) {
            const xs = simplex[i].x.map((xj, j) => best.x[j] + 0.5 * (xj - best.x[j]));
            simplex[i] = evalPenalized(xs);
          }
        }
      }
    }
  } else if (method === 'coordinate-descent') {
    for (let it = 1; it <= maxIter; it++) {
      const prevCost = cur.penaltyCost;
      for (let j = 0; j < dim; j++) {
        let step = Math.max(1e-3, (hi[j] - lo[j]) * 0.12);
        for (let shrink = 0; shrink < 5; shrink++) {
          const pVec = [...cur.x];
          pVec[j] += step;
          const evP = evalPenalized(pVec);
          if (evP.penaltyCost < cur.penaltyCost) {
            cur = evP;
            break;
          }
          const mVec = [...cur.x];
          mVec[j] -= step;
          const evM = evalPenalized(mVec);
          if (evM.penaltyCost < cur.penaltyCost) {
            cur = evM;
            break;
          }
          step *= 0.45;
        }
      }
      recordCandidate(cur, it);
      if (Math.abs(prevCost - cur.penaltyCost) < tol && cur.feasible) {
        converged = true;
        terminatedReason = 'Coordinate descent improvement fell below tolerance.';
        break;
      }
    }
  } else {
    // 'gradient-descent' or 'damped-newton' with central-difference gradient + Armijo backtracking
    for (let it = 1; it <= maxIter; it++) {
      const grad = new Array<number>(dim).fill(0);
      for (let j = 0; j < dim; j++) {
        const h = Math.max(1e-4, (hi[j] - lo[j]) * 1e-3);
        const xp = [...cur.x];
        const xm = [...cur.x];
        xp[j] = clamp(xp[j] + h, lo[j], hi[j]);
        xm[j] = clamp(xm[j] - h, lo[j], hi[j]);
        const span = xp[j] - xm[j];
        if (span > 1e-9) {
          grad[j] = (evalPenalized(xp).penaltyCost - evalPenalized(xm).penaltyCost) / span;
        }
      }

      let dir = grad.map((g) => -g);
      if (method === 'damped-newton' && dim <= 6) {
        const H: number[][] = Array.from({ length: dim }, () => new Array<number>(dim).fill(0));
        for (let j = 0; j < dim; j++) {
          const h = Math.max(1e-3, (hi[j] - lo[j]) * 5e-3);
          const xp = [...cur.x];
          const xm = [...cur.x];
          xp[j] = clamp(xp[j] + h, lo[j], hi[j]);
          xm[j] = clamp(xm[j] - h, lo[j], hi[j]);
          const f2 =
            (evalPenalized(xp).penaltyCost - 2 * cur.penaltyCost + evalPenalized(xm).penaltyCost) / (h * h);
          H[j][j] = Math.max(1e-2, Math.abs(f2)) + 0.5;
        }
        const newtonDir = solveLinearSystem(H, grad.map((g) => -g));
        if (newtonDir) dir = newtonDir;
      }

      const dirNorm = Math.sqrt(dir.reduce((s, d) => s + d * d, 0));
      if (dirNorm < 1e-9) {
        converged = true;
        terminatedReason = 'Projected gradient magnitude near zero.';
        break;
      }
      const scale = Math.min(1, 0.25 / Math.max(1e-6, dirNorm));
      let alpha = 1.0;
      let accepted = false;
      for (let ls = 0; ls < 8; ls++) {
        const candVec = cur.x.map((v, j) => v + alpha * scale * (hi[j] - lo[j]) * dir[j]);
        const ev = evalPenalized(candVec);
        if (ev.penaltyCost < cur.penaltyCost) {
          const improv = cur.penaltyCost - ev.penaltyCost;
          cur = ev;
          recordCandidate(cur, it);
          accepted = true;
          if (improv < tol && cur.feasible) {
            converged = true;
            terminatedReason = `${method} step improvement converged below tolerance.`;
          }
          break;
        }
        alpha *= 0.45;
      }
      if (converged) break;
      if (!accepted) {
        converged = cur.feasible;
        terminatedReason = cur.feasible
          ? 'Line search stopped at local constrained minimum.'
          : 'No strictly feasible descent direction found within bounds.';
        break;
      }
    }
  }

  const feasibleFound = bestFeasibleX !== null;
  const finalX = bestFeasibleX ?? lastEval.x;
  const finalCheck = evalPenalized(finalX);

  return {
    method,
    status: !feasibleFound ? 'infeasible' : converged ? 'converged' : 'max-iterations',
    terminationReason: !feasibleFound
      ? `INFEASIBLE: Every evaluated candidate violated required constraints (${finalCheck.violations[0] ?? 'limit violation'}).`
      : terminatedReason,
    initialCandidate: initEval.x,
    initialCost: initEval.rawCost,
    bestCandidate: finalX,
    bestCost: feasibleFound ? bestFeasibleCost : finalCheck.rawCost,
    bestFeasible: feasibleFound,
    constraintViolations: feasibleFound ? [] : finalCheck.violations,
    bestMetrics: feasibleFound ? bestFeasibleMetrics : finalCheck.metrics,
    history,
    iterations: history.length - 1,
    algorithmCaveat: METHOD_CAVEATS[method],
  };
}

/**
 * Integrated Objective Adapter 1: Optimize Trajectory Duration [T] + Mid-blend [ratio]
 * using the real `planMultiJointTrajectory` & `evaluateManipulatorDynamics` engines with hard limits.
 */
export function buildTrajectoryTorqueOptimizationProblem(params: {
  robotId?: RobotId;
  maxTorqueNm?: number;
  maxVelRadS?: number;
  weightDuration?: number;
  weightEffort?: number;
}): OptimizationProblem {
  const preset = ROBOT_PRESETS[params.robotId ?? 'planar-2r'];
  const dhRows = preset.dh;
  const links = getDefaultInertialParams(dhRows, preset.id);
  const maxTorque = params.maxTorqueNm ?? 35;
  const maxVel = params.maxVelRadS ?? 3.2;
  const wDur = params.weightDuration ?? 1.5;
  const wEff = params.weightEffort ?? 0.08;

  const startQ = preset.readyPose;
  const targetQ = startQ.map((v, idx) => (idx === 0 ? v + 0.75 : idx === 1 ? v - 0.55 : v));

  return {
    paramNames: ['Trajectory Duration T (s)', 'Jerk Smoothness Weight'],
    initialGuess: [1.1, 0.35],
    lowerBounds: [0.35, 0.05],
    upperBounds: [5.0, 1.0],
    maxIterations: 30,
    evaluate: ([duration, smoothBlend]) => {
      const traj = planMultiJointTrajectory({
        method: 'quintic',
        startQ,
        targetQ,
        vMax: dhRows.map(() => maxVel),
        aMax: dhRows.map(() => 12.0),
        duration,
        sampleCount: 40,
      });
      let sumTauSq = 0;
      let sumAccSq = 0;
      let peakTau = 0;
      let peakVel = 0;

      for (const s of traj.samples) {
        const dyn = evaluateManipulatorDynamics(dhRows, s.q, s.qDot, s.qDDot, links);
        for (let j = 0; j < dyn.totalEffort.length; j++) {
          const tAbs = Math.abs(dyn.totalEffort[j]);
          if (tAbs > peakTau) peakTau = tAbs;
          sumTauSq += dyn.totalEffort[j] ** 2;
          sumAccSq += s.qDDot[j] ** 2;
          peakVel = Math.max(peakVel, Math.abs(s.qDot[j]));
        }
      }

      const rmsEffort = Math.sqrt(sumTauSq / Math.max(1, traj.samples.length));
      const rmsSmooth = Math.sqrt(sumAccSq / Math.max(1, traj.samples.length));
      const violations: string[] = [];
      if (peakTau > maxTorque) {
        violations.push(`Peak torque ${peakTau.toFixed(2)} N·m > limit ${maxTorque} N·m`);
      }
      if (peakVel > maxVel) {
        violations.push(`Peak velocity ${peakVel.toFixed(2)} rad/s > limit ${maxVel} rad/s`);
      }

      const cost = wDur * duration + wEff * rmsEffort + smoothBlend * 0.05 * rmsSmooth;
      return {
        cost,
        violations,
        metrics: { duration, rmsEffort, peakTorque: peakTau, peakVel, rmsSmooth },
      };
    },
  };
}

/**
 * Integrated Objective Adapter 2: Closed-loop PID Tuning [Kp_scale, Kd_scale] using `simulateClosedLoopControl`.
 */
export function buildPidControlOptimizationProblem(params?: {
  robotId?: RobotId;
  maxOvershootPct?: number;
  maxTorqueLimit?: number;
}): OptimizationProblem {
  const preset = ROBOT_PRESETS[params?.robotId ?? 'planar-2r'];
  const dhRows = preset.dh;
  const links = getDefaultInertialParams(dhRows, preset.id);
  const baseGains = getDefaultJointGains(dhRows);
  const qGoal = preset.readyPose.map((v, i) => (i === 0 ? v + 0.35 : v));
  const maxOvershoot = params?.maxOvershootPct ?? 20;
  const maxEffort = params?.maxTorqueLimit ?? 55;

  return {
    paramNames: ['Kp Scale Factor', 'Kd Scale Factor'],
    initialGuess: [0.65, 0.65],
    lowerBounds: [0.2, 0.15],
    upperBounds: [3.0, 3.0],
    maxIterations: 25,
    evaluate: ([kpScale, kdScale]) => {
      const gains = baseGains.map((g) => ({
        ...g,
        kp: g.kp * kpScale,
        kd: g.kd * kdScale,
        effortLimit: maxEffort,
      }));
      const sim = simulateClosedLoopControl({
        dhRows,
        links,
        initialQ: preset.readyPose,
        referenceAt: () => qGoal,
        gains,
        gravityCompensation: true,
        enforceEffortLimits: true,
        duration: 1.6,
        dt: 0.008,
      });

      const violations: string[] = [];
      if (sim.status !== 'completed') {
        violations.push(`Closed-loop solver status: ${sim.status}`);
      }
      const peakOv = Math.max(...sim.jointMetrics.map((m) => m.overshootPct), 0);
      const peakTau = Math.max(...sim.jointMetrics.map((m) => m.peakEffort), 0);
      if (peakOv > maxOvershoot) {
        violations.push(`Overshoot ${peakOv.toFixed(1)}% > limit ${maxOvershoot}%`);
      }
      const rmsErr = sim.jointMetrics.length
        ? Math.sqrt(sim.jointMetrics.reduce((s, m) => s + m.rmsError ** 2, 0) / sim.jointMetrics.length)
        : 10;
      const cost = rmsErr * 100 + 0.02 * peakOv + 0.01 * peakTau;
      return {
        cost,
        violations,
        metrics: {
          rmsError: rmsErr,
          overshootPct: peakOv,
          peakEffort: peakTau,
        },
      };
    },
  };
}
