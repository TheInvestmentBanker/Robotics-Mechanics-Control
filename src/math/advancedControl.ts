/**
 * Advanced Motion Control & Operational-Space Analysis Engine
 * Pure TypeScript, zero React/Zustand/Three.js/DOM dependencies.
 *
 * Implements:
 * 1. Computed-Torque (Inverse Dynamics) Control + PID + PID+G(q) under unified fixed-step RK4:
 *    τ = M_hat(q)[q̈_d + Kd(q̇_d - q̇) + Kp(q_d - q)] + C_hat(q,q̇)q̇ + G_hat(q) + F_hat(q̇)
 * 2. Model-mismatch sensitivity testing (nominal vs perturbed controller inertial parameters).
 * 3. Operational-Space Inertia Matrix analysis:
 *    Λ(q) = [J(q) M(q)⁻¹ J(q)ᵀ]⁻¹
 *    with explicit rank/singularity guarding and regularized fallback near singular configurations.
 */

import { DHRow } from './dh';
import {
  computeCoriolisVectorRNEA,
  computeForwardDynamicsRNEA,
  computeGravityVectorRNEA,
  computeMassMatrixRNEA,
  DEFAULT_EARTH_GRAVITY,
  evaluateManipulatorDynamics,
  LinkInertialParams,
  validateLinkInertialParams,
} from './dynamics';
import { computeGeometricJacobian } from './kinematics';
import {
  clamp,
  solveLinearSystem,
  symmetricEigenvaluesJacobi,
  Vec3,
} from './matrix';
import type { RobotId } from './robots';
import type { ClosedLoopSample, JointControlMetrics, JointPIDGains } from './simulation';

export type ControllerArchitecture = 'pid' | 'pid-gravity' | 'computed-torque';

export interface ReferenceStateSample {
  q: number[];
  qDot: number[];
  qDDot: number[];
}

export interface AdvancedControlParams {
  architecture: ControllerArchitecture;
  dhRows: DHRow[];
  /** True plant inertial parameters used in forward dynamics M(q)q̈ = τ - bias. */
  plantLinks: LinkInertialParams[];
  /** Model inertial parameters used by the controller (equal to plantLinks when zero mismatch). */
  controllerLinks?: LinkInertialParams[];
  initialQ: number[];
  initialQDot?: number[];
  referenceStateAt: (t: number) => ReferenceStateSample;
  gains: JointPIDGains[];
  gravity?: Vec3;
  enforceEffortLimits: boolean;
  includePlantFriction?: boolean;
  compensateFriction?: boolean;
  duration: number;
  dt?: number;
}

export interface AdvancedControlRunResult {
  architecture: ControllerArchitecture;
  architectureLabel: string;
  status: 'completed' | 'invalid-params' | 'singular-mass' | 'diverged';
  statusMessage: string;
  dt: number;
  duration: number;
  hasModelMismatch: boolean;
  samples: ClosedLoopSample[];
  jointMetrics: JointControlMetrics[];
  overallRmsPosError: number;
  overallMaxPosError: number;
  overallRmsVelError: number;
  totalSaturationEvents: number;
  peakEffortAllJoints: number;
  warnings: string[];
}

export interface ControllerComparisonReport {
  pid: AdvancedControlRunResult;
  pidGravity: AdvancedControlRunResult;
  computedTorque: AdvancedControlRunResult;
  hasModelMismatch: boolean;
  controllerMassScaleNote: string;
}

const ARCH_LABELS: Record<ControllerArchitecture, string> = {
  pid: 'PID (Model-Free)',
  'pid-gravity': 'PID + G(q) Compensation',
  'computed-torque': 'Computed-Torque (Inverse Dynamics)',
};

function invertSquareMatrix(A: number[][]): number[][] | null {
  const m = A.length;
  if (m === 0) return [];
  const inv: number[][] = Array.from({ length: m }, () => new Array<number>(m).fill(0));
  for (let col = 0; col < m; col++) {
    const eCol = new Array<number>(m).fill(0);
    eCol[col] = 1;
    const sol = solveLinearSystem(A, eCol);
    if (!sol) return null;
    for (let row = 0; row < m; row++) inv[row][col] = sol[row];
  }
  return inv;
}

export function scaleLinkInertialParams(
  links: LinkInertialParams[],
  scaleFactor: number
): LinkInertialParams[] {
  const s = Math.max(0.1, scaleFactor);
  return links.map((l) => ({
    ...l,
    mass: l.mass * s,
    inertia: l.inertia.map((row) => row.map((v) => v * s)) as LinkInertialParams['inertia'],
  }));
}

/**
 * Executes fixed-timestep RK4 closed-loop control under the selected architecture
 * while keeping existing simulation.ts PID behavior untouched.
 */
export function simulateAdvancedController(
  params: AdvancedControlParams
): AdvancedControlRunResult {
  const { architecture, dhRows, plantLinks, gains } = params;
  const controllerLinks = params.controllerLinks ?? plantLinks;
  const n = dhRows.length;
  const gravity: Vec3 = params.gravity ?? DEFAULT_EARTH_GRAVITY;
  const includePlantFriction = params.includePlantFriction ?? true;
  const compensateFriction = params.compensateFriction ?? true;
  const dt = clamp(params.dt ?? 0.004, 0.0005, 0.01);
  const duration = clamp(params.duration, 0.2, 10);
  const steps = Math.max(10, Math.round(duration / dt));
  const stride = Math.max(1, Math.floor(steps / 180));

  const hasModelMismatch =
    controllerLinks !== plantLinks &&
    controllerLinks.some(
      (c, idx) =>
        Math.abs(c.mass - (plantLinks[idx]?.mass ?? c.mass)) > 1e-6 ||
        Math.abs(c.viscousFriction - (plantLinks[idx]?.viscousFriction ?? c.viscousFriction)) > 1e-6
    );

  const plantVal = validateLinkInertialParams(plantLinks, n);
  const ctrlVal = validateLinkInertialParams(controllerLinks, n);
  if (!plantVal.valid || !ctrlVal.valid) {
    const issue = plantVal.issues[0] ?? ctrlVal.issues[0] ?? 'Invalid inertial parameters.';
    return {
      architecture,
      architectureLabel: ARCH_LABELS[architecture],
      status: 'invalid-params',
      statusMessage: issue,
      dt,
      duration,
      hasModelMismatch,
      samples: [],
      jointMetrics: [],
      overallRmsPosError: NaN,
      overallMaxPosError: NaN,
      overallRmsVelError: NaN,
      totalSaturationEvents: 0,
      peakEffortAllJoints: 0,
      warnings: [...plantVal.issues, ...ctrlVal.issues],
    };
  }

  let q = dhRows.map((r, i) => (Number.isFinite(params.initialQ[i]) ? params.initialQ[i] : r.home));
  let qDot = dhRows.map((_, i) =>
    Number.isFinite(params.initialQDot?.[i]) ? (params.initialQDot?.[i] as number) : 0
  );
  const integral = new Array<number>(n).fill(0);

  const sqErrSum = new Array<number>(n).fill(0);
  const sqVelErrSum = new Array<number>(n).fill(0);
  const maxAbsErr = new Array<number>(n).fill(0);
  const peakEffort = new Array<number>(n).fill(0);
  const satSteps = new Array<number>(n).fill(0);
  const hitLimit = new Array<boolean>(n).fill(false);

  const samples: ClosedLoopSample[] = [];
  const warnings: string[] = [];
  const rneaPlantOpts = { gravity, includeFriction: includePlantFriction, smoothCoulombEps: 0.02 };

  for (let k = 0; k <= steps; k++) {
    const t = k * dt;
    const ref = params.referenceStateAt(t);
    if (
      !ref.q.slice(0, n).every(Number.isFinite) ||
      !ref.qDot.slice(0, n).every(Number.isFinite) ||
      !ref.qDDot.slice(0, n).every(Number.isFinite)
    ) {
      return {
        architecture,
        architectureLabel: ARCH_LABELS[architecture],
        status: 'invalid-params',
        statusMessage: `Non-finite reference state at t = ${t.toFixed(3)} s.`,
        dt,
        duration: t,
        hasModelMismatch,
        samples,
        jointMetrics: [],
        overallRmsPosError: NaN,
        overallMaxPosError: NaN,
        overallRmsVelError: NaN,
        totalSaturationEvents: 0,
        peakEffortAllJoints: 0,
        warnings: [...warnings, `Reference contained non-finite entries at t = ${t.toFixed(3)} s.`],
      };
    }

    const ePos = new Array<number>(n).fill(0);
    const eVel = new Array<number>(n).fill(0);
    for (let i = 0; i < n; i++) {
      ePos[i] = (ref.q[i] ?? q[i]) - q[i];
      eVel[i] = (ref.qDot[i] ?? 0) - qDot[i];
      sqErrSum[i] += ePos[i] * ePos[i];
      sqVelErrSum[i] += eVel[i] * eVel[i];
      maxAbsErr[i] = Math.max(maxAbsErr[i], Math.abs(ePos[i]));
      if (q[i] < dhRows[i].min - 1e-3 || q[i] > dhRows[i].max + 1e-3) hitLimit[i] = true;
    }

    const rawCmd = new Array<number>(n).fill(0);

    if (architecture === 'computed-torque') {
      const Mhat = computeMassMatrixRNEA(dhRows, q, controllerLinks);
      const Chat = computeCoriolisVectorRNEA(dhRows, q, qDot, controllerLinks);
      const Ghat = computeGravityVectorRNEA(dhRows, q, controllerLinks, gravity);

      // v = qDDot_d + Kd*(qDot_d - qDot) + Kp*(q_d - q)
      const vAccel = new Array<number>(n).fill(0);
      for (let i = 0; i < n; i++) {
        const g = gains[i] ?? { kp: 40, ki: 8, kd: 8, effortLimit: 40 };
        vAccel[i] = (ref.qDDot[i] ?? 0) + g.kd * eVel[i] + g.kp * ePos[i];
      }

      for (let i = 0; i < n; i++) {
        let mv = 0;
        for (let j = 0; j < n; j++) mv += Mhat[i][j] * vAccel[j];
        let fHat = 0;
        if (compensateFriction && includePlantFriction) {
          const link = controllerLinks[i];
          const qd = qDot[i] ?? 0;
          fHat =
            link.viscousFriction * qd +
            link.coulombFriction * Math.tanh(qd / 0.02);
        }
        rawCmd[i] = mv + Chat[i] + Ghat[i] + fHat;
      }
    } else {
      const Ghat =
        architecture === 'pid-gravity'
          ? computeGravityVectorRNEA(dhRows, q, controllerLinks, gravity)
          : new Array<number>(n).fill(0);
      for (let i = 0; i < n; i++) {
        const g = gains[i] ?? { kp: 40, ki: 8, kd: 8, effortLimit: 40 };
        // Derivative on measurement matches existing PID mode
        rawCmd[i] = g.kp * ePos[i] + g.ki * integral[i] - g.kd * qDot[i] + Ghat[i];
      }
    }

    const effort = new Array<number>(n).fill(0);
    const saturated = new Array<boolean>(n).fill(false);
    for (let i = 0; i < n; i++) {
      const g = gains[i] ?? { kp: 40, ki: 8, kd: 8, effortLimit: 40 };
      const lim = Math.max(0.1, g.effortLimit);
      const uApplied = params.enforceEffortLimits ? clamp(rawCmd[i], -lim, lim) : rawCmd[i];
      const isSat = params.enforceEffortLimits && Math.abs(rawCmd[i] - uApplied) > 1e-6;
      effort[i] = uApplied;
      saturated[i] = isSat;
      peakEffort[i] = Math.max(peakEffort[i], Math.abs(uApplied));
      if (isSat) satSteps[i]++;
      if (architecture !== 'computed-torque' && k < steps && (!isSat || Math.sign(ePos[i]) !== Math.sign(rawCmd[i]))) {
        integral[i] += ePos[i] * dt;
      }
    }

    const fd0 = computeForwardDynamicsRNEA(dhRows, q, qDot, effort, plantLinks, rneaPlantOpts);
    if (!fd0.qDDot) {
      return {
        architecture,
        architectureLabel: ARCH_LABELS[architecture],
        status: 'singular-mass',
        statusMessage: `Singular mass matrix M(q) at t = ${t.toFixed(3)} s.`,
        dt,
        duration: t,
        hasModelMismatch,
        samples,
        jointMetrics: [],
        overallRmsPosError: NaN,
        overallMaxPosError: NaN,
        overallRmsVelError: NaN,
        totalSaturationEvents: satSteps.reduce((a, b) => a + b, 0),
        peakEffortAllJoints: Math.max(...peakEffort, 0),
        warnings,
      };
    }

    const maxAcc = Math.max(...fd0.qDDot.map(Math.abs));
    if (!fd0.qDDot.every(Number.isFinite) || maxAcc > 3500) {
      return {
        architecture,
        architectureLabel: ARCH_LABELS[architecture],
        status: 'diverged',
        statusMessage: `${ARCH_LABELS[architecture]} diverged at t = ${t.toFixed(3)} s (max |q̈| = ${maxAcc.toFixed(1)}).`,
        dt,
        duration: t,
        hasModelMismatch,
        samples,
        jointMetrics: [],
        overallRmsPosError: NaN,
        overallMaxPosError: NaN,
        overallRmsVelError: NaN,
        totalSaturationEvents: satSteps.reduce((a, b) => a + b, 0),
        peakEffortAllJoints: Math.max(...peakEffort, 0),
        warnings,
      };
    }

    if (k % stride === 0 || k === steps) {
      const diag = evaluateManipulatorDynamics(
        dhRows,
        q,
        qDot,
        fd0.qDDot,
        plantLinks,
        gravity,
        includePlantFriction
      );
      samples.push({
        t,
        qRef: [...ref.q],
        q: [...q],
        qDot: [...qDot],
        qDDot: [...fd0.qDDot],
        error: ePos,
        effort,
        saturated,
        kineticEnergy: diag.kineticEnergy,
        potentialEnergy: diag.potentialEnergy,
        totalEnergy: diag.totalEnergy,
      });
    }

    if (k === steps) break;

    const deriv = (qS: number[], qdS: number[]) => {
      const fd = computeForwardDynamicsRNEA(dhRows, qS, qdS, effort, plantLinks, rneaPlantOpts);
      return fd.qDDot ? { dq: [...qdS], ddq: fd.qDDot } : null;
    };
    const k1 = { dq: [...qDot], ddq: fd0.qDDot };
    const k2 = deriv(q.map((v, i) => v + 0.5 * dt * k1.dq[i]), qDot.map((v, i) => v + 0.5 * dt * k1.ddq[i]));
    if (!k2) return { ...buildFailReturn('singular-mass', t) };
    const k3 = deriv(q.map((v, i) => v + 0.5 * dt * k2.dq[i]), qDot.map((v, i) => v + 0.5 * dt * k2.ddq[i]));
    if (!k3) return { ...buildFailReturn('singular-mass', t) };
    const k4 = deriv(q.map((v, i) => v + dt * k3.dq[i]), qDot.map((v, i) => v + dt * k3.ddq[i]));
    if (!k4) return { ...buildFailReturn('singular-mass', t) };

    const nextQ = q.map((v, i) => v + (dt / 6) * (k1.dq[i] + 2 * k2.dq[i] + 2 * k3.dq[i] + k4.dq[i]));
    const nextQDot = qDot.map((v, i) => v + (dt / 6) * (k1.ddq[i] + 2 * k2.ddq[i] + 2 * k3.ddq[i] + k4.ddq[i]));
    if (!nextQ.every(Number.isFinite) || !nextQDot.every(Number.isFinite)) {
      return { ...buildFailReturn('diverged', t) };
    }
    q = nextQ;
    qDot = nextQDot;

    function buildFailReturn(st: 'singular-mass' | 'diverged', tFail: number): AdvancedControlRunResult {
      return {
        architecture,
        architectureLabel: ARCH_LABELS[architecture],
        status: st,
        statusMessage: `${ARCH_LABELS[architecture]} failed (${st}) at t = ${tFail.toFixed(3)} s.`,
        dt,
        duration: tFail,
        hasModelMismatch,
        samples,
        jointMetrics: [],
        overallRmsPosError: NaN,
        overallMaxPosError: NaN,
        overallRmsVelError: NaN,
        totalSaturationEvents: satSteps.reduce((a, b) => a + b, 0),
        peakEffortAllJoints: Math.max(...peakEffort, 0),
        warnings,
      };
    }
  }

  const totalSteps = steps + 1;
  const firstSample = samples[0];
  const lastSample = samples[samples.length - 1];

  const jointMetrics: JointControlMetrics[] = dhRows.map((row, i) => {
    const rmsError = Math.sqrt(sqErrSum[i] / totalSteps);
    const finalError = lastSample ? lastSample.error[i] : 0;
    const refStart = firstSample?.qRef[i] ?? q[i];
    const refEnd = lastSample?.qRef[i] ?? q[i];
    const span = refEnd - refStart;
    let overshootPct = 0;
    if (Math.abs(span) > 1e-4) {
      const sgn = Math.sign(span);
      let maxExc = 0;
      for (const s of samples) maxExc = Math.max(maxExc, (s.q[i] - refEnd) * sgn);
      overshootPct = Math.max(0, (maxExc / Math.abs(span)) * 100);
    }
    const band = Math.max(0.02 * Math.abs(span), 1e-3);
    let settlingTime2Pct: number | null = null;
    for (let idx = samples.length - 1; idx >= 0; idx--) {
      if (Math.abs(samples[idx].q[i] - refEnd) > band) {
        settlingTime2Pct = idx + 1 < samples.length ? samples[idx + 1].t : null;
        break;
      }
      if (idx === 0) settlingTime2Pct = 0;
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
      saturationDurationS: satSteps[i] * dt,
      saturationPct: (satSteps[i] / totalSteps) * 100,
      hitJointLimit: hitLimit[i],
    };
  });

  const overallRmsPosError = Math.sqrt(
    sqErrSum.reduce((a, b) => a + b, 0) / Math.max(1, n * totalSteps)
  );
  const overallRmsVelError = Math.sqrt(
    sqVelErrSum.reduce((a, b) => a + b, 0) / Math.max(1, n * totalSteps)
  );
  const overallMaxPosError = Math.max(...maxAbsErr, 0);
  const totalSaturationEvents = satSteps.reduce((a, b) => a + b, 0);

  if (totalSaturationEvents > 0) {
    warnings.push(`${ARCH_LABELS[architecture]} experienced ${totalSaturationEvents} saturated control step(s).`);
  }

  return {
    architecture,
    architectureLabel: ARCH_LABELS[architecture],
    status: 'completed',
    statusMessage: `Simulated ${duration.toFixed(2)} s (${steps} RK4 steps, dt = ${(dt * 1000).toFixed(1)} ms).`,
    dt,
    duration,
    hasModelMismatch,
    samples,
    jointMetrics,
    overallRmsPosError,
    overallMaxPosError,
    overallRmsVelError,
    totalSaturationEvents,
    peakEffortAllJoints: Math.max(...peakEffort, 0),
    warnings,
  };
}

/**
 * Runs PID, PID+G(q), and Computed-Torque side-by-side under identical initial conditions and reference trajectory.
 */
export function compareControllers(
  baseParams: Omit<AdvancedControlParams, 'architecture'> & { controllerMassScale?: number }
): ControllerComparisonReport {
  const scale = baseParams.controllerMassScale ?? 1.0;
  const controllerLinks =
    Math.abs(scale - 1.0) > 1e-6
      ? scaleLinkInertialParams(baseParams.plantLinks, scale)
      : baseParams.plantLinks;

  const shared = { ...baseParams, controllerLinks };
  const pid = simulateAdvancedController({ ...shared, architecture: 'pid' });
  const pidGravity = simulateAdvancedController({ ...shared, architecture: 'pid-gravity' });
  const computedTorque = simulateAdvancedController({ ...shared, architecture: 'computed-torque' });

  return {
    pid,
    pidGravity,
    computedTorque,
    hasModelMismatch: Math.abs(scale - 1.0) > 1e-6,
    controllerMassScaleNote:
      Math.abs(scale - 1.0) > 1e-6
        ? `Controller internal model scaled to ${(scale * 100).toFixed(0)}% of plant inertia/mass to demonstrate model mismatch sensitivity.`
        : 'Nominal matched model (controller parameters equal plant parameters).',
  };
}

export interface OperationalSpaceInertiaAnalysis {
  valid: boolean;
  taskLabel: string;
  taskDim: number;
  mobilityMatrix: number[][]; // J * M^-1 * J^T
  lambdaMatrix: number[][]; // Lambda(q) = (J M^-1 J^T)^-1 (damped if singular)
  eigenvaluesMobility: number[];
  conditionNumber: number;
  isSingular: boolean;
  regularized: boolean;
  statusMessage: string;
  controlLawNote: string;
}

/**
 * Computes Operational-Space (Task-Space) Kinetic Energy Matrix:
 *   Λ(q) = [J(q) M(q)⁻¹ J(q)ᵀ]⁻¹
 * Safeguards singular configurations using eigenvalue inspection and Tikhonov damping if degenerate.
 */
export function analyzeOperationalSpaceInertia(
  dhRows: DHRow[],
  q: number[],
  links: LinkInertialParams[],
  robotId?: RobotId
): OperationalSpaceInertiaAnalysis {
  const n = dhRows.length;
  const val = validateLinkInertialParams(links, n);
  if (!val.valid || n === 0) {
    return {
      valid: false,
      taskLabel: 'Invalid Parameters',
      taskDim: 0,
      mobilityMatrix: [],
      lambdaMatrix: [],
      eigenvaluesMobility: [],
      conditionNumber: Infinity,
      isSingular: true,
      regularized: false,
      statusMessage: val.issues[0] ?? 'Invalid inertial parameters for operational-space analysis.',
      controlLawNote: 'Operational-space decoupling F = Λ(q)(ẍ_d + Kp e_x + Kd ė_x) + μ + p requires valid positive-definite M(q).',
    };
  }

  const M = computeMassMatrixRNEA(dhRows, q, links);
  const Minv = invertSquareMatrix(M);
  if (!Minv) {
    return {
      valid: false,
      taskLabel: 'Singular Mass Matrix',
      taskDim: 0,
      mobilityMatrix: [],
      lambdaMatrix: [],
      eigenvaluesMobility: [],
      conditionNumber: Infinity,
      isSingular: true,
      regularized: false,
      statusMessage: 'Mass matrix M(q) is singular; M⁻¹ does not exist.',
      controlLawNote: 'Cannot form operational-space inertia when M(q) is singular.',
    };
  }

  const Jfull = computeGeometricJacobian(dhRows, q);
  let rowsIdx: number[];
  let taskLabel: string;
  if (robotId === 'planar-2r') {
    rowsIdx = [0, 1];
    taskLabel = '2D Planar Position [vx, vy]';
  } else if (robotId === 'rrp-spherical' || robotId === 'rpp-cylindrical') {
    rowsIdx = [0, 1, 2];
    taskLabel = '3D Cartesian Position [vx, vy, vz]';
  } else if (robotId === 'scara') {
    rowsIdx = [0, 1, 2, 5];
    taskLabel = 'SCARA 4D [vx, vy, vz, ωz]';
  } else {
    rowsIdx = n >= 6 ? [0, 1, 2, 3, 4, 5] : [0, 1, 2].slice(0, n);
    taskLabel = n >= 6 ? 'Full 6D Spatial Twist [v; ω]' : '3D Linear Velocity';
  }

  const m = rowsIdx.length;
  const Jtask = rowsIdx.map((r) => Jfull[r].slice(0, n));

  // Compute mobility G = Jtask * M^-1 * Jtask^T (m x m symmetric PSD)
  const JMInv: number[][] = Array.from({ length: m }, () => new Array<number>(n).fill(0));
  for (let i = 0; i < m; i++) {
    for (let j = 0; j < n; j++) {
      let s = 0;
      for (let k = 0; k < n; k++) s += Jtask[i][k] * Minv[k][j];
      JMInv[i][j] = s;
    }
  }
  const G: number[][] = Array.from({ length: m }, () => new Array<number>(m).fill(0));
  for (let i = 0; i < m; i++) {
    for (let j = i; j < m; j++) {
      let s = 0;
      for (let k = 0; k < n; k++) s += JMInv[i][k] * Jtask[j][k];
      G[i][j] = s;
      G[j][i] = s;
    }
  }

  const eigs = m > 0 ? symmetricEigenvaluesJacobi(G) : [0];
  const maxEig = Math.max(eigs[0] ?? 0, 0);
  const minEig = Math.max(eigs[eigs.length - 1] ?? 0, 0);
  const cond = minEig > 1e-12 ? maxEig / minEig : Infinity;
  const isSingular = minEig < 1e-5 || !Number.isFinite(cond) || cond > 1e4;

  let lambdaMatrix = invertSquareMatrix(G);
  let regularized = false;
  if (!lambdaMatrix || isSingular) {
    regularized = true;
    const damp = 1e-3;
    const Gdamped = G.map((row, i) => row.map((v, j) => (i === j ? v + damp : v)));
    lambdaMatrix = invertSquareMatrix(Gdamped) ?? G.map((row, i) => row.map((_, j) => (i === j ? 0 : 0)));
  }

  return {
    valid: true,
    taskLabel,
    taskDim: m,
    mobilityMatrix: G,
    lambdaMatrix,
    eigenvaluesMobility: eigs,
    conditionNumber: cond,
    isSingular,
    regularized,
    statusMessage: isSingular
      ? `Near-singular or singular task mobility J·M⁻¹·Jᵀ (min λ = ${minEig.toExponential(2)}); Λ(q) shown with λ=1e-3 Tikhonov damping.`
      : `Full-rank operational-space inertia Λ(q) (κ = ${cond.toFixed(1)}, min λ = ${minEig.toExponential(2)}).`,
    controlLawNote:
      'Operational-space analysis foundation: τ = Jᵀ F with Λ(q) = (J M⁻¹ Jᵀ)⁻¹ computes effective end-effector reflected inertia. Full closed-loop Cartesian force control requires operational-space acceleration tracking & dynamically consistent nullspace projection (documented as future controller extension).',
  };
}
