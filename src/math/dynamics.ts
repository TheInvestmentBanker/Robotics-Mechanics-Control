/**
 * Robot Dynamics Engine:
 * 1. Rigid-Body Moment of Inertia (MOI) & Parallel Axis Theorem (I = I_cm + m d^2)
 * 2. Exact 2-Link Planar Lagrangian Dynamics: M(q) q̈ + C(q, q̇) q̇ + G(q) + B q̇ = τ
 *    with RK4 time-domain integrator & energy conservation verification.
 * 3. General n-DOF Standard-DH Recursive Newton-Euler Algorithm (RNEA)
 *    supporting mixed Revolute (N*m) and Prismatic (N) serial manipulators.
 */

import { computeForwardKinematics, DHRow, effectiveDHValues } from './dh';
import {
  Mat3,
  mat3Transpose,
  mat4ExtractR,
  solveLinearSystem,
  symmetricEigenvaluesJacobi,
  Vec3,
  vec3Add,
  vec3Cross,
  vec3Dot,
  vec3Scale,
} from './matrix';
import type { RobotId } from './robots';

export type MOIShape =
  | 'slender-rod'
  | 'solid-cylinder'
  | 'hollow-cylinder'
  | 'rectangular-link'
  | 'solid-sphere';

export interface MOIParams {
  shape: MOIShape;
  mass: number; // kg
  length: number; // m (L for rod/prism)
  width: number; // m (W for prism)
  radiusOuter: number; // m (R for cylinder/sphere)
  radiusInner: number; // m (r_i for hollow cylinder)
  pivotOffset: number; // m (parallel axis distance d)
}

export interface MOIResult {
  Icm: number;
  parallelTerm: number;
  Ipivot: number;
  radiusOfGyrationCm: number;
  radiusOfGyrationPivot: number;
  formulaLatex: string;
}

export function computeMOI(p: MOIParams): MOIResult {
  const m = Math.max(0.001, p.mass);
  const d = Math.max(0, p.pivotOffset);
  let Icm = 0;
  let formulaLatex = '';

  switch (p.shape) {
    case 'slender-rod':
      Icm = (1 / 12) * m * p.length * p.length;
      formulaLatex = String.raw`I_{\mathrm{cm}} = \frac{1}{12} m L^2, \quad I = I_{\mathrm{cm}} + m d^2`;
      break;
    case 'solid-cylinder':
      Icm = 0.5 * m * p.radiusOuter * p.radiusOuter;
      formulaLatex = String.raw`I_{\mathrm{cm}} = \frac{1}{2} m R^2, \quad I = I_{\mathrm{cm}} + m d^2`;
      break;
    case 'hollow-cylinder': {
      const ri = Math.min(p.radiusInner, p.radiusOuter);
      Icm = 0.5 * m * (p.radiusOuter * p.radiusOuter + ri * ri);
      formulaLatex = String.raw`I_{\mathrm{cm}} = \frac{1}{2} m (R_o^2 + R_i^2), \quad I = I_{\mathrm{cm}} + m d^2`;
      break;
    }
    case 'rectangular-link':
      Icm = (1 / 12) * m * (p.length * p.length + p.width * p.width);
      formulaLatex = String.raw`I_{\mathrm{cm}} = \frac{1}{12} m (L^2 + W^2), \quad I = I_{\mathrm{cm}} + m d^2`;
      break;
    case 'solid-sphere':
      Icm = (2 / 5) * m * p.radiusOuter * p.radiusOuter;
      formulaLatex = String.raw`I_{\mathrm{cm}} = \frac{2}{5} m R^2, \quad I = I_{\mathrm{cm}} + m d^2`;
      break;
  }

  const parallelTerm = m * d * d;
  const Ipivot = Icm + parallelTerm;
  return {
    Icm,
    parallelTerm,
    Ipivot,
    radiusOfGyrationCm: Math.sqrt(Icm / m),
    radiusOfGyrationPivot: Math.sqrt(Ipivot / m),
    formulaLatex,
  };
}

/**
 * Exact 2-Link Planar Manipulator Dynamics (Spong Ch. 7, uniform slender links)
 * q1 measured from horizontal +X, gravity acts in -Y direction.
 * Link i has mass m_i, length l_i, COM at l_ci = l_i / 2, and centroidal inertia I_i = (1/12) m_i l_i^2.
 */
export interface TwoLinkDynamicsParams {
  m1: number; // kg
  m2: number; // kg
  l1: number; // m
  l2: number; // m
  g: number; // m/s^2
  b1: number; // viscous damping N*m*s/rad
  b2: number; // viscous damping N*m*s/rad
  tau1: number; // constant applied torque N*m
  tau2: number; // constant applied torque N*m
}

export interface TwoLinkTerms {
  M: [[number, number], [number, number]];
  Cvec: [number, number]; // C(q, dq) * dq
  G: [number, number];
  kineticEnergy: number;
  potentialEnergy: number;
  totalEnergy: number;
}

export function evaluateTwoLinkTerms(
  params: TwoLinkDynamicsParams,
  q1: number,
  q2: number,
  dq1: number,
  dq2: number
): TwoLinkTerms {
  const { m1, m2, l1, l2, g } = params;
  const lc1 = l1 / 2;
  const lc2 = l2 / 2;
  const I1 = (1 / 12) * m1 * l1 * l1;
  const I2 = (1 / 12) * m2 * l2 * l2;

  const c2 = Math.cos(q2);
  const s2 = Math.sin(q2);

  const M11 = m1 * lc1 * lc1 + m2 * (l1 * l1 + lc2 * lc2 + 2 * l1 * lc2 * c2) + I1 + I2;
  const M12 = m2 * (lc2 * lc2 + l1 * lc2 * c2) + I2;
  const M22 = m2 * lc2 * lc2 + I2;

  const h = -m2 * l1 * lc2 * s2;
  const C1 = h * (2 * dq1 * dq2 + dq2 * dq2);
  const C2 = -h * dq1 * dq1;

  const G1 = (m1 * lc1 + m2 * l1) * g * Math.cos(q1) + m2 * lc2 * g * Math.cos(q1 + q2);
  const G2 = m2 * lc2 * g * Math.cos(q1 + q2);

  const kineticEnergy = 0.5 * (M11 * dq1 * dq1 + 2 * M12 * dq1 * dq2 + M22 * dq2 * dq2);
  const y1 = lc1 * Math.sin(q1);
  const y2 = l1 * Math.sin(q1) + lc2 * Math.sin(q1 + q2);
  const potentialEnergy = m1 * g * y1 + m2 * g * y2;

  return {
    M: [
      [M11, M12],
      [M12, M22],
    ],
    Cvec: [C1, C2],
    G: [G1, G2],
    kineticEnergy,
    potentialEnergy,
    totalEnergy: kineticEnergy + potentialEnergy,
  };
}

export interface TwoLinkSample {
  t: number;
  q1: number;
  q2: number;
  dq1: number;
  dq2: number;
  ke: number;
  pe: number;
  totalE: number;
}

/**
 * RK4 forward integration of the 2-link manipulator equations of motion.
 */
export function simulateTwoLinkDynamics(
  params: TwoLinkDynamicsParams,
  initial: { q1: number; q2: number; dq1: number; dq2: number },
  duration = 5.0,
  dt = 0.005
): TwoLinkSample[] {
  const steps = Math.max(1, Math.round(duration / dt));
  const out: TwoLinkSample[] = [];

  const deriv = (state: [number, number, number, number]): [number, number, number, number] => {
    const [q1, q2, dq1, dq2] = state;
    const { M, Cvec, G } = evaluateTwoLinkTerms(params, q1, q2, dq1, dq2);
    const rhs1 = params.tau1 - Cvec[0] - G[0] - params.b1 * dq1;
    const rhs2 = params.tau2 - Cvec[1] - G[1] - params.b2 * dq2;
    const det = M[0][0] * M[1][1] - M[0][1] * M[1][0];
    const ddq1 = (M[1][1] * rhs1 - M[0][1] * rhs2) / det;
    const ddq2 = (-M[1][0] * rhs1 + M[0][0] * rhs2) / det;
    return [dq1, dq2, ddq1, ddq2];
  };

  let s: [number, number, number, number] = [initial.q1, initial.q2, initial.dq1, initial.dq2];

  // Decimate output for clean plotting while integrating at high resolution (dt = 5 ms)
  const stride = Math.max(1, Math.floor(steps / 250));

  for (let k = 0; k <= steps; k++) {
    const t = k * dt;
    if (k % stride === 0 || k === steps) {
      const terms = evaluateTwoLinkTerms(params, s[0], s[1], s[2], s[3]);
      out.push({
        t,
        q1: s[0],
        q2: s[1],
        dq1: s[2],
        dq2: s[3],
        ke: terms.kineticEnergy,
        pe: terms.potentialEnergy,
        totalE: terms.totalEnergy,
      });
    }
    if (k === steps) break;

    const k1 = deriv(s);
    const s2: [number, number, number, number] = [
      s[0] + 0.5 * dt * k1[0],
      s[1] + 0.5 * dt * k1[1],
      s[2] + 0.5 * dt * k1[2],
      s[3] + 0.5 * dt * k1[3],
    ];
    const k2 = deriv(s2);
    const s3: [number, number, number, number] = [
      s[0] + 0.5 * dt * k2[0],
      s[1] + 0.5 * dt * k2[1],
      s[2] + 0.5 * dt * k2[2],
      s[3] + 0.5 * dt * k2[3],
    ];
    const k3 = deriv(s3);
    const s4: [number, number, number, number] = [
      s[0] + dt * k3[0],
      s[1] + dt * k3[1],
      s[2] + dt * k3[2],
      s[3] + dt * k3[3],
    ];
    const k4 = deriv(s4);

    s = [
      s[0] + (dt / 6) * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]),
      s[1] + (dt / 6) * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]),
      s[2] + (dt / 6) * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]),
      s[3] + (dt / 6) * (k1[3] + 2 * k2[3] + 2 * k3[3] + k4[3]),
    ];
  }

  return out;
}

// ============================================================================
// General n-DOF Standard-DH Recursive Newton-Euler Dynamics (RNEA)
// ============================================================================

export const DEFAULT_EARTH_GRAVITY: Vec3 = [0, 0, -9.80665];

export interface LinkInertialParams {
  /** Link mass m_i (kg), strictly positive. */
  mass: number;
  /** Center of mass r_{c,i} expressed in link Frame {i} (m). */
  com: Vec3;
  /** 3x3 inertia tensor I_i about link COM, expressed in link Frame {i} (kg*m^2). */
  inertia: Mat3;
  /** Viscous friction b_i (N*m*s/rad for R, N*s/m for P). */
  viscousFriction: number;
  /** Coulomb friction tau_{c,i} (N*m for R, N for P). */
  coulombFriction: number;
}

export interface InertialValidationResult {
  valid: boolean;
  issues: string[];
}

export function validateLinkInertialParams(
  links: LinkInertialParams[],
  expectedCount?: number
): InertialValidationResult {
  const issues: string[] = [];
  if (expectedCount !== undefined && links.length !== expectedCount) {
    issues.push(`Expected ${expectedCount} link inertial entries, received ${links.length}.`);
  }
  links.forEach((link, idx) => {
    const label = `Link ${idx + 1}`;
    if (!Number.isFinite(link.mass) || link.mass <= 0) {
      issues.push(`${label}: mass must be finite and strictly positive (> 0 kg).`);
    }
    if (!link.com.every(Number.isFinite)) {
      issues.push(`${label}: center-of-mass coordinates must be finite.`);
    }
    if (!Number.isFinite(link.viscousFriction) || link.viscousFriction < 0) {
      issues.push(`${label}: viscous friction must be finite and >= 0.`);
    }
    if (!Number.isFinite(link.coulombFriction) || link.coulombFriction < 0) {
      issues.push(`${label}: Coulomb friction must be finite and >= 0.`);
    }
    const I = link.inertia;
    const allFinite = I.length === 3 && I.every((r) => r.length === 3 && r.every(Number.isFinite));
    if (!allFinite) {
      issues.push(`${label}: inertia tensor must be a finite 3×3 matrix.`);
      return;
    }
    const symErr = Math.max(
      Math.abs(I[0][1] - I[1][0]),
      Math.abs(I[0][2] - I[2][0]),
      Math.abs(I[1][2] - I[2][1])
    );
    if (symErr > 1e-8) {
      issues.push(`${label}: inertia tensor is not symmetric (max asymmetry ${symErr.toExponential(1)}).`);
    }
    const eigs = symmetricEigenvaluesJacobi(I);
    if (eigs.some((e) => e <= 0)) {
      issues.push(`${label}: inertia tensor must be positive definite (min eigenvalue ${eigs[2].toExponential(2)}).`);
    } else if (eigs[1] + eigs[2] < eigs[0] - 1e-8) {
      issues.push(`${label}: principal inertias violate physical triangle inequality (I₂ + I₃ < I₁).`);
    }
  });
  return { valid: issues.length === 0, issues };
}

/**
 * Generates explicitly illustrative educational inertial parameters aligned with
 * Standard DH link geometry (COM placed at link midpoint -0.5 * r_i^* in Frame {i}).
 * These are educational approximations, not manufacturer CAD specifications.
 */
export function getDefaultInertialParams(
  dhRows: DHRow[],
  robotId?: RobotId
): LinkInertialParams[] {
  return dhRows.map((row, idx) => {
    const eff = effectiveDHValues(row, row.home);
    const sa = Math.sin(eff.alpha);
    const ca = Math.cos(eff.alpha);
    const rStar: Vec3 = [eff.a, eff.d * sa, eff.d * ca];
    const com: Vec3 = [-0.5 * rStar[0], -0.5 * rStar[1], -0.5 * rStar[2]];
    const linkLen = Math.max(0.12, Math.hypot(rStar[0], rStar[1], rStar[2]));

    // Plausible educational masses (heavier proximal links, lighter distal wrist links)
    let mass = Math.max(0.8, 3.2 - idx * 0.45);
    if (robotId === 'puma-560') {
      const pumaApproxMasses = [4.5, 6.2, 3.8, 1.4, 1.0, 0.5];
      mass = pumaApproxMasses[idx] ?? mass;
    } else if (robotId === 'scara') {
      const scaraApproxMasses = [3.8, 2.6, 1.5, 0.6];
      mass = scaraApproxMasses[idx] ?? mass;
    }

    const rCyl = 0.045;
    // Slender-link / cylindrical inertia tensor aligned with principal axes in Frame {i}
    const iAxial = Math.max(1e-4, 0.5 * mass * rCyl * rCyl);
    const iTrans = Math.max(2e-4, (1 / 12) * mass * linkLen * linkLen + 0.25 * mass * rCyl * rCyl);
    const alongX = Math.abs(rStar[0]) >= Math.hypot(rStar[1], rStar[2]);
    const inertia: Mat3 = alongX
      ? [
          [iAxial, 0, 0],
          [0, iTrans, 0],
          [0, 0, iTrans],
        ]
      : [
          [iTrans, 0, 0],
          [0, iTrans, 0],
          [0, 0, iAxial],
        ];

    return {
      mass,
      com,
      inertia,
      viscousFriction: row.jointType === 'R' ? 0.08 : 1.5,
      coulombFriction: 0,
    };
  });
}

function mat3VecMul(M: Mat3, v: Vec3): Vec3 {
  return [
    M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2],
    M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2],
    M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2],
  ];
}

function resolveLinksForDH(
  dhRows: DHRow[],
  links: LinkInertialParams[]
): LinkInertialParams[] {
  if (links.length === dhRows.length) return links;
  const fallback = getDefaultInertialParams(dhRows);
  return dhRows.map((_, idx) => links[idx] ?? fallback[idx]);
}

export interface RNEAOptions {
  gravity?: Vec3;
  includeFriction?: boolean;
  /** If > 0, uses smooth tanh(qDot / smoothCoulombEps) for Coulomb friction during RK4 integration. */
  smoothCoulombEps?: number;
}

/**
 * Recursive Newton-Euler Algorithm (RNEA) for general n-DOF Standard-DH manipulators.
 * Frame convention:
 * - Standard DH: A_i = Rot_z(theta_i) * Trans_z(d_i) * Trans_x(a_i) * Rot_x(alpha_i)
 * - Joint i acts along z_{i-1}.
 * - Link i forward kinematics and backward wrench balance are computed in Frame {i}.
 * - Returns generalized effort tau (N*m for revolute, N for prismatic).
 */
export function computeInverseDynamicsRNEA(
  dhRows: DHRow[],
  q: number[],
  qDot: number[],
  qDDot: number[],
  links: LinkInertialParams[],
  options: RNEAOptions = {}
): number[] {
  const n = dhRows.length;
  const g0: Vec3 = options.gravity ?? DEFAULT_EARTH_GRAVITY;
  const includeFriction = options.includeFriction ?? true;
  const smoothEps = options.smoothCoulombEps ?? 0;
  const fallback = resolveLinksForDH(dhRows, links);
  const safeLinks = fallback;

  const fk = computeForwardKinematics(dhRows, q);
  const R_prev_to_curr: Mat3[] = [];
  const R_curr_to_prev: Mat3[] = [];
  const rStar: Vec3[] = [];
  const zPrevInCurr: Vec3[] = [];

  for (let i = 0; i < n; i++) {
    const f = fk.factors[i];
    const R_i_minus_1_to_i = mat4ExtractR(f.A);
    const R_i_to_i_minus_1 = mat3Transpose(R_i_minus_1_to_i);
    R_curr_to_prev.push(R_i_minus_1_to_i); // transforms vector in {i} -> {i-1}
    R_prev_to_curr.push(R_i_to_i_minus_1); // transforms vector in {i-1} -> {i}

    const eff = f.effective;
    const sa = Math.sin(eff.alpha);
    const ca = Math.cos(eff.alpha);
    // Origin of {i} relative to {i-1}, expressed in {i}
    rStar.push([eff.a, eff.d * sa, eff.d * ca]);
    // z_{i-1} = [0, 0, 1]^T in {i-1}, expressed in {i}
    zPrevInCurr.push([0, sa, ca]);
  }

  // Forward recursion (in Frame {i})
  const omega: Vec3[] = [];
  const alpha: Vec3[] = [];
  const aCom: Vec3[] = [];

  let wPrev: Vec3 = [0, 0, 0];
  let alPrev: Vec3 = [0, 0, 0];
  // Base proper linear acceleration a_{e,0} = -g_0 introduces gravity cleanly
  let aePrev: Vec3 = [-g0[0], -g0[1], -g0[2]];
  const e3: Vec3 = [0, 0, 1];

  for (let i = 0; i < n; i++) {
    const row = dhRows[i];
    const qd = qDot[i] ?? 0;
    const qdd = qDDot[i] ?? 0;
    const R_p2c = R_prev_to_curr[i];
    const r = rStar[i];
    const zInI = zPrevInCurr[i];

    let wi: Vec3;
    let ali: Vec3;
    let aei: Vec3;

    if (row.jointType === 'R') {
      const wPlus = vec3Add(wPrev, vec3Scale(e3, qd));
      wi = mat3VecMul(R_p2c, wPlus);
      const alPlus = vec3Add(
        vec3Add(alPrev, vec3Scale(e3, qdd)),
        vec3Cross(wPrev, vec3Scale(e3, qd))
      );
      ali = mat3VecMul(R_p2c, alPlus);
      const aeRot = mat3VecMul(R_p2c, aePrev);
      aei = vec3Add(
        aeRot,
        vec3Add(vec3Cross(ali, r), vec3Cross(wi, vec3Cross(wi, r)))
      );
    } else {
      wi = mat3VecMul(R_p2c, wPrev);
      ali = mat3VecMul(R_p2c, alPrev);
      const aeBase = mat3VecMul(R_p2c, vec3Add(aePrev, vec3Scale(e3, qdd)));
      const coriolisP = vec3Scale(vec3Cross(wi, vec3Scale(zInI, qd)), 2);
      aei = vec3Add(
        vec3Add(aeBase, coriolisP),
        vec3Add(vec3Cross(ali, r), vec3Cross(wi, vec3Cross(wi, r)))
      );
    }

    const rc = safeLinks[i].com;
    const aci = vec3Add(
      aei,
      vec3Add(vec3Cross(ali, rc), vec3Cross(wi, vec3Cross(wi, rc)))
    );

    omega.push(wi);
    alpha.push(ali);
    aCom.push(aci);

    wPrev = wi;
    alPrev = ali;
    aePrev = aei;
  }

  // Backward recursion (in Frame {i})
  const tau = new Array<number>(n).fill(0);
  let fNextInNext: Vec3 = [0, 0, 0];
  let nNextInNext: Vec3 = [0, 0, 0];

  for (let i = n - 1; i >= 0; i--) {
    const link = safeLinks[i];
    const row = dhRows[i];
    const r = rStar[i];
    const rc = link.com;
    const zInI = zPrevInCurr[i];

    // Rotate wrench from {i+1} to {i}
    const fNextInI: Vec3 =
      i === n - 1 ? [0, 0, 0] : mat3VecMul(R_curr_to_prev[i + 1], fNextInNext);
    const nNextInI: Vec3 =
      i === n - 1 ? [0, 0, 0] : mat3VecMul(R_curr_to_prev[i + 1], nNextInNext);

    const fi = vec3Add(fNextInI, vec3Scale(aCom[i], link.mass));

    const wi = omega[i];
    const ali = alpha[i];
    const Ial = mat3VecMul(link.inertia, ali);
    const wCrossIw = vec3Cross(wi, mat3VecMul(link.inertia, wi));
    const rPlusRc = vec3Add(r, rc);

    const ni = vec3Add(
      vec3Add(nNextInI, vec3Cross(rPlusRc, fi)),
      vec3Add(
        vec3Scale(vec3Cross(rc, fNextInI), -1),
        vec3Add(Ial, wCrossIw)
      )
    );

    let effort = row.jointType === 'R' ? vec3Dot(ni, zInI) : vec3Dot(fi, zInI);
    if (includeFriction) {
      const qd = qDot[i] ?? 0;
      const viscous = link.viscousFriction * qd;
      const coulomb =
        smoothEps > 0
          ? link.coulombFriction * Math.tanh(qd / smoothEps)
          : Math.abs(qd) > 1e-6
          ? link.coulombFriction * Math.sign(qd)
          : 0;
      effort += viscous + coulomb;
    }

    tau[i] = effort;
    fNextInNext = fi;
    nNextInNext = ni;
  }

  return tau;
}

/**
 * Computes joint-space inertia matrix M(q) via RNEA unit accelerations:
 * M(q) * e_i = ID(q, 0, e_i, g=0, noFriction)
 */
export function computeMassMatrixRNEA(
  dhRows: DHRow[],
  q: number[],
  links: LinkInertialParams[]
): number[][] {
  const n = dhRows.length;
  const zero = new Array<number>(n).fill(0);
  const M: number[][] = Array.from({ length: n }, () => new Array<number>(n).fill(0));
  const opts: RNEAOptions = { gravity: [0, 0, 0], includeFriction: false };

  for (let col = 0; col < n; col++) {
    const unitAcc = new Array<number>(n).fill(0);
    unitAcc[col] = 1;
    const colVec = computeInverseDynamicsRNEA(dhRows, q, zero, unitAcc, links, opts);
    for (let row = 0; row < n; row++) {
      M[row][col] = colVec[row];
    }
  }
  return M;
}

export function computeGravityVectorRNEA(
  dhRows: DHRow[],
  q: number[],
  links: LinkInertialParams[],
  gravity: Vec3 = DEFAULT_EARTH_GRAVITY
): number[] {
  const zero = new Array<number>(dhRows.length).fill(0);
  return computeInverseDynamicsRNEA(dhRows, q, zero, zero, links, {
    gravity,
    includeFriction: false,
  });
}

export function computeCoriolisVectorRNEA(
  dhRows: DHRow[],
  q: number[],
  qDot: number[],
  links: LinkInertialParams[]
): number[] {
  const zero = new Array<number>(dhRows.length).fill(0);
  return computeInverseDynamicsRNEA(dhRows, q, qDot, zero, links, {
    gravity: [0, 0, 0],
    includeFriction: false,
  });
}

export interface ManipulatorDynamicsBreakdown {
  M: number[][];
  coriolisVec: number[];
  gravityVec: number[];
  frictionVec: number[];
  totalEffort: number[];
  kineticEnergy: number;
  potentialEnergy: number;
  totalEnergy: number;
  massSymmetryError: number;
  massMinEigenvalue: number;
  isMassPositiveDefinite: boolean;
}

export function evaluateManipulatorDynamics(
  dhRows: DHRow[],
  q: number[],
  qDot: number[],
  qDDot: number[],
  links: LinkInertialParams[],
  gravity: Vec3 = DEFAULT_EARTH_GRAVITY,
  includeFriction = true
): ManipulatorDynamicsBreakdown {
  const n = dhRows.length;
  const safeLinks = resolveLinksForDH(dhRows, links);
  const M = computeMassMatrixRNEA(dhRows, q, safeLinks);
  const coriolisVec = computeCoriolisVectorRNEA(dhRows, q, qDot, safeLinks);
  const gravityVec = computeGravityVectorRNEA(dhRows, q, safeLinks, gravity);

  const totalNoFriction = computeInverseDynamicsRNEA(dhRows, q, qDot, qDDot, safeLinks, {
    gravity,
    includeFriction: false,
  });
  const totalEffort = computeInverseDynamicsRNEA(dhRows, q, qDot, qDDot, safeLinks, {
    gravity,
    includeFriction,
  });
  const frictionVec = totalEffort.map((v, i) => v - totalNoFriction[i]);

  // Kinetic energy = 0.5 * qDot^T * M(q) * qDot
  let ke = 0;
  for (let i = 0; i < n; i++) {
    let rowSum = 0;
    for (let j = 0; j < n; j++) {
      rowSum += M[i][j] * (qDot[j] ?? 0);
    }
    ke += 0.5 * (qDot[i] ?? 0) * rowSum;
  }

  // Potential energy = sum_i (-m_i * g_0^T * p_{c,i}^0)
  const fk = computeForwardKinematics(dhRows, q);
  let pe = 0;
  for (let i = 0; i < n; i++) {
    const T0i = fk.cumulativeTransforms[i + 1];
    const rc = safeLinks[i].com;
    const pComWorld: Vec3 = [
      T0i[0][0] * rc[0] + T0i[0][1] * rc[1] + T0i[0][2] * rc[2] + T0i[0][3],
      T0i[1][0] * rc[0] + T0i[1][1] * rc[1] + T0i[1][2] * rc[2] + T0i[1][3],
      T0i[2][0] * rc[0] + T0i[2][1] * rc[1] + T0i[2][2] * rc[2] + T0i[2][3],
    ];
    pe += -safeLinks[i].mass * vec3Dot(gravity, pComWorld);
  }

  let symErr = 0;
  for (let i = 0; i < n; i++) {
    for (let j = i + 1; j < n; j++) {
      symErr = Math.max(symErr, Math.abs(M[i][j] - M[j][i]));
    }
  }
  const Msym = M.map((row, i) => row.map((v, j) => 0.5 * (v + M[j][i])));
  const eigs = n > 0 ? symmetricEigenvaluesJacobi(Msym) : [0];
  const minEig = eigs[eigs.length - 1] ?? 0;

  return {
    M,
    coriolisVec,
    gravityVec,
    frictionVec,
    totalEffort,
    kineticEnergy: ke,
    potentialEnergy: pe,
    totalEnergy: ke + pe,
    massSymmetryError: symErr,
    massMinEigenvalue: minEig,
    isMassPositiveDefinite: Number.isFinite(minEig) && minEig > 1e-10,
  };
}

/**
 * Forward Dynamics via RNEA:
 * Solves M(q) * qDDot = tau_applied - C(q, qDot)qDot - G(q) - tau_friction(qDot)
 */
export function computeForwardDynamicsRNEA(
  dhRows: DHRow[],
  q: number[],
  qDot: number[],
  tauApplied: number[],
  links: LinkInertialParams[],
  options: RNEAOptions = {}
): { qDDot: number[] | null; M: number[][] } {
  const n = dhRows.length;
  const zeroAcc = new Array<number>(n).fill(0);
  const M = computeMassMatrixRNEA(dhRows, q, links);
  const bias = computeInverseDynamicsRNEA(dhRows, q, qDot, zeroAcc, links, options);
  const rhs = tauApplied.map((t, i) => t - bias[i]);
  const qDDot = solveLinearSystem(M, rhs);
  return { qDDot, M };
}

export interface TorqueDecomposition {
  inertialVec: number[]; // M(q) * qDDot
  velocityVec: number[]; // Generalized velocity-dependent C(q, qDot)*qDot vector (Coriolis + centrifugal)
  gravityVec: number[]; // G(q)
  viscousFrictionVec: number[]; // b_i * qDot_i
  coulombFrictionVec: number[]; // tau_c,i * sgn(qDot_i)
  totalFrictionVec: number[];
  totalEffort: number[]; // Exact sum matching computeInverseDynamicsRNEA
  decompositionResidual: number; // max |sum(components) - rneaTotal|
  resultingAccelCheck: number[] | null; // M(q)^(-1)(totalEffort - bias) check
}

/**
 * Separates the manipulator equation into explicit per-joint torque/force contributions:
 * M(q)q̈ + C(q,q̇)q̇ + G(q) + τ_viscous(q̇) + τ_coulomb(q̇) = τ
 * Note: RNEA provides the generalized velocity-dependent torque vector C(q,q̇)q̇ rather than
 * a factorized matrix C(q,q̇), since the factorization is non-unique.
 */
export function computeTorqueDecomposition(
  dhRows: DHRow[],
  q: number[],
  qDot: number[],
  qDDot: number[],
  links: LinkInertialParams[],
  options: RNEAOptions = {}
): TorqueDecomposition {
  const n = dhRows.length;
  const safeLinks = resolveLinksForDH(dhRows, links);
  const gravity: Vec3 = options.gravity ?? DEFAULT_EARTH_GRAVITY;
  const includeFriction = options.includeFriction ?? true;
  const smoothEps = options.smoothCoulombEps ?? 0;

  const M = computeMassMatrixRNEA(dhRows, q, safeLinks);
  const inertialVec = new Array<number>(n).fill(0);
  for (let i = 0; i < n; i++) {
    let s = 0;
    for (let j = 0; j < n; j++) {
      s += M[i][j] * (qDDot[j] ?? 0);
    }
    inertialVec[i] = s;
  }

  const velocityVec = computeCoriolisVectorRNEA(dhRows, q, qDot, links);
  const gravityVec = computeGravityVectorRNEA(dhRows, q, links, gravity);

  const viscousFrictionVec = new Array<number>(n).fill(0);
  const coulombFrictionVec = new Array<number>(n).fill(0);
  if (includeFriction) {
    for (let i = 0; i < n; i++) {
      const link = links[i];
      const qd = qDot[i] ?? 0;
      viscousFrictionVec[i] = link.viscousFriction * qd;
      coulombFrictionVec[i] =
        smoothEps > 0
          ? link.coulombFriction * Math.tanh(qd / smoothEps)
          : Math.abs(qd) > 1e-6
          ? link.coulombFriction * Math.sign(qd)
          : 0;
    }
  }
  const totalFrictionVec = viscousFrictionVec.map((v, i) => v + coulombFrictionVec[i]);
  const sumEffort = inertialVec.map(
    (v, i) => v + velocityVec[i] + gravityVec[i] + totalFrictionVec[i]
  );

  const directRnea = computeInverseDynamicsRNEA(dhRows, q, qDot, qDDot, links, options);
  let decompositionResidual = 0;
  for (let i = 0; i < n; i++) {
    decompositionResidual = Math.max(decompositionResidual, Math.abs(sumEffort[i] - directRnea[i]));
  }

  const fdCheck = computeForwardDynamicsRNEA(dhRows, q, qDot, directRnea, links, options);

  return {
    inertialVec,
    velocityVec,
    gravityVec,
    viscousFrictionVec,
    coulombFrictionVec,
    totalFrictionVec,
    totalEffort: directRnea,
    decompositionResidual,
    resultingAccelCheck: fdCheck.qDDot,
  };
}

export interface LinkEnergyEntry {
  linkIndex: number;
  mass: number;
  comWorld: Vec3;
  kineticEnergy: number; // J
  potentialEnergy: number; // J
}

export interface EnergyPowerReport {
  kineticEnergy: number; // Total KE (J) via 0.5 q̇ᵀ M(q) q̇
  linkSumKineticEnergy: number; // Cross-check Σ(0.5 m v_c² + 0.5 ωᵀ I ω)
  potentialEnergy: number; // Total PE (J) relative to World {0} datum with g_0
  totalEnergy: number; // KE + PE (J)
  actuatorPowerPerJoint: number[]; // τ_i * q̇_i (W)
  totalActuatorPower: number; // Σ τ_i * q̇_i (W)
  frictionDissipationPower: number; // Σ τ_{f,i} * q̇_i >= 0 (W)
  mechanicalPowerInput: number; // (τ - τ_f)·q̇ (rate of total mechanical energy change) (W)
  linkEntries: LinkEnergyEntry[];
  gravityReference: Vec3;
}

/**
 * Computes exact kinetic energy, gravitational potential energy (referenced to World {0} origin),
 * per-link COM world coordinates, and instantaneous actuator & dissipation powers (SI Watts).
 */
export function computeEnergyAndPower(
  dhRows: DHRow[],
  q: number[],
  qDot: number[],
  tauApplied: number[],
  links: LinkInertialParams[],
  options: RNEAOptions = {}
): EnergyPowerReport {
  const n = dhRows.length;
  const safeLinks = resolveLinksForDH(dhRows, links);
  const gravity: Vec3 = options.gravity ?? DEFAULT_EARTH_GRAVITY;
  const includeFriction = options.includeFriction ?? true;
  const smoothEps = options.smoothCoulombEps ?? 0;

  const M = computeMassMatrixRNEA(dhRows, q, safeLinks);
  let keMatrix = 0;
  for (let i = 0; i < n; i++) {
    let rowSum = 0;
    for (let j = 0; j < n; j++) rowSum += M[i][j] * (qDot[j] ?? 0);
    keMatrix += 0.5 * (qDot[i] ?? 0) * rowSum;
  }

  // Forward velocity sweep in Frame {i} (without gravity bias) to cross-check link KE & PE
  const fk = computeForwardKinematics(dhRows, q);
  let wPrev: Vec3 = [0, 0, 0];
  let vPrev: Vec3 = [0, 0, 0];
  const e3: Vec3 = [0, 0, 1];
  let linkSumKineticEnergy = 0;
  let potentialEnergy = 0;
  const linkEntries: LinkEnergyEntry[] = [];

  for (let i = 0; i < n; i++) {
    const f = fk.factors[i];
    const R_p2c = mat3Transpose(mat4ExtractR(f.A));
    const eff = f.effective;
    const sa = Math.sin(eff.alpha);
    const ca = Math.cos(eff.alpha);
    const rStar: Vec3 = [eff.a, eff.d * sa, eff.d * ca];
    const zPrevInCurr: Vec3 = [0, sa, ca];
    const qd = qDot[i] ?? 0;
    const row = dhRows[i];

    let wi: Vec3;
    let vi: Vec3;
    if (row.jointType === 'R') {
      wi = mat3VecMul(R_p2c, vec3Add(wPrev, vec3Scale(e3, qd)));
      vi = vec3Add(mat3VecMul(R_p2c, vPrev), vec3Cross(wi, rStar));
    } else {
      wi = mat3VecMul(R_p2c, wPrev);
      vi = vec3Add(
        mat3VecMul(R_p2c, vPrev),
        vec3Add(vec3Scale(zPrevInCurr, qd), vec3Cross(wi, rStar))
      );
    }

    const rc = safeLinks[i].com;
    const vCom = vec3Add(vi, vec3Cross(wi, rc));
    const vSq = vec3Dot(vCom, vCom);
    const rotKE = 0.5 * vec3Dot(wi, mat3VecMul(safeLinks[i].inertia, wi));
    const transKE = 0.5 * safeLinks[i].mass * vSq;
    const linkKE = transKE + rotKE;
    linkSumKineticEnergy += linkKE;

    const T0i = fk.cumulativeTransforms[i + 1];
    const comWorld: Vec3 = [
      T0i[0][0] * rc[0] + T0i[0][1] * rc[1] + T0i[0][2] * rc[2] + T0i[0][3],
      T0i[1][0] * rc[0] + T0i[1][1] * rc[1] + T0i[1][2] * rc[2] + T0i[1][3],
      T0i[2][0] * rc[0] + T0i[2][1] * rc[1] + T0i[2][2] * rc[2] + T0i[2][3],
    ];
    const linkPE = -links[i].mass * vec3Dot(gravity, comWorld);
    potentialEnergy += linkPE;

    linkEntries.push({
      linkIndex: i,
      mass: links[i].mass,
      comWorld,
      kineticEnergy: linkKE,
      potentialEnergy: linkPE,
    });

    wPrev = wi;
    vPrev = vi;
  }

  const actuatorPowerPerJoint = new Array<number>(n).fill(0);
  let totalActuatorPower = 0;
  let frictionDissipationPower = 0;
  for (let i = 0; i < n; i++) {
    const qd = qDot[i] ?? 0;
    const tauI = tauApplied[i] ?? 0;
    const pAct = tauI * qd;
    actuatorPowerPerJoint[i] = pAct;
    totalActuatorPower += pAct;

    if (includeFriction) {
      const link = links[i];
      const fVis = link.viscousFriction * qd;
      const fCoul =
        smoothEps > 0
          ? link.coulombFriction * Math.tanh(qd / smoothEps)
          : Math.abs(qd) > 1e-6
          ? link.coulombFriction * Math.sign(qd)
          : 0;
      frictionDissipationPower += (fVis + fCoul) * qd;
    }
  }

  return {
    kineticEnergy: keMatrix,
    linkSumKineticEnergy,
    potentialEnergy,
    totalEnergy: keMatrix + potentialEnergy,
    actuatorPowerPerJoint,
    totalActuatorPower,
    frictionDissipationPower,
    mechanicalPowerInput: totalActuatorPower - frictionDissipationPower,
    linkEntries,
    gravityReference: [...gravity] as Vec3,
  };
}

export interface DynamicsScenarioConfig {
  label: string;
  q: number[];
  qDot: number[];
  qDDot: number[];
  links: LinkInertialParams[];
  gravity: Vec3;
  includeFriction: boolean;
}

export interface DynamicsScenarioComparison {
  baselineLabel: string;
  variantLabel: string;
  baseline: TorqueDecomposition;
  variant: TorqueDecomposition;
  effortDelta: number[];
  baselinePeakEffort: number;
  variantPeakEffort: number;
}

/**
 * Compares torque decomposition between two physical scenarios (e.g. Zero-G vs Earth, Friction ON vs OFF)
 * using exact RNEA calculations.
 */
export function compareDynamicsScenarios(
  dhRows: DHRow[],
  baselineCfg: DynamicsScenarioConfig,
  variantCfg: DynamicsScenarioConfig
): DynamicsScenarioComparison {
  const baseline = computeTorqueDecomposition(
    dhRows,
    baselineCfg.q,
    baselineCfg.qDot,
    baselineCfg.qDDot,
    baselineCfg.links,
    { gravity: baselineCfg.gravity, includeFriction: baselineCfg.includeFriction }
  );
  const variant = computeTorqueDecomposition(
    dhRows,
    variantCfg.q,
    variantCfg.qDot,
    variantCfg.qDDot,
    variantCfg.links,
    { gravity: variantCfg.gravity, includeFriction: variantCfg.includeFriction }
  );
  const effortDelta = variant.totalEffort.map((v, i) => v - baseline.totalEffort[i]);
  return {
    baselineLabel: baselineCfg.label,
    variantLabel: variantCfg.label,
    baseline,
    variant,
    effortDelta,
    baselinePeakEffort: Math.max(...baseline.totalEffort.map(Math.abs), 0),
    variantPeakEffort: Math.max(...variant.totalEffort.map(Math.abs), 0),
  };
}
