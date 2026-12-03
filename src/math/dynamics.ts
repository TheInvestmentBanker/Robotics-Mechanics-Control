/**
 * Robot Dynamics Engine:
 * 1. Rigid-Body Moment of Inertia (MOI) & Parallel Axis Theorem (I = I_cm + m d^2)
 * 2. Exact 2-Link Planar Lagrangian Dynamics: M(q) q̈ + C(q, q̇) q̇ + G(q) + B q̇ = τ
 *    with RK4 time-domain integrator & energy conservation verification.
 */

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
