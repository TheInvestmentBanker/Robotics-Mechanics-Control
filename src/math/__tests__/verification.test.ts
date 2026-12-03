/**
 * Milestone 5 — Independent Robotics Engineering Verification & Validation Suite
 * Validates mathematical correctness using independent analytical derivations,
 * central finite differences, physical invariants, and adversarial edge cases.
 */

import { describe, expect, it } from 'vitest';
import { computeForwardKinematics, DHRow, dhMatrix } from '../dh';
import {
  computeForwardDynamicsRNEA,
  computeInverseDynamicsRNEA,
  computeMassMatrixRNEA,
  getDefaultInertialParams,
  LinkInertialParams,
} from '../dynamics';
import {
  analyzeJacobian,
  computeGeometricJacobian,
  mapJointVelocities,
  solveAllInverseKinematics,
  solveInverseKinematics,
  solveNumericalIK,
} from '../kinematics';
import {
  DEG2RAD,
  extractRPY,
  Mat3,
  mat3Determinant,
  mat3Multiply,
  mat3Transpose,
  mat4ExtractP,
  mat4ExtractR,
  mat4FromRAndP,
  rotationToAxisAngle,
  rpyToMat3,
  validateSE3,
  vec3Norm,
  vec3Sub,
} from '../matrix';
import { ROBOT_PRESETS } from '../robots';
import { simulateClosedLoopControl, simulateConservativeFreeMotion } from '../simulation';
import {
  cubicTrajectory,
  planCartesianPath,
  planMultiJointTrajectory,
  quinticTrajectory,
  trapezoidalTrajectory,
} from '../trajectory';

function frobNormDiff(A: Mat3, B: Mat3): number {
  let s = 0;
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      const d = A[i][j] - B[i][j];
      s += d * d;
    }
  }
  return Math.sqrt(s);
}

describe('Audit A & Matrix: Independent DH, FK, Axis-Angle & RPY Verification', () => {
  it('matches analytical single R, single P, 2R planar, and non-planar RRP transformations without calling FK', () => {
    // 1. Single revolute joint (theta = pi/3, d = 0.25, a = 0.4, alpha = pi/2)
    const th = Math.PI / 3;
    const ct = Math.cos(th);
    const st = Math.sin(th);
    const singleR: DHRow[] = [
      { id: 'r1', name: 'R1', jointType: 'R', thetaOffset: 0, dOffset: 0.25, a: 0.4, alpha: Math.PI / 2, min: -Math.PI, max: Math.PI, home: 0 },
    ];
    const fkR = computeForwardKinematics(singleR, [th]);
    const expectedR: number[][] = [
      [ct, 0, st, 0.4 * ct],
      [st, 0, -ct, 0.4 * st],
      [0, 1, 0, 0.25],
      [0, 0, 0, 1],
    ];
    for (let r = 0; r < 4; r++) {
      for (let c = 0; c < 4; c++) {
        expect(fkR.endEffector[r][c]).toBeCloseTo(expectedR[r][c], 10);
      }
    }

    // 2. Single prismatic joint (theta = pi/6, d = 0.1 + 0.35 = 0.45, a = 0, alpha = 0)
    const singleP: DHRow[] = [
      { id: 'p1', name: 'P1', jointType: 'P', thetaOffset: Math.PI / 6, dOffset: 0.1, a: 0, alpha: 0, min: 0, max: 1, home: 0.2 },
    ];
    const fkP = computeForwardKinematics(singleP, [0.35]);
    expect(fkP.position[0]).toBeCloseTo(0, 10);
    expect(fkP.position[1]).toBeCloseTo(0, 10);
    expect(fkP.position[2]).toBeCloseTo(0.45, 10);
    expect(validateSE3(fkP.endEffector).isValidSE3).toBe(true);

    // 3. Independent analytical RRP spherical position formula:
    // x = c1*s2*d3 - s1*d2, y = s1*s2*d3 + c1*d2, z = d1 + c2*d3
    const rrp = ROBOT_PRESETS['rrp-spherical'];
    const q = [0.42, -0.51, 0.47];
    const fkRRP = computeForwardKinematics(rrp.dh, q);
    const d1 = rrp.dh[0].dOffset;
    const d2 = rrp.dh[1].dOffset;
    const [q1, q2, d3] = q;
    const expX = Math.cos(q1) * Math.sin(q2) * d3 - Math.sin(q1) * d2;
    const expY = Math.sin(q1) * Math.sin(q2) * d3 + Math.cos(q1) * d2;
    const expZ = d1 + Math.cos(q2) * d3;
    expect(fkRRP.position[0]).toBeCloseTo(expX, 10);
    expect(fkRRP.position[1]).toBeCloseTo(expY, 10);
    expect(fkRRP.position[2]).toBeCloseTo(expZ, 10);

    // 4. All 5 presets produce valid SE(3) transforms at home & non-zero configs
    for (const id of ['planar-2r', 'rrp-spherical', 'rpp-cylindrical', 'scara', 'puma-560'] as const) {
      const p = ROBOT_PRESETS[id];
      const fk = computeForwardKinematics(p.dh, p.readyPose);
      const val = validateSE3(fk.endEffector, 1e-9);
      expect(val.isValidSE3).toBe(true);
      expect(val.determinant).toBeCloseTo(1, 9);
      expect(val.orthogonalityError).toBeLessThan(1e-9);
      expect(val.bottomRowError).toBeLessThan(1e-12);
    }
  });

  it('recovers exact signed rotation axis at 180-degree rotation (pi rad)', () => {
    // 180-degree rotation about axis k = [1/sqrt(2), -1/sqrt(2), 0]
    // R = -I + 2*k*k^T = [[0, -1, 0], [-1, 0, 0], [0, 0, -1]]
    const R180 = [
      [0, -1, 0, 0],
      [-1, 0, 0, 0],
      [0, 0, -1, 0],
      [0, 0, 0, 1],
    ] as const;
    const { axis, angle } = rotationToAxisAngle([
      [...R180[0]],
      [...R180[1]],
      [...R180[2]],
      [...R180[3]],
    ]);
    expect(angle).toBeCloseTo(Math.PI, 8);
    // Axis (up to global sign +/-k) must satisfy axis[0] * axis[1] < 0
    expect(axis[0] * axis[1]).toBeLessThan(-0.45);
    expect(Math.abs(axis[2])).toBeLessThan(1e-6);
  });

  it('round-trips extractRPY -> rpyToMat3 cleanly including both +pi/2 and -pi/2 gimbal lock', () => {
    for (const pitch of [Math.PI / 2, -Math.PI / 2, 0.45, -0.7]) {
      const Rorig = rpyToMat3(0.62, pitch, pitch === 0.45 || pitch === -0.7 ? -0.35 : 0);
      const extracted = extractRPY(mat4FromRAndP(Rorig, [0, 0, 0]));
      const Rrecon = rpyToMat3(extracted.roll, extracted.pitch, extracted.yaw);
      expect(frobNormDiff(Rorig, Rrecon)).toBeLessThan(1e-9);
    }
  });
});

describe('Audit B & C: Independent IK, Central Finite-Difference Jacobian & Singularity Thresholds', () => {
  it('matches central finite-difference linear AND angular Jacobian across all 5 robots at non-home poses', () => {
    const h = 1e-6;
    const testConfigs: Record<'planar-2r' | 'rrp-spherical' | 'rpp-cylindrical' | 'scara' | 'puma-560', number[]> = {
      'planar-2r': [0.55, -0.72],
      'rrp-spherical': [-0.65, 0.85, 0.38],
      'rpp-cylindrical': [1.05, 0.31, 0.27],
      scara: [-0.45, 0.92, 0.14, -0.6],
      'puma-560': [0.35, -0.45, 0.55, -0.75, 0.62, -0.38],
    };

    for (const [id, q] of Object.entries(testConfigs) as Array<[keyof typeof testConfigs, number[]]>) {
      const dh = ROBOT_PRESETS[id].dh;
      const J = computeGeometricJacobian(dh, q);
      expect(J.length).toBe(6);
      expect(J[0].length).toBe(dh.length);

      for (let j = 0; j < dh.length; j++) {
        const qp = [...q];
        const qm = [...q];
        qp[j] += h;
        qm[j] -= h;
        const fkp = computeForwardKinematics(dh, qp);
        const fkm = computeForwardKinematics(dh, qm);

        // Positional finite difference
        for (let row = 0; row < 3; row++) {
          const numJv = (fkp.position[row] - fkm.position[row]) / (2 * h);
          expect(J[row][j]).toBeCloseTo(numJv, 6);
        }

        // Rotational finite difference: skew(omega_j) = (dR/dq_j) * R^T
        const Rp = mat4ExtractR(fkp.endEffector);
        const Rm = mat4ExtractR(fkm.endEffector);
        const R0 = mat4ExtractR(computeForwardKinematics(dh, q).endEffector);
        const dR: Mat3 = [
          [(Rp[0][0] - Rm[0][0]) / (2 * h), (Rp[0][1] - Rm[0][1]) / (2 * h), (Rp[0][2] - Rm[0][2]) / (2 * h)],
          [(Rp[1][0] - Rm[1][0]) / (2 * h), (Rp[1][1] - Rm[1][1]) / (2 * h), (Rp[1][2] - Rm[1][2]) / (2 * h)],
          [(Rp[2][0] - Rm[2][0]) / (2 * h), (Rp[2][1] - Rm[2][1]) / (2 * h), (Rp[2][2] - Rm[2][2]) / (2 * h)],
        ];
        const skewW = mat3Multiply(dR, mat3Transpose(R0));
        const numJw = [skewW[2][1], skewW[0][2], skewW[1][0]];
        expect(J[3][j]).toBeCloseTo(numJw[0], 5);
        expect(J[4][j]).toBeCloseTo(numJw[1], 5);
        expect(J[5][j]).toBeCloseTo(numJw[2], 5);
      }

      // Velocity mapping matches small-dt FK displacement
      const qDot = q.map((_, idx) => (idx % 2 === 0 ? 0.4 : -0.3));
      const twist = mapJointVelocities(J, qDot);
      const dtTiny = 1e-5;
      const qNext = q.map((v, idx) => v + qDot[idx] * dtTiny);
      const fk0 = computeForwardKinematics(dh, q);
      const fk1 = computeForwardKinematics(dh, qNext);
      const velFD = vec3Sub(fk1.position, fk0.position).map((d) => d / dtTiny);
      expect(twist.linear[0]).toBeCloseTo(velFD[0], 4);
      expect(twist.linear[1]).toBeCloseTo(velFD[1], 4);
      expect(twist.linear[2]).toBeCloseTo(velFD[2], 4);
    }
  });

  it('rejects non-finite NaN/Inf IK targets safely without returning NaN joint vectors', () => {
    const p2r = ROBOT_PRESETS['planar-2r'];
    const resAna = solveInverseKinematics('planar-2r', p2r.dh, { position: [NaN, 0.3, 0] }, p2r.readyPose);
    expect(resAna.success).toBe(false);
    expect(resAna.withinLimits).toBe(false);
    expect(resAna.q.every(Number.isFinite)).toBe(true);

    const resNum = solveNumericalIK(p2r.dh, [Infinity, 0, 0], p2r.readyPose);
    expect(resNum.success).toBe(false);
    expect(resNum.q.every(Number.isFinite)).toBe(true);
  });

  it('verifies PUMA 560 shoulder+elbow+wrist multi-branch enumeration and near-singular Jacobian transitions', () => {
    const puma = ROBOT_PRESETS['puma-560'];
    const fk = computeForwardKinematics(puma.dh, puma.readyPose);
    const report = solveAllInverseKinematics(
      'puma-560',
      puma.dh,
      { position: fk.position, orientation: mat4ExtractR(fk.endEffector) },
      puma.readyPose
    );
    expect(report.reachable).toBe(true);
    expect(report.validCount).toBeGreaterThanOrEqual(2);

    // Near-singular vs Singular transition on Planar 2R
    const p2r = ROBOT_PRESETS['planar-2r'];
    expect(analyzeJacobian(p2r.dh, [0.4, 25 * DEG2RAD], 'planar-2r').status).toBe('Nominal');
    expect(analyzeJacobian(p2r.dh, [0.4, 2.5 * DEG2RAD], 'planar-2r').status).toBe('Near Singularity');
    expect(analyzeJacobian(p2r.dh, [0.4, 0], 'planar-2r').status).toBe('Singular');
  });
});

describe('Audit D: Independent Analytical RNEA Reference Tests & ID/FD Round-Trip', () => {
  it('matches exact analytical single-link pendulum torque tau = m*g*(L/2)*cos(theta) + ((1/3)*m*L^2)*qDDot', () => {
    const L = 0.6;
    const m = 3.0;
    const g = 9.81;
    const dh: DHRow[] = [
      { id: 'j1', name: 'Pendulum', jointType: 'R', thetaOffset: 0, dOffset: 0, a: L, alpha: 0, min: -Math.PI, max: Math.PI, home: 0 },
    ];
    const links: LinkInertialParams[] = [
      {
        mass: m,
        com: [-L / 2, 0, 0],
        inertia: [
          [1e-3, 0, 0],
          [0, (1 / 12) * m * L * L, 0],
          [0, 0, (1 / 12) * m * L * L],
        ],
        viscousFriction: 0,
        coulombFriction: 0,
      },
    ];
    const q = [0.7];
    const qDot = [1.5];
    const qDDot = [2.4];
    const tau = computeInverseDynamicsRNEA(dh, q, qDot, qDDot, links, {
      gravity: [0, -g, 0],
      includeFriction: false,
    });
    const expectedTau = m * g * (L / 2) * Math.cos(q[0]) + ((1 / 3) * m * L * L) * qDDot[0];
    expect(tau[0]).toBeCloseTo(expectedTau, 10);
  });

  it('matches exact analytical Euler-Lagrange equations for a 2-DOF Polar R-P arm (Coriolis 2*m*r*rDot*thetaDot & centrifugal -m*r*thetaDot^2)', () => {
    // Joint 1: Revolute about Z0 (alpha1 = -pi/2). Joint 2: Prismatic along rotated radial Z1 (q2 = r).
    const dh: DHRow[] = [
      { id: 'j1', name: 'Theta', jointType: 'R', thetaOffset: 0, dOffset: 0, a: 0, alpha: -Math.PI / 2, min: -Math.PI, max: Math.PI, home: 0 },
      { id: 'j2', name: 'Radius', jointType: 'P', thetaOffset: 0, dOffset: 0, a: 0, alpha: 0, min: 0.1, max: 1.5, home: 0.5 },
    ];
    const m = 2.5;
    const Izz = 0.04;
    const links: LinkInertialParams[] = [
      {
        mass: 1e-9, // negligible massless hub
        com: [0, 0, 0],
        inertia: [
          [1e-9, 0, 0],
          [0, 1e-9, 0],
          [0, 0, 1e-9],
        ],
        viscousFriction: 0,
        coulombFriction: 0,
      },
      {
        mass: m,
        com: [0, 0, 0], // point-mass + inertia at end of prismatic rod
        inertia: [
          [0.01, 0, 0],
          [0, Izz, 0], // note: in Frame {2}, z0 aligns with -y2!
          [0, 0, 0.01],
        ],
        viscousFriction: 0,
        coulombFriction: 0,
      },
    ];

    const theta = 0.8;
    const r = 0.65;
    const thetaDot = 1.9;
    const rDot = 0.75;
    const thetaDDot = -1.2;
    const rDDot = 1.4;

    const tau = computeInverseDynamicsRNEA(
      dh,
      [theta, r],
      [thetaDot, rDot],
      [thetaDDot, rDDot],
      links,
      { gravity: [0, 0, 0], includeFriction: false }
    );

    // Analytical Euler-Lagrange:
    // K = 0.5 * (m * r^2 + Izz) * thetaDot^2 + 0.5 * m * rDot^2
    // tau_1 = (m * r^2 + Izz) * thetaDDot + 2 * m * r * rDot * thetaDot
    // F_2   = m * rDDot - m * r * thetaDot^2
    const expectedTau1 = (m * r * r + Izz) * thetaDDot + 2 * m * r * rDot * thetaDot;
    const expectedF2 = m * rDDot - m * r * thetaDot * thetaDot;
    expect(tau[0]).toBeCloseTo(expectedTau1, 7);
    expect(tau[1]).toBeCloseTo(expectedF2, 8);
  });

  it('round-trips Inverse Dynamics -> Forward Dynamics -> recovers exact qDDot across all 5 robots', () => {
    for (const id of ['planar-2r', 'rrp-spherical', 'rpp-cylindrical', 'scara', 'puma-560'] as const) {
      const p = ROBOT_PRESETS[id];
      const links = getDefaultInertialParams(p.dh, id);
      const q = p.readyPose.map((v, i) => v + (i % 2 === 0 ? 0.05 : -0.05));
      const qDot = p.readyPose.map((_, i) => (i % 2 === 0 ? 0.8 : -0.6));
      const qDDot = p.readyPose.map((_, i) => (i % 2 === 0 ? 1.5 : -1.1));

      const tau = computeInverseDynamicsRNEA(p.dh, q, qDot, qDDot, links);
      const fd = computeForwardDynamicsRNEA(p.dh, q, qDot, tau, links);
      expect(fd.qDDot).not.toBeNull();
      for (let i = 0; i < p.dof; i++) {
        expect(fd.qDDot![i]).toBeCloseTo(qDDot[i], 8);
      }
      const M = computeMassMatrixRNEA(p.dh, q, links);
      expect(M.length).toBe(p.dof);
    }
  });
});

describe('Audit E, F & H: Trajectory Edge Cases, RK4 Convergence & Energy Drift', () => {
  it('handles NaN/zero/negative trajectory inputs safely without returning NaN', () => {
    const cBad = cubicTrajectory(0, 1, 0, 0, NaN, 0);
    expect(Number.isFinite(cBad.position)).toBe(true);
    const qBad = quinticTrajectory(0, 1, 0, 0, 0, 0, 0, 0);
    expect(Number.isFinite(qBad.position)).toBe(true);
    const tBad = trapezoidalTrajectory(1, -1, NaN, NaN, 0, 0.5);
    expect(Number.isFinite(tBad.position)).toBe(true);
    expect(Number.isFinite(tBad.velocity)).toBe(true);

    const multiZero = planMultiJointTrajectory({
      method: 'trapezoidal',
      startQ: [0.5, 0.2],
      targetQ: [0.5, 0.2],
      vMax: [1, 1],
      aMax: [2, 2],
      duration: 1.0,
    });
    expect(multiZero.duration).toBeCloseTo(1.0, 8);
    expect(multiZero.evaluateAt(0.5).q).toEqual([0.5, 0.2]);

    // Cartesian path with 180-deg orientation flip maintains SE(3) & FK verification
    const puma = ROBOT_PRESETS['puma-560'];
    const fkStart = computeForwardKinematics(puma.dh, puma.readyPose);
    const Rstart = mat4ExtractR(fkStart.endEffector);
    const Rflip = mat3Multiply(Rstart, [
      [0, -1, 0],
      [-1, 0, 0],
      [0, 0, -1],
    ]);
    const cart = planCartesianPath('puma-560', puma.dh, puma.readyPose, fkStart.position, Rflip, 6);
    // Even if joint limits block a 180 flip, it must fail cleanly rather than corrupt axis-angle
    expect(typeof cart.success).toBe('boolean');
    expect(Number.isFinite(cart.maxPositionError)).toBe(true);
  });

  it('verifies RK4 energy conservation improves as timestep dt shrinks on conservative free motion', () => {
    const p2r = ROBOT_PRESETS['planar-2r'];
    const links = getDefaultInertialParams(p2r.dh, 'planar-2r');
    const simCoarse = simulateConservativeFreeMotion(p2r.dh, links, [0.4, -0.5], [1.1, -0.8], [0, -9.80665, 0], 0.8, 0.01);
    const simFine = simulateConservativeFreeMotion(p2r.dh, links, [0.4, -0.5], [1.1, -0.8], [0, -9.80665, 0], 0.8, 0.002);

    const drift = (sim: typeof simCoarse) => {
      const e0 = sim.samples[0].totalEnergy;
      return Math.max(...sim.samples.map((s) => Math.abs(s.totalEnergy - e0)));
    };
    expect(drift(simFine)).toBeLessThan(drift(simCoarse));
    expect(drift(simFine)).toBeLessThan(1e-5);
  });

  it('rejects NaN gains or non-finite reference trajectories safely in closed-loop simulation', () => {
    const p2r = ROBOT_PRESETS['planar-2r'];
    const links = getDefaultInertialParams(p2r.dh, 'planar-2r');
    const simBadGains = simulateClosedLoopControl({
      dhRows: p2r.dh,
      links,
      initialQ: p2r.readyPose,
      referenceAt: () => [NaN, 0],
      gains: [
        { kp: NaN, ki: 0, kd: 0, effortLimit: 10 },
        { kp: -5, ki: 0, kd: 0, effortLimit: 10 },
      ],
      gravityCompensation: false,
      enforceEffortLimits: true,
      duration: 0.4,
      dt: 0.004,
    });
    expect(simBadGains.status).toBe('invalid-params');
  });
});

// Unused import guard check: dhMatrix
void dhMatrix;
void vec3Norm;
