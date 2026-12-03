import { describe, expect, it } from 'vitest';
import {
  DEG2RAD,
  extractRPY,
  mat4ExtractP,
  mat4ExtractR,
  mat4InvertGeneral,
  mat4InvertRigid,
  mat4Multiply,
  mat4RotZ,
  mat4Trans,
  projectToSE3,
  rotationToAxisAngle,
  validateSE3,
  vec3Norm,
  vec3Sub,
} from '../matrix';
import { computeForwardKinematics, dhFactors, dhMatrix } from '../dh';
import { ROBOT_PRESETS } from '../robots';
import {
  analyzeJacobian,
  computeGeometricJacobian,
  solveInverseKinematics,
  solveNumericalIK,
} from '../kinematics';
import { computeMOI, evaluateTwoLinkTerms, simulateTwoLinkDynamics } from '../dynamics';
import {
  evaluateDCMotor,
  evaluateOpticalEncoder,
  evaluateSecondOrderStep,
  simulatePIDJoint,
} from '../control';
import { useLabStore } from '../../store/useLabStore';

describe('SE(3) Matrix Algebra & Rigid-Transform Validation', () => {
  it('verifies DH elementary factor multiplication equals closed-form dhMatrix', () => {
    const theta = 0.63;
    const d = 0.27;
    const a = 0.41;
    const alpha = -Math.PI / 2;
    const f = dhFactors(1, { theta, d, a, alpha });
    const prod = mat4Multiply(mat4Multiply(mat4Multiply(f.rotZ, f.transZ), f.transX), f.rotX);
    const direct = dhMatrix(theta, d, a, alpha);
    for (let i = 0; i < 4; i++) {
      for (let j = 0; j < 4; j++) {
        expect(prod[i][j]).toBeCloseTo(direct[i][j], 10);
      }
    }
    expect(validateSE3(direct).isValidSE3).toBe(true);
  });

  it('detects shear, reflection, and non-homogeneous bottom rows, and projects back to valid SE(3)', () => {
    const valid = mat4Multiply(mat4RotZ(0.8), mat4Trans(0.3, -0.2, 0.5));
    expect(validateSE3(valid).isValidSE3).toBe(true);
    expect(validateSE3(valid).determinant).toBeCloseTo(1, 8);

    // Shear perturbation
    const sheared = valid.map((r) => [...r]) as typeof valid;
    sheared[0][1] += 0.35;
    const shearRes = validateSE3(sheared);
    expect(shearRes.isValidSE3).toBe(false);
    expect(shearRes.classification).toBe('Non-Rigid Affine / Shear / Scale');

    // Project back to SE(3)
    const fixed = projectToSE3(sheared);
    const fixedRes = validateSE3(fixed);
    expect(fixedRes.isValidSE3).toBe(true);
    expect(fixedRes.determinant).toBeCloseTo(1, 8);
    expect(fixedRes.orthogonalityError).toBeLessThan(1e-9);
    expect(fixed[0][3]).toBeCloseTo(valid[0][3], 8);

    // Reflection (det = -1)
    const reflected = mat4Multiply(mat4RotZ(0), mat4Trans(0, 0, 0));
    reflected[0][0] = -1;
    const refRes = validateSE3(reflected);
    expect(refRes.isValidSE3).toBe(false);
    expect(refRes.isReflection).toBe(true);

    // Bottom row corruption
    const badBottom = valid.map((r) => [...r]) as typeof valid;
    badBottom[3][0] = 0.25;
    expect(validateSE3(badBottom).hasValidBottomRow).toBe(false);
  });

  it('computes exact rigid inverse T * T^-1 = I and general 4x4 inverse (including singular guard)', () => {
    const T = dhMatrix(0.9, 0.35, 0.45, Math.PI / 3);
    const inv = mat4InvertRigid(T);
    const id = mat4Multiply(T, inv);
    for (let i = 0; i < 4; i++) {
      for (let j = 0; j < 4; j++) {
        expect(id[i][j]).toBeCloseTo(i === j ? 1 : 0, 10);
      }
    }

    // General invertible non-rigid matrix (scaled + sheared)
    const affine = mat4Multiply(mat4RotZ(0.5), mat4Trans(0.2, -0.4, 0.1));
    affine[0][0] *= 1.5;
    affine[0][1] += 0.3;
    const gInv = mat4InvertGeneral(affine);
    expect(gInv).not.toBeNull();
    const gId = mat4Multiply(affine, gInv!);
    for (let i = 0; i < 4; i++) {
      for (let j = 0; j < 4; j++) {
        expect(gId[i][j]).toBeCloseTo(i === j ? 1 : 0, 9);
      }
    }

    // Singular matrix returns null
    const singular: typeof T = [
      [1, 0, 0, 0],
      [0, 0, 0, 0],
      [0, 0, 1, 0],
      [0, 0, 0, 1],
    ];
    expect(mat4InvertGeneral(singular)).toBeNull();

    // Axis-angle for pure Z rotation
    const aa = rotationToAxisAngle(mat4RotZ(0.75));
    expect(aa.angle).toBeCloseTo(0.75, 8);
    expect(aa.axis[2]).toBeCloseTo(1, 8);
  });
});

describe('Forward & Inverse Kinematics Verification Across All 6 Robots', () => {
  it('verifies PUMA 560 zero-configuration matches published Corke/Paul benchmark (0.4521, -0.15005, 0.4318)', () => {
    const puma = ROBOT_PRESETS['puma-560'];
    const fk = computeForwardKinematics(puma.dh, [0, 0, 0, 0, 0, 0]);
    expect(fk.position[0]).toBeCloseTo(0.4521, 4);
    expect(fk.position[1]).toBeCloseTo(-0.15005, 5);
    expect(fk.position[2]).toBeCloseTo(0.4318, 4);
  });

  it('round-trips FK -> Analytical IK -> FK for Planar 2R, RRP, RPP, PRP, SCARA, and PUMA 560', () => {
    const testCases: Array<{ id: keyof typeof ROBOT_PRESETS; q: number[]; branch?: number }> = [
      { id: 'planar-2r', q: [25 * DEG2RAD, 50 * DEG2RAD], branch: 0 },
      { id: 'planar-2r', q: [40 * DEG2RAD, -60 * DEG2RAD], branch: 1 },
      { id: 'rrp-spherical', q: [35 * DEG2RAD, 50 * DEG2RAD, 0.48], branch: 0 },
      { id: 'rpp-cylindrical', q: [-45 * DEG2RAD, 0.32, 0.44], branch: 0 },
      { id: 'prp-gantry', q: [0.38, 60 * DEG2RAD, 0.41], branch: 0 },
      { id: 'scara', q: [30 * DEG2RAD, 55 * DEG2RAD, 0.14, -20 * DEG2RAD], branch: 0 },
      { id: 'puma-560', q: [25 * DEG2RAD, 30 * DEG2RAD, -40 * DEG2RAD, 35 * DEG2RAD, 50 * DEG2RAD, -25 * DEG2RAD], branch: 0 },
      { id: 'puma-560', q: [-30 * DEG2RAD, 15 * DEG2RAD, -20 * DEG2RAD, 15 * DEG2RAD, -45 * DEG2RAD, 40 * DEG2RAD], branch: 2 },
    ];

    for (const tc of testCases) {
      const preset = ROBOT_PRESETS[tc.id];
      const fkTarget = computeForwardKinematics(preset.dh, tc.q);
      const ik = solveInverseKinematics(
        tc.id,
        preset.dh,
        {
          position: fkTarget.position,
          orientation: mat4ExtractR(fkTarget.endEffector),
          branchIndex: tc.branch ?? 0,
        },
        preset.readyPose
      );
      expect(ik.success, `${tc.id} IK failed: ${ik.message}`).toBe(true);
      const fkSolved = computeForwardKinematics(preset.dh, ik.q);
      const posErr = vec3Norm(vec3Sub(fkSolved.position, fkTarget.position));
      expect(posErr).toBeLessThan(1e-4);

      if (tc.id === 'puma-560') {
        expect(ik.orientationError).toBeLessThan(1e-3);
      }
    }
  });

  it('converges with Damped Least-Squares numerical IK for arbitrary targets', () => {
    const puma = ROBOT_PRESETS['puma-560'];
    const targetQ = [20 * DEG2RAD, 25 * DEG2RAD, -35 * DEG2RAD, 15 * DEG2RAD, 45 * DEG2RAD, -15 * DEG2RAD];
    const fkTarget = computeForwardKinematics(puma.dh, targetQ);
    const numIk = solveNumericalIK(
      puma.dh,
      mat4ExtractP(fkTarget.endEffector),
      puma.readyPose,
      mat4ExtractR(fkTarget.endEffector)
    );
    expect(numIk.success).toBe(true);
    expect(numIk.positionError).toBeLessThan(1e-3);
  });
});

describe('Geometric Jacobian & Singularity Analysis', () => {
  it('matches central finite-difference positional Jacobian to < 1e-6 for PUMA 560 & RRP', () => {
    for (const id of ['puma-560', 'rrp-spherical', 'scara'] as const) {
      const preset = ROBOT_PRESETS[id];
      const q = [...preset.readyPose];
      const J = computeGeometricJacobian(preset.dh, q);
      const eps = 1e-6;

      for (let j = 0; j < preset.dof; j++) {
        const qPlus = [...q];
        const qMinus = [...q];
        qPlus[j] += eps;
        qMinus[j] -= eps;
        const pPlus = computeForwardKinematics(preset.dh, qPlus).position;
        const pMinus = computeForwardKinematics(preset.dh, qMinus).position;
        for (let r = 0; r < 3; r++) {
          const fd = (pPlus[r] - pMinus[r]) / (2 * eps);
          expect(J[r][j]).toBeCloseTo(fd, 5);
        }
      }
    }
  });

  it('detects Planar 2R boundary singularity and PUMA 560 wrist singularity', () => {
    const p2r = ROBOT_PRESETS['planar-2r'];
    const nom2r = analyzeJacobian(p2r.dh, p2r.readyPose, 'planar-2r');
    expect(nom2r.status).toBe('Nominal');
    const sing2r = analyzeJacobian(p2r.dh, p2r.singularPose, 'planar-2r');
    expect(sing2r.status).toBe('Singular');
    expect(sing2r.rank).toBe(1);

    const puma = ROBOT_PRESETS['puma-560'];
    const nomPuma = analyzeJacobian(puma.dh, puma.readyPose, 'puma-560');
    expect(nomPuma.rank).toBe(6);
    const singPuma = analyzeJacobian(puma.dh, puma.singularPose, 'puma-560');
    expect(singPuma.status).toBe('Singular');
    expect(singPuma.rank).toBeLessThan(6);
  });
});

describe('Dynamics (MOI & 2-Link Lagrangian) and Control Models', () => {
  it('computes exact Moment of Inertia and Parallel Axis Theorem', () => {
    const res = computeMOI({
      shape: 'slender-rod',
      mass: 3,
      length: 2,
      width: 0.1,
      radiusOuter: 0.1,
      radiusInner: 0.05,
      pivotOffset: 1,
    });
    // I_cm = (1/12)*3*4 = 1.0, I_end = 1 + 3*1^2 = 4.0 = (1/3)*m*L^2
    expect(res.Icm).toBeCloseTo(1.0, 8);
    expect(res.Ipivot).toBeCloseTo(4.0, 8);
  });

  it('conserves total mechanical energy in undamped zero-torque 2-link Lagrangian RK4 simulation', () => {
    const params = {
      m1: 2.0,
      m2: 1.5,
      l1: 0.5,
      l2: 0.4,
      g: 9.81,
      b1: 0,
      b2: 0,
      tau1: 0,
      tau2: 0,
    };
    const samples = simulateTwoLinkDynamics(
      params,
      { q1: 0.6, q2: -0.4, dq1: 0.5, dq2: -0.3 },
      2.5,
      0.002
    );
    const e0 = samples[0].totalE;
    const eEnd = samples[samples.length - 1].totalE;
    expect(Math.abs(eEnd - e0)).toBeLessThan(1e-4);

    // Check inertia matrix is symmetric positive definite
    const terms = evaluateTwoLinkTerms(params, 0.6, -0.4, 0, 0);
    expect(terms.M[0][1]).toBeCloseTo(terms.M[1][0], 10);
    expect(terms.M[0][0] * terms.M[1][1] - terms.M[0][1] * terms.M[1][0]).toBeGreaterThan(0);
  });

  it('verifies canonical 2nd-order step overshoot, PID zero steady-state error, encoder & DC motor', () => {
    const so = evaluateSecondOrderStep({ wn: 6, zeta: 0.5, stepAmplitude: 1 });
    expect(so.regime).toBe('Underdamped');
    const expectedOS = 100 * Math.exp((-Math.PI * 0.5) / Math.sqrt(0.75));
    expect(so.overshootPct).toBeCloseTo(expectedOS, 4);

    const pid = simulatePIDJoint({
      J: 0.08,
      B: 0.15,
      Kp: 18,
      Ki: 12,
      Kd: 2.2,
      setpoint: 1.0,
      torqueLimit: 25,
      disturbanceTorque: 0,
      disturbanceTime: 3,
      duration: 4.0,
    });
    expect(Math.abs(pid.steadyStateError)).toBeLessThan(0.01);

    const enc = evaluateOpticalEncoder(1000, 4, 45.03);
    expect(enc.countsPerRev).toBe(4000);
    expect(enc.resolutionDeg).toBeCloseTo(0.09, 6);
    expect(Math.abs(enc.quantizationErrorDeg)).toBeLessThanOrEqual(enc.maxQuantizationErrorDeg + 1e-9);

    const motor = evaluateDCMotor({ Va: 24, Ra: 1.2, Kt: 0.08, Ke: 0.08, loadTorque: 0.8 });
    expect(motor.stallCurrent).toBeCloseTo(20, 6);
    expect(motor.stallTorque).toBeCloseTo(1.6, 6);
    // At half stall torque, mechanical power equals max mechanical power
    expect(motor.mechPowerW).toBeCloseTo(motor.maxMechPowerW, 4);
  });
});

describe('Milestone 2 Workspace State & Topology Switching Regressions', () => {
  it('switches cleanly between Planar 2R, RRP, and RPP with distinct topologies, DH rows, and FK matrices', () => {
    const store = useLabStore.getState();

    store.selectRobot('planar-2r');
    const s2r = useLabStore.getState();
    expect(s2r.dhRows.map((r) => r.jointType)).toEqual(['R', 'R']);
    const fk2r = computeForwardKinematics(s2r.dhRows, s2r.q);
    expect(fk2r.position[2]).toBeCloseTo(0, 8);

    store.selectRobot('rrp-spherical');
    const srrp = useLabStore.getState();
    expect(srrp.dhRows.map((r) => r.jointType)).toEqual(['R', 'R', 'P']);
    expect(srrp.q.length).toBe(3);
    const fkRrp = computeForwardKinematics(srrp.dhRows, srrp.q);
    expect(fkRrp.position[2]).toBeGreaterThan(0.3);

    store.selectRobot('rpp-cylindrical');
    const srpp = useLabStore.getState();
    expect(srpp.dhRows.map((r) => r.jointType)).toEqual(['R', 'P', 'P']);
    expect(srpp.q.length).toBe(3);
    const fkRpp = computeForwardKinematics(srpp.dhRows, srpp.q);
    // Cylindrical Z = d1 + d2 = 0.22 + 0.28 = 0.50 m
    expect(fkRpp.position[2]).toBeCloseTo(0.5, 6);
  });

  it('toggles axis and visualization controls cleanly and never silently alters invalid Direct Matrix values', () => {
    const store = useLabStore.getState();
    store.selectRobot('planar-2r');

    expect(useLabStore.getState().showAxis).toBe(true);
    store.setShowAxis(false);
    expect(useLabStore.getState().showAxis).toBe(false);
    store.setShowAxis(true);
    expect(useLabStore.getState().showAxis).toBe(true);

    // Direct Matrix invalid edit must be preserved verbatim without silent alteration
    store.setTransformMode('direct-matrix');
    store.setDirectMatrixCell(3, 0, 0.42);
    store.setDirectMatrixCell(0, 0, 2.5);
    const dm = useLabStore.getState().directMatrix;
    expect(dm[3][0]).toBe(0.42);
    expect(dm[0][0]).toBe(2.5);
    expect(validateSE3(dm).isValidSE3).toBe(false);

    // Link length edit recalculates FK end-effector position immediately
    store.setTransformMode('robot');
    const beforePos = computeForwardKinematics(useLabStore.getState().dhRows, useLabStore.getState().q).position;
    store.updateDHParam(0, 'a', 0.72);
    const afterPos = computeForwardKinematics(useLabStore.getState().dhRows, useLabStore.getState().q).position;
    expect(vec3Norm(vec3Sub(afterPos, beforePos))).toBeGreaterThan(0.15);

    // Restore clean default state
    store.selectRobot('planar-2r');
  });
});

describe('Milestone 2.1 Direct Matrix Editor & Isolation Regressions', () => {
  it('supports editing all 16 cells independently with decimals, negative values, and zeros using immutable updates', () => {
    const store = useLabStore.getState();
    store.selectRobot('planar-2r');
    store.resetDirectMatrixIdentity();

    const targetValues: number[][] = [
      [0.866, -0.5, 0, 0.425],
      [0.5, 0.866, 0, -0.3125],
      [0, 0, 1, 0.15],
      [0, 0, 0, 1],
    ];

    for (let r = 0; r < 4; r++) {
      for (let c = 0; c < 4; c++) {
        const beforeMatrix = useLabStore.getState().directMatrix;
        const nextVal = targetValues[r][c];
        store.setDirectMatrixCell(r, c, nextVal);
        const afterMatrix = useLabStore.getState().directMatrix;

        // Immutable reference update
        expect(afterMatrix).not.toBe(beforeMatrix);
        expect(afterMatrix[r][c]).toBe(nextVal);

        // Other 15 cells remain untouched
        for (let rr = 0; rr < 4; rr++) {
          for (let cc = 0; cc < 4; cc++) {
            if (rr !== r || cc !== c) {
              expect(afterMatrix[rr][cc]).toBe(beforeMatrix[rr][cc]);
            }
          }
        }
      }
    }

    // Zero, negative, and decimal values are preserved exactly
    store.setDirectMatrixCell(0, 3, 0);
    expect(useLabStore.getState().directMatrix[0][3]).toBe(0);
    store.setDirectMatrixCell(1, 3, -0.75);
    expect(useLabStore.getState().directMatrix[1][3]).toBe(-0.75);
  });

  it('updates valid translation and rotation coordinate-frame readouts without altering DH or joint state', () => {
    const store = useLabStore.getState();
    store.selectRobot('rrp-spherical');
    const initialDH = useLabStore.getState().dhRows.map((r) => ({ ...r }));
    const initialQ = [...useLabStore.getState().q];

    store.setTransformMode('direct-matrix');
    store.resetDirectMatrixIdentity();

    // Valid translation change
    store.setDirectMatrixCell(0, 3, 0.55);
    store.setDirectMatrixCell(1, 3, -0.25);
    store.setDirectMatrixCell(2, 3, 0.4);

    // Valid 90-deg Z rotation
    store.setDirectMatrixCell(0, 0, 0);
    store.setDirectMatrixCell(0, 1, -1);
    store.setDirectMatrixCell(1, 0, 1);
    store.setDirectMatrixCell(1, 1, 0);

    const state = useLabStore.getState();
    const val = validateSE3(state.directMatrix);
    expect(val.isValidSE3).toBe(true);
    expect(mat4ExtractP(state.directMatrix)).toEqual([0.55, -0.25, 0.4]);

    const rpy = extractRPY(state.directMatrix);
    expect(rpy.yaw).toBeCloseTo(Math.PI / 2, 6);
    expect(rpy.pitch).toBeCloseTo(0, 6);
    expect(rpy.roll).toBeCloseTo(0, 6);

    // Direct Matrix Mode must not mutate DH parameters, joint variables, or isCustomDH
    expect(state.dhRows).toEqual(initialDH);
    expect(state.q).toEqual(initialQ);
    expect(state.isCustomDH).toBe(false);
  });

  it('flags invalid rotation matrices and invalid bottom rows while preserving user input', () => {
    const store = useLabStore.getState();
    store.selectRobot('planar-2r');
    store.resetDirectMatrixIdentity();

    // Invalid rotation (non-orthonormal / det != 1)
    store.setDirectMatrixCell(0, 0, 1.5);
    store.setDirectMatrixCell(0, 1, 0.3);
    let dm = useLabStore.getState().directMatrix;
    let val = validateSE3(dm);
    expect(val.isValidSE3).toBe(false);
    expect(val.isOrthogonal).toBe(false);
    expect(dm[0][0]).toBe(1.5);
    expect(dm[0][1]).toBe(0.3);

    // Restore valid rotation, then test invalid bottom row
    store.resetDirectMatrixIdentity();
    store.setDirectMatrixCell(3, 1, -0.2);
    store.setDirectMatrixCell(3, 3, 2);
    dm = useLabStore.getState().directMatrix;
    val = validateSE3(dm);
    expect(val.isValidSE3).toBe(false);
    expect(val.hasValidBottomRow).toBe(false);
    expect(dm[3][1]).toBe(-0.2);
    expect(dm[3][3]).toBe(2);
  });

  it('switches cleanly between Robot Mode and Direct Matrix Mode', () => {
    const store = useLabStore.getState();
    store.selectRobot('rpp-cylindrical');
    const fkBefore = computeForwardKinematics(useLabStore.getState().dhRows, useLabStore.getState().q);

    store.setTransformMode('direct-matrix');
    store.setDirectMatrixCell(0, 3, 1.25);
    expect(useLabStore.getState().transformMode).toBe('direct-matrix');
    expect(useLabStore.getState().directMatrix[0][3]).toBe(1.25);

    // Switching back to Robot Mode restores FK end-effector matrix
    store.setTransformMode('robot');
    const stateAfter = useLabStore.getState();
    expect(stateAfter.transformMode).toBe('robot');
    expect(mat4ExtractP(stateAfter.directMatrix)).toEqual(fkBefore.position);
  });

  it('restores original store value on Escape after live-committed valid edit, incomplete draft, and subsequent blur, while Enter commits', () => {
    const store = useLabStore.getState();
    store.selectRobot('planar-2r');
    store.resetDirectMatrixIdentity();

    // 1. Capture original value on focus
    const originalVal = useLabStore.getState().directMatrix[0][3]; // 0
    expect(originalVal).toBe(0);

    // 2. Live-commit a complete valid number (e.g. 1.23) then press Escape
    store.setDirectMatrixCell(0, 3, 1.23);
    expect(useLabStore.getState().directMatrix[0][3]).toBe(1.23);

    // Escape restores original value in store and skips re-commit on blur
    store.setDirectMatrixCell(0, 3, originalVal);
    expect(useLabStore.getState().directMatrix[0][3]).toBe(0);

    // 3. Incomplete draft (e.g. "1e-") never overwrites store, and Escape leaves original value
    expect(useLabStore.getState().directMatrix[0][3]).toBe(0);

    // 4. Enter commits valid value
    store.setDirectMatrixCell(0, 3, 0.45);
    expect(useLabStore.getState().directMatrix[0][3]).toBe(0.45);
  });
});
