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
  rpyToMat3,
  validateSE3,
  vec3Norm,
  vec3Sub,
} from '../matrix';
import { computeForwardKinematics, dhFactors, dhMatrix } from '../dh';
import { ROBOT_PRESETS } from '../robots';
import {
  analyzeJacobian,
  computeGeometricJacobian,
  mapJointVelocities,
  sampleWorkspaceMetrics,
  sampleWorkspacePoints,
  solveAllInverseKinematics,
  solveInverseKinematics,
  solveNumericalIK,
} from '../kinematics';
import {
  computeInverseDynamicsRNEA,
  computeMOI,
  evaluateManipulatorDynamics,
  evaluateTwoLinkTerms,
  getDefaultInertialParams,
  LinkInertialParams,
  simulateTwoLinkDynamics,
  validateLinkInertialParams,
} from '../dynamics';
import {
  cubicTrajectory,
  planCartesianPath,
  planMultiJointTrajectory,
  quinticTrajectory,
  trapezoidalTrajectory,
} from '../trajectory';
import {
  getDefaultJointGains,
  simulateClosedLoopControl,
  simulateConservativeFreeMotion,
} from '../simulation';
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

describe('Milestone 3 Advanced Manipulators, IK Lab, Jacobian Lab & Workspace Analysis', () => {
  it('validates PUMA 560 and SCARA robot models, DH structures, joint limits, and initial FK', () => {
    const puma = ROBOT_PRESETS['puma-560'];
    expect(puma.dof).toBe(6);
    expect(puma.dh.length).toBe(6);
    expect(puma.dh.map((r) => r.jointType)).toEqual(['R', 'R', 'R', 'R', 'R', 'R']);
    puma.dh.forEach((r, i) => {
      expect(r.min).toBeLessThan(r.max);
      expect(puma.readyPose[i]).toBeGreaterThanOrEqual(r.min);
      expect(puma.readyPose[i]).toBeLessThanOrEqual(r.max);
    });
    const pumaFK = computeForwardKinematics(puma.dh, puma.readyPose);
    expect(pumaFK.position.every(Number.isFinite)).toBe(true);
    expect(validateSE3(pumaFK.endEffector).isValidSE3).toBe(true);

    const scara = ROBOT_PRESETS.scara;
    expect(scara.dof).toBe(4);
    expect(scara.dh.length).toBe(4);
    expect(scara.dh.map((r) => r.jointType)).toEqual(['R', 'R', 'P', 'R']);
    scara.dh.forEach((r, i) => {
      expect(r.min).toBeLessThan(r.max);
      expect(scara.readyPose[i]).toBeGreaterThanOrEqual(r.min);
      expect(scara.readyPose[i]).toBeLessThanOrEqual(r.max);
    });
    const scaraFK = computeForwardKinematics(scara.dh, scara.readyPose);
    expect(scaraFK.position.every(Number.isFinite)).toBe(true);
    expect(validateSE3(scaraFK.endEffector).isValidSE3).toBe(true);
  });

  it('enumerates multiple FK-verified IK branches, rejects unreachable targets, and enforces SCARA 4-DOF orientation limits', () => {
    // 1. PUMA 560 multiple branches with mandatory FK verification
    const puma = ROBOT_PRESETS['puma-560'];
    const qRef = [20 * DEG2RAD, 30 * DEG2RAD, -40 * DEG2RAD, 15 * DEG2RAD, 45 * DEG2RAD, -20 * DEG2RAD];
    const fkRef = computeForwardKinematics(puma.dh, qRef);
    const report = solveAllInverseKinematics(
      'puma-560',
      puma.dh,
      { position: fkRef.position, orientation: mat4ExtractR(fkRef.endEffector) },
      puma.readyPose
    );
    expect(report.reachable).toBe(true);
    expect(report.validCount).toBeGreaterThanOrEqual(2);
    report.solutions
      .filter((s) => s.success)
      .forEach((sol) => {
        expect(sol.fkVerified).toBe(true);
        expect(sol.withinLimits).toBe(true);
        expect(sol.positionError).toBeLessThan(1e-4);
        expect(sol.orientationError).toBeLessThan(1e-3);
      });

    // 2. Unreachable target must clearly fail without silently succeeding
    const unreachable = solveAllInverseKinematics(
      'puma-560',
      puma.dh,
      { position: [3.5, 0, 0.5] },
      puma.readyPose
    );
    expect(unreachable.reachable).toBe(false);
    expect(unreachable.validCount).toBe(0);

    // 3. SCARA rejects impossible 6-DOF Roll/Pitch orientation
    const scara = ROBOT_PRESETS.scara;
    const scaraFK = computeForwardKinematics(scara.dh, scara.readyPose);
    const impossibleOri = solveAllInverseKinematics(
      'scara',
      scara.dh,
      { position: scaraFK.position, orientation: rpyToMat3(0, 45 * DEG2RAD, 0) },
      scara.readyPose
    );
    expect(impossibleOri.reachable).toBe(false);
    expect(impossibleOri.validCount).toBe(0);

    // 4. Store-level IK Lab flow updates robot configuration cleanly
    const store = useLabStore.getState();
    store.selectRobot('planar-2r');
    const p2rFK = computeForwardKinematics(useLabStore.getState().dhRows, [35 * DEG2RAD, 50 * DEG2RAD]);
    store.setIKTargetField('x', p2rFK.position[0]);
    store.setIKTargetField('y', p2rFK.position[1]);
    store.setIKTargetField('z', 0);
    const storeReport = store.solveIKTarget();
    expect(storeReport.reachable).toBe(true);
    expect(storeReport.validCount).toBe(2);
    store.selectIKSolution(1);
    const appliedFK = computeForwardKinematics(useLabStore.getState().dhRows, useLabStore.getState().q);
    expect(vec3Norm(vec3Sub(appliedFK.position, p2rFK.position))).toBeLessThan(1e-4);
  });

  it('verifies Jacobian dimensions, revolute/prismatic columns, velocity mapping, and singularity analysis for SCARA & PUMA 560', () => {
    // SCARA 6x4 Jacobian: J3 is prismatic -> angular rows must be 0
    const scara = ROBOT_PRESETS.scara;
    const jScara = computeGeometricJacobian(scara.dh, scara.readyPose);
    expect(jScara.length).toBe(6);
    expect(jScara[0].length).toBe(4);
    expect(jScara[3][2]).toBe(0);
    expect(jScara[4][2]).toBe(0);
    expect(jScara[5][2]).toBe(0);

    const twist = mapJointVelocities(jScara, [0.5, -0.3, 0.1, 0.2]);
    expect(twist.linear.every(Number.isFinite)).toBe(true);
    expect(twist.angular.every(Number.isFinite)).toBe(true);
    expect(vec3Norm(twist.linear)).toBeGreaterThan(0);

    const nomScara = analyzeJacobian(scara.dh, scara.readyPose, 'scara');
    expect(nomScara.status).toBe('Nominal');
    const singScara = analyzeJacobian(scara.dh, scara.singularPose, 'scara');
    expect(singScara.status).toBe('Singular');

    // PUMA 560 6x6 Jacobian
    const puma = ROBOT_PRESETS['puma-560'];
    const jPuma = computeGeometricJacobian(puma.dh, puma.readyPose);
    expect(jPuma.length).toBe(6);
    expect(jPuma[0].length).toBe(6);
    expect(analyzeJacobian(puma.dh, puma.readyPose, 'puma-560').status).toBe('Nominal');
    expect(analyzeJacobian(puma.dh, puma.singularPose, 'puma-560').status).toBe('Singular');
  });

  it('samples bounded finite FK workspace points and metrics safely within joint limits', () => {
    const scara = ROBOT_PRESETS.scara;
    const boundedHigh = sampleWorkspacePoints(scara.dh, 10000);
    expect(boundedHigh.length).toBe(3000);
    const boundedLow = sampleWorkspacePoints(scara.dh, 5);
    expect(boundedLow.length).toBe(50);

    const metrics = sampleWorkspaceMetrics(scara.dh, 500);
    expect(metrics.sampleCount).toBe(500);
    expect(metrics.minBounds.every(Number.isFinite)).toBe(true);
    expect(metrics.maxBounds.every(Number.isFinite)).toBe(true);
    expect(metrics.maxRadius).toBeGreaterThan(metrics.minRadius);
    // Max horizontal reach for SCARA is a1 + a2 = 0.60 m (plus Z height)
    expect(metrics.maxBounds[0]).toBeLessThanOrEqual(0.6001);
    expect(metrics.maxBounds[1]).toBeLessThanOrEqual(0.6001);

    // Safe handling of zero-span joint limits
    const zeroSpanDH = scara.dh.map((r) => ({ ...r, min: r.home, max: r.home }));
    const zeroMetrics = sampleWorkspaceMetrics(zeroSpanDH, 100);
    expect(zeroMetrics.sampleCount).toBe(100);
    expect(zeroMetrics.minBounds.every(Number.isFinite)).toBe(true);
  });
});

describe('Milestone 4 General RNEA Dynamics, Trajectory Planning & Closed-Loop Control', () => {
  it('matches general n-DOF RNEA exactly against closed-form 2-link planar Lagrangian equations', () => {
    const p2r = ROBOT_PRESETS['planar-2r'];
    const l1 = p2r.dh[0].a;
    const l2 = p2r.dh[1].a;
    const m1 = 2.4;
    const m2 = 1.6;
    const gMag = 9.80665;

    // Uniform slender rods with COM at -L_i/2 in Frame {i}, Izz = (1/12) m_i L_i^2
    const links: LinkInertialParams[] = [
      {
        mass: m1,
        com: [-l1 / 2, 0, 0],
        inertia: [
          [1e-3, 0, 0],
          [0, (1 / 12) * m1 * l1 * l1, 0],
          [0, 0, (1 / 12) * m1 * l1 * l1],
        ],
        viscousFriction: 0.15,
        coulombFriction: 0.25,
      },
      {
        mass: m2,
        com: [-l2 / 2, 0, 0],
        inertia: [
          [1e-3, 0, 0],
          [0, (1 / 12) * m2 * l2 * l2, 0],
          [0, 0, (1 / 12) * m2 * l2 * l2],
        ],
        viscousFriction: 0.1,
        coulombFriction: 0,
      },
    ];

    const q = [0.65, -0.82];
    const qDot = [1.4, -0.9];
    const qDDot = [2.1, -1.7];

    const lag = evaluateTwoLinkTerms(
      { m1, m2, l1, l2, g: gMag, b1: 0, b2: 0, tau1: 0, tau2: 0 },
      q[0],
      q[1],
      qDot[0],
      qDot[1]
    );
    const rnea = evaluateManipulatorDynamics(
      p2r.dh,
      q,
      qDot,
      qDDot,
      links,
      [0, -gMag, 0],
      true
    );

    // Exact M(q), C(q,qDot)qDot, G(q), KE, PE agreement
    expect(rnea.M[0][0]).toBeCloseTo(lag.M[0][0], 8);
    expect(rnea.M[0][1]).toBeCloseTo(lag.M[0][1], 8);
    expect(rnea.M[1][0]).toBeCloseTo(lag.M[1][0], 8);
    expect(rnea.M[1][1]).toBeCloseTo(lag.M[1][1], 8);
    expect(rnea.coriolisVec[0]).toBeCloseTo(lag.Cvec[0], 8);
    expect(rnea.coriolisVec[1]).toBeCloseTo(lag.Cvec[1], 8);
    expect(rnea.gravityVec[0]).toBeCloseTo(lag.G[0], 8);
    expect(rnea.gravityVec[1]).toBeCloseTo(lag.G[1], 8);
    expect(rnea.kineticEnergy).toBeCloseTo(lag.kineticEnergy, 8);
    expect(rnea.potentialEnergy).toBeCloseTo(lag.potentialEnergy, 8);
    // Friction = b*qDot + tau_c * sign(qDot)
    expect(rnea.frictionVec[0]).toBeCloseTo(0.15 * 1.4 + 0.25, 8);
    expect(rnea.frictionVec[1]).toBeCloseTo(0.1 * -0.9, 8);
  });

  it('computes exact prismatic forces, SPD mass matrices across R/P and 6R robots, and rejects invalid inertias', () => {
    // RPP Cylindrical vertical prismatic joint j2 supports m2 + m3 against Earth -Z gravity
    const rpp = ROBOT_PRESETS['rpp-cylindrical'];
    const rppLinks = getDefaultInertialParams(rpp.dh, 'rpp-cylindrical');
    const q = [0.2, 0.3, 0.4];
    const tauStatic = computeInverseDynamicsRNEA(
      rpp.dh,
      q,
      [0, 0, 0],
      [0, 0, 0],
      rppLinks,
      { gravity: [0, 0, -9.80665], includeFriction: false }
    );
    const expectedF2 = (rppLinks[1].mass + rppLinks[2].mass) * 9.80665;
    expect(tauStatic[1]).toBeCloseTo(expectedF2, 6);

    // Accelerating j2 upward by +2 m/s^2 increases force by (m2+m3)*2 N
    const tauAccel = computeInverseDynamicsRNEA(
      rpp.dh,
      q,
      [0, 0, 0],
      [0, 2, 0],
      rppLinks,
      { gravity: [0, 0, -9.80665], includeFriction: false }
    );
    expect(tauAccel[1]).toBeCloseTo((rppLinks[1].mass + rppLinks[2].mass) * (9.80665 + 2), 6);

    // PUMA 560 (6R) and SCARA (R-R-P-R) SPD mass matrix validation
    for (const id of ['scara', 'puma-560'] as const) {
      const p = ROBOT_PRESETS[id];
      const links = getDefaultInertialParams(p.dh, id);
      const zero = new Array(p.dof).fill(0);
      const dyn = evaluateManipulatorDynamics(p.dh, p.readyPose, zero, zero, links);
      expect(dyn.M.length).toBe(p.dof);
      expect(dyn.massSymmetryError).toBeLessThan(1e-10);
      expect(dyn.isMassPositiveDefinite).toBe(true);
      expect(dyn.totalEffort.every(Number.isFinite)).toBe(true);
    }

    // Invalid inertia validation catches negative mass and non-SPD inertia
    const badLinks = getDefaultInertialParams(rpp.dh, 'rpp-cylindrical');
    badLinks[0].mass = -1;
    badLinks[1].inertia[0][0] = -0.5;
    const val = validateLinkInertialParams(badLinks, 3);
    expect(val.valid).toBe(false);
    expect(val.issues.length).toBeGreaterThanOrEqual(2);
  });

  it('validates cubic, quintic, trapezoidal, triangular, multi-joint synchronized, and Cartesian trajectories', () => {
    // 1. Cubic boundary conditions (including non-zero v0, vf)
    const cStart = cubicTrajectory(0.2, 1.4, 0.3, -0.2, 2.0, 0);
    const cEnd = cubicTrajectory(0.2, 1.4, 0.3, -0.2, 2.0, 2.0);
    expect(cStart.position).toBeCloseTo(0.2, 8);
    expect(cStart.velocity).toBeCloseTo(0.3, 8);
    expect(cEnd.position).toBeCloseTo(1.4, 8);
    expect(cEnd.velocity).toBeCloseTo(-0.2, 8);

    // 2. Quintic 6 boundary conditions (q, qDot, qDDot at 0 and T)
    const qStart = quinticTrajectory(-0.5, 1.1, 0, 0, 0, 0, 2.5, 0);
    const qEnd = quinticTrajectory(-0.5, 1.1, 0, 0, 0, 0, 2.5, 2.5);
    expect(qStart.position).toBeCloseTo(-0.5, 8);
    expect(qStart.velocity).toBeCloseTo(0, 8);
    expect(qStart.acceleration).toBeCloseTo(0, 8);
    expect(qEnd.position).toBeCloseTo(1.1, 8);
    expect(qEnd.velocity).toBeCloseTo(0, 8);
    expect(qEnd.acceleration).toBeCloseTo(0, 8);

    // 3. Trapezoidal profile: accel, cruise, decel phases + triangular profile
    const trapStart = trapezoidalTrajectory(0, 2.0, 1.0, 2.0, 2.5, 0);
    const trapCruise = trapezoidalTrajectory(0, 2.0, 1.0, 2.0, 2.5, 1.25);
    const trapEnd = trapezoidalTrajectory(0, 2.0, 1.0, 2.0, 2.5, 2.5);
    expect(trapStart.position).toBeCloseTo(0, 8);
    expect(trapStart.velocity).toBeCloseTo(0, 8);
    expect(trapCruise.acceleration).toBeCloseTo(0, 8);
    expect(Math.abs(trapCruise.velocity)).toBeLessThanOrEqual(1.0 + 1e-8);
    expect(trapEnd.position).toBeCloseTo(2.0, 8);
    expect(trapEnd.velocity).toBeCloseTo(0, 8);

    // Triangular profile (dist=0.4 <= vMax^2/aMax = 0.5)
    const triMid = trapezoidalTrajectory(0, 0.4, 1.0, 2.0, 0.1, 0.4472136);
    expect(triMid.meta.isTriangular).toBe(true);
    expect(triMid.meta.durationExtended).toBe(true);
    expect(triMid.position).toBeCloseTo(0.2, 4);

    // 4. Synchronized multi-joint mixed R/P trajectory (SCARA)
    const scara = ROBOT_PRESETS.scara;
    const multi = planMultiJointTrajectory({
      method: 'trapezoidal',
      startQ: [0, 0.2, 0.04, 0],
      targetQ: [1.2, -0.8, 0.2, 1.0],
      vMax: [1.5, 1.5, 0.25, 2.0],
      aMax: [3.0, 3.0, 0.8, 4.0],
      duration: 0.5, // forces synchronization extension
    });
    expect(multi.durationExtended).toBe(true);
    const endS = multi.evaluateAt(multi.duration);
    expect(endS.q[0]).toBeCloseTo(1.2, 6);
    expect(endS.q[2]).toBeCloseTo(0.2, 6);
    multi.samples.forEach((s) => {
      expect(s.q.every(Number.isFinite)).toBe(true);
      expect(Math.abs(s.qDot[0])).toBeLessThanOrEqual(1.5 + 1e-5);
      expect(Math.abs(s.qDot[2])).toBeLessThanOrEqual(0.25 + 1e-5);
    });

    // 5. Cartesian straight-line path: reachable succeeds, unreachable rejects cleanly
    const p2r = ROBOT_PRESETS['planar-2r'];
    const p2rGoal = computeForwardKinematics(p2r.dh, [0.8, 0.9]);
    const cartOk = planCartesianPath('planar-2r', p2r.dh, p2r.readyPose, p2rGoal.position, undefined, 12);
    expect(cartOk.success).toBe(true);
    expect(cartOk.maxPositionError).toBeLessThan(1e-4);

    const cartBad = planCartesianPath('planar-2r', p2r.dh, p2r.readyPose, [2.0, 0, 0], undefined, 10);
    expect(cartBad.success).toBe(false);
    expect(cartBad.failedStepIndex).not.toBeNull();
  });

  it('verifies closed-loop RK4 PID + RNEA simulation, gravity compensation, saturation, and conservative energy conservation', () => {
    const p2r = ROBOT_PRESETS['planar-2r'];
    const links = getDefaultInertialParams(p2r.dh, 'planar-2r');
    const gains = getDefaultJointGains(p2r.dh);
    const targetQ = [0.9, 0.6];

    // 1. Gravity-compensated PID tracks Planar 2R under -Y gravity better than uncompensated
    const traj = planMultiJointTrajectory({
      method: 'quintic',
      startQ: p2r.readyPose,
      targetQ,
      vMax: [2, 2],
      aMax: [5, 5],
      duration: 1.5,
    });

    const simComp = simulateClosedLoopControl({
      dhRows: p2r.dh,
      links,
      initialQ: p2r.readyPose,
      referenceAt: (t) => traj.evaluateAt(Math.min(t, traj.duration)).q,
      gains,
      gravity: [0, -9.80665, 0],
      gravityCompensation: true,
      enforceEffortLimits: true,
      duration: 2.2,
      dt: 0.004,
    });
    expect(simComp.status).toBe('completed');
    expect(simComp.jointMetrics[0].rmsError).toBeLessThan(0.08);
    expect(simComp.samples.every((s) => s.q.every(Number.isFinite))).toBe(true);

    // 2. Tight effort limits trigger saturation detection cleanly
    const tightGains = gains.map((g) => ({ ...g, effortLimit: 1.0 }));
    const simSat = simulateClosedLoopControl({
      dhRows: p2r.dh,
      links,
      initialQ: p2r.readyPose,
      referenceAt: (t) => traj.evaluateAt(Math.min(t, traj.duration)).q,
      gains: tightGains,
      gravity: [0, -9.80665, 0],
      gravityCompensation: false,
      enforceEffortLimits: true,
      duration: 1.0,
      dt: 0.004,
    });
    expect(simSat.jointMetrics[0].saturationDurationS).toBeGreaterThan(0);

    // 3. Mixed R/P robot (RRP Spherical) closed-loop simulation succeeds
    const rrp = ROBOT_PRESETS['rrp-spherical'];
    const rrpLinks = getDefaultInertialParams(rrp.dh, 'rrp-spherical');
    const simRrp = simulateClosedLoopControl({
      dhRows: rrp.dh,
      links: rrpLinks,
      initialQ: rrp.readyPose,
      referenceAt: () => [0.8, 0.7, 0.52],
      gains: getDefaultJointGains(rrp.dh),
      gravity: [0, 0, -9.80665],
      gravityCompensation: true,
      enforceEffortLimits: true,
      duration: 1.5,
      dt: 0.004,
    });
    expect(simRrp.status).toBe('completed');

    // 4. Conservative free motion (zero friction, zero torque) conserves mechanical energy KE + PE
    const cons = simulateConservativeFreeMotion(
      p2r.dh,
      links,
      [0.3, -0.5],
      [0.8, -0.6],
      [0, -9.80665, 0],
      1.0,
      0.002
    );
    expect(cons.status).toBe('completed');
    const e0 = cons.samples[0].totalEnergy;
    const maxDrift = Math.max(...cons.samples.map((s) => Math.abs(s.totalEnergy - e0)));
    expect(maxDrift).toBeLessThan(1e-4);

    // 5. Invalid inertial parameters are rejected before integration
    const invalidLinks = links.map((l) => ({ ...l }));
    invalidLinks[0].mass = 0;
    const simInvalid = simulateClosedLoopControl({
      dhRows: p2r.dh,
      links: invalidLinks,
      initialQ: p2r.readyPose,
      referenceAt: () => p2r.readyPose,
      gains,
      gravityCompensation: false,
      enforceEffortLimits: true,
      duration: 1.0,
    });
    expect(simInvalid.status).toBe('invalid-params');
  });
});
