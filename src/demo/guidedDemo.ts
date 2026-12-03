/**
 * Guided Engineering Demonstration Scenario (PUMA 560 6R)
 * Uses ONLY the verified pure mathematics core (FK, IK, Jacobian, RNEA, Trajectory, RK4 Control).
 * Zero fabricated outputs; all numbers are computed deterministically from the math engines.
 */

import { computeForwardKinematics, ForwardKinematicsResult } from '../math/dh';
import { getDefaultInertialParams } from '../math/dynamics';
import {
  analyzeJacobian,
  computeGeometricJacobian,
  IKSolveReport,
  JacobianAnalysis,
  mapJointVelocities,
  solveAllInverseKinematics,
} from '../math/kinematics';
import { DEG2RAD, mat4ExtractR, Vec3 } from '../math/matrix';
import { ROBOT_PRESETS } from '../math/robots';
import {
  ClosedLoopSimResult,
  getDefaultJointGains,
  JointPIDGains,
  simulateClosedLoopControl,
} from '../math/simulation';
import type { DHRow } from '../math/dh';
import {
  MultiJointTrajectoryResult,
  planMultiJointTrajectory,
} from '../math/trajectory';

export interface DemoStageSpec {
  index: number; // 0..7
  number: number; // 1..8
  title: string;
  subtitle: string;
  explanation: string;
  keyTakeaway: string;
  inspectorTab: 'inspector' | 'ik' | 'jacobian' | 'trajectory' | 'control';
}

export const GUIDED_DEMO_STAGES: DemoStageSpec[] = [
  {
    index: 0,
    number: 1,
    title: 'Robot Introduction',
    subtitle: 'Unimation PUMA 560 · 6-DOF Articulated Manipulator',
    explanation:
      'We begin with the 6-revolute (6R) PUMA 560 using published Armstrong/Khatib/Burdick & Corke Standard Denavit-Hartenberg parameters. Its first three joints (Waist, Shoulder, Elbow) position the wrist center, while its orthogonal spherical wrist (J4-J6, d5 = d6 = 0) controls orientation.',
    keyTakeaway:
      'Standard DH assigns Frame {0} at the shoulder intersection above a 0.6718 m floor pedestal, keeping graphics aligned with kinematic equations.',
    inspectorTab: 'inspector',
  },
  {
    index: 1,
    number: 2,
    title: 'Joint Configuration',
    subtitle: 'Joint-Space Variables q = [θ₁, θ₂, θ₃, θ₄, θ₅, θ₆]ᵀ',
    explanation:
      'Adjusting the six revolute joint angles drives the robot from its ready pose into a general articulated configuration. Internally, all trigonometry executes in radians while the UI converts cleanly to degrees.',
    keyTakeaway:
      'Joint coordinates uniquely specify the configuration of an open serial chain without ambiguity.',
    inspectorTab: 'inspector',
  },
  {
    index: 2,
    number: 3,
    title: 'Forward Kinematics',
    subtitle: 'Homogeneous Transformation T₀⁶(q) ∈ SE(3)',
    explanation:
      'Composing all six link matrices A₁(q₁)…A₆(q₆) computes the exact end-effector position (m), RPY orientation (°), and 4×4 rigid transform in World {0}, verified against RᵀR = I and det(R) = +1.',
    keyTakeaway:
      'Forward kinematics is single-valued and always yields one valid SE(3) rigid transformation.',
    inspectorTab: 'inspector',
  },
  {
    index: 3,
    number: 4,
    title: 'Inverse Kinematics',
    subtitle: 'Decoupled Multi-Branch IK & Mandatory FK Verification',
    explanation:
      'Given a reachable 6D target pose (position + orientation), the decoupled analytical solver enumerates shoulder, elbow, and wrist-flip branches, checks joint limits, and re-evaluates FK on every candidate to verify millimeter/degree residuals.',
    keyTakeaway:
      'Multiple distinct joint configurations can reach the exact same 6D pose; joint limits determine how many of the up to 8 geometric branches are feasible.',
    inspectorTab: 'ik',
  },
  {
    index: 4,
    number: 5,
    title: 'Differential Kinematics',
    subtitle: '6×6 Geometric Jacobian & SVD Singularity Analysis',
    explanation:
      'The geometric Jacobian maps joint velocities q̇ (rad/s) to spatial twist V = [v; ω]ᵀ (m/s and rad/s) in World {0}. Singular-value decomposition monitors rank, Yoshikawa manipulability w, and condition number κ(J).',
    keyTakeaway:
      'SVD accurately detects near-singular wrist/arm configurations without relying on fragile determinant heuristics.',
    inspectorTab: 'jacobian',
  },
  {
    index: 5,
    number: 6,
    title: 'Trajectory Planning',
    subtitle: 'Synchronized 6-DOF Quintic Polynomial Motion',
    explanation:
      'A 6-axis quintic polynomial trajectory plans smooth position, velocity, and acceleration profiles between the ready pose and target configuration, enforcing zero start/stop velocity and acceleration.',
    keyTakeaway:
      'Zero boundary accelerations eliminate instantaneous torque jumps (jerk impulses) at motion start and completion.',
    inspectorTab: 'trajectory',
  },
  {
    index: 6,
    number: 7,
    title: 'Motion Control',
    subtitle: 'Closed-Loop PID + RNEA Gravity Compensation (RK4, dt = 2 ms)',
    explanation:
      'Per-joint PID feedback with derivative-on-measurement, conditional anti-windup, inertia-matched wrist gains, and live RNEA gravity compensation +G(q) drives the 6-DOF forward-dynamics plant M(q)q̈ = τ - C - G - τ_f at a fixed 2 ms timestep.',
    keyTakeaway:
      'Closed-loop dynamics integrates physical joint accelerations rather than simply animating the kinematic reference.',
    inspectorTab: 'control',
  },
  {
    index: 7,
    number: 8,
    title: 'Results & Engineering Interpretation',
    subtitle: 'Verified Pipeline Summary & Modeling Assumptions',
    explanation:
      'Review the complete end-to-end numerical outputs computed live across Kinematics, Differential Kinematics, Trajectory Planning, and Closed-Loop Dynamics, alongside documented educational inertial assumptions.',
    keyTakeaway:
      'Kinematics uses published Corke/Paul PUMA 560 DH parameters; link masses and inertias are illustrative educational defaults suitable for classroom study.',
    inspectorTab: 'inspector',
  },
];

// Deterministic validated PUMA 560 configurations (all strictly within joint limits)
export const DEMO_STAGE2_Q: number[] = [
  25 * DEG2RAD,
  20 * DEG2RAD,
  -35 * DEG2RAD,
  15 * DEG2RAD,
  50 * DEG2RAD,
  -20 * DEG2RAD,
];

export const DEMO_TARGET_REF_Q: number[] = [
  30 * DEG2RAD,
  15 * DEG2RAD,
  -30 * DEG2RAD,
  -20 * DEG2RAD,
  45 * DEG2RAD,
  10 * DEG2RAD,
];

export const DEMO_JOINT_VELOCITIES: number[] = [0.6, -0.4, 0.5, 0.2, -0.3, 0.4];

/**
 * Scales distal wrist PID gains (J4-J6) to match the low rotational inertia
 * of PUMA 560's spherical wrist so fixed-timestep explicit RK4 remains well-damped.
 */
export function getDemoPumaGains(dhRows: DHRow[]): JointPIDGains[] {
  const base = getDefaultJointGains(dhRows);
  return base.map((g, idx) => {
    if (idx === 3) return { kp: 3.2, ki: 0.4, kd: 0.35, effortLimit: 10 };
    if (idx === 4) return { kp: 2.4, ki: 0.3, kd: 0.25, effortLimit: 10 };
    if (idx >= 5) return { kp: 1.5, ki: 0.2, kd: 0.14, effortLimit: 8 };
    return g;
  });
}

export interface GuidedDemoBundle {
  readyQ: number[];
  stage2Q: number[];
  fkStage3: ForwardKinematicsResult;
  ikTargetPos: Vec3;
  ikTargetRpy: { roll: number; pitch: number; yaw: number };
  ikReport: IKSolveReport;
  jacobianMatrix: number[][];
  jacobianAnalysis: JacobianAnalysis;
  twist: { linear: Vec3; angular: Vec3 };
  trajectory: MultiJointTrajectoryResult;
  controlSim: ClosedLoopSimResult;
}

/**
 * Computes the complete 8-stage PUMA 560 demonstration bundle using the real math core.
 * Deterministic and fast (~20 ms).
 */
export function computeGuidedDemoBundle(): GuidedDemoBundle {
  const puma = ROBOT_PRESETS['puma-560'];
  const dh = puma.dh;
  const readyQ = [...puma.readyPose];
  const stage2Q = [...DEMO_STAGE2_Q];

  // Stage 3: FK at stage2Q
  const fkStage3 = computeForwardKinematics(dh, stage2Q);

  // Stage 4: Reachable 6D target generated from DEMO_TARGET_REF_Q
  const fkTarget = computeForwardKinematics(dh, DEMO_TARGET_REF_Q);
  const targetOri = mat4ExtractR(fkTarget.endEffector);
  const ikReport = solveAllInverseKinematics(
    'puma-560',
    dh,
    { position: fkTarget.position, orientation: targetOri },
    readyQ
  );

  // Stage 5: Jacobian & velocity mapping at stage2Q
  const jacobianMatrix = computeGeometricJacobian(dh, stage2Q);
  const jacobianAnalysis = analyzeJacobian(dh, stage2Q, 'puma-560');
  const twist = mapJointVelocities(jacobianMatrix, DEMO_JOINT_VELOCITIES);

  // Stage 6: Synchronized 6-DOF Quintic trajectory from readyQ -> DEMO_TARGET_REF_Q
  const trajectory = planMultiJointTrajectory({
    method: 'quintic',
    startQ: readyQ,
    targetQ: DEMO_TARGET_REF_Q,
    vMax: dh.map(() => 2.2),
    aMax: dh.map(() => 4.5),
    duration: 2.5,
    sampleCount: 150,
  });

  // Stage 7: Fixed-timestep RK4 PID + RNEA gravity compensation tracking the trajectory
  const links = getDefaultInertialParams(dh, 'puma-560');
  const gains = getDemoPumaGains(dh);
  const controlSim = simulateClosedLoopControl({
    dhRows: dh,
    links,
    initialQ: readyQ,
    referenceAt: (t) => trajectory.evaluateAt(Math.min(t, trajectory.duration)).q,
    gains,
    gravity: [0, 0, -9.80665],
    gravityCompensation: true,
    enforceEffortLimits: true,
    includeFriction: true,
    duration: 2.5,
    dt: 0.002,
  });

  return {
    readyQ,
    stage2Q,
    fkStage3,
    ikTargetPos: fkTarget.position,
    ikTargetRpy: fkTarget.rpy,
    ikReport,
    jacobianMatrix,
    jacobianAnalysis,
    twist,
    trajectory,
    controlSim,
  };
}
