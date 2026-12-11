import { ROBOT_PRESETS, type RobotId } from '../math/robots';
import type { AssessmentQuestion, ExperimentReportData, ExperimentSpec } from './types';

export const ASSESSMENT_QUESTIONS: AssessmentQuestion[] = [
  // Module 1: Foundations
  {
    id: 'q-m1-1',
    moduleId: 'm1',
    kind: 'mcq',
    prompt: 'Which two properties must every $3\\times 3$ rotation matrix $R \\in SO(3)$ satisfy?',
    options: [
      '$R^T R = I$ and $\\det(R) = +1$',
      '$R^T = -R$ and $\\det(R) = 0$',
      '$\\operatorname{tr}(R) = 3$ and $\\det(R) = -1$',
      'All entries non-negative and row sums equal to $1$',
    ],
    correctIndex: 0,
    explanation: '$SO(3)$ requires orthonormal columns ($R^T R = I$) and right-handed orientation preservation ($\\det(R) = +1$).',
  },
  {
    id: 'q-m1-2',
    moduleId: 'm1',
    kind: 'numerical',
    prompt: 'A pure translation T moves origin by [0.4, -0.3, 0.0] m with identity rotation. What is the Euclidean distance of the translated origin from World {0} (in m)?',
    numericAnswer: 0.5,
    tolerance: 1e-3,
    unit: 'm',
    explanation: 'sqrt(0.4^2 + (-0.3)^2 + 0^2) = sqrt(0.16 + 0.09) = 0.500 m.',
  },
  {
    id: 'q-m1-3',
    moduleId: 'm1',
    kind: 'multi-select',
    prompt: 'Select ALL manipulators in Robotics Lab that contain at least one prismatic (P) joint:',
    options: ['Planar 2R', 'RRP Spherical', 'RPP Cylindrical', 'SCARA (4-DOF)', 'PUMA 560 (6R)'],
    correctIndices: [1, 2, 3],
    explanation: 'RRP (1P), RPP (2P), and SCARA (1P quill) contain prismatic joints; Planar 2R and PUMA 560 are all-revolute.',
  },
  {
    id: 'q-m1-4',
    moduleId: 'm1',
    kind: 'short-answer',
    prompt: 'Briefly explain why a 4x4 matrix with bottom row [0, 0, 0, 2] is NOT a valid SE(3) rigid transformation.',
    keywords: ['bottom row', '1', 'scale', 'homogeneous', 'perspective'],
    modelAnswer: 'SE(3) requires the bottom row to be [0, 0, 0, 1] so homogeneous coordinates remain unscaled without projective distortion.',
    explanation: 'Any non-[0,0,0,1] bottom row introduces scaling or projective distortion rather than rigid-body motion.',
  },

  // Module 2: Kinematics
  {
    id: 'q-m2-1',
    moduleId: 'm2',
    kind: 'mcq',
    prompt: 'In Standard Denavit-Hartenberg (SDH) convention, what is the exact matrix composition order for $A_i$?',
    mathLatex: String.raw`A_i = \,?`,
    options: [
      '$R_x(\\alpha_i)\\,T_x(a_i)\\,T_z(d_i)\\,R_z(\\theta_i)$',
      '$R_z(\\theta_i)\\,T_z(d_i)\\,T_x(a_i)\\,R_x(\\alpha_i)$',
      '$T_z(d_i)\\,R_x(\\alpha_i)\\,R_z(\\theta_i)\\,T_x(a_i)$',
      '$R_y(\\theta_i)\\,T_x(d_i)\\,R_z(\\alpha_i)$',
    ],
    correctIndex: 1,
    explanation: 'SDH always composes $R_z(\\theta_i)\\,T_z(d_i)\\,T_x(a_i)\\,R_x(\\alpha_i)$.',
  },
  {
    id: 'q-m2-2',
    moduleId: 'm2',
    kind: 'numerical',
    prompt: 'A Planar 2R arm has a_1 = 0.50 m and a_2 = 0.30 m. At q_1 = 0 deg and q_2 = 90 deg, what is the end-effector Y coordinate (in m)?',
    numericAnswer: 0.3,
    tolerance: 1e-3,
    unit: 'm',
    explanation: 'y = a1 sin(0) + a2 sin(90 deg) = 0 + 0.30 * 1 = 0.30 m.',
  },
  {
    id: 'q-m2-3',
    moduleId: 'm2',
    kind: 'predict',
    prompt: 'Predict what happens when you send a target orientation with Pitch = 30 deg, Roll = 0 deg to the 4-DOF SCARA IK solver.',
    options: [
      'SCARA solves all 6 DOF exactly',
      'SCARA silently ignores Pitch and claims success',
      'FK orientation verification rejects the target because 4-DOF SCARA constrains tool Z straight downward',
      'SCARA rotates its prismatic joint to match pitch',
    ],
    correctIndex: 2,
    explanation: 'Because SCARA has only vertical rotation axes (J1, J2, J4) and vertical quill (J3), it cannot tilt Roll or Pitch.',
  },
  {
    id: 'q-m2-4',
    moduleId: 'm2',
    kind: 'numerical',
    prompt: 'For Planar 2R with a_1 = 0.48 m and a_2 = 0.36 m, what is the maximum reachable planar radius r_max (in m)?',
    numericAnswer: 0.84,
    tolerance: 1e-3,
    unit: 'm',
    explanation: 'Maximum reach occurs at full extension (q_2 = 0): r_max = a_1 + a_2 = 0.48 + 0.36 = 0.84 m.',
  },

  // Module 3: Differential Kinematics
  {
    id: 'q-m3-1',
    moduleId: 'm3',
    kind: 'numerical',
    prompt: 'A revolute joint rotates at q_dot = 1.5 rad/s about Z_0 with end-effector at [0.4, 0, 0] m relative to origin {0}. What is the magnitude of linear tip speed ||v|| (in m/s)?',
    numericAnswer: 0.6,
    tolerance: 1e-3,
    unit: 'm/s',
    explanation: 'v = (0, 0, 1.5) x (0.4, 0, 0) = (0, 0.6, 0) m/s, so ||v|| = 0.60 m/s.',
  },
  {
    id: 'q-m3-2',
    moduleId: 'm3',
    kind: 'mcq',
    prompt: 'For a prismatic joint $i$ in a $6 \\times n$ geometric Jacobian, what is column $i$?',
    options: [
      '$\\begin{bmatrix} z_{i-1} \\times (o_n - o_{i-1}) \\\\ z_{i-1} \\end{bmatrix}$',
      '$\\begin{bmatrix} z_{i-1} \\\\ 0_{3\\times 1} \\end{bmatrix}$',
      '$\\begin{bmatrix} 0_{3\\times 1} \\\\ z_{i-1} \\end{bmatrix}$',
      '$\\begin{bmatrix} o_n \\\\ 0_{3\\times 1} \\end{bmatrix}$',
    ],
    correctIndex: 1,
    explanation: 'Prismatic joints translate purely along z_{i-1} (Jv = z_{i-1}) with zero rotational contribution (Jw = 0).',
  },
  {
    id: 'q-m3-3',
    moduleId: 'm3',
    kind: 'predict',
    prompt: 'Predict what happens to Yoshikawa manipulability w and condition number kappa as Planar 2R moves from J2 = 60 deg to J2 = 0 deg.',
    options: [
      'w increases to infinity and kappa approaches 1',
      'w drops to 0 and kappa diverges toward infinity (Singular)',
      'Both w and kappa stay constant',
      'Only angular Jacobian vanishes while w stays positive',
    ],
    correctIndex: 1,
    explanation: 'At J2 = 0 deg, both links align, losing radial velocity (sigma_min -> 0, w -> 0, kappa -> infinity).',
  },
  {
    id: 'q-m3-4',
    moduleId: 'm3',
    kind: 'short-answer',
    prompt: 'Why must rectangular task Jacobians (e.g., 3x4 or 6x4) use singular-value decomposition (SVD) instead of det(J) for singularity detection?',
    keywords: ['square', 'rectangular', 'singular value', 'rank', 'undefined'],
    modelAnswer: 'Determinants are only defined for square matrices, whereas SVD provides singular values, numerical rank, and conditioning for any m x n Jacobian.',
    explanation: 'det(J) does not exist for non-square matrices, and even on square matrices a small determinant does not measure conditioning kappa.',
  },

  // Module 4: Dynamics
  {
    id: 'q-m4-1',
    moduleId: 'm4',
    kind: 'numerical',
    prompt: 'A 1-link horizontal uniform rod of mass m = 2.0 kg and length L = 0.60 m is held static horizontally under gravity g = 9.81 m/s^2. What holding torque tau (in N*m) is required at the pivot?',
    numericAnswer: 5.886,
    tolerance: 0.02,
    unit: 'N·m',
    explanation: 'tau = m * g * (L / 2) = 2.0 * 9.81 * 0.30 = 5.886 N·m.',
  },
  {
    id: 'q-m4-2',
    moduleId: 'm4',
    kind: 'numerical',
    prompt: 'A vertical prismatic lift raises a total downstream mass of 4.0 kg upward with acceleration +2.0 m/s^2 against g = 9.81 m/s^2 (zero friction). What upward force (in N) is required?',
    numericAnswer: 47.24,
    tolerance: 0.1,
    unit: 'N',
    explanation: 'F = m (g + a) = 4.0 * (9.81 + 2.0) = 47.24 N.',
  },
  {
    id: 'q-m4-3',
    moduleId: 'm4',
    kind: 'multi-select',
    prompt: 'Select ALL true mathematical properties of the joint-space mass matrix M(q) for a valid non-degenerate serial robot:',
    options: [
      'It is symmetric (M = M^T)',
      'It is positive definite (all eigenvalues > 0)',
      'It depends on joint configuration q',
      'It is skew-symmetric',
    ],
    correctIndices: [0, 1, 2],
    explanation: 'M(q) is always symmetric positive-definite and configuration-dependent.',
  },
  {
    id: 'q-m4-4',
    moduleId: 'm4',
    kind: 'predict',
    prompt: 'In RNEA, if you set base linear acceleration a_{e,0} = -g_0 with q_dot = 0 and q_ddot = 0, what vector does ID(q, 0, 0) return (with friction disabled)?',
    options: [
      'Zero vector',
      'The mass matrix diagonal',
      'The gravity loading vector G(q)',
      'Coriolis torque C(q, q_dot) q_dot',
    ],
    correctIndex: 2,
    explanation: 'With zero velocities and accelerations, RNEA returns purely the gravitational effort G(q).',
  },

  // Module 5: Trajectory Planning
  {
    id: 'q-m5-1',
    moduleId: 'm5',
    kind: 'numerical',
    prompt: 'A joint moves delta_q = 1.0 rad over T = 2.0 s using a cubic polynomial with zero initial and final velocities. What is its peak velocity (in rad/s) at t = 1.0 s?',
    numericAnswer: 0.75,
    tolerance: 1e-3,
    unit: 'rad/s',
    explanation: 'For cubic with v0 = vf = 0, v_peak = 1.5 * |delta_q| / T = 1.5 * 1.0 / 2.0 = 0.75 rad/s.',
  },
  {
    id: 'q-m5-2',
    moduleId: 'm5',
    kind: 'numerical',
    prompt: 'Using trapezoidal limits v_max = 1.0 rad/s and a_max = 2.0 rad/s^2, a short move has |delta_q| = 0.50 rad. What is the minimum feasible triangular duration T_min (in s)?',
    numericAnswer: 1.0,
    tolerance: 1e-3,
    unit: 's',
    explanation: '|delta_q| = 0.50 <= v_max^2 / a_max = 0.50, so T_min = 2 sqrt(0.50 / 2.0) = 2 * 0.5 = 1.00 s.',
  },
  {
    id: 'q-m5-3',
    moduleId: 'm5',
    kind: 'mcq',
    prompt: 'How many boundary conditions does a quintic polynomial trajectory enforce?',
    options: ['3', '4', '5', '6 (q, q_dot, q_ddot at both t=0 and t=T)'],
    correctIndex: 3,
    explanation: 'A 5th-degree polynomial has 6 coefficients matching position, velocity, and acceleration at both endpoints.',
  },
  {
    id: 'q-m5-4',
    moduleId: 'm5',
    kind: 'short-answer',
    prompt: 'In multi-joint synchronized trajectory planning, how is the common duration T_sync determined when joints have different distances and speed limits?',
    keywords: ['slowest', 'max', 'minimum', 'bottleneck', 'synchronize'],
    modelAnswer: 'Compute the minimum feasible duration T_min,i for every joint and set T_sync = max(T_requested, max_i T_min,i) so all joints arrive together within limits.',
    explanation: 'Matching all joints to the bottleneck duration guarantees synchronized arrival without exceeding any axis limits.',
  },

  // Module 6: Control & Simulation
  {
    id: 'q-m6-1',
    moduleId: 'm6',
    kind: 'numerical',
    prompt: 'A single revolute joint holds a static gravity torque of G = 12 N*m using proportional-only control (K_i = 0, no gravity compensation) with K_p = 60 N*m/rad. What is the steady-state error magnitude (in rad)?',
    numericAnswer: 0.2,
    tolerance: 1e-3,
    unit: 'rad',
    explanation: 'In static equilibrium K_p * e_ss = G => e_ss = 12 / 60 = 0.20 rad.',
  },
  {
    id: 'q-m6-2',
    moduleId: 'm6',
    kind: 'mcq',
    prompt: 'Why does the closed-loop PID controller in Robotics Lab use conditional integration?',
    options: [
      'To prevent integrator windup when actuator effort saturates at +/-u_max',
      'To turn RK4 into Euler integration',
      'To disable proportional gain',
      'To make friction negative',
    ],
    correctIndex: 0,
    explanation: 'Conditional integration stops integrating error further into saturation, preventing delayed overshoot.',
  },
  {
    id: 'q-m6-3',
    moduleId: 'm6',
    kind: 'predict',
    prompt: 'Predict what happens to steady-state error in a PD controller (K_i = 0) under Planar -Y gravity when Gravity Compensation +G(q) is enabled.',
    options: [
      'Steady-state sag doubles',
      'Gravity torque is canceled by +G(q), eliminating gravity-induced steady-state sag',
      'Actuator limits drop to zero',
      'The robot becomes unstable for all K_p > 0',
    ],
    correctIndex: 1,
    explanation: 'Feedforward G(q) supplies the static holding torque so PD error converges to zero.',
  },
  {
    id: 'q-m6-4',
    moduleId: 'm6',
    kind: 'short-answer',
    prompt: 'Explain why closed-loop dynamic simulation uses a fixed timestep dt (e.g. 4 ms) instead of browser frame delta time.',
    keywords: ['deterministic', 'frame rate', 'stability', 'independent', 'rk4'],
    modelAnswer: 'Fixed timestep dt guarantees deterministic numerical stability and identical physical integration results regardless of monitor refresh rate or FPS drops.',
    explanation: 'Decoupling physics integration timestep from rendering frame rate protects numerical accuracy and reproducibility.',
  },

  // Module 7: Cartesian Planning, Collision & Intelligent Control
  {
    id: 'q-m7-1',
    moduleId: 'm7',
    kind: 'mcq',
    prompt: 'Why is quaternion SLERP preferred over linear interpolation of ZYX RPY angles for 3D tool orientation planning?',
    options: [
      'SLERP follows shortest-arc geodesics on SO(3), avoiding angle-wrap jumps at +/-180 deg and gimbal spin artifacts',
      'SLERP eliminates position errors even outside the workspace',
      'RPY interpolation guarantees R^T R = I directly in angle space',
      'SLERP uses twice as many joints',
    ],
    correctIndex: 0,
    explanation: 'Quaternion SLERP interpolates orthogonally along the unit hypersphere S^3 without Euler wrap discontinuities.',
  },
  {
    id: 'q-m7-2',
    moduleId: 'm7',
    kind: 'mcq',
    prompt: 'When checking non-adjacent robot self-collision with capsule proxies, why are pairs with |linkA - linkB| <= 1 skipped?',
    options: [
      'Adjacent links physically share a joint bearing and legitimately touch/overlap at the joint center',
      'Adjacent links cannot reach obstacles',
      'The mass matrix is singular for adjacent links',
      'Adjacent links always move at identical speed',
    ],
    correctIndex: 0,
    explanation: 'Neighboring links are mechanically joined at every bearing by construction.',
  },
  {
    id: 'q-m7-3',
    moduleId: 'm7',
    kind: 'numerical',
    prompt: 'Two spherical collision primitives with radii r1 = 0.08 m and r2 = 0.05 m have centers separated by 0.17 m. What is their positive surface clearance distance (in m)?',
    numericAnswer: 0.04,
    tolerance: 1e-3,
    unit: 'm',
    explanation: 'Clearance = ||c2 - c1|| - (r1 + r2) = 0.17 - (0.08 + 0.05) = 0.04 m.',
  },
  {
    id: 'q-m7-4',
    moduleId: 'm7',
    kind: 'mcq',
    prompt: 'What expression defines the Khatib operational-space inertia matrix Lambda(q) at non-singular configurations?',
    mathLatex: String.raw`\Lambda(q) = \text{?}`,
    options: [
      '[ J(q) M(q)^(-1) J(q)^T ]^(-1)',
      'J(q) M(q) J(q)^T',
      'M(q)^(-1) + J(q)',
      'G(q) / Kp',
    ],
    correctIndex: 0,
    explanation: 'Lambda(q) = [J M^{-1} J^T]^{-1} maps task accelerations to operational forces consistently with kinetic energy.',
  },
  {
    id: 'q-m7-5',
    moduleId: 'm7',
    kind: 'predict',
    prompt: 'Predict how Computed-Torque tracking responds when the controller model mass estimate is scaled to 70% of true plant mass without increasing feedback gains.',
    options: [
      'Dynamic inertial and gravity cancellation becomes inexact, producing noticeable tracking residual compared to the 100% matched model',
      'Tracking error drops to exact floating-point zero instantaneously',
      'Actuator torque limits increase automatically',
      'The robot switches into Direct Matrix Mode',
    ],
    correctIndex: 0,
    explanation: 'Computed-Torque relies on accurate model cancellation; inertial mismatch leaves residual disturbances for PD gains.',
  },
  {
    id: 'q-m7-6',
    moduleId: 'm7',
    kind: 'short-answer',
    prompt: 'Why should RNEA Coriolis/centrifugal output C(q,q_dot)q_dot be labeled as a generalized velocity-dependent torque vector rather than a factorized matrix C(q,q_dot)?',
    keywords: ['vector', 'unique', 'factorization', 'matrix', 'rnea'],
    modelAnswer: 'RNEA computes the unique velocity-dependent torque vector C(q,q_dot)q_dot directly without defining a non-unique factorized matrix C(q,q_dot).',
    explanation: 'C(q,q_dot) factorizations are non-unique, whereas the resulting joint torque vector C(q,q_dot)q_dot is unique.',
  },

  // Module 8: Multi-Robot Manipulation, Calibration & Autonomy
  {
    id: 'q-m8-1',
    moduleId: 'm8',
    kind: 'mcq',
    prompt: 'How are Robot k joint frames expressed in a shared multi-robot World coordinate system {W}?',
    options: [
      'T_W^{i,k} = T_W^{0,k} * T_{0,k}^{i,k}(q_k)',
      'T_W^{i,k} = T_{0,k}^{i,k}(q_k) * (T_W^{0,k})^(-1)',
      'T_W^{i,k} = T_W^{0,k} + T_{0,k}^{i,k}',
      'By overwriting DH link length a_1 with base position X',
    ],
    correctIndex: 0,
    explanation: 'World placement premultiplies each local DH cumulative transform cleanly in SE(3).',
  },
  {
    id: 'q-m8-2',
    moduleId: 'm8',
    kind: 'mcq',
    prompt: 'During a rigid object grasp, what keeps the object moving identically with the owning end-effector?',
    options: [
      'Recording T_{ee}^{obj} = (T_W^{ee})^(-1) T_W^{obj} at attachment and updating T_W^{obj} = T_W^{ee}(q) T_{ee}^{obj}',
      'Setting object pose equal to Robot B Ready joints',
      'Resetting mass to zero during transport',
      'Setting world base yaw to zero',
    ],
    correctIndex: 0,
    explanation: 'Maintaining the fixed rigid EE-to-object offset preserves exact pose coherence under arm motion.',
  },
  {
    id: 'q-m8-3',
    moduleId: 'm8',
    kind: 'numerical',
    prompt: 'A 100 Hz joint encoder with sigma_theta = 0.005 rad estimates velocity via simple backward finite difference. Estimate approximate velocity noise sqrt(2)*sigma_theta / dt (in rad/s, within 0.05).',
    numericAnswer: 0.707,
    tolerance: 0.05,
    unit: 'rad/s',
    explanation: 'dt = 0.01 s -> sqrt(2) * 0.005 / 0.01 = 0.707 rad/s.',
  },
  {
    id: 'q-m8-4',
    moduleId: 'm8',
    kind: 'mcq',
    prompt: 'Which parameter adjustment improves identifiability of the last rotational axis offset (Delta q6) during position-only FK calibration?',
    options: [
      'Mounting a non-zero radial/axial tool tip offset t_tool so rotating q6 moves the measured marker in 3D space',
      'Setting all joint velocities to zero',
      'Measuring only the base pedestal height',
      'Disabling Levenberg-Marquardt damping',
    ],
    correctIndex: 0,
    explanation: 'When the wrist center coincides with the measured point, pure rotation about Z_5 leaves position invariant unless a tool offset breaks radial symmetry.',
  },
  {
    id: 'q-m8-5',
    moduleId: 'm8',
    kind: 'predict',
    prompt: 'In Cartesian impedance M_d ẍ + B_d ẋ + K_d(x - x_d) = F_ext, predicting what happens when Kd doubles from 100 to 200 N/m at fixed Md and Bd:',
    options: [
      'Steady-state surface contact force per mm deflection doubles and damping ratio zeta decreases slightly',
      'Damping ratio doubles',
      'Wall penetration increases for zero force',
      'Velocity error diverges under any Bd > 0',
    ],
    correctIndex: 0,
    explanation: 'Higher stiffness increases contact force proportionally while zeta = Bd / (2 sqrt(Kd Md)) scales inversely with sqrt(Kd).',
  },
  {
    id: 'q-m8-6',
    moduleId: 'm8',
    kind: 'mcq',
    prompt: 'What state transition matrix F updates x = [theta, thetaDot]^T over timestep dt in the Constant-Velocity Kalman Filter?',
    options: [
      '[[1, dt], [0, 1]]',
      '[[0, 1], [1, 0]]',
      '[[dt, 0], [0, dt]]',
      '[[1, 0], [dt, 1]]',
    ],
    correctIndex: 0,
    explanation: 'theta_{k+1} = theta_k + dt * thetaDot_k and thetaDot_{k+1} = thetaDot_k.',
  },
  {
    id: 'q-m8-7',
    moduleId: 'm8',
    kind: 'mcq',
    prompt: 'Which safety invariant MUST hold when applying shortcut smoothing to an RRT or PRM joint-space path?',
    options: [
      'Every candidate shortcut edge (q_i -> q_j) must be re-validated against collision geometry before removing intermediate waypoints',
      'Shortcuts may slice freely through obstacles',
      'Only the Start and Goal need collision checking',
      'Shortcut smoothing guarantees global shortest path optimality across all of C-space',
    ],
    correctIndex: 0,
    explanation: 'Removing waypoints without edge collision validation could slice directly through workspace obstacles.',
  },
  {
    id: 'q-m8-8',
    moduleId: 'm8',
    kind: 'short-answer',
    prompt: 'Explain the practical engineering difference between RRT and PRM planning strategies and whether either guarantees globally shortest paths under finite iterations.',
    keywords: ['tree', 'roadmap', 'probabilistic', 'optimal', 'finite'],
    modelAnswer: 'RRT grows a single-query exploration tree from Start toward sampled targets, whereas PRM builds a reusable multi-query k-NN roadmap graph searched by Dijkstra; neither guarantees global shortest path optimality under finite sample budgets.',
    explanation: 'Both planners are probabilistically complete rather than globally optimal on finite sample counts.',
  },

  // Module 9: Mobile Robotics & Autonomous Navigation
  {
    id: 'q-m9-1',
    moduleId: 'm9',
    kind: 'numerical',
    prompt: 'A differential-drive robot has wheel radius $r = 0.08\\text{ m}$ and track separation $L = 0.32\\text{ m}$. If $\\omega_L = 4\\text{ rad/s}$ and $\\omega_R = 8\\text{ rad/s}$, what is its forward linear speed $v$ (in $\\text{m/s}$)?',
    mathLatex: String.raw`v = \frac{r}{2}(\omega_R + \omega_L)`,
    numericAnswer: 0.48,
    tolerance: 1e-3,
    unit: 'm/s',
    explanation: '$v = \\frac{0.08}{2}(8 + 4) = 0.04 \\times 12 = 0.48\\text{ m/s}$.',
  },
  {
    id: 'q-m9-2',
    moduleId: 'm9',
    kind: 'numerical',
    prompt: 'For the same robot ($r = 0.08\\text{ m}, L = 0.32\\text{ m}, \\omega_L = 4\\text{ rad/s}, \\omega_R = 8\\text{ rad/s}$), what is angular yaw velocity $\\omega$ (in $\\text{rad/s}$)?',
    mathLatex: String.raw`\omega = \frac{r}{L}(\omega_R - \omega_L)`,
    numericAnswer: 1.0,
    tolerance: 1e-3,
    unit: 'rad/s',
    explanation: '$\\omega = \\frac{0.08}{0.32}(8 - 4) = 0.25 \\times 4 = 1.00\\text{ rad/s}$.',
  },
  {
    id: 'q-m9-3',
    moduleId: 'm9',
    kind: 'mcq',
    prompt: 'In an inverse LiDAR occupancy-grid update, what occurs when a valid beam expires at $r = r_{\\max}$ with `hit = false`?',
    options: [
      'Cells along the ray up to $r_{\\max}$ receive free-space decrement $\\ell_{\\text{free}} < 0$, and NO occupied endpoint is marked',
      'The endpoint at $r_{\\max}$ is marked permanently occupied',
      'All unknown cells in the entire grid become occupied',
      'The robot teleports to $r_{\\max}$',
    ],
    correctIndex: 0,
    explanation: 'Non-hit beams prove space along the laser sightline is clear up to $r_{\\max}$, without inventing a phantom wall at $r_{\\max}$.',
  },
  {
    id: 'q-m9-4',
    moduleId: 'm9',
    kind: 'numerical',
    prompt: 'A cell has accumulated log-odds $l(m_i) = 0.0$ prior to any LiDAR ray crossing it. What is its occupancy probability $p(m_i)$?',
    mathLatex: String.raw`p(m_i) = \frac{1}{1 + e^{-l(m_i)}}`,
    numericAnswer: 0.5,
    tolerance: 1e-3,
    unit: 'probability',
    explanation: '$p(m_i) = 1 / (1 + e^0) = 0.500$.',
  },
  {
    id: 'q-m9-5',
    moduleId: 'm9',
    kind: 'mcq',
    prompt: 'Why must 8-connected A* inspect both shared cardinal cells before taking a diagonal move $(dx, dy)$?',
    options: [
      'To prevent the robot path from slicing diagonally between touching obstacle corners',
      'To make $f(n)$ strictly larger than $2^{31}$',
      'Because Bresenham lines cannot draw diagonals',
      'To turn every obstacle into free space',
    ],
    correctIndex: 0,
    explanation: 'Checking cardinal adjacency prevents illegal corner-cutting through solid diagonal walls.',
  },
  {
    id: 'q-m9-6',
    moduleId: 'm9',
    kind: 'predict',
    prompt: 'Predict what happens in Pure Pursuit steering ($\\kappa = 2 y_{\\text{local}} / L_d^2$) if lookahead distance $L_d$ is set too short relative to cruise speed $v$.',
    options: [
      'Steering gains become aggressive and the robot tends to oscillate around the reference line',
      'Steering commands drop identically to zero',
      'Obstacle inflation radius doubles automatically',
      'Odometry bias disappears completely',
    ],
    correctIndex: 0,
    explanation: 'Very small $L_d$ magnifies lateral errors via $1/L_d^2$, creating underdamped path-tracking oscillation.',
  },
  {
    id: 'q-m9-7',
    moduleId: 'm9',
    kind: 'numerical',
    prompt: 'With Pure Pursuit lookahead $L_d = 0.5\\text{ m}$ and body-frame lateral offset $y_{\\text{local}} = 0.25\\text{ m}$, what steering curvature $\\kappa$ (in $\\text{m}^{-1}$) is commanded?',
    mathLatex: String.raw`\kappa = \frac{2\,y_{\text{local}}}{L_d^2}`,
    numericAnswer: 2.0,
    tolerance: 1e-3,
    unit: 'm^-1',
    explanation: '$\\kappa = \\frac{2 \\times 0.25}{0.5^2} = \\frac{0.5}{0.25} = 2.0\\text{ m}^{-1}$.',
  },
  {
    id: 'q-m9-8',
    moduleId: 'm9',
    kind: 'mcq',
    prompt: 'Why is occupancy-grid mapping using ground-truth poses + known-map EKF localization classified as a SLAM foundation rather than full SLAM?',
    options: [
      'Full SLAM jointly estimates BOTH an initially unknown map AND the uncertain robot trajectory including loop closures',
      'EKF only works on 6-DOF serial arms',
      'Occupancy grids cannot store walls',
      'LiDAR sensors cannot detect circles',
    ],
    correctIndex: 0,
    explanation: 'Mapping with known poses decouples localization; true SLAM simultaneously solves correlated pose and map uncertainty.',
  },
  {
    id: 'q-m9-9',
    moduleId: 'm9',
    kind: 'multi-select',
    prompt: 'Select ALL rigid transforms multiplied together to obtain World end-effector pose $T_W^{\\text{tool}}$ of a mobile manipulator:',
    options: [
      'Mobile base floor pose $T_W^{\\text{base}}(x_b, y_b, \\theta_b)$',
      'Chassis-to-arm pedestal mount offset $T_{\\text{base}}^0$',
      'Manipulator Denavit-Hartenberg forward kinematics $T_0^n(q_{\\text{arm}})$',
      'Battery state-of-charge percentage scalar',
    ],
    correctIndices: [0, 1, 2],
    explanation: '$T_W^{\\text{tool}} = T_W^{\\text{base}}\\,T_{\\text{base}}^0\\,T_0^n(q_{\\text{arm}})$.',
  },
  {
    id: 'q-m9-10',
    moduleId: 'm9',
    kind: 'short-answer',
    prompt: 'Explain why biased wheel odometry drifts indefinitely while a landmark-aided EKF bounds localization error across a multi-lap patrol.',
    keywords: ['drift', 'open-loop', 'landmark', 'innovation', 'covariance'],
    modelAnswer: 'Open-loop odometry integrates encoder bias and slip cumulatively without external reference, causing unbounded drift. An EKF fuses external range-bearing landmark innovations weighed by Kalman gain K to contract covariance P and bound global pose error.',
    explanation: 'External landmark corrections inject bounded global observations that reset accumulated odometric integration drift.',
  },
  // Module 10: Computer Vision, Visual Servoing & Intelligent Automation
  {
    id: 'q-m10-1',
    moduleId: 'm10',
    kind: 'mcq',
    prompt: 'In standard computer vision optical coordinates $\\{C\\}$, which direction corresponds to $+Y_c$ and $+Z_c$?',
    options: [
      '$+Y_c$ points down along image rows and $+Z_c$ points forward along the optical viewing axis',
      '$+Y_c$ points straight up vertically and $+Z_c$ points backward toward the sensor body',
      '$+Y_c$ points right and $+Z_c$ points down',
      'Optical frames use two time axes instead of spatial axes',
    ],
    correctIndex: 0,
    explanation: 'Standard pinhole CV coordinates align $+X_c$ right, $+Y_c$ down, and $+Z_c$ forward along depth.',
  },
  {
    id: 'q-m10-2',
    moduleId: 'm10',
    kind: 'numerical',
    prompt: 'A 3D point lies at $(X_c, Y_c, Z_c) = (0.3, -0.15, 1.5)\\text{ m}$ in a camera with $f_x = 300\\text{ px}, c_x = 160\\text{ px}$. What is its horizontal pixel index $u$ (in px)?',
    numericAnswer: 220,
    tolerance: 0.5,
    unit: 'px',
    explanation: '$u = f_x (X_c / Z_c) + c_x = 300 \\times (0.3 / 1.5) + 160 = 60 + 160 = 220\\text{ px}$.',
  },
  {
    id: 'q-m10-3',
    moduleId: 'm10',
    kind: 'mcq',
    prompt: 'Why is HSV color thresholding typically preferred over raw RGB channel intervals for segmenting colored parts?',
    options: [
      'Hue separates chromatic color from overall brightness variations and shadows',
      'HSV removes the need for a camera intrinsic matrix $K$',
      'RGB images do not store red intensities',
      'HSV guarantees zero specular glare in every metallic mirror',
    ],
    correctIndex: 0,
    explanation: 'Hue encodes color angle largely independent of illumination intensity $V$.',
  },
  {
    id: 'q-m10-4',
    moduleId: 'm10',
    kind: 'predict',
    prompt: 'Predict what happens to a standard non-wraparound red threshold `[340, 360]` if red painted surfaces shift slightly to Hue $= 5^\\circ$ under warm lighting:',
    options: [
      'Pixels near Hue $= 5^\\circ$ drop out of the mask unless circular wraparound across $360^\\circ \\to 0^\\circ$ is handled',
      'The focal length $f_x$ automatically doubles',
      'Every blue object turns red in the image',
      'Circularity drops to negative values',
    ],
    correctIndex: 0,
    explanation: 'Red straddles $0^\\circ / 360^\\circ$, so segmentation must evaluate circular hue intervals cleanly.',
  },
  {
    id: 'q-m10-5',
    moduleId: 'm10',
    kind: 'numerical',
    prompt: 'A segmented circular blob has area $A = 314.16\\text{ px}^2$ and perimeter $P = 62.83\\text{ px}$. Compute its isoperimetric circularity $C = 4\\pi A / P^2$:',
    numericAnswer: 1.0,
    tolerance: 0.05,
    unit: 'ratio',
    explanation: '$C = 4\\pi (314.16) / (62.83)^2 \\approx 3947.8 / 3947.6 \\approx 1.00$.',
  },
  {
    id: 'q-m10-6',
    moduleId: 'm10',
    kind: 'mcq',
    prompt: 'Which nonlinear $3\\times 3$ filter removes isolated single-pixel salt-and-pepper noise most effectively while preserving sharp step edges?',
    options: [
      '$3\\times 3$ Median filter',
      'Box averaging filter',
      'Forward Sobel derivative',
      'Perspective division',
    ],
    correctIndex: 0,
    explanation: 'Median rank sorting discards isolated extreme outlier pixels without smearing crisp edges.',
  },
  {
    id: 'q-m10-7',
    moduleId: 'm10',
    kind: 'multi-select',
    prompt: 'Select ALL valid safeguards required inside a reliable IBVS visual servoing control loop:',
    options: [
      'Halt safely if tracked image feature exits FOV boundaries (`fov-loss`)',
      'Reject non-positive or invalid depth $Z_c \\le 0$ before building $L_s$',
      'Use Levenberg-Marquardt damping when inverting $L_s$ and arm Jacobian $J(q)$',
      'Assume infinite joint velocity limits to accelerate convergence',
    ],
    correctIndices: [0, 1, 2],
    explanation: 'FOV checks, depth positivity guards, and damped pseudoinverses keep closed-loop servoing stable and safe.',
  },
  {
    id: 'q-m10-8',
    moduleId: 'm10',
    kind: 'mcq',
    prompt: 'How do PBVS and IBVS differ primarily in how their feedback error vector is defined?',
    options: [
      'PBVS computes error in reconstructed 3D Cartesian pose space, whereas IBVS computes error directly in 2D image feature coordinates $s - s^*$',
      'PBVS controls joint torques directly while IBVS uses GPS waypoints',
      'IBVS only applies to mobile bases',
      'PBVS uses $2\\times 6$ Image Jacobians directly on pixel rows',
    ],
    correctIndex: 0,
    explanation: 'Position-based servoing lifts features to 3D $SE(3)$ pose first; image-based servoing drives 2D pixel features straight via $L_s$.',
  },
  {
    id: 'q-m10-9',
    moduleId: 'm10',
    kind: 'mcq',
    prompt: 'In a Behavior Tree, when child 1 of a `Sequence` node returns `failure`, what does the `Sequence` return immediately?',
    options: [
      '`failure` without ticking later siblings in that tick',
      '`success` and starts child 2',
      '`running` forever until reset',
      'It swaps child 1 with child 2 automatically',
    ],
    correctIndex: 0,
    explanation: 'A `Sequence` acts as short-circuit logical AND and fails immediately when any step fails.',
  },
  {
    id: 'q-m10-10',
    moduleId: 'm10',
    kind: 'mcq',
    prompt: 'Why must eye-in-hand mobile manipulation compose $T_W^E = T_W^{\\text{base}}\\,T_{\\text{base}}^0\\,T_0^6(q)$ before solving grasp alignment?',
    options: [
      'Both chassis pose $T_W^{\\text{base}}$ and arm joints $q$ move the wrist camera and gripper relative to stationary workstation targets in $\\{W\\}$',
      'Wheel encoders measure pixel HSV saturation directly',
      'Mobile bases eliminate DH parameters',
      'Camera focal length depends on chassis mass',
    ],
    correctIndex: 0,
    explanation: 'The arm base rides atop the mobile platform, so World tool pose couples base $SE(2)$ motion with 6-DOF kinematics.',
  },
  {
    id: 'q-m10-11',
    moduleId: 'm10',
    kind: 'multi-select',
    prompt: 'Select ALL fault classes explicitly tested by the autonomous mobile manipulation Behavior Tree mission:',
    options: [
      'Perception target missing / lost (`fault-perception`)',
      'Unreachable target outside navigable / workspace limits (`fault-unreachable`)',
      'Predicted arm-obstacle interference collision (`fault-collision`)',
      'Cloud SaaS billing API rate exhaustion',
    ],
    correctIndices: [0, 1, 2],
    explanation: 'The offline platform tests perception loss, reachability failure, and obstacle collision recovery without any cloud services.',
  },
  {
    id: 'q-m10-12',
    moduleId: 'm10',
    kind: 'short-answer',
    prompt: 'Explain how a camera pixel centroid detection $(\\bar{u}, \\bar{v})$ is transformed into a graspable World coordinate $\\hat{p}^W$ for a mobile manipulator, and why depth $Z_c$ is necessary.',
    keywords: ['ray', 'depth', 'Z_c', 'intrinsic', 'extrinsic', 'T_W^C'],
    modelAnswer: 'A single 2D pixel only defines a 3D optical ray through K^{-1}[u, v, 1]^T; scaling that ray by measured optical depth Z_c recovers the 3D point p^C in optical frame {C}, which is then transformed by camera extrinsics T_W^C into World coordinates p^W for A* navigation and arm IK.',
    explanation: 'Perspective projection loses scale along the ray, so metric depth Z_c plus calibrated K and T_W^C are essential to locate targets in 3D.',
  },
  // Module 11: Industrial Robotics, Digital Twins & Smart Manufacturing
  {
    id: 'q-m11-1',
    moduleId: 'm11',
    kind: 'mcq',
    prompt: 'In an educational Digital Twin architecture, why should the discrete-event factory clock decouple simulation steps $\\Delta t$ from browser GPU FPS?',
    options: [
      'So production makespan, sensor triggers, and OEE remain identical regardless of monitor refresh rate or frame drops',
      'So products can teleport across unloaded workstations',
      'To force all conveyors to run only in reverse',
      'To require external cloud SQL servers',
    ],
    correctIndex: 0,
    explanation: 'Fixed-timestep simulation paired with seeded PRNG keeps outputs deterministic and frame-rate independent.',
  },
  {
    id: 'q-m11-2',
    moduleId: 'm11',
    kind: 'numerical',
    prompt: 'A conveyor moves forward at $v_{\\text{belt}} = 0.50\\text{ m/s}$ along a $3.0\\text{ m}$ segment from $s = 0.25\\text{ m}$. At what position $s$ (in m) does the unblocked product sit after $\\Delta t = 2.5\\text{ s}$?',
    numericAnswer: 1.5,
    tolerance: 0.02,
    unit: 'm',
    explanation: '$s = 0.25 + 0.50 \\times 2.5 = 1.50\\text{ m}$.',
  },
  {
    id: 'q-m11-3',
    moduleId: 'm11',
    kind: 'mcq',
    prompt: 'Which priority rule minimizes average waiting time across static jobs competing on a shared bottleneck workstation?',
    options: [
      'Shortest Processing Time (`SPT`)',
      'Longest Processing Time (`LPT`)',
      'Random tie-breaking only',
      'Reversing conveyor belts continuously',
    ],
    correctIndex: 0,
    explanation: 'Executing shorter operations first clears queued waiting jobs quickly and shrinks mean flow time.',
  },
  {
    id: 'q-m11-4',
    moduleId: 'm11',
    kind: 'numerical',
    prompt: 'A simulated factory runs with Availability $= 0.85$, Performance $= 0.80$, and Quality $= 0.90$. What is the resulting educational OEE (in %)?',
    numericAnswer: 61.2,
    tolerance: 0.3,
    unit: '%',
    explanation: '$\\text{OEE} = 0.85 \\times 0.80 \\times 0.90 = 0.612 = 61.2\\%$.',
  },
  {
    id: 'q-m11-5',
    moduleId: 'm11',
    kind: 'mcq',
    prompt: 'How are factory discrete events ordered inside `DeterministicEventQueue` when two events share the exact same timestamp $t$?',
    options: [
      'By monotonically increasing deterministic sequence number `seq`',
      'By calling `Math.random()` on every pop',
      'By dropping the second event silently',
      'By alphabetical browser user-agent string',
    ],
    correctIndex: 0,
    explanation: 'Sorting by `(timeS, seq)` guarantees identical execution order across every replay.',
  },
  {
    id: 'q-m11-6',
    moduleId: 'm11',
    kind: 'predict',
    prompt: 'Predict what happens on an active conveyor when downstream belt exit blocks and a second unit follows closely behind unit 1:',
    options: [
      'Unit 2 stops upstream behind unit 1 obeying minimum spacing $d_{\\min}$ instead of intersecting through unit 1',
      'Unit 2 teleports directly onto bin-accept',
      'Conveyor speed flips negative automatically',
      'Robot joint angles reset to NaN',
    ],
    correctIndex: 0,
    explanation: 'Spacing bounds along belt distance $s$ make blocked parts accumulate cleanly.',
  },
  {
    id: 'q-m11-7',
    moduleId: 'm11',
    kind: 'multi-select',
    prompt: 'Select ALL valid fault behaviors enforced by the Smart Factory fault-management engine:',
    options: [
      'Cancel pending completion events owned by the faulted workstation so no phantom completion occurs',
      'Preserve affected workpiece state rather than deleting parts silently',
      'Block dependent operations until explicit recovery clears the active fault',
      'Fabricate 100% OEE by hiding downtime hours',
    ],
    correctIndices: [0, 1, 2],
    explanation: 'Safe fault handling cancels stale timers, preserves parts, blocks dependent ops, and tracks real downtime in OEE.',
  },
  {
    id: 'q-m11-8',
    moduleId: 'm11',
    kind: 'mcq',
    prompt: 'Why must robot workstation pick-and-place tasks use planned FK/IK trajectories rather than instant pose teleportation?',
    options: [
      'Cycle time, collision clearance, joint limits, and object attachment depend on real articulated manipulator motion over time',
      'Teleportation requires paying cloud API fees',
      'Trajectories only affect conveyor width',
      'Forward kinematics cannot evaluate 6-DOF arms',
    ],
    correctIndex: 0,
    explanation: 'Planned `q(t)` trajectories ensure cycle duration, collision clearance, and visual physics match kinematic laws.',
  },
  {
    id: 'q-m11-9',
    moduleId: 'm11',
    kind: 'numerical',
    prompt: 'If a cell produces $18$ accepted units across $T_{\\text{sim}} = 45.0\\text{ s}$, what is the good production throughput in units/min?',
    numericAnswer: 24.0,
    tolerance: 0.1,
    unit: 'units/min',
    explanation: '$\\text{TH} = (18 / 45.0) \\times 60 = 24.0\\text{ units/min}$.',
  },
  {
    id: 'q-m11-10',
    moduleId: 'm11',
    kind: 'mcq',
    prompt: 'Which graph property causes the visual workflow compiler (`validateFactoryWorkflow`) to reject a workflow before execution?',
    options: [
      'Cyclic dependency loops, unreachable nodes, missing End reachability, or unknown workstation assignments',
      'Having sequential Start -> Input -> Robot -> End edges',
      'Inspecting components before packaging',
      'Setting positive node durations',
    ],
    correctIndex: 0,
    explanation: 'Kahn’s topological check and reachability ensure every compiled workflow is a valid executable DAG.',
  },
  {
    id: 'q-m11-11',
    moduleId: 'm11',
    kind: 'multi-select',
    prompt: 'Select ALL conveyor photo-eye sensor types simulated along factory belt segments:',
    options: ['Entry beam sensor', 'Object-detect midpoint sensor', 'Exit sensor', 'Jam occupancy sensor'],
    correctIndices: [0, 1, 2, 3],
    explanation: 'Conveyor segments monitor entry, midpoint object presence, exit passage, and over-capacity jam conditions.',
  },
  {
    id: 'q-m11-12',
    moduleId: 'm11',
    kind: 'mcq',
    prompt: 'Which honest limitation applies to this Smart Factory Simulation Studio?',
    options: [
      'It models educational discrete-event logistics, kinematics, and OEE—not certified physical PLC safety or hard fieldbus protocols',
      'It cannot run offline without paid assets',
      'It omits 3D visualization of robots',
      'It supports only fixed-base 2R robots inside factory cells',
    ],
    correctIndex: 0,
    explanation: 'Transparent engineering documentation separates simulated digital-twin models from certified industrial PLCs.',
  },
  {
    id: 'q-m11-13',
    moduleId: 'm11',
    kind: 'numerical',
    prompt: 'Workstation A runs busy for $18.0\\text{ s}$ and faulted/down for $4.0\\text{ s}$ across a $30.0\\text{ s}$ simulation run. What is Workstation A busy utilization (in %)?',
    numericAnswer: 60.0,
    tolerance: 0.2,
    unit: '%',
    explanation: '$U_A = (18.0 / 30.0) \\times 100\\% = 60.0\\%$.',
  },
  {
    id: 'q-m11-14',
    moduleId: 'm11',
    kind: 'short-answer',
    prompt: 'Explain Little’s Law ($\\text{WIP} = \\text{TH} \\times \\text{CT}$) for an automated sorting line and why flooding a bottleneck belt with extra parts degrades lead time.',
    keywords: ['bottleneck', 'cycle time', 'throughput', 'WIP', 'queue'],
    modelAnswer: 'Since line throughput TH is bounded by the slowest bottleneck station, releasing excess WIP onto conveyors beyond capacity cannot raise TH and instead proportionally increases queue length and average cycle time CT = WIP / TH.',
    explanation: 'Balancing release rates to bottleneck capacity keeps Work-In-Process low and cycle times fast.',
  },
  // Module 12: Industrial PLC Programming & Automation Control
  {
    id: 'q-m12-1',
    moduleId: 'm12',
    kind: 'mcq',
    prompt: 'What is the correct ordered sequence of phases within one deterministic virtual PLC scan cycle?',
    options: [
      'Freeze Input Snapshot $\\to$ Execute Ladder/FBD/SFC $\\to$ Update Timers/Counters $\\to$ Apply Interlock Gating $\\to$ Resolve Outputs & Diagnostics',
      'Write Random Outputs $\\to$ Skip Inputs $\\to$ Sleep Wall-Clock',
      'Execute React Render $\\to$ Read Physical PLC Cable $\\to$ Delete Alarms',
      'Compute Inverse Kinematics $\\to$ Ignore Coils',
    ],
    correctIndex: 0,
    explanation: 'Reading a consistent input snapshot prior to logic evaluation ensures deterministic coil resolution.',
  },
  {
    id: 'q-m12-2',
    moduleId: 'm12',
    kind: 'numerical',
    prompt: 'A conveyor motor load channel (`4–20 mA` scaled linearly to `0–16 A`) reads raw $16.0\\text{ mA}$. What is the scaled engineering current (in A)?',
    numericAnswer: 12.0,
    tolerance: 0.05,
    unit: 'A',
    explanation: 'Normalized fraction $= (16 - 4)/(20 - 4) = 12/16 = 0.75$, giving $0.75 \\times 16\\text{ A} = 12.0\\text{ A}$.',
  },
  {
    id: 'q-m12-3',
    moduleId: 'm12',
    kind: 'mcq',
    prompt: 'What fault condition does an analog `4–20 mA` current-loop transmitter diagnose whenever raw current drops below `3.6 mA`?',
    options: [
      'Open-circuit wire-break or transmitter power-loss fault',
      'Maximum overload torque spike',
      'Full tank calibration reached',
      'Valid 100% nominal belt speed',
    ],
    correctIndex: 0,
    explanation: 'Live-zero `4–20 mA` instrumentation places dead $0\\text{ mA}$ cleanly outside normal `[4, 20]` measurement span.',
  },
  {
    id: 'q-m12-4',
    moduleId: 'm12',
    kind: 'numerical',
    prompt: 'A `TON` timer with preset $\\text{PT} = 1.2\\text{ s}$ is scanned deterministically at fixed step $\\Delta t_{\\text{scan}} = 0.05\\text{ s}$ with `IN = TRUE`. How many scans elapse until `Q` transitions TRUE?',
    numericAnswer: 24,
    tolerance: 0.5,
    unit: 'scans',
    explanation: '$1.2 / 0.05 = 24\\text{ scans}$.',
  },
  {
    id: 'q-m12-5',
    moduleId: 'm12',
    kind: 'predict',
    prompt: 'Predict what happens to a standard non-retentive `TON` timer (`PT = 1.0 s`) if `IN` stays `TRUE` for `0.7 s`, drops `FALSE` for one scan, and turns `TRUE` again:',
    options: [
      'Accumulated time `ET` resets immediately to `0.0 s` on the drop, requiring another full `1.0 s` before `Q` asserts',
      '`ET` stays frozen at `0.7 s` and finishes in `0.3 s`',
      '`Q` latches permanently TRUE',
      '`ET` counts backward into negative seconds',
    ],
    correctIndex: 0,
    explanation: 'Standard `TON` clears `ET = 0` and `Q = FALSE` immediately whenever `IN` turns off.',
  },
  {
    id: 'q-m12-6',
    moduleId: 'm12',
    kind: 'mcq',
    prompt: 'Which industrial timer produces a clean fixed-duration output pulse of length `PT` triggered on a rising edge `0 -> 1`, ignoring bounces during the active pulse?',
    options: ['Pulse Timer (`TP`)', 'On-Delay Timer (`TON`)', 'Off-Delay Timer (`TOF`)', 'Count-Up (`CTU`)'],
    correctIndex: 0,
    explanation: 'Pulse timer `TP` starts a fixed non-retriggerable `PT` pulse on rising trigger.',
  },
  {
    id: 'q-m12-7',
    moduleId: 'm12',
    kind: 'multi-select',
    prompt: 'Select ALL defects caught statically by `validateLadderProgram` before permitting PLC `RUN` mode:',
    options: [
      'Multiple standard `( )` coils writing to the exact same `%QX` output address (`CONFLICTING_COILS`)',
      'Coils attempting to overwrite a physical input address (`%IX`)',
      'Negative timer preset `PT < 0` or missing contact operand',
      'Using parallel OR contact branches to seal around a momentary Start button',
    ],
    correctIndices: [0, 1, 2],
    explanation: 'Conflicting standard coils, invalid input targets, and invalid timer parameters are flagged as errors; OR seal-in latches are valid standard practice.',
  },
  {
    id: 'q-m12-8',
    moduleId: 'm12',
    kind: 'numerical',
    prompt: 'A batch Counter `CTU` (`PV = 10`, initially `CV = 0`) monitors a photo-eye remaining continuously `TRUE` for `15` scans, then drops `FALSE` for `2` scans, then pulses `TRUE` once more. What is final `CV`?',
    numericAnswer: 2,
    tolerance: 0.1,
    unit: 'counts',
    explanation: 'Edge-triggered counting increments strictly on rising `0 -> 1` transitions ($1 + 1 = 2$).',
  },
  {
    id: 'q-m12-9',
    moduleId: 'm12',
    kind: 'mcq',
    prompt: 'Why does the Robot Program Interpreter reject pose teleportation on `MOVEJ` and `MOVEL` instructions?',
    options: [
      'So motions follow trajectory-planned joint/Cartesian samples verified against collisions and pause safely on PLC interlock drops',
      'So subroutines never return',
      'So `WAIT_DI` loops infinitely',
      'So PLC modes convert into analog volts',
    ],
    correctIndex: 0,
    explanation: 'Actual trajectory sampling enforces kinematics, velocity bounds, collision guards, and mid-motion interlock holds.',
  },
  {
    id: 'q-m12-10',
    moduleId: 'm12',
    kind: 'mcq',
    prompt: 'How should the HMI Manual mode control treat an active Conveyor Jam fault or Simulated Emergency Stop?',
    options: [
      'Honor the interlock latch cleanly and prohibit equipment motion until safe recovery and Reset occur',
      'Automatically override every interlock when clicked twice',
      'Clear all alarm logs silently',
      'Switch `%IX0.2` to analog input',
    ],
    correctIndex: 0,
    explanation: 'HMI panels must respect PLC operational interlocks and never silently bypass fault latches.',
  },
  {
    id: 'q-m12-11',
    moduleId: 'm12',
    kind: 'multi-select',
    prompt: 'Select ALL valid stages in an industrial `AlarmManager` lifecycle preserving audit integrity:',
    options: [
      '`active` when fault triggers',
      '`acknowledged` when operator logs awareness',
      '`cleared` once field fault recovers while retaining permanent record in history',
      'Permanently purged/erased from memory the moment fault clears',
    ],
    correctIndices: [0, 1, 2],
    explanation: 'Cleared alarms preserve their activation, acknowledgement, and recovery timestamps inside audit history.',
  },
  {
    id: 'q-m12-12',
    moduleId: 'm12',
    kind: 'mcq',
    prompt: 'Which engineering boundary accurately describes this PLC Studio environment?',
    options: [
      'Deterministic virtual educational PLC (Ladder, FBD subset, SFC, HMI, Robot Seq) driving Factory Twin—not certified SIL safety PLCs or physical EtherCAT hardware',
      'Full ISO 13849 PLe safety PLC replacing physical safety relays',
      'Proprietary Siemens TIA Portal Profinet hardware driver',
      'Supports zero real timers or counters',
    ],
    correctIndex: 0,
    explanation: 'Honest technical scoping distinguishes software education tools cleanly from certified industrial safety controllers.',
  },
  {
    id: 'q-m12-13',
    moduleId: 'm12',
    kind: 'mcq',
    prompt: 'In an FBD diagram, why does connecting `SCALE` output directly to `AND` input trigger a validation error?',
    options: [
      '`SCALE` outputs a `real` numeric engineering value whereas `AND` requires `bool` logic operands (`GT`/`LT` comparator needed)',
      '`SCALE` cannot execute in topological order',
      '`AND` gates do not support pins',
      '`FBD` runs only in `STOP` mode',
    ],
    correctIndex: 0,
    explanation: 'Strict typed pin validation catches analog-vs-boolean wiring bugs.',
  },
  {
    id: 'q-m12-14',
    moduleId: 'm12',
    kind: 'numerical',
    prompt: 'With fixed PLC scan period `25 ms`, executing coupled simulation for `2.5 s` runs how many deterministic PLC scan cycles?',
    numericAnswer: 100,
    tolerance: 0.5,
    unit: 'scans',
    explanation: '$2.5 / 0.025 = 100\\text{ scans}$.',
  },
  {
    id: 'q-m12-15',
    moduleId: 'm12',
    kind: 'short-answer',
    prompt: 'Explain the role of the Start/Stop seal-in `%MX0.0` ladder circuit alongside `NC` fault interlocks (`Stop`, `E-Stop`, `Jam`) during the Signature Sorting & Assembly conveyor jam drill.',
    keywords: ['seal-in', 'momentary', 'NC', 'latch', 'interlock', 'reset'],
    modelAnswer: 'Momentary Start (%IX0.0) initiates parallel feedback latch %MX0.0 cleanly while series NC inputs (Stop, E-Stop, and NOT Jam) allow power to sustain conveyor command %QX0.0. When a jam triggers %IX0.2, NC(%IX0.2) opens immediately, dropping %MX0.0 and conveyor output while latching an alarm until acknowledged, cleared, and explicitly reset.',
    explanation: 'Series fail-safe/fault contacts inside a parallel seal-in rung guarantee immediate deterministic shutdown on jam or stop.',
  },
  {
    id: 'q-m13-1',
    moduleId: 'm13',
    kind: 'mcq',
    prompt: 'For IPv4 host `192.168.10.21/24`, what is the network address and subnet broadcast address?',
    options: [
      'Network `192.168.10.0`, Broadcast `192.168.10.255`',
      'Network `192.168.0.0`, Broadcast `192.168.255.255`',
      'Network `192.168.10.1`, Broadcast `192.168.10.254`',
      'Network `192.168.10.16`, Broadcast `192.168.10.31`',
    ],
    correctIndex: 0,
    explanation: 'With `/24` (`255.255.255.0`), the last octet contains all host bits: `0` is network ID and `255` is broadcast.',
  },
  {
    id: 'q-m13-2',
    moduleId: 'm13',
    kind: 'numerical',
    prompt: 'How many usable host IPv4 addresses exist inside a `/26` (`255.255.255.192`) subnet?',
    numericAnswer: 62,
    tolerance: 0.1,
    unit: 'hosts',
    explanation: '$2^{32-26} - 2 = 2^6 - 2 = 64 - 2 = 62\\text{ usable hosts}$.',
  },
  {
    id: 'q-m13-3',
    moduleId: 'm13',
    kind: 'mcq',
    prompt: 'Which Modbus exception code is returned when a client requests register `startAddress = 999` beyond the slave register bank?',
    options: [
      '`0x02` (Illegal Data Address)',
      '`0x01` (Illegal Function)',
      '`0x06` (Server Device Busy)',
      '`0x00` (No Error)',
    ],
    correctIndex: 0,
    explanation: 'Invalid coil or register ranges return Modbus Exception `0x02`.',
  },
  {
    id: 'q-m13-4',
    moduleId: 'm13',
    kind: 'mcq',
    prompt: 'Which polynomial and byte order does standard Modbus RTU use for its 16-bit frame checksum?',
    options: [
      'Reflected `0xA001` (`0x8005`), init `0xFFFF`, transmitted little-endian (`CRC_Lo`, `CRC_Hi`)',
      'XOR sum only, init `0x0000`, ASCII hex string',
      'CRC-32 Ethernet polynomial, big-endian',
      'IPv4 header ones-complement checksum',
    ],
    correctIndex: 0,
    explanation: 'Modbus RTU specifies reflected CRC-16 `0xA001` initialized at `0xFFFF` with little-endian trailing bytes.',
  },
  {
    id: 'q-m13-5',
    moduleId: 'm13',
    kind: 'numerical',
    prompt: 'For serial port `9600 bps` and `8E1` framing (`11` bits per byte), what is the Modbus RTU $T_{3.5}$ inter-frame silence duration in milliseconds (within `+/- 0.1 ms`)?',
    numericAnswer: 4.01,
    tolerance: 0.1,
    unit: 'ms',
    explanation: '$t_{\\text{char}} = 11 / 9600 \\approx 1.1458\\text{ ms}$; $T_{3.5} = 3.5 \\times 1.1458 \\approx 4.01\\text{ ms}$.',
  },
  {
    id: 'q-m13-6',
    moduleId: 'm13',
    kind: 'mcq',
    prompt: 'In OPC UA, why does writing a new float to `ns=2;s=Line.OEE_Pct` fail?',
    options: [
      'Because its `accessLevel` is `RO` (Read-Only), returning `Bad_NotWritable`',
      'Because OPC UA only allows Booleans',
      'Because Port 502 is closed',
      'Because the Historian compressed it away',
    ],
    correctIndex: 0,
    explanation: 'Read-only KPIs and sensor variables enforce `accessLevel: RO` and reject writes cleanly with `Bad_NotWritable`.',
  },
  {
    id: 'q-m13-7',
    moduleId: 'm13',
    kind: 'mcq',
    prompt: 'How should SCADA classify a tag when its source PLC becomes partitioned and silence exceeds `staleTimeoutS`?',
    options: [
      'Explicitly set quality to `Bad` / `Stale` instead of displaying cached data as `Good`',
      'Keep displaying the cached number as green `Good` permanently',
      'Reset the IPv4 subnet mask to `/8`',
      'Turn off the 3D Factory viewport',
    ],
    correctIndex: 0,
    explanation: 'Honest quality flags prevent operators from acting on frozen stale sensor values during comm outages.',
  },
  {
    id: 'q-m13-8',
    moduleId: 'm13',
    kind: 'mcq',
    prompt: 'Why does a managed `Ring` topology preserve communication after one broken link between adjacent nodes?',
    options: [
      'Shortest-latency routing dynamically switches to the opposite path around the ring (`usedBackupLink = true`)',
      'Broken cables automatically heal themselves via UDP broadcast',
      'Ring switches skip IPv4 subnet checks completely',
      'It sends Modbus RTU frames over Wi-Fi',
    ],
    correctIndex: 0,
    explanation: 'With biconnected edge redundancy, routing fails over cleanly onto the alternate path.',
  },
  {
    id: 'q-m13-9',
    moduleId: 'm13',
    kind: 'multi-select',
    prompt: 'Which statements are TRUE regarding this educational Net / SCADA environment?',
    options: [
      'Uses deterministic seeded PRNG, bounded queues (`256`), and a single shared clock with Factory Simulation',
      'Implements MBAP Modbus TCP framing, Modbus RTU CRC-16 (`0xA001`), and educational OPC UA node browsing',
      'Is NOT a certified IEC 62541 server, physical RS-485 serial port driver, or persistent external SQL historian',
      'Directly deploys unauthorized exploit payloads onto real plant infrastructure',
    ],
    correctIndices: [0, 1, 2],
    explanation: 'The simulator accurately models bounded protocols and defensive education while explicitly scoping hardware/persistence boundaries.',
  },
  {
    id: 'q-m13-10',
    moduleId: 'm13',
    kind: 'mcq',
    prompt: 'In Historian `COV Deadband` mode (`deadband = 0.25`), when is a new numeric sample stored?',
    options: [
      'When $|v_{\\text{curr}} - v_{\\text{last}}| \\ge 0.25$ OR when tag quality changes',
      'Strictly every `10 ms` even if constant',
      'Only when packets time out',
      'Never on floating-point tags',
    ],
    correctIndex: 0,
    explanation: 'COV stores points only when deviation exceeds the deadband or when tag quality transitions.',
  },
  {
    id: 'q-m13-11',
    moduleId: 'm13',
    kind: 'numerical',
    prompt: 'If one-way path latency between `scada-srv` and `plc-1` is `4 ms` and artificial `latencyBoostMs = 25 ms`, what is the Ping RTT reported in milliseconds?',
    numericAnswer: 58,
    tolerance: 0.1,
    unit: 'ms',
    explanation: '$\\text{RTT} = 2 \\times (4 + 25) = 58\\text{ ms}$.',
  },
  {
    id: 'q-m13-12',
    moduleId: 'm13',
    kind: 'predict',
    prompt: 'In the Distributed Smart Factory simulation, you sever the link `PLC-1 <-> PLC-2` while workpieces are feeding. What happens after the communication watchdog expires (`2.5s`)?',
    options: [
      '`PLC-1` enters communication timeout hold, conveyor stops feeding blind, `SCADA` displays `Bad`/`Stale` tags, and recovery resumes cleanly once restored',
      'Conveyors double speed indefinitely',
      'VLAN enforcement switches off automatically',
      'CRC-16 fails on all TCP headers',
    ],
    correctIndex: 0,
    explanation: 'Safe fail-stop interlocks pause transport during cross-PLC partitions and clear cleanly on network recovery.',
  },
  {
    id: 'q-m13-13',
    moduleId: 'm13',
    kind: 'mcq',
    prompt: 'Which defensive control blocks a remote device `vis-sens` from altering registers on write-protected `rio-1`?',
    options: [
      'Device `allowRemoteWrite = false` enforcement and Security Audit Trail `DENIED` logging',
      'Lowering Modbus RTU baud rate to 9600 bps',
      'Disabling Historian CSV export',
      'Doubling OPC UA `publishingIntervalS`',
    ],
    correctIndex: 0,
    explanation: 'Write-protection ACLs block unauthorized write mutations before registers change and emit critical audit logs.',
  },
  {
    id: 'q-m13-14',
    moduleId: 'm13',
    kind: 'mcq',
    prompt: 'When `enforceVlanSegmentation` is enabled, why is direct unrouted access from `eng-ws` (`OT-SUPERVISORY`) to `plc-1` (`OT-CELL`) blocked?',
    options: [
      'Zone segmentation restricts direct cell-controller writes exclusively to authorized peers or approved supervisory gateways',
      'Because `eng-ws` lacks a MAC address',
      'Because switches cannot forward TCP port 502',
      'Because Holding Registers (`4x`) do not support VLANs',
    ],
    correctIndex: 0,
    explanation: 'OT segmentation isolates field control networks from general engineering workstations.',
  },
  {
    id: 'q-m13-15',
    moduleId: 'm13',
    kind: 'mcq',
    prompt: 'What prevents an inflight queue flood or duplicate packet replay from corrupting distributed `PLC-2` cycle handshakes?',
    options: [
      'Bounded queue capacity (`<= 256` msgs) paired with monotonic `seenDedupKeys` duplicate blocking',
      'Disabling MBAP Transaction IDs completely',
      'Setting OPC UA lifetime to 0 seconds',
      'Removing switch links from the topology',
    ],
    correctIndex: 0,
    explanation: 'Admission bounds keep runtime stable while deduplication guarantees idempotent handshake execution.',
  },
  {
    id: 'q-m13-16',
    moduleId: 'm13',
    kind: 'short-answer',
    prompt: 'Describe how SCADA tags, OPC UA monitored items, Historian sampling, Distributed PLCs (`PLC-1/2/3`), and the 3D Factory Twin stay consistent without drift on one shared simulation clock.',
    keywords: ['clock', 'sync', 'watchdog', 'quality', 'historian', 'handshake'],
    modelAnswer: 'Each tick advances Factory physics, PLC-1/2/3 scans, the bounded network message queue, OPC UA subscriptions, SCADA tag quality evaluation (`Good/Bad/Stale`), and Historian sampling (`periodic/COV`) sequentially using one shared deterministic `dt`. Distributed PLC handshakes and SCADA commands travel exclusively through the network queue so partitions trigger explicit watchdog holds and consistent telemetry timestamps across UI views.',
    explanation: 'Centralizing all time steps on one synchronized simulation clock eliminates drift between physical motion, communication delays, alarms, and historian charts.',
  },
  {
    id: 'q-m14-1',
    moduleId: 'm14',
    kind: 'mcq',
    prompt: 'Why must Research Studio data acquisition decouple timestamps (`simTimeS`) from browser wall-clock rendering (`requestAnimationFrame`)?',
    options: [
      'Fixed simulated-time sampling ensures deterministic FFT spacing and repeatable differential equation residuals regardless of UI frame drops',
      'Browser `requestAnimationFrame` disables floating-point addition',
      'Simulated timestamps run backward during CSV exports',
      'Wall-clock rendering automatically calibrates DC motors',
    ],
    correctIndex: 0,
    explanation: 'Independent simulation clocks eliminate UI-induced jitter in derivatives, filters, and Fourier bins.',
  },
  {
    id: 'q-m14-2',
    moduleId: 'm14',
    kind: 'numerical',
    prompt: 'A signal is sampled uniformly at $f_s = 100\\text{ Hz}$ for $N = 200$ samples. What is the Nyquist frequency $f_{\\text{nyq}}$ in Hz?',
    numericAnswer: 50,
    tolerance: 0.1,
    unit: 'Hz',
    explanation: '$f_{\\text{nyq}} = f_s / 2 = 100 / 2 = 50\\text{ Hz}$.',
  },
  {
    id: 'q-m14-3',
    moduleId: 'm14',
    kind: 'numerical',
    prompt: 'With $f_s = 128\\text{ Hz}$ and $N = 256$ uniform samples, what is the DFT frequency bin resolution $\\Delta f$ in Hz?',
    numericAnswer: 0.5,
    tolerance: 0.01,
    unit: 'Hz',
    explanation: '$\\Delta f = f_s / N = 128 / 256 = 0.5\\text{ Hz}$.',
  },
  {
    id: 'q-m14-4',
    moduleId: 'm14',
    kind: 'mcq',
    prompt: 'What occurs if an incoming continuous mechanical vibration at `38 Hz` is sampled at `50 Hz` ($f_{\\text{nyq}} = 25\\text{ Hz}$)?',
    options: [
      'It aliases irreversibly down to an apparent `12 Hz` component in the discrete spectrum',
      'FFT filters it automatically to `0 Hz`',
      'Hann window doubles the Nyquist frequency cleanly to `50 Hz`',
      'Bilinear transformation restores `38 Hz`',
    ],
    correctIndex: 0,
    explanation: 'Frequency above $f_s/2$ folds by $|38 - 50| = 12\\text{ Hz}$ and cannot be separated post-sampling.',
  },
  {
    id: 'q-m14-5',
    moduleId: 'm14',
    kind: 'mcq',
    prompt: 'Which filter removes isolated single-sample spike outliers most effectively without blurring sharp step edges?',
    options: ['Odd-window Median filter', 'Raw finite-difference derivative', 'Linear integration', 'Exponential moving average with α=0.05'],
    correctIndex: 0,
    explanation: 'Rank-order median selection discards extreme single spikes completely cleanly.',
  },
  {
    id: 'q-m14-6',
    moduleId: 'm14',
    kind: 'mcq',
    prompt: 'Why is Hann window tapering commonly applied prior to spectral peak estimation on non-integer-cycle records?',
    options: [
      'To attenuate boundary discontinuities and reduce sidelobe spectral leakage across neighboring frequency bins',
      'To increase sample count $N$ to infinity',
      'To eliminate constant encoder zero-offset bias without subtraction',
      'To convert torques into volts',
    ],
    correctIndex: 0,
    explanation: 'Smooth zero-boundary tapering suppresses sidelobe ringing caused by abrupt finite-record truncation.',
  },
  {
    id: 'q-m14-7',
    moduleId: 'm14',
    kind: 'mcq',
    prompt: 'If Levenberg–Marquardt System Identification achieves `Fit = 99.1%` yet reports `Jacobian Rank = 2 / 3` and `Cond # = ∞`, what should an engineer conclude?',
    options: [
      'The excitation lacked richness to uniquely separate all 3 parameters; low residual fit does NOT guarantee physical parameter uniqueness',
      'All 3 physical parameters are verified hardware truths',
      'RMSE calculation is broken',
      'Increasing noise will make Rank equal 4',
    ],
    correctIndex: 0,
    explanation: 'Rank deficiency proves collinear directions shift parameters freely without changing the observed fit.',
  },
  {
    id: 'q-m14-8',
    moduleId: 'm14',
    kind: 'mcq',
    prompt: 'Which excitation signal class provides superior persistent excitation across multiple modes for 2nd-order dynamics identification?',
    options: [
      'Multi-frequency sine or Pseudo-Random Binary Sequence (PRBS)',
      'Constant zero input $u(t)=0$',
      'Single constant DC step holding steady only',
      'Tiny finite difference $\\delta = 10^{-11}$',
    ],
    correctIndex: 0,
    explanation: 'Broadband multi-sine and PRBS inputs excite both transient natural modes and steady gains simultaneously.',
  },
  {
    id: 'q-m14-9',
    moduleId: 'm14',
    kind: 'mcq',
    prompt: 'If a constrained trajectory optimizer searches for minimum duration, yet even the slowest admissible trajectory violates $\\tau_{\\max} = 5\\text{ N}\\cdot\\text{m}$ under gravity, what must happen?',
    options: [
      'The optimizer reports `INFEASIBLE` with explicit constraint violations instead of presenting an unsafe invalid solution',
      'It ignores gravity torques and returns $T = 0.35\\text{ s}$',
      'It overrides $\\tau_{\\max}$ quietly to `50 Nm`',
      'It converts torque units to millinewtons',
    ],
    correctIndex: 0,
    explanation: 'Strict hard-constraint enforcement forbids claiming optimality when physical feasibility fails.',
  },
  {
    id: 'q-m14-10',
    moduleId: 'm14',
    kind: 'mcq',
    prompt: 'When does Nelder–Mead Simplex hold a practical advantage over numerical Gradient Descent?',
    options: [
      'When simulation objectives (e.g. peak overshoot or saturation clipping) contain non-smooth kinks or numerical noise in low dimensions',
      'When there are 10,000 smooth linear parameters',
      'Only when Hessian matrices are strictly diagonal zero',
      'Only on CSV string columns',
    ],
    correctIndex: 0,
    explanation: 'Derivative-free simplex comparisons navigate small-dimensional nonsmooth simulation metrics without gradient blowups.',
  },
  {
    id: 'q-m14-11',
    moduleId: 'm14',
    kind: 'numerical',
    prompt: 'In seeded Monte Carlo analysis, standard error of the mean scales as $\\sigma / \\sqrt{N}$. By what factor does standard error change when $N$ increases from $40$ to $360$ ($9\\times$ larger)? Answer as the factor $< 1$ (e.g. `0.333`).',
    numericAnswer: 0.333,
    tolerance: 0.01,
    unit: '×',
    explanation: '$1 / \\sqrt{9} = 1/3 \\approx 0.333$.',
  },
  {
    id: 'q-m14-12',
    moduleId: 'm14',
    kind: 'mcq',
    prompt: 'In uncertainty quantification on nonlinear Forward Kinematics, why do we report `[p05, p95]` percentiles alongside `mean ± 1.96·SE`?',
    options: [
      '`mean CI` bounds where the average lies, while `[p05, p95]` characterizes actual skewed single-shot spread of the physical output',
      'Percentiles delete outliers permanently from datasets',
      '`mean CI` equals standard deviation times 100',
      'Percentiles require zero random draws',
    ],
    correctIndex: 0,
    explanation: 'Non-parametric percentiles capture true skewed spread while CI tracks sample-mean precision.',
  },
  {
    id: 'q-m14-13',
    moduleId: 'm14',
    kind: 'mcq',
    prompt: 'Why should normalized relative sensitivity $S_{\\text{rel}} = (p/y_0)(\\partial y/\\partial p)$ be inspected when comparing `Duration (s)` vs `Smoothness Weight`?',
    options: [
      'Dimensionless elasticity normalizes mismatched engineering units so relative percentage impacts compare directly',
      'Relative sensitivity eliminates all rounding errors automatically',
      'Raw partial derivatives always equal zero',
      'Relative sensitivity multiplies parameters by $f_s$',
    ],
    correctIndex: 0,
    explanation: 'Normalized elasticity removes unit dependence across heterogeneous parameter types.',
  },
  {
    id: 'q-m14-14',
    moduleId: 'm14',
    kind: 'multi-select',
    prompt: 'Which statements correctly describe Research Studio Data Acquisition & Reporting guarantees?',
    options: [
      'Rejects non-finite (`NaN`/`Infinity`) sample values explicitly and caps dataset size (`MAX_DAQ_SAMPLES = 4000`)',
      'Strictly preserves `simulated` vs `imported` provenance and refuses silent incompatible unit conversions',
      'Does NOT claim physical hardware lab validation or automated cloud persistence',
      'Rewrites existing RNEA robotics physics with hardcoded lookup tables',
    ],
    correctIndices: [0, 1, 2],
    explanation: 'All datasets follow strict bounds, unit checking, real simulator adapters, and transparent scope provenance.',
  },
  {
    id: 'q-m14-15',
    moduleId: 'm14',
    kind: 'predict',
    prompt: 'You run Case Study #6 (`Sampling Frequency on Velocity`) and double $f_s$ without low-pass filtering while encoder noise stays $\\sigma = 0.01\\text{ rad}$. What happens to raw finite-difference velocity RMS error?',
    options: [
      'Velocity RMS noise roughly doubles because differentiation divides constant step noise by halved $\\Delta t$',
      'Velocity error cuts in half cleanly',
      'Noise disappears identically to zero',
      'Encoder bias reverses sign',
    ],
    correctIndex: 0,
    explanation: '$\\sigma_{\\dot{q}} \\propto \\sigma / \\Delta t = \\sigma f_s$.',
  },
  {
    id: 'q-m14-16',
    moduleId: 'm14',
    kind: 'short-answer',
    prompt: 'Explain why a systematic research workflow connects Excitation Design -> DAQ -> Signal/FFT -> System ID + Identifiability -> Model Validation -> Technical Report rather than trusting raw optimizer outputs blindly.',
    keywords: ['excitation', 'identifiability', 'residual', 'validation', 'constraint', 'provenance'],
    modelAnswer: 'Informative persistent excitation guarantees full Jacobian rank before estimation; DAQ and unit/NaN checks protect data integrity; FFT/filtering exposes aliasing or noise amplification; System ID identifiability warnings prevent false confidence from rank-deficient low-residual fits; constrained optimization prevents violating torque/kinematic limits; and technical reports preserve simulated vs imported provenance with error bounds and limitations.',
    explanation: 'End-to-end engineering rigor binds data integrity, physical constraints, identifiability diagnostics, and transparent reporting.',
  },
];

export type UserAnswerValue = number | number[] | string;

export function evaluateAssessmentAnswer(
  question: AssessmentQuestion,
  answer: UserAnswerValue | undefined
): { correct: boolean; feedback: string } {
  if (answer === undefined || answer === '') {
    return { correct: false, feedback: 'No answer submitted.' };
  }

  if (question.kind === 'mcq' || question.kind === 'predict') {
    const ok = typeof answer === 'number' && answer === question.correctIndex;
    return {
      correct: ok,
      feedback: ok ? `Correct. ${question.explanation}` : `Incorrect. ${question.explanation}`,
    };
  }

  if (question.kind === 'multi-select') {
    const selected = Array.isArray(answer) ? [...answer].sort((a, b) => a - b) : [];
    const target = [...(question.correctIndices ?? [])].sort((a, b) => a - b);
    const ok =
      selected.length === target.length &&
      selected.every((v, idx) => v === target[idx]);
    return {
      correct: ok,
      feedback: ok ? `Correct. ${question.explanation}` : `Incorrect selection. ${question.explanation}`,
    };
  }

  if (question.kind === 'numerical') {
    const num = typeof answer === 'number' ? answer : Number(String(answer).trim());
    const target = question.numericAnswer ?? 0;
    const tol = question.tolerance ?? 1e-3;
    const ok = Number.isFinite(num) && Math.abs(num - target) <= tol;
    return {
      correct: ok,
      feedback: ok
        ? `Correct (within +/-${tol} ${question.unit ?? ''}). ${question.explanation}`
        : `Expected ${target} ${question.unit ?? ''} (+/-${tol}). ${question.explanation}`,
    };
  }

  // short-answer: keyword concept match (offline deterministic check)
  const text = String(answer).toLowerCase();
  const keywords = question.keywords ?? [];
  const hits = keywords.filter((kw) => text.includes(kw.toLowerCase())).length;
  const ok = text.trim().length >= 8 && hits >= Math.min(2, keywords.length);
  return {
    correct: ok,
    feedback: ok
      ? `Key concepts identified (${hits}/${keywords.length}). Model answer: ${question.modelAnswer ?? question.explanation}`
      : `Include core concepts (${keywords.slice(0, 3).join(', ')}). Model answer: ${question.modelAnswer ?? question.explanation}`,
  };
}

export function scoreAssessment(
  questions: AssessmentQuestion[],
  answers: Record<string, UserAnswerValue>
): {
  score: number;
  total: number;
  percentage: number;
  details: Array<{ questionId: string; correct: boolean; feedback: string }>;
} {
  const details = questions.map((q) => {
    const res = evaluateAssessmentAnswer(q, answers[q.id]);
    return { questionId: q.id, ...res };
  });
  const score = details.filter((d) => d.correct).length;
  const total = questions.length;
  const percentage = total > 0 ? Math.round((score / total) * 100) : 0;
  return { score, total, percentage, details };
}

/** Deterministic Fisher-Yates shuffle using optional seed for reproducible tests. */
export function shuffleQuestions<T>(items: T[], seed?: number): T[] {
  const arr = [...items];
  let state = seed ?? Date.now();
  const rand = () => {
    state = (state * 1664525 + 1013904223) % 4294967296;
    return state / 4294967296;
  };
  for (let i = arr.length - 1; i > 0; i--) {
    const j = Math.floor(rand() * (i + 1));
    [arr[i], arr[j]] = [arr[j], arr[i]];
  }
  return arr;
}

// ============================================================================
// Experiment Report Serialization (JSON + CSV, 100% client-side, zero cost)
// ============================================================================

export function buildExperimentReport(params: {
  experiment: ExperimentSpec;
  robotId: RobotId;
  initialConditions: Record<string, unknown>;
  parametersUsed: Record<string, unknown>;
  numericalResults: Array<{ metric: string; value: string; unit: string }>;
  observations: string;
  conclusion: string;
}): ExperimentReportData {
  const preset = ROBOT_PRESETS[params.robotId];
  return {
    generatedAt: new Date().toISOString(),
    experimentId: params.experiment.id,
    experimentTitle: params.experiment.title,
    objective: params.experiment.objective,
    robotId: params.robotId,
    robotName: preset.name,
    initialConditions: params.initialConditions,
    parametersUsed: params.parametersUsed,
    numericalResults: params.numericalResults,
    observations: params.observations,
    conclusion: params.conclusion,
    educationalDisclaimer:
      preset.provenanceKind === 'literature'
        ? 'Kinematics use published Standard DH parameters; dynamic inertial parameters (mass, COM, inertia, friction) are illustrative educational defaults.'
        : 'Kinematic and dynamic parameters are illustrative educational approximations designed for robotics instruction.',
  };
}

export function serializeReportJSON(report: ExperimentReportData): string {
  return JSON.stringify(report, null, 2);
}

function csvEscape(cell: string): string {
  const safe = cell.replace(/"/g, '""');
  return /[",\n\r]/.test(safe) ? `"${safe}"` : safe;
}

export function serializeReportCSV(report: ExperimentReportData): string {
  const lines: string[] = [
    'Section,Metric,Value,Unit',
    ['Metadata', 'Experiment Title', report.experimentTitle, ''].map(csvEscape).join(','),
    ['Metadata', 'Robot', report.robotName, ''].map(csvEscape).join(','),
    ['Metadata', 'Generated At', report.generatedAt, 'ISO-8601'].map(csvEscape).join(','),
  ];

  for (const [k, v] of Object.entries(report.parametersUsed)) {
    lines.push(['Parameters', k, String(v), ''].map(csvEscape).join(','));
  }

  for (const row of report.numericalResults) {
    lines.push(['Results', row.metric, row.value, row.unit].map(csvEscape).join(','));
  }

  lines.push(['Notes', 'Observations', report.observations, ''].map(csvEscape).join(','));
  lines.push(['Notes', 'Conclusion', report.conclusion, ''].map(csvEscape).join(','));
  lines.push(['Notice', 'Educational Disclaimer', report.educationalDisclaimer, ''].map(csvEscape).join(','));

  return lines.join('\n');
}
