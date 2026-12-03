import type { LearningModule, Lesson } from './types';

function makeLesson(
  moduleId: string,
  order: number,
  partial: Omit<Lesson, 'id' | 'moduleId' | 'order'>
): Lesson {
  return {
    id: `${moduleId}-l${order}`,
    moduleId,
    order,
    ...partial,
  };
}

export const MODULES_4_TO_6: LearningModule[] = [
  {
    id: 'm4',
    order: 4,
    title: 'Robot Dynamics',
    subtitle: 'Inertial tensors, energy, Lagrangian & general n-DOF RNEA equations of motion',
    lessons: [
      makeLesson('m4', 1, {
        title: 'Mass & Moment of Inertia Tensor',
        durationMin: 12,
        objectives: [
          'Define the 3x3 rotational inertia tensor about a link center of mass.',
          'Validate physical symmetry, positive definiteness, and triangle inequalities.',
        ],
        conceptExplanation:
          'Translational inertia depends solely on scalar mass m (kg), whereas rotational inertia depends on mass distribution via a symmetric positive-definite 3x3 tensor I_cm in Frame {i} (kg·m^2).',
        mathLatex: String.raw`I_{\mathrm{cm}} = \int_V \left( (r^T r)I_3 - r r^T \right) \rho\, dV = \begin{bmatrix} I_{xx} & -I_{xy} & -I_{xz} \\ -I_{xy} & I_{yy} & -I_{yz} \\ -I_{xz} & -I_{yz} & I_{zz} \end{bmatrix}`,
        variables: [
          { symbol: 'm', meaning: 'Link mass (strictly positive)', unit: 'kg' },
          { symbol: 'I_{\\mathrm{cm}}', meaning: '3x3 inertia tensor about link COM in Frame {i}', unit: 'kg·m^2' },
        ],
        derivationSteps: [
          'Check symmetry: I_xy = I_yx, I_xz = I_zx, I_yz = I_zy.',
          'Compute eigenvalues (principal inertias I_1, I_2, I_3) and require all > 0.',
          'Verify physical triangle inequality: I_1 + I_2 >= I_3.',
        ],
        engineeringInterpretation:
          'For a slender rod of mass m and length L along x, I_xx is small while transverse inertias I_yy = I_zz = (1/12) m L^2.',
        commonMistakes: [
          'Entering negative or zero inertia diagonal elements, producing singular mass matrices.',
        ],
        practicalExample:
          'validateLinkInertialParams() rejects any non-SPD inertia tensor before dynamics integration.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-7',
        knowledgeCheck: {
          prompt: 'Which mathematical properties must every physically valid 3x3 inertia tensor satisfy?',
          options: [
            'Skew-symmetric with det = 0',
            'Symmetric, positive-definite, and satisfying principal triangle inequalities',
            'Diagonal with zero entries',
            'Determinant equal to +1',
          ],
          correctIndex: 1,
          explanation: 'Kinetic energy 0.5 omega^T I omega > 0 requires symmetry and positive definiteness, and mass positivity requires I_i + I_j >= I_k.',
        },
      }),
      makeLesson('m4', 2, {
        title: 'Center of Mass (COM)',
        durationMin: 10,
        objectives: [
          'Specify link COM vector r_{c,i} relative to Standard DH Frame {i}.',
          'Understand why SDH link i COM coordinates are negative along r_i^*.',
        ],
        conceptExplanation:
          'In Standard DH, Frame {i} sits at the distal end of Link i. Thus a uniform link spanning from Frame {i-1} to Frame {i} has its midpoint COM at r_{c,i} = -0.5 r_i^* = [-a_i/2, -d_i/2 sin(alpha_i), -d_i/2 cos(alpha_i)]^T in Frame {i}.',
        mathLatex: String.raw`r_{c,i} = \frac{1}{m_i} \int_{V_i} r\,dm \in \mathbb{R}^3, \qquad r_{c,\text{uniform}} = -\frac{1}{2} r_i^*`,
        variables: [
          { symbol: 'r_{c,i}', meaning: 'COM position relative to Frame {i} origin, in Frame {i}', unit: 'm' },
          { symbol: 'r_i^*', meaning: 'Vector from Frame {i-1} to Frame {i} expressed in Frame {i}', unit: 'm' },
        ],
        derivationSteps: [
          'Identify distal origin o_i in Frame {i} as [0, 0, 0]^T.',
          'Locate proximal origin o_{i-1} in Frame {i} as -r_i^*.',
          'Take midpoint -0.5 r_i^* for uniform symmetric links.',
        ],
        engineeringInterpretation:
          'Shifting COM closer to the joint axis reduces gravity torque and reflected joint inertia.',
        commonMistakes: [
          'Using +a_i/2 in Standard DH Frame {i}, which places the link COM past the distal joint!',
        ],
        practicalExample:
          'Our 2-link RNEA vs Lagrangian test confirms exact equality when r_{c,i} = [-L_i/2, 0, 0].',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-7',
        knowledgeCheck: {
          prompt: 'In Standard DH where Frame {i} is at the distal end of link i (length a_i along x_i), where is the midpoint COM in Frame {i}?',
          options: ['[+a_i/2, 0, 0]', '[-a_i/2, 0, 0]', '[0, +a_i/2, 0]', '[0, 0, -a_i/2]'],
          correctIndex: 1,
          explanation: 'Frame {i-1} sits at -a_i along x_i relative to Frame {i}, so the link midpoint is at [-a_i/2, 0, 0].',
        },
      }),
      makeLesson('m4', 3, {
        title: 'Parallel Axis Theorem',
        durationMin: 10,
        objectives: [
          'Relate centroidal inertia I_cm to pivot inertia I_pivot.',
          'Compute effective rod inertia about a joint axis.',
        ],
        conceptExplanation:
          'Steiner / Parallel Axis Theorem states that shifting the rotation axis parallel to itself by distance d increases the scalar moment of inertia by m d^2.',
        mathLatex: String.raw`I_{\text{pivot}} = I_{\mathrm{cm}} + m d^2`,
        variables: [
          { symbol: 'I_{\\mathrm{cm}}', meaning: 'Moment of inertia about parallel axis through COM', unit: 'kg·m^2' },
          { symbol: 'd', meaning: 'Perpendicular distance between COM axis and pivot axis', unit: 'm' },
        ],
        derivationSteps: [
          'For a slender uniform rod pivoted at its end: I_cm = (1/12) m L^2 and d = L/2.',
          'Compute I_pivot = (1/12) m L^2 + m (L/2)^2 = (1/3) m L^2.',
        ],
        engineeringInterpretation:
          'Doubling link length L quadruples rotational inertia! Lightening distal tooling reduces torque quadratically.',
        commonMistakes: [
          'Applying Parallel Axis Theorem from one non-COM point directly to another without going through the COM.',
        ],
        practicalExample:
          'Audit D verified our single-link RNEA pendulum reproduces (1/3) m L^2 q_ddot to machine precision.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-7',
        knowledgeCheck: {
          prompt: 'For a uniform slender rod of mass m and length L pivoted at one end, what is its moment of inertia about the pivot?',
          options: ['(1/12) m L^2', '(1/4) m L^2', '(1/3) m L^2', 'm L^2'],
          correctIndex: 2,
          explanation: '(1/12) m L^2 + m (L/2)^2 = (1/12 + 1/4) m L^2 = (1/3) m L^2.',
        },
      }),
      makeLesson('m4', 4, {
        title: 'Kinetic & Potential Energy',
        durationMin: 10,
        objectives: [
          'Compute total kinetic energy K from M(q) and q_dot.',
          'Compute gravitational potential energy U from link COM positions.',
        ],
        conceptExplanation:
          'Total kinetic energy K = 0.5 q_dot^T M(q) q_dot is always non-negative because M(q) is symmetric positive-definite. Gravitational potential energy U sums -m_i g_0^T p_{c,i}^0 across all links.',
        mathLatex: String.raw`K = \frac{1}{2}\dot{q}^T M(q)\dot{q}, \qquad U = -\sum_{i=1}^n m_i\,g_0^T p_{c,i}^0, \qquad E = K + U`,
        variables: [
          { symbol: 'K', meaning: 'Total manipulator kinetic energy', unit: 'J' },
          { symbol: 'U', meaning: 'Total gravitational potential energy', unit: 'J' },
          { symbol: 'g_0', meaning: 'Gravity acceleration vector in Base Frame {0}', unit: 'm/s^2' },
        ],
        derivationSteps: [
          'Transform each link COM r_{c,i} to Base Frame {0} using T_0^i.',
          'Accumulate U = sum(-m_i g_0^T p_{c,i}^0).',
          'Evaluate K = 0.5 q_dot^T M(q) q_dot.',
        ],
        engineeringInterpretation:
          'Under zero friction and zero actuator torque, total energy E = K + U must remain constant—providing a gold-standard verification test for RK4 integrators.',
        commonMistakes: [
          'Using g = +9.81 without checking sign convention relative to +Z or +Y up.',
        ],
        practicalExample:
          'With g_0 = [0, 0, -9.80665] m/s^2, raising a 2 kg mass by 0.5 m increases U by +9.807 J.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-7',
        knowledgeCheck: {
          prompt: 'In an undamped, zero-torque conservative simulation, what should happen to total mechanical energy E = K + U?',
          options: [
            'It increases linearly with time',
            'It drops to zero immediately',
            'It remains constant (except tiny O(dt^4) RK4 truncation drift)',
            'Only K stays constant while U grows',
          ],
          correctIndex: 2,
          explanation: 'By conservation of mechanical energy, external work and dissipation are zero so E = K + U is invariant.',
        },
      }),
      makeLesson('m4', 5, {
        title: 'Lagrangian Formulation',
        durationMin: 12,
        objectives: [
          'Form the Lagrangian L = K - U and derive Euler-Lagrange equations.',
          'Understand why Lagrangian mechanics yields closed-form M, C, G structures.',
        ],
        conceptExplanation:
          'Euler-Lagrange equations derive joint equations of motion from scalar energies K and U without solving internal constraint forces at the bearings.',
        mathLatex: String.raw`\mathcal{L}(q, \dot{q}) = K - U, \qquad \frac{d}{dt}\left(\frac{\partial \mathcal{L}}{\partial \dot{q}_i}\right) - \frac{\partial \mathcal{L}}{\partial q_i} = \tau_i`,
        variables: [
          { symbol: '\\mathcal{L}', meaning: 'Lagrangian scalar function K - U', unit: 'J' },
          { symbol: '\\tau_i', meaning: 'Non-conservative generalized effort on joint i', unit: 'N·m or N' },
        ],
        derivationSteps: [
          'Write K(q, q_dot) = 0.5 q_dot^T M(q) q_dot and U(q).',
          'Differentiate w.r.t. q_dot and t to produce M(q) q_ddot + C(q, q_dot) q_dot.',
          'Take dU/dq to obtain gravity vector G(q).',
        ],
        engineeringInterpretation:
          'Lagrangian derivation is compact for 2-3 DOF arms (e.g. Planar 2R and Polar R-P), while RNEA scales linearly O(n) for 6+ DOF arms.',
        commonMistakes: [
          'Forgetting the partial derivative dK/dq_i when q_i appears inside M(q), missing centrifugal terms!',
        ],
        practicalExample:
          'Our Milestone 5 test verifies exact equality between 2-link Lagrangian equations and general RNEA to < 1e-8.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-7',
        knowledgeCheck: {
          prompt: 'What is a key practical advantage of Euler-Lagrange formulation over direct free-body diagrams?',
          options: [
            'It automatically eliminates internal constraint forces',
            'It requires no mass parameters',
            'It ignores gravity',
            'It works only for prismatic joints',
          ],
          correctIndex: 0,
          explanation: 'Working in generalized coordinates eliminates bearing reaction forces that do zero virtual work.',
        },
      }),
      makeLesson('m4', 6, {
        title: 'Newton-Euler Formulation',
        durationMin: 12,
        objectives: [
          'Write translational Newton and rotational Euler rigid-body equations.',
          'Recognize the gyroscopic term omega x (I omega).',
        ],
        conceptExplanation:
          'Newton-Euler mechanics balances linear force f = m a_c and rotational moment n = I alpha + omega x (I omega) for every rigid link in the chain.',
        mathLatex: String.raw`F_i = m_i a_{c,i}, \qquad N_i = I_i \alpha_i + \omega_i \times (I_i \omega_i)`,
        variables: [
          { symbol: 'a_{c,i}', meaning: 'Linear acceleration of link i COM in Frame {i}', unit: 'm/s^2' },
          { symbol: '\\omega_i, \\alpha_i', meaning: 'Angular velocity and acceleration of link i in Frame {i}', unit: 'rad/s, rad/s^2' },
        ],
        derivationSteps: [
          'Propagate angular velocity omega_i and angular acceleration alpha_i outward.',
          'Compute linear acceleration a_{e,i} of frame origin and shift to COM a_{c,i}.',
          'Compute net inertial force F_i and torque N_i about link COM.',
        ],
        engineeringInterpretation:
          'Newton-Euler yields both actuator torques AND internal bearing forces/moments needed for structural sizing.',
        commonMistakes: [
          'Omitting omega x (I omega) when links rotate around non-principal or multi-axis directions.',
        ],
        practicalExample:
          'On a 6-DOF PUMA 560, waist rotation coupled with elbow motion creates out-of-plane gyroscopic moments captured by Newton-Euler.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-7',
        knowledgeCheck: {
          prompt: 'Which term in Euler rotational equation represents gyroscopic coupling when a rigid body spins?',
          options: ['m a_c', 'I alpha', 'omega x (I omega)', 'G(q)'],
          correctIndex: 2,
          explanation: 'omega x (I omega) arises from differentiating angular momentum I omega in a rotating body frame.',
        },
      }),
      makeLesson('m4', 7, {
        title: 'Recursive Newton-Euler Algorithm (RNEA)',
        durationMin: 14,
        objectives: [
          'Trace the forward kinematics sweep (i = 1..n) and backward wrench sweep (i = n..1).',
          'Explain how gravity enters via base acceleration a_{e,0} = -g_0.',
        ],
        conceptExplanation:
          'RNEA computes inverse dynamics in O(n) operations: a forward sweep propagates velocities and accelerations from Base {0} to {n}, and a backward sweep balances forces and moments from {n} back to {0}, projecting onto each joint axis z_{i-1}.',
        mathLatex: String.raw`a_{e,0} = -g_0 \;\xrightarrow{\text{Forward } i=1..n}\; (\omega_i, \alpha_i, a_{c,i}) \;\xrightarrow{\text{Backward } i=n..1}\; (f_i, n_i) \implies \tau_i`,
        variables: [
          { symbol: 'f_i, n_i', meaning: 'Force and moment exerted by link i-1 on link i, in Frame {i}', unit: 'N, N·m' },
          { symbol: '\\tau_i', meaning: 'n_i^T z_{i-1} (R) or f_i^T z_{i-1} (P) plus friction', unit: 'N·m or N' },
        ],
        derivationSteps: [
          'Initialize w_0 = 0, alpha_0 = 0, a_{e,0} = -g_0.',
          'Forward: propagate w_i, alpha_i, a_{e,i} (including 2 w_i x q_dot_i z for prismatic joints) and a_{c,i}.',
          'Backward: rotate f_{i+1}, n_{i+1} into {i}, sum inertial wrench, and project onto z_{i-1}.',
        ],
        engineeringInterpretation:
          'Setting a_{e,0} = -g_0 mimics an upward-accelerating base elevator—mathematically equivalent to downward gravity!',
        commonMistakes: [
          'Adding gravity with the wrong sign (+g_0 instead of -g_0), causing G(q) to assist falling instead of holding links up.',
        ],
        practicalExample:
          'Our Dynamics Lab runs computeInverseDynamicsRNEA live for all 5 manipulators.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-7',
        knowledgeCheck: {
          prompt: 'How is gravitational acceleration g_0 typically injected into the RNEA forward sweep?',
          options: [
            'By setting initial base linear acceleration a_{e,0} = -g_0',
            'By doubling all link masses',
            'By modifying alpha_0 = g_0',
            'By adding g_0 to q_dot',
          ],
          correctIndex: 0,
          explanation: 'Setting a_{e,0} = -g_0 incorporates m_i (-g_0) directly into every link force balance.',
        },
      }),
      makeLesson('m4', 8, {
        title: 'Joint-Space Mass Matrix M(q)',
        durationMin: 10,
        objectives: [
          'Extract column i of M(q) using RNEA with unit acceleration e_i.',
          'Verify symmetry and configuration dependence of M(q).',
        ],
        conceptExplanation:
          'By linearity of RNEA in q_ddot when q_dot = 0 and g = 0, calling ID(q, 0, e_i, g=0, noFriction) yields column i of the n x n symmetric positive-definite mass matrix M(q).',
        mathLatex: String.raw`M(q)\,e_i = \mathrm{ID}(q, 0, e_i, g=0, \tau_f=0), \qquad M(q) = M(q)^T \succ 0`,
        variables: [
          { symbol: 'M(q)', meaning: 'n x n joint-space inertia matrix', unit: 'kg·m^2 (R-R), kg (P-P)' },
          { symbol: 'e_i', meaning: 'i-th standard basis acceleration vector', unit: 'rad/s^2 or m/s^2' },
        ],
        derivationSteps: [
          'Disable gravity and friction, set q_dot = 0.',
          'Loop col = 0..n-1 with unit acceleration e_col and fill M[:, col].',
          'Check symmetry |M_ij - M_ji| and positive eigenvalues lambda_min > 0.',
        ],
        engineeringInterpretation:
          'Off-diagonal entries M_ij represent inertial coupling: accelerating joint j induces reaction torque on joint i.',
        commonMistakes: [
          'Forgetting to zero gravity when extracting M(q), which contaminates every column with G(q).',
        ],
        practicalExample:
          'Solving M(q) q_ddot = tau - C - G - tau_f gives exact Forward Dynamics for RK4 simulation.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-7',
        knowledgeCheck: {
          prompt: 'Why must gravity and friction be disabled (with q_dot = 0) when extracting column i of M(q) via RNEA?',
          options: [
            'Otherwise G(q) and C/friction pollute the unit-acceleration response',
            'Because RNEA crashes with gravity enabled',
            'To make M(q) skew-symmetric',
            'Because prismatic joints have zero mass',
          ],
          correctIndex: 0,
          explanation: 'ID(q, 0, e_i) = M(q) e_i + G(q), so G(q) must be zeroed (or subtracted) to isolate M(q) e_i.',
        },
      }),
      makeLesson('m4', 9, {
        title: 'Gravity, Coriolis & Centrifugal Effects',
        durationMin: 12,
        objectives: [
          'Separate total torque into inertial M q_ddot, velocity C q_dot, and static G(q).',
          'Distinguish centrifugal (q_dot_i^2) from Coriolis (q_dot_i q_dot_j) terms.',
        ],
        conceptExplanation:
          'Even at zero acceleration (q_ddot = 0), moving joints experience quadratic velocity forces C(q, q_dot) q_dot (centrifugal forces pulling links outward and Coriolis cross-coupling) plus configuration-dependent gravity torques G(q).',
        mathLatex: String.raw`\tau = \underbrace{M(q)\ddot{q}}_{\text{Inertial}} + \underbrace{C(q,\dot{q})\dot{q}}_{\text{Coriolis + Centrifugal}} + \underbrace{G(q)}_{\text{Gravity}} + \tau_f`,
        variables: [
          { symbol: 'C(q,\\dot{q})\\dot{q}', meaning: 'Quadratic velocity torques/forces', unit: 'N·m or N' },
          { symbol: 'G(q)', meaning: 'Static gravitational load vector', unit: 'N·m or N' },
        ],
        derivationSteps: [
          'Compute G(q) = ID(q, 0, 0, gravity).',
          'Compute C(q, q_dot) q_dot = ID(q, q_dot, 0, g=0).',
          'Observe superposition: tau = M q_ddot + C q_dot + G + tau_f.',
        ],
        engineeringInterpretation:
          'At low speeds G(q) dominates; at high speeds quadratic C(q, q_dot) q_dot terms grow rapidly with velocity squared.',
        commonMistakes: [
          'Assuming a robot running at constant joint velocity (q_ddot = 0) needs zero torque aside from gravity.',
        ],
        practicalExample:
          'On the Polar R-P arm, spinning Joint 1 at theta_dot induces outward centrifugal force -m r theta_dot^2 on prismatic Joint 2.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-7',
        knowledgeCheck: {
          prompt: 'How do centrifugal and Coriolis torques scale if all joint velocities q_dot are doubled (while q and q_ddot = 0 stay fixed)?',
          options: ['They stay constant', 'They double (2x)', 'They quadruple (4x)', 'They halve (0.5x)'],
          correctIndex: 2,
          explanation: 'C(q, q_dot) q_dot is quadratic in joint velocities, so doubling q_dot multiplies it by 2^2 = 4.',
        },
      }),
      makeLesson('m4', 10, {
        title: 'Joint Friction Modeling',
        durationMin: 10,
        objectives: [
          'Model viscous damping and Coulomb dry friction.',
          'Understand smooth tanh regularization for RK4 numerical integration.',
        ],
        conceptExplanation:
          'Real joints experience viscous friction proportional to velocity (b q_dot) and Coulomb friction opposing motion direction (tau_c sign(q_dot)). Smooth tanh(q_dot / eps) prevents stiff ODE chattering near zero velocity.',
        mathLatex: String.raw`\tau_{f,i}(\dot{q}_i) = b_i \dot{q}_i + \tau_{c,i}\,\operatorname{sgn}(\dot{q}_i) \;\approx\; b_i \dot{q}_i + \tau_{c,i}\tanh\!\left(\frac{\dot{q}_i}{\varepsilon}\right)`,
        variables: [
          { symbol: 'b_i', meaning: 'Viscous damping coefficient', unit: 'N·m·s/rad (R) or N·s/m (P)' },
          { symbol: '\\tau_{c,i}', meaning: 'Coulomb friction magnitude', unit: 'N·m (R) or N (P)' },
        ],
        derivationSteps: [
          'Verify friction always opposes motion: tau_f * q_dot >= 0.',
          'Observe friction dissipates mechanical energy dE/dt = -tau_f^T q_dot <= 0.',
        ],
        engineeringInterpretation:
          'Viscous friction stabilizes open-loop oscillation, while uncompensated Coulomb friction causes stick-slip deadbands.',
        commonMistakes: [
          'Using a negative sign on viscous friction inside ID, which injects energy instead of dissipating it.',
        ],
        practicalExample:
          'Toggle friction on and off in the Dynamics Lab while setting non-zero q_dot to inspect tau_f.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-7',
        knowledgeCheck: {
          prompt: 'Why does RK4 time-domain simulation often replace sign(q_dot) with tanh(q_dot / eps) for Coulomb friction?',
          options: [
            'To avoid discontinuous step jumps across q_dot = 0 that cause RK4 chattering',
            'To increase static friction to infinity',
            'To disable viscous damping',
            'Because tanh is linear',
          ],
          correctIndex: 0,
          explanation: 'A smooth continuous approximation near zero velocity preserves fixed-step RK4 stability.',
        },
      }),
    ],
  },

  {
    id: 'm5',
    order: 5,
    title: 'Trajectory Planning',
    subtitle: 'Cubic, quintic, trapezoidal/triangular LSPB, synchronization & Cartesian paths',
    lessons: [
      makeLesson('m5', 1, {
        title: 'Joint-Space Trajectory Planning',
        durationMin: 10,
        objectives: [
          'Distinguish path (spatial geometry) from trajectory (time-parameterized motion).',
          'Compare joint-space vs Cartesian-space planning.',
        ],
        conceptExplanation:
          'A trajectory specifies joint position q(t), velocity q_dot(t), and acceleration q_ddot(t) as smooth functions of time t in [0, T]. Joint-space planning guarantees smooth actuator commands and naturally avoids IK singularities during motion.',
        mathLatex: String.raw`q(t),\; \dot{q}(t),\; \ddot{q}(t) \quad \text{for } t \in [0, T], \qquad q(0)=q_0,\; q(T)=q_f`,
        variables: [
          { symbol: 'T', meaning: 'Total synchronized motion duration', unit: 's' },
          { symbol: 'q_0, q_f', meaning: 'Initial and final joint positions', unit: 'rad or m' },
        ],
        derivationSteps: [
          'Specify boundary conditions (position, velocity, acceleration) at t = 0 and t = T.',
          'Check actuator velocity and acceleration limits.',
          'Sample smooth trajectory at fixed controller timestep.',
        ],
        engineeringInterpretation:
          'Never step-jump reference positions on real robots—smooth velocity profiles limit mechanical shock and saturation.',
        commonMistakes: [
          'Animating robot poses directly in render frames without defining time-based q_dot(t) and q_ddot(t).',
        ],
        practicalExample:
          'Experiment 8 compares Cubic, Quintic, and Trapezoidal profiles over the same joint move.',
        visualizer: 'trajectory',
        relatedExperimentId: 'exp-8',
        knowledgeCheck: {
          prompt: 'What distinguishes a trajectory from a geometric path?',
          options: [
            'A trajectory includes explicit time scheduling q(t), q_dot(t), and q_ddot(t)',
            'A path requires PID gains',
            'A trajectory only exists in 2D',
            'They are identical terms',
          ],
          correctIndex: 0,
          explanation: 'A path is purely geometric, whereas a trajectory parameterizes motion vs time t.',
        },
      }),
      makeLesson('m5', 2, {
        title: 'Cubic Polynomial Trajectories',
        durationMin: 12,
        objectives: [
          'Derive the 4 coefficients of a cubic polynomial from q0, qf, v0, vf.',
          'Identify acceleration discontinuity at t = 0 and t = T.',
        ],
        conceptExplanation:
          'A cubic polynomial has 4 free coefficients (a_0..a_3), allowing exact matching of initial/final position and velocity. Its acceleration profile is linear in t, which jumps non-zero at t = 0 and t = T.',
        mathLatex: String.raw`q(t) = a_0 + a_1 t + a_2 t^2 + a_3 t^3, \quad \begin{cases} a_0 = q_0,\; a_1 = v_0 \\ a_2 = \frac{3\Delta q - (2v_0 + v_f)T}{T^2} \\ a_3 = \frac{-2\Delta q + (v_0 + v_f)T}{T^3} \end{cases}`,
        variables: [
          { symbol: '\\Delta q', meaning: 'Total joint displacement q_f - q_0', unit: 'rad or m' },
          { symbol: 'v_0, v_f', meaning: 'Initial and final joint velocities', unit: 'rad/s or m/s' },
        ],
        derivationSteps: [
          'Evaluate q(0) = a_0 = q_0 and q_dot(0) = a_1 = v_0.',
          'Solve the 2x2 linear system from q(T) = q_f and q_dot(T) = v_f for a_2, a_3.',
          'Differentiate twice to obtain linear acceleration q_ddot(t) = 2 a_2 + 6 a_3 t.',
        ],
        engineeringInterpretation:
          'When v_0 = v_f = 0, peak velocity occurs at t = T/2 with magnitude 1.5 |Delta q| / T.',
        commonMistakes: [
          'Using a cubic polynomial when zero initial/final acceleration (jerk-free start/stop) is required.',
        ],
        practicalExample:
          'Inspect the Cubic acceleration plot in the Trajectory tab: notice the straight diagonal line jumping at t = 0 and t = T.',
        visualizer: 'trajectory',
        relatedExperimentId: 'exp-8',
        knowledgeCheck: {
          prompt: 'How many boundary conditions can a cubic polynomial trajectory enforce uniquely?',
          options: ['2', '4 (position & velocity at start and end)', '6', '8'],
          correctIndex: 1,
          explanation: 'A degree-3 polynomial has 4 coefficients, matching 4 conditions: q(0), q(T), q_dot(0), q_dot(T).',
        },
      }),
      makeLesson('m5', 3, {
        title: 'Quintic Polynomial Trajectories',
        durationMin: 12,
        objectives: [
          'Enforce all 6 boundary conditions (position, velocity, acceleration) with a 5th-order polynomial.',
          'Compare jerk smoothness against cubic polynomials.',
        ],
        conceptExplanation:
          'Adding 2 extra degrees of freedom (degree 5: c_0..c_5) lets us specify initial and final accelerations a_0 and a_f (commonly 0), eliminating torque jumps at start and stop.',
        mathLatex: String.raw`q(t) = \sum_{k=0}^{5} c_k t^k, \qquad q(0)=q_0,\; \dot{q}(0)=v_0,\; \ddot{q}(0)=a_0,\; q(T)=q_f,\; \dot{q}(T)=v_f,\; \ddot{q}(T)=a_f`,
        variables: [
          { symbol: 'c_0..c_5', meaning: 'Quintic polynomial coefficients', unit: 'rad/s^k or m/s^k' },
          { symbol: 'a_0, a_f', meaning: 'Initial and final boundary accelerations', unit: 'rad/s^2 or m/s^2' },
        ],
        derivationSteps: [
          'Read off c_0 = q_0, c_1 = v_0, c_2 = 0.5 a_0.',
          'Solve the 3x3 boundary system at t = T for c_3, c_4, c_5.',
          'Verify q_ddot(0) = a_0 and q_ddot(T) = a_f.',
        ],
        engineeringInterpretation:
          'For zero boundary velocities and accelerations, quintic peak velocity is 1.875 |Delta q| / T (25% higher than cubic) in exchange for zero start/stop acceleration.',
        commonMistakes: [
          'Forgetting the higher peak velocity factor (1.875 vs 1.5) when sizing duration against v_max.',
        ],
        practicalExample:
          'Observe the bell-shaped velocity and smooth S-curve acceleration of Quintic in the Trajectory Lab.',
        visualizer: 'trajectory',
        relatedExperimentId: 'exp-8',
        knowledgeCheck: {
          prompt: 'What is the primary advantage of a quintic trajectory (with a_0 = a_f = 0) over a cubic trajectory?',
          options: [
            'Lower peak velocity',
            'Zero acceleration jumps at start and end, reducing actuator jerk and vibration',
            'Simpler constant velocity',
            'Works without duration T',
          ],
          correctIndex: 1,
          explanation: 'Enforcing q_ddot(0) = q_ddot(T) = 0 prevents instantaneous torque discontinuities.',
        },
      }),
      makeLesson('m5', 4, {
        title: 'Trapezoidal Velocity Profiles (LSPB)',
        durationMin: 12,
        objectives: [
          'Analyze the 3 phases of a Linear Segment with Parabolic Blends (LSPB) profile.',
          'Compute blend time t_b from displacement, duration, and acceleration limit.',
        ],
        conceptExplanation:
          'A trapezoidal velocity profile accelerates at constant +a for blend time t_b, cruises at constant velocity v_c, and decelerates at -a for t_b. Solving t_b(T - t_b) = |Delta q|/a gives exact continuous position and velocity.',
        mathLatex: String.raw`t_b = \frac{T - \sqrt{T^2 - 4|\Delta q|/a}}{2}, \qquad v_c = a\,t_b \le v_{\max}`,
        variables: [
          { symbol: 't_b', meaning: 'Parabolic blend (acceleration/deceleration) duration', unit: 's' },
          { symbol: 'v_c', meaning: 'Cruise velocity during middle segment', unit: 'rad/s or m/s' },
        ],
        derivationSteps: [
          'Enforce T >= T_min = |Delta q|/v_max + v_max/a_max (or triangular time).',
          'Integrate piecewise-constant acceleration across [0, t_b], [t_b, T-t_b], [T-t_b, T].',
          'Check q(t_b) and q(T - t_b) for C^1 position and velocity continuity.',
        ],
        engineeringInterpretation:
          'Trapezoidal profiles maximize time spent at speed limit v_max, making them standard for industrial point-to-point motion.',
        commonMistakes: [
          'Approximating a trapezoidal profile with a polynomial instead of integrating exact piecewise-constant acceleration.',
        ],
        practicalExample:
          'In the Trajectory tab, select Trapezoidal to see flat cruise velocity and three-step rectangular acceleration.',
        visualizer: 'trajectory',
        relatedExperimentId: 'exp-8',
        knowledgeCheck: {
          prompt: 'During the middle cruise phase (t_b <= t <= T - t_b) of a trapezoidal profile, what is the joint acceleration q_ddot(t)?',
          options: ['+a_max', '-a_max', '0', 'Linearly decreasing'],
          correctIndex: 2,
          explanation: 'Velocity is constant during the cruise segment, so acceleration is zero.',
        },
      }),
      makeLesson('m5', 5, {
        title: 'Triangular Velocity Profiles',
        durationMin: 10,
        objectives: [
          'Identify the threshold |Delta q| <= v_max^2 / a_max where cruise phase vanishes.',
          'Calculate triangular minimum time T_tri = 2 sqrt(|Delta q| / a_max).',
        ],
        conceptExplanation:
          'For short moves where the distance covered during acceleration and deceleration is less than v_max^2 / a_max, the joint cannot reach v_max before it must begin braking—producing a triangular velocity profile with t_b = T/2.',
        mathLatex: String.raw`|\Delta q| \le \frac{v_{\max}^2}{a_{\max}} \implies T_{\min} = 2\sqrt{\frac{|\Delta q|}{a_{\max}}}, \qquad t_b = \frac{T}{2}`,
        variables: [
          { symbol: 'T_{\\min}', meaning: 'Minimum feasible triangular motion time', unit: 's' },
        ],
        derivationSteps: [
          'Distance in accel + decel = 2 * (0.5 a_max t_b^2) = a_max t_b^2.',
          'Equate to |Delta q|: t_b = sqrt(|Delta q| / a_max), so T_min = 2 t_b.',
        ],
        engineeringInterpretation:
          'If a user requests duration T < T_min, the planner automatically extends duration to T_min and flags durationExtended = true.',
        commonMistakes: [
          'Forcing v_c = v_max on a short move, which overshoots the target position!',
        ],
        practicalExample:
          'Set a short move and small requested duration (e.g. 0.2 s) in Trajectory Lab to trigger triangular/limit-extended planning.',
        visualizer: 'trajectory',
        relatedExperimentId: 'exp-8',
        knowledgeCheck: {
          prompt: 'When does a trapezoidal velocity profile reduce to a triangular velocity profile?',
          options: [
            'When |Delta q| <= v_max^2 / a_max (so t_b = T/2)',
            'When a_max = 0',
            'When start and target positions are negative',
            'Only for prismatic joints',
          ],
          correctIndex: 0,
          explanation: 'There is no cruise segment when peak velocity reached at t = T/2 is below v_max.',
        },
      }),
      makeLesson('m5', 6, {
        title: 'Multi-Joint Synchronization',
        durationMin: 10,
        objectives: [
          'Synchronize all n joints to arrive at targetQ simultaneously.',
          'Handle mixed revolute/prismatic limits safely.',
        ],
        conceptExplanation:
          'In multi-axis robots, the slowest joint (requiring largest T_min,i) dictates the synchronized motion duration T_sync = max(T_req, max_i T_min,i). Faster joints stretch their trajectories to T_sync so all joints finish together smoothly.',
        mathLatex: String.raw`T_{\text{sync}} = \max\!\left( T_{\text{req}},\; \max_{i=1..n} T_{\min,i}(q_{0,i}, q_{f,i}, v_{\max,i}, a_{\max,i}) \right)`,
        variables: [
          { symbol: 'T_{\\text{sync}}', meaning: 'Common synchronized duration for all joints', unit: 's' },
        ],
        derivationSteps: [
          'Evaluate T_min,i independently for every joint i using its own units (rad or m).',
          'Take T_sync = max(T_req, max_i T_min,i).',
          'Evaluate every joint over [0, T_sync].',
        ],
        engineeringInterpretation:
          'Synchronization ensures predictable coordinated arrival and lowers speeds/accelerations on non-bottleneck axes.',
        commonMistakes: [
          'Letting fast wrist joints finish at 0.3 s while the heavy waist arrives at 2.5 s.',
        ],
        practicalExample:
          'On SCARA (R-R-P-R), slow prismatic quill stroke limits often govern T_sync.',
        visualizer: 'trajectory',
        relatedExperimentId: 'exp-8',
        knowledgeCheck: {
          prompt: 'In time-synchronized multi-joint planning, which joint sets the minimum allowable trajectory duration?',
          options: [
            'Always Joint 1',
            'The bottleneck joint with the largest minimum feasible time T_min,i',
            'The fastest joint',
            'The last wrist joint',
          ],
          correctIndex: 1,
          explanation: 'Stretching faster joints to match the slowest joint ensures all axes stay within limits and arrive simultaneously.',
        },
      }),
      makeLesson('m5', 7, {
        title: 'Cartesian Path Planning',
        durationMin: 12,
        objectives: [
          'Interpolate straight-line Cartesian waypoints with axis-angle orientation SLERP.',
          'Enforce IK + FK verification at every intermediate waypoint.',
        ],
        conceptExplanation:
          'Cartesian path planning interpolates end-effector position p(s) = (1-s)p_0 + s p_1 and relative rotation R_0 exp(s theta [k]_x), solving IK along consecutive waypoints seeded by the prior joint state.',
        mathLatex: String.raw`p(s) = p_0 + s(p_1 - p_0), \qquad R(s) = R_0 \exp\!\left(s\,\theta\,[k]_\times\right), \quad s \in [0, 1]`,
        variables: [
          { symbol: 's', meaning: 'Normalized path progress parameter', unit: 'dimensionless' },
          { symbol: 'k, \\theta', meaning: 'Unit axis and angle of relative rotation R_0^T R_1', unit: '1, rad' },
        ],
        derivationSteps: [
          'Compute start pose (p_0, R_0) = FK(startQ).',
          'Extract axis-angle (k, theta) of R_rel = R_0^T R_1 (handling theta = pi safely!).',
          'For each waypoint s_k, solve IK seeded with q_{k-1} and verify FK error.',
          'Abort and report failure if any intermediate waypoint is unreachable or hits limits.',
        ],
        engineeringInterpretation:
          'Notice a straight line in Cartesian space between two valid endpoints can still cross an unreachable hole (e.g. Planar 2R inner dead circle r < |a_1 - a_2|)!',
        commonMistakes: [
          'Using Euler-angle linear interpolation (which causes non-geodesic wobble) or silently teleporting across unreachable waypoints.',
        ],
        practicalExample:
          'planCartesianPath() in src/math/trajectory.ts implements verified straight-line planning (currently exposed in the pure math core and test suite).',
        visualizer: 'ik',
        relatedExperimentId: 'exp-3',
        knowledgeCheck: {
          prompt: 'Why can a straight-line Cartesian path fail even when both start and target poses are reachable?',
          options: [
            'Cartesian interpolation can pass through workspace holes, joint limits, or singularities in between',
            'FK fails along straight lines',
            'Gravity pulls the line downward',
            'Axis-angle cannot represent 90 deg rotations',
          ],
          correctIndex: 0,
          explanation: 'Workspace non-convexity (like inner dead zones) can intersect the straight segment connecting two reachable points.',
        },
      }),
    ],
  },

  {
    id: 'm6',
    order: 6,
    title: 'Robot Control',
    subtitle: 'Closed-loop PID control, anti-windup, gravity compensation, saturation & RK4',
    lessons: [
      makeLesson('m6', 1, {
        title: 'Open-Loop vs Closed-Loop Control',
        durationMin: 10,
        objectives: [
          'Contrast feedforward open-loop torque commands against sensor-driven feedback.',
          'Explain why modeling errors and disturbances require feedback.',
        ],
        conceptExplanation:
          'Open-loop control relies solely on an exact inverse dynamics model without measuring actual joint state. Closed-loop control measures q and q_dot, computes error e = q_d - q, and corrects disturbances and inertial mismatches in real time.',
        mathLatex: String.raw`\text{Open-loop: } \tau = \hat{\tau}(q_d, \dot{q}_d, \ddot{q}_d), \qquad \text{Closed-loop: } \tau = u(q_d - q, \dot{q})`,
        variables: [
          { symbol: 'e(t)', meaning: 'Joint tracking error q_d(t) - q(t)', unit: 'rad or m' },
        ],
        derivationSteps: [
          'Measure actual plant state q(t) and q_dot(t).',
          'Compare against reference q_d(t) to form error e = q_d - q.',
          'Drive actuator effort to suppress error despite load uncertainty.',
        ],
        engineeringInterpretation:
          'In the Control Lab, the PID controller runs against the true RNEA forward-dynamics plant rather than animating q_d directly.',
        commonMistakes: [
          'Confusing kinematic trajectory playback with closed-loop dynamic control.',
        ],
        practicalExample:
          'In Experiment 9, lowering K_p visibly increases RMS tracking error under gravity and inertia.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-9',
        knowledgeCheck: {
          prompt: 'What is the defining feature of a closed-loop motion controller?',
          options: [
            'It uses live feedback of actual joint state q(t) to compute error e = q_d - q',
            'It ignores joint inertia',
            'It sets actuator limits to infinity',
            'It runs only once before motion starts',
          ],
          correctIndex: 0,
          explanation: 'Closed-loop feedback continuously compares measured plant state against the desired reference.',
        },
      }),
      makeLesson('m6', 2, {
        title: 'Feedback Control Architecture & Second-Order Response',
        durationMin: 10,
        objectives: [
          'Relate PD gains on an inertia-damper plant J q_ddot + B q_dot = tau to natural frequency w_n and damping ratio zeta.',
          'Interpret underdamped, critically damped, and overdamped regimes.',
        ],
        conceptExplanation:
          'For a single joint J q_ddot + B q_dot = K_p(q_d - q) - K_d q_dot, the closed-loop characteristic polynomial is s^2 + ((B + K_d)/J) s + K_p/J = 0, giving w_n = sqrt(K_p / J) and zeta = (B + K_d) / (2 sqrt(J K_p)).',
        mathLatex: String.raw`\omega_n = \sqrt{\frac{K_p}{J}}, \qquad \zeta = \frac{B + K_d}{2\sqrt{J K_p}}, \qquad \%OS = 100\,e^{-\pi\zeta/\sqrt{1-\zeta^2}}`,
        variables: [
          { symbol: '\\omega_n', meaning: 'Closed-loop natural frequency', unit: 'rad/s' },
          { symbol: '\\zeta', meaning: 'Closed-loop damping ratio', unit: 'dimensionless' },
        ],
        derivationSteps: [
          'Substitute tau = K_p(q_d - q) - K_d q_dot into J q_ddot + B q_dot = tau.',
          'Collect s^2 + 2 zeta w_n s + w_n^2 = 0.',
          'Solve for w_n and zeta in terms of J, B, K_p, K_d.',
        ],
        engineeringInterpretation:
          'Critical damping (zeta = 1) delivers fastest non-overshooting response, essential when approaching delicate fixtures.',
        commonMistakes: [
          'Increasing K_p without raising K_d, which shrinks zeta and causes oscillatory overshoot.',
        ],
        practicalExample:
          'In control.ts, evaluateSecondOrderStep() computes exact poles, rise time, peak time, and 2% settling time.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-9',
        knowledgeCheck: {
          prompt: 'If you quadruple proportional gain K_p while leaving inertia J and damping K_d unchanged, what happens to natural frequency w_n?',
          options: ['Halves', 'Doubles', 'Quadruples', 'Unchanged'],
          correctIndex: 1,
          explanation: 'w_n = sqrt(K_p / J), so 4x K_p gives sqrt(4) = 2x w_n.',
        },
      }),
      makeLesson('m6', 3, {
        title: 'PID Controller Formulation',
        durationMin: 12,
        objectives: [
          'Write the discrete/continuous PID control law with derivative on measurement.',
          'Identify units of K_p, K_i, and K_d for revolute vs prismatic joints.',
        ],
        conceptExplanation:
          'Robotics Lab implements independent per-joint PID using derivative-on-measurement (-K_d q_dot) to prevent abrupt torque spikes when reference setpoints step.',
        mathLatex: String.raw`\tau_{\mathrm{PID},i} = K_{p,i}\,e_i + K_{i,i}\!\int_0^t e_i(\sigma)\,d\sigma - K_{d,i}\,\dot{q}_i`,
        variables: [
          { symbol: 'K_{p,i}', meaning: 'Proportional stiffness gain', unit: 'N·m/rad (R) or N/m (P)' },
          { symbol: 'K_{i,i}', meaning: 'Integral gain', unit: 'N·m/(rad·s) or N/(m·s)' },
          { symbol: 'K_{d,i}', meaning: 'Derivative damping gain', unit: 'N·m·s/rad or N·s/m' },
        ],
        derivationSteps: [
          'Compute error e_i = q_{d,i} - q_i.',
          'Accumulate filtered/anti-windup integral sum(e_i dt).',
          'Subtract K_{d,i} q_dot_i (derivative on measurement).',
        ],
        engineeringInterpretation:
          'Prismatic joints use force units (N/m) and typically need numerically larger K_p than revolute wrist joints (N·m/rad).',
        commonMistakes: [
          'Differentiating a discontinuous step reference r(t), causing an unbounded derivative kick.',
        ],
        practicalExample:
          'Inspect simulateClosedLoopControl() in src/math/simulation.ts.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-9',
        knowledgeCheck: {
          prompt: 'Why does Robotics Lab use -K_d * q_dot (derivative on measurement) rather than +K_d * de/dt?',
          options: [
            'To eliminate sudden torque spikes (derivative kick) on step changes in target reference',
            'Because q_dot is always zero',
            'To disable proportional control',
            'To invert the mass matrix',
          ],
          correctIndex: 0,
          explanation: 'Differentiating a step in q_d produces an impulse spike; differentiating -q alone avoids derivative kick.',
        },
      }),
      makeLesson('m6', 4, {
        title: 'Proportional Action (K_p)',
        durationMin: 8,
        objectives: [
          'Understand proportional spring-like stiffness.',
          'Explain why proportional-only control exhibits steady-state sag under gravity.',
        ],
        conceptExplanation:
          'Proportional control acts like a virtual torsional/linear spring pulling q toward q_d. Under constant gravity torque G != 0, steady state (q_dot = q_ddot = 0) requires K_p e_ss = G, so static error e_ss = G / K_p never vanishes with K_p alone.',
        mathLatex: String.raw`K_p e_{ss} = G(q_{ss}) \implies e_{ss} = \frac{G(q_{ss})}{K_p}`,
        variables: [
          { symbol: 'e_{ss}', meaning: 'Steady-state position error under static load', unit: 'rad or m' },
        ],
        derivationSteps: [
          'Set q_dot = 0 and q_ddot = 0 in closed-loop equation.',
          'With K_i = 0 and no gravity compensation: K_p e_ss = G(q_ss).',
        ],
        engineeringInterpretation:
          'Cranking K_p extremely high shrinks e_ss, but causes violent oscillation and actuator saturation.',
        commonMistakes: [
          'Expecting pure P control to achieve zero steady-state error under gravity.',
        ],
        practicalExample:
          'In Experiment 10, set K_i = 0 and disable gravity compensation to observe gravity sag e_ss = G / K_p.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-10',
        knowledgeCheck: {
          prompt: 'Under a constant gravity torque of 10 N·m, what is the steady-state error of a pure P controller with K_p = 50 N·m/rad?',
          options: ['0 rad', '0.2 rad', '5.0 rad', '500 rad'],
          correctIndex: 1,
          explanation: 'e_ss = G / K_p = 10 / 50 = 0.2 rad.',
        },
      }),
      makeLesson('m6', 5, {
        title: 'Integral Action (K_i)',
        durationMin: 8,
        objectives: [
          'Explain how integral action eliminates steady-state error.',
          'Identify phase lag and windup risks of excessive K_i.',
        ],
        conceptExplanation:
          'Integral action accumulates error over time so that even small persistent errors build enough effort to cancel constant gravity or Coulomb friction disturbances.',
        mathLatex: String.raw`\tau_I(t) = K_i \int_0^t e(\sigma)\,d\sigma`,
        variables: [
          { symbol: '\\tau_I', meaning: 'Integral control effort', unit: 'N·m or N' },
        ],
        derivationSteps: [
          'Observe that in steady state with constant nonzero tau_I, the integrand e must approach 0.',
          'Note that adding a pole at the origin reduces phase margin if K_i is too large.',
        ],
        engineeringInterpretation:
          'Combine moderate K_i with anti-windup—or better yet, use feedforward gravity compensation G(q) so the integrator only handles small residual uncertainties.',
        commonMistakes: [
          'Tuning K_i overly aggressively, causing slow sluggish overshoot.',
        ],
        practicalExample:
          'Compare RMS error with and without K_i under Planar -Y gravity.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-9',
        knowledgeCheck: {
          prompt: 'What is the primary steady-state benefit of adding integral action K_i to a PD controller?',
          options: [
            'Eliminating steady-state error under constant load disturbances',
            'Increasing natural frequency without affecting phase',
            'Removing the need for sensors',
            'Reducing actuator limits',
          ],
          correctIndex: 0,
          explanation: 'An integrator holds constant non-zero torque even once error e reaches zero.',
        },
      }),
      makeLesson('m6', 6, {
        title: 'Derivative Action (K_d)',
        durationMin: 8,
        objectives: [
          'Interpret K_d as synthetic viscous damping.',
          'Tune K_d to suppress overshoot and shorten settling time.',
        ],
        conceptExplanation:
          'Derivative action adds velocity-proportional damping (-K_d q_dot), dissipating kinetic energy during transients to curb overshoot without fighting steady-state equilibrium.',
        mathLatex: String.raw`\tau_D(t) = -K_d\,\dot{q}(t), \qquad \text{Effective Damping} = B + K_d`,
        variables: [
          { symbol: 'K_d', meaning: 'Derivative damping gain', unit: 'N·m·s/rad or N·s/m' },
        ],
        derivationSteps: [
          'Combine mechanical viscous damping B with derivative gain K_d.',
          'Increase K_d toward critical damping zeta = 1.',
        ],
        engineeringInterpretation:
          'On hardware, high K_d amplifies encoder quantization/velocity noise; in our noise-free RK4 plant, excessive K_d makes the ODE stiff at large dt.',
        commonMistakes: [
          'Setting K_d = 0 on low-friction arms with high K_p, resulting in sustained ringing.',
        ],
        practicalExample:
          'Increase K_d in Control Lab to see Tracking Error oscillation damp out smoothly.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-9',
        knowledgeCheck: {
          prompt: 'How does increasing K_d affect the damping ratio zeta of a second-order joint servo?',
          options: ['Decreases zeta', 'Increases zeta', 'Has no effect', 'Makes steady-state error infinite'],
          correctIndex: 1,
          explanation: 'zeta = (B + K_d) / (2 sqrt(J K_p)), so larger K_d directly increases damping.',
        },
      }),
      makeLesson('m6', 7, {
        title: 'Integrator Anti-Windup',
        durationMin: 10,
        objectives: [
          'Diagnose integrator windup during actuator saturation.',
          'Implement conditional integration clamping.',
        ],
        conceptExplanation:
          'When an actuator saturates at +/-tau_max, the joint cannot accelerate faster, yet error remains large. Without anti-windup, the integral state grows huge ("winds up"), causing massive delayed overshoot once the target is reached.',
        mathLatex: String.raw`\text{Integrate } e \iff \neg\text{saturated} \;\lor\; \operatorname{sgn}(e) \neq \operatorname{sgn}(u_{\text{raw}})`,
        variables: [
          { symbol: 'u_{\\text{raw}}', meaning: 'Unsaturated controller command before clamping', unit: 'N·m or N' },
        ],
        derivationSteps: [
          'Compare u_raw against clamped effort u_sat.',
          'Freeze integral update whenever |u_raw - u_sat| > 1e-6 and error pushes further into saturation.',
          'Still allow integration when error reverses sign to unwind naturally.',
        ],
        engineeringInterpretation:
          'Conditional integration requires zero extra tuning parameters and protects transients under tight motor torque limits.',
        commonMistakes: [
          'Freezing the integrator unconditionally even when error has flipped sign to unwind it.',
        ],
        practicalExample:
          'Verify anti-windup behavior in Control Lab when setting tau_max = 1.0 N·m.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-9',
        knowledgeCheck: {
          prompt: 'What causes integrator windup in a saturated PID loop?',
          options: [
            'The integrator continues accumulating large error while the actuator is clamped at its limit',
            'Gravity vanishes at high speed',
            'K_d is negative',
            'RK4 timestep is zero',
          ],
          correctIndex: 0,
          explanation: 'Continued integration during saturation stores excess control effort that must later be unwound via overshoot.',
        },
      }),
      makeLesson('m6', 8, {
        title: 'Gravity Compensation',
        durationMin: 10,
        objectives: [
          'Combine PD/PID feedback with nonlinear feedforward G(q).',
          'Prove global asymptotic stability of PD + G(q) regulation (Takegaki-Arimoto).',
        ],
        conceptExplanation:
          'Adding live RNEA gravity compensation G(q) cancels gravitational loading at every configuration, leaving the feedback loop to regulate only inertial motion and small model residuals.',
        mathLatex: String.raw`\tau_{\mathrm{cmd}} = \tau_{\mathrm{PID}} + G(q), \qquad M(q)\ddot{q} + C\dot{q} + B\dot{q} = K_p e - K_d\dot{q}`,
        variables: [
          { symbol: 'G(q)', meaning: 'Exact or estimated gravity torque/force vector at current q', unit: 'N·m or N' },
        ],
        derivationSteps: [
          'Evaluate G(q) = computeGravityVectorRNEA(dhRows, q, links, gravity).',
          'Add G(q) to PID command prior to actuator saturation.',
          'Observe G(q) cancels gravity in the equations of motion.',
        ],
        engineeringInterpretation:
          'Gravity compensation allows much softer, safer K_p gains without sagging under gravity.',
        commonMistakes: [
          'Evaluating G at initialQ only instead of live q(t) as the arm moves.',
        ],
        practicalExample:
          'Run Experiment 10 under Planar -Y gravity with Gravity Compensation ON vs OFF.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-10',
        knowledgeCheck: {
          prompt: 'What is the main advantage of adding G(q) feedforward to a joint PD/PID controller?',
          options: [
            'It cancels configuration-dependent gravity sag so feedback gains need not fight static weight',
            'It doubles mass inertia',
            'It removes all velocity limits',
            'It turns revolute joints into prismatic ones',
          ],
          correctIndex: 0,
          explanation: 'Feedforward G(q) supplies the exact static holding torque at every joint angle.',
        },
      }),
      makeLesson('m6', 9, {
        title: 'Actuator Saturation & Physical Realism',
        durationMin: 10,
        objectives: [
          'Distinguish torque limits (N·m) from prismatic force limits (N).',
          'Interpret saturation duration and idealized unlimited-effort warnings.',
        ],
        conceptExplanation:
          'Physical servomotors and linear actuators have strict peak torque (+/-tau_max) or force (+/-F_max) limits. Ignoring saturation makes unrealistically high gains look stable when real hardware would clip.',
        mathLatex: String.raw`u_{\text{applied},i} = \operatorname{clamp}\!\left( u_{\text{cmd},i},\; -u_{\max,i},\; +u_{\max,i} \right)`,
        variables: [
          { symbol: 'u_{\\max,i}', meaning: 'Peak actuator effort limit (tau_max or F_max)', unit: 'N·m (R) or N (P)' },
        ],
        derivationSteps: [
          'Clamp commanded effort before passing to forward dynamics M(q) q_ddot = tau - bias.',
          'Log total saturation duration and percentage for diagnostics.',
        ],
        engineeringInterpretation:
          'Whenever Enforce Motor Effort Limits is unchecked, the simulator explicitly warns that the run is idealized and unbounded.',
        commonMistakes: [
          'Accepting simulation results requiring 500 N·m on a desktop arm without checking effort plots.',
        ],
        practicalExample:
          'Set tau_max = 1.0 N·m on Planar 2R under gravity in Control Lab to see Effort Output flat-topping and Saturation Duration warnings.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-9',
        knowledgeCheck: {
          prompt: 'What are the SI units of actuator saturation limits for a prismatic joint vs a revolute joint?',
          options: [
            'N for prismatic, N·m for revolute',
            'N·m for prismatic, N for revolute',
            'rad/s for both',
            'kg·m^2 for both',
          ],
          correctIndex: 0,
          explanation: 'Prismatic actuators apply linear force (N), whereas revolute actuators apply rotational torque (N·m).',
        },
      }),
      makeLesson('m6', 10, {
        title: 'Tracking Performance & Fixed-Timestep RK4',
        durationMin: 12,
        objectives: [
          'Evaluate RMS error, max absolute error, overshoot, and 2% settling time.',
          'Explain why RK4 integration uses a fixed timestep independent of browser FPS.',
        ],
        conceptExplanation:
          'Closed-loop tracking quality is quantified using RMS error, peak error, overshoot %, settling time, and saturation duration. Integrating M(q) q_ddot = tau - bias with fixed-timestep 4th-order Runge-Kutta (dt = 4 ms) ensures deterministic physical accuracy regardless of display refresh rate.',
        mathLatex: String.raw`e_{\mathrm{RMS}} = \sqrt{\frac{1}{N}\sum_{k=1}^N e_k^2}, \qquad x_{k+1} = x_k + \frac{\Delta t}{6}(k_1 + 2k_2 + 2k_3 + k_4)`,
        variables: [
          { symbol: 'e_{\\mathrm{RMS}}', meaning: 'Root-mean-square tracking error over simulation window', unit: 'deg or m' },
          { symbol: '\\Delta t', meaning: 'Fixed RK4 integration timestep (0.004 s)', unit: 's' },
        ],
        derivationSteps: [
          'Evaluate derivative f(x) = [q_dot; M(q)^{-1}(tau - C - G - tau_f)] at 4 RK4 stages.',
          'Combine weighted slopes with O(dt^5) local truncation error.',
          'Compute summary metrics over the fixed simulation horizon.',
        ],
        engineeringInterpretation:
          'Performance metrics always depend on the chosen reference trajectory, duration, and effort limits.',
        commonMistakes: [
          'Coupling physics timestep dt directly to requestAnimationFrame frame time, causing physics to change on 60 Hz vs 120 Hz monitors.',
        ],
        practicalExample:
          'Audit F verified RK4 energy drift decreases rapidly as dt shrinks from 10 ms to 2 ms.',
        visualizer: 'dynamics',
        relatedExperimentId: 'exp-10',
        knowledgeCheck: {
          prompt: 'Why must closed-loop robot dynamics integration use a fixed timestep dt rather than browser frame delta time?',
          options: [
            'So physical simulation results are deterministic, stable, and independent of rendering frame rate',
            'Because Three.js cannot render at 60 Hz',
            'To make the simulation run slower',
            'Because RK4 only works at 60 FPS',
          ],
          correctIndex: 0,
          explanation: 'Decoupling physics integration timestep dt from display refresh ensures reproducible dynamics on any monitor.',
        },
      }),
    ],
  },
];
