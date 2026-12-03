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

export const MODULE_7_ADVANCED: LearningModule = {
  id: 'm7',
  order: 7,
  title: 'Cartesian Planning, Collision & Intelligent Control',
  subtitle: 'Dynamics Decomposition, SO(3) Task Planning, Geometric Clearance, and Model-Based Control',
  lessons: [
    makeLesson('m7', 1, {
      title: 'Robot Dynamics Decomposition',
      durationMin: 14,
      objectives: [
        'Decompose required joint effort into inertial, generalized velocity-dependent, gravity, viscous, and Coulomb terms.',
        'Distinguish a non-unique factorized Coriolis matrix C(q, q̇) from the unique velocity torque vector C(q, q̇)q̇.',
      ],
      conceptExplanation:
        'The rigid-body manipulator equation equilibrates applied joint torques with five physical effects. RNEA evaluates the exact generalized velocity-dependent vector C(q, q̇)q̇ without committing to an arbitrary Christoffel-symbol matrix factorization.',
      mathLatex: String.raw`\tau = M(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q) + B\dot{q} + \tau_c\operatorname{sgn}(\dot{q})`,
      variables: [
        { symbol: 'M(q)\\ddot{q}', meaning: 'Inertial acceleration torque/force vector', unit: 'N·m or N' },
        { symbol: 'C(q,\\dot{q})\\dot{q}', meaning: 'Unique velocity-dependent Coriolis + centrifugal vector', unit: 'N·m or N' },
        { symbol: 'G(q)', meaning: 'Configuration-dependent gravitational torque', unit: 'N·m or N' },
      ],
      derivationSteps: [
        'Compute M(q) columns via RNEA with zero gravity, zero velocity, and unit acceleration vectors e_i.',
        'Compute C(q, q̇)q̇ via RNEA with zero gravity, zero acceleration, and zero friction.',
        'Compute G(q) via RNEA at rest (q̇ = 0, q̈ = 0) under gravity g₀.',
        'Separate viscous damping b_i q̇_i and Coulomb friction τ_c sgn(q̇_i) so all five components sum identically to total RNEA torque.',
      ],
      engineeringInterpretation:
        'Isolating which component dominates torque helps engineers diagnose whether heavy motors are fighting gravity (add counterbalance), inertia (smooth trajectories), or high-speed Coriolis coupling.',
      commonMistakes: [
        'Confusing the unique torque vector C(q, q̇)q̇ returned by RNEA with a unique factorized matrix C(q, q̇).',
      ],
      practicalExample:
        'Open Dynamics Lab and trigger Static Gravity vs 1×/2× Inertia comparisons to inspect the 5-term numerical breakdown.',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-11',
      knowledgeCheck: {
        prompt: 'Which physical property holds for C(q, q̇)q̇ vs C(q, q̇)?',
        options: [
          'The velocity-dependent vector C(q, q̇)q̇ is uniquely determined by the Lagrange equations, whereas matrix factorizations C(q, q̇) are not unique',
          'Both M(q) and C(q, q̇) vanish whenever q̇ ≠ 0',
          'Gravity G(q) depends quadratically on q̇',
          'Friction contributes even when b = 0 and τ_c = 0',
        ],
        correctIndex: 0,
        explanation: 'Many matrices C satisfy the Euler-Lagrange equation, but their product C(q,q̇)q̇ is unique.',
      },
    }),

    makeLesson('m7', 2, {
      title: 'Mechanical Energy and Actuator Power',
      durationMin: 12,
      objectives: [
        'Verify equivalence between quadratic joint-space kinetic energy 1/2 q̇ᵀ M(q) q̇ and summed link kinetic energies.',
        'Relate net mechanical energy change ΔE to actuator work minus friction dissipation.',
      ],
      conceptExplanation:
        'Mechanical energy balances kinetic energy K across translational and rotational motion with gravitational potential energy U referenced to World {0}. Instantaneous actuator power P_act = Σ τ_i q̇_i splits into mechanical storage rate dE/dt and friction heat loss.',
      mathLatex: String.raw`K = \frac{1}{2}\dot{q}^T M(q)\dot{q}, \qquad U = -\sum_{i=1}^n m_i g_0^T p_{c,i}^0, \qquad P_{\mathrm{act}} = \tau^T \dot{q}`,
      variables: [
        { symbol: 'K', meaning: 'Total rotational + translational kinetic energy', unit: 'J' },
        { symbol: 'U', meaning: 'Gravitational potential energy relative to World {0}', unit: 'J' },
        { symbol: 'P_{\\mathrm{act}}', meaning: 'Instantaneous mechanical power delivered by actuators', unit: 'W' },
      ],
      derivationSteps: [
        'Evaluate velocity sweep v_{c,i} and ω_i along serial DH links to cross-check K = Σ (0.5 m v² + 0.5 ωᵀ I ω).',
        'Project each link COM world coordinate onto -g₀ to sum potential energy U.',
        'Evaluate P_act = Σ τ_i q̇_i and P_loss = Σ τ_{f,i} q̇_i ≥ 0.',
      ],
      engineeringInterpretation:
        'When closed-loop simulation runs with zero friction and zero applied torque, total energy E = K + U should remain constant up to tiny RK4 truncation drift—an indispensable solver correctness check.',
      commonMistakes: [
        'Forgetting negative signs or arbitrary datum offsets in U when World Z or planar -Y gravity conventions differ.',
      ],
      practicalExample:
        'Set non-zero joint velocities q̇ in Dynamics Lab and verify K, U, E_total, and Actuator Power updates.',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-11',
      knowledgeCheck: {
        prompt: 'What occurs in a frictionless, unactuated (τ = 0) conservative free-fall simulation?',
        options: [
          'Total mechanical energy K + U remains conserved while K and U exchange smoothly',
          'Kinetic energy increases monotonically forever',
          'Potential energy stays zero for all q',
          'Friction dissipation becomes negative',
        ],
        correctIndex: 0,
        explanation: 'By conservation of mechanical energy with zero non-conservative work, Δ(K + U) = 0.',
      },
    }),

    makeLesson('m7', 3, {
      title: 'Cartesian Motion Planning in Task Space',
      durationMin: 14,
      objectives: [
        'Contrast joint-space interpolation against straight-line task-space Cartesian paths.',
        'Select appropriate linear, cubic, or quintic path time-scaling profiles.',
      ],
      conceptExplanation:
        'While joint-space trajectories yield curved end-effector arcs in 3D space, manufacturing tasks (welding, dispensing, assembly insertion) require the tool tip to follow a straight line between Cartesian waypoints in World {0}.',
      mathLatex: String.raw`p(u) = p_0 + s(u)(p_1 - p_0), \qquad s(u) \in \{u,\; 3u^2 - 2u^3,\; 10u^3 - 15u^4 + 6u^5\}`,
      variables: [
        { symbol: 'p_0, p_1', meaning: 'Segment start and end task positions in World {0}', unit: 'm' },
        { symbol: 's(u)', meaning: 'Normalized path progress parameter in [0, 1]', unit: 'dimensionless' },
      ],
      derivationSteps: [
        'Define Start, End, and optional Via waypoints in World {0}.',
        'Evaluate position along the chord p_0 -> p_1 using linear, cubic, or quintic time scaling s(u).',
        'Solve Inverse Kinematics sequentially along dense path samples and verify FK reconstruction.',
      ],
      engineeringInterpretation:
        'Straight-line Cartesian motion can unexpectedly traverse interior singularities or workspace holes that look benign from endpoint inspection alone.',
      commonMistakes: [
        'Assuming that because Start and End poses are reachable, the straight line connecting them is also reachable.',
      ],
      practicalExample:
        'In the Cartesian tab, inspect desired (amber) vs FK-reconstructed (cyan) paths across multiple waypoints.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-12',
      knowledgeCheck: {
        prompt: 'Why must Cartesian straight-line paths be converted sequentially through IK rather than interpolated solely at endpoints?',
        options: [
          'A straight Cartesian line is a nonlinear curve in joint space requiring joint samples at every pose along the segment',
          'Joints always move in straight lines without IK',
          'FK cannot evaluate joint configurations',
          'Linear interpolation ignores position units',
        ],
        correctIndex: 0,
        explanation: 'DH kinematics is nonlinear, so intermediate task-space collinearity must be enforced sample-by-sample via IK.',
      },
    }),

    makeLesson('m7', 4, {
      title: 'SO(3) Orientation Interpolation (SLERP)',
      durationMin: 15,
      objectives: [
        'Explain why linearly interpolating RPY angles causes angle-wrap jumps and gimbal artifacts.',
        'Implement shortest-arc unit-quaternion SLERP between SO(3) rotation matrices.',
      ],
      conceptExplanation:
        'Naive linear interpolation of Roll-Pitch-Yaw triples suffers from +/-180° wrap discontinuities and curved non-geodesic rotations near +/-90° pitch. Converting endpoint rotations to unit quaternions and interpolating along the shortest great-circle arc on S³ preserves exact orthogonality RᵀR = I and constant angular velocity.',
      mathLatex: String.raw`\operatorname{SLERP}(q_0, q_1; s) = \frac{\sin((1-s)\theta_0)}{\sin\theta_0} q_0 + \frac{\sin(s\theta_0)}{\sin\theta_0} q_1, \quad \cos\theta_0 = q_0 \cdot q_1 \ge 0`,
      variables: [
        { symbol: 'q_0, q_1', meaning: 'Unit quaternions representing endpoint SO(3) frames', unit: 'unitless' },
        { symbol: '\\theta_0', meaning: 'Geodesic rotation half-angle between frames', unit: 'rad' },
      ],
      derivationSteps: [
        'Convert start and end ZYX RPY boundaries into exact proper rotation matrices via rpyToMat3.',
        'Extract unit quaternions and flip q_1 -> -q_1 if q_0·q_1 < 0 to guarantee shortest-arc rotation.',
        'Apply SLERP (or NLERP for θ₀ ≈ 0) and convert back to SO(3) rotation matrices.',
      ],
      engineeringInterpretation:
        'SO(3)-consistent interpolation prevents sudden tool flips when yaw crosses ±180°, protecting wrist cables and tooling clearances.',
      commonMistakes: [
        'Forgetting the antipodal hemisphere check (q_0·q_1 < 0), causing the tool to spin almost 360° the long way around.',
      ],
      practicalExample:
        'Rotate a PUMA 560 waypoint yaw from +170° to -170° in Cartesian Lab and observe smooth 20° geodesic wrist motion.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-12',
      knowledgeCheck: {
        prompt: 'Why must SLERP negate q_1 when dot(q_0, q_1) < 0?',
        options: [
          'Quaternions q and -q represent the same SO(3) orientation, and negating selects the shortest rotation arc (<= 180 deg)',
          'Because negative dot products mean det(R) = -1',
          'To convert radians to degrees',
          'To force Euler pitch to +90 deg',
        ],
        correctIndex: 0,
        explanation: 'Unit quaternions double-cover SO(3); picking the positive hemisphere avoids taking the >180° long arc.',
      },
    }),

    makeLesson('m7', 5, {
      title: 'IK Continuity, Branch Switches & Singularities',
      durationMin: 13,
      objectives: [
        'Seed sequential IK solves from previous valid joint vectors to maintain branch continuity.',
        'Differentiate validation failures (unreachable, limit violations) from warnings (branch flip, near-singularity).',
      ],
      conceptExplanation:
        'A 6-DOF manipulator like PUMA 560 has up to 8 inverse kinematic branches for a single pose. Unseeded IK can jump instantaneously from Elbow-Up to Elbow-Down on consecutive milliseconds. Seeding from q_{k-1} and selecting the closest in-limit FK-verified branch ensures physical smoothness—while explicit jump and singularity detectors warn when continuity breaks.',
      mathLatex: String.raw`q_k^* = \arg\min_{q \in \mathcal{I}(T_k)} \| q - q_{k-1} \|_W, \qquad \kappa(J) = \frac{\sigma_{\max}(J)}{\sigma_{\min}(J)}`,
      variables: [
        { symbol: '\\mathcal{I}(T_k)', meaning: 'Set of FK-verified in-limit IK branches at sample k', unit: 'rad / m' },
        { symbol: '\\kappa(J)', meaning: 'Jacobian condition number along Cartesian path', unit: 'dimensionless' },
      ],
      derivationSteps: [
        'Solve all applicable IK branches at sample k starting from seed q_{k-1}.',
        'Discard branches exceeding joint limits or failing FK residual checks.',
        'Record branch switches, large joint step discontinuities, and Jacobian rank/condition number at every point.',
      ],
      engineeringInterpretation:
        'An unreachable sample or limit violation stops valid path completion (< 100%), whereas a near-singularity or branch change flags required velocity derating or re-routing.',
      commonMistakes: [
        'Silently clamping out-of-reach poses onto the workspace boundary instead of reporting failure.',
      ],
      practicalExample:
        'Move an End waypoint beyond PUMA 560 reach in Cartesian Lab to verify Completion % drops and failure samples are highlighted.',
      visualizer: 'ik',
      relatedExperimentId: 'exp-12',
      knowledgeCheck: {
        prompt: 'How should a Cartesian-to-joint path converter behave when an intermediate sample lies outside the robot workspace?',
        options: [
          'Report the unreachable sample index/time explicitly as a validation failure without silently skipping it',
          'Delete the sample and interpolate linearly across the gap',
          'Disable joint limits automatically',
          'Return the ready pose for every point',
        ],
        correctIndex: 0,
        explanation: 'Never silently skip unreachable path samples; honest validation flags exact failing indices.',
      },
    }),

    makeLesson('m7', 6, {
      title: 'Geometric Collision Primitives & Approximations',
      durationMin: 12,
      objectives: [
        'Formulate Sphere, Capsule, AABB, and OBB distance and intersection queries mathematically.',
        'State clearly why conservative robot capsule proxies approximate rather than duplicate visual CAD geometry.',
      ],
      conceptExplanation:
        'Exact triangle-mesh intersection per timestep is expensive and unnecessary for coarse clearance checks. Sweeping segments into capsules (line segment + radius) and bounding fixtures with spheres or oriented boxes reduces narrowphase clearance to analytical closest-point geometry independent of the 3D renderer.',
      mathLatex: String.raw`\operatorname{dist}(C_1, C_2) = \min_{p \in \overline{a_1 b_1},\; q \in \overline{a_2 b_2}} \|p - q\|_2 - (r_1 + r_2)`,
      variables: [
        { symbol: 'C_1, C_2', meaning: 'Capsule primitives defined by spine segment and radius', unit: 'm' },
        { symbol: 'd_{\\mathrm{signed}}', meaning: 'Signed clearance distance (< 0 indicates penetration)', unit: 'm' },
      ],
      derivationSteps: [
        'Fit conservative capsules along Standard DH joint origins and offsets in World {0}.',
        'Compute exact segment-segment closest points for capsule pairs and SAT separating axes for OBB pairs.',
        'Return colliding boolean, non-negative distance, and positive penetration depth.',
      ],
      engineeringInterpretation:
        'Bounding proxies should overestimate link radius conservatively so any safety margin holds despite small actuator bracket geometry.',
      commonMistakes: [
        'Treating visual educational capsule checks as SIL/PLd hardware safety certification.',
      ],
      practicalExample:
        'Enable Show Link Collision Proxies in Collision Lab and adjust a spherical obstacle toward Link 2.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-13',
      knowledgeCheck: {
        prompt: 'What condition determines whether two capsules (segment1, r1) and (segment2, r2) intersect?',
        options: [
          'Closest Euclidean distance between their spine segments is <= r1 + r2',
          'Their midpoints coincide exactly',
          'Their lengths are equal',
          'Their axes are parallel',
        ],
        correctIndex: 0,
        explanation: 'A capsule is the Minkowski sum of a segment and a sphere of radius r.',
      },
    }),

    makeLesson('m7', 7, {
      title: 'Self-Collision Detection & Adjacent Exclusions',
      durationMin: 11,
      objectives: [
        'Explain why consecutive links |i - j| <= 1 and spherical wrist centers must be excluded from self-collision flags.',
        'Identify real non-adjacent link contacts (e.g., forearm hitting pedestal or shoulder).',
      ],
      conceptExplanation:
        'Adjacent links physically share a bearing housing and touch at joint origins by design. Naive all-pairs capsule checks flag every valid robot pose as colliding! Excluding |i - j| <= 1 and degenerate zero-length spherical wrist frames isolates genuine non-adjacent self-collisions.',
      mathLatex: String.raw`\text{Check}(i, j) \iff |i - j| > 1 \;\land\; \|b_i - a_i\| > \varepsilon \;\land\; \|b_j - a_j\| > \varepsilon`,
      variables: [
        { symbol: 'i, j', meaning: 'Link proxy indices (-1 for base pedestal, 0..n-1 for links)', unit: 'index' },
        { symbol: '\\varepsilon', meaning: 'Minimum finite span threshold excluding coincident wrist origins', unit: 'm' },
      ],
      derivationSteps: [
        'Tag each collision proxy with its kinematic linkIndex.',
        'Skip pairs where |linkIndexA - linkIndexB| <= 1 (adjacent links and base-to-Link1 bearing).',
        'Skip zero-length offsets (such as orthogonal spherical wrist axes J4-J6 on PUMA 560).',
      ],
      engineeringInterpretation:
        'Well-tuned adjacent exclusions achieve zero false positives at nominal Ready poses while still catching folded forearm-to-pedestal collisions.',
      commonMistakes: [
        'Forgetting spherical wrist zero-length coincident frames, causing constant false positives on 6R wrists.',
      ],
      practicalExample:
        'Compare Collision Lab clearance across PUMA 560 Ready Pose vs tightly folded Elbow configurations.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-13',
      knowledgeCheck: {
        prompt: 'Why are adjacent link pairs (|i - j| <= 1) excluded from self-collision error reporting?',
        options: [
          'Adjacent links legitimately meet at the shared joint bearing housing',
          'Adjacent links have zero mass',
          'Three.js hides adjacent links automatically',
          'Prismatic joints cannot collide',
        ],
        correctIndex: 0,
        explanation: 'Neighboring links overlap structurally around the shared joint axis by mechanical design.',
      },
    }),

    makeLesson('m7', 8, {
      title: 'Collision-Aware Path Validation',
      durationMin: 12,
      objectives: [
        'Evaluate collision-free path percentage, minimum clearance, and first collision timestamp.',
        'Distinguish deterministic path checking from probabilistic collision-free path planning.',
      ],
      conceptExplanation:
        'Validating a planned joint-space or Cartesian trajectory samples every waypoint configuration against self-collision and active environment obstacles, logging the exact sample index where clearance goes negative and the overall minimum margin.',
      mathLatex: String.raw`c_{\min} = \min_{k=0 \dots N} d_{\mathrm{signed}}(q_k), \qquad \text{Pass} \iff c_{\min} > 0`,
      variables: [
        { symbol: 'c_{\\min}', meaning: 'Minimum signed clearance across all trajectory samples', unit: 'm' },
      ],
      derivationSteps: [
        'Iterate over all planned trajectory samples q_k in chronological order.',
        'Build world-space link proxies via FK(q_k) and test against non-adjacent links + enabled obstacles.',
        'Record first collision sample index, involved links/obstacles, min clearance, and collision-free %.',
      ],
      engineeringInterpretation:
        'Path validation verifies whether a proposed path is safe; if not, engineers adjust waypoints or add intermediate via poses—noting that automatic RRT/PRM obstacle avoidance is separate from validation.',
      commonMistakes: [
        'Checking only endpoints and assuming intermediate swept motion misses obstacles.',
      ],
      practicalExample:
        'Place a sphere obstacle intersecting a planned Cartesian chord and click Validate Cartesian Path.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-13',
      knowledgeCheck: {
        prompt: 'What does Collision-Free % = 72% with first hit at sample #14 communicate?',
        options: [
          '28% of path samples intersect geometry, first occurring at sample #14; the path is unsafe as planned',
          'The planner automatically rerouted around the obstacle',
          'The robot reached 72% velocity',
          'Self-collision exclusion failed',
        ],
        correctIndex: 0,
        explanation: 'Path validation diagnoses collisions quantitatively rather than pretending a colliding trajectory passed.',
      },
    }),

    makeLesson('m7', 9, {
      title: 'Computed-Torque (Inverse Dynamics) Control',
      durationMin: 16,
      objectives: [
        'Derive feedback linearization via Computed-Torque control.',
        'Analyze sensitivity to plant-controller inertial model mismatch and actuator torque saturation.',
      ],
      conceptExplanation:
        'Pure PID treats each coupled nonlinear joint as an independent SISO system, leaving configuration-dependent lag during fast motion. Computed-Torque wraps an inner nonlinear cancellation loop around the outer PD error dynamics—yielding decoupled second-order error convergence ë + Kd ė + Kp e = 0 when the dynamic model matches.',
      mathLatex: String.raw`\tau = \hat{M}(q)\big[\ddot{q}_d + K_d(\dot{q}_d - \dot{q}) + K_p(q_d - q)\big] + \hat{C}(q,\dot{q})\dot{q} + \hat{G}(q) + \hat{F}(\dot{q})`,
      variables: [
        { symbol: '\\hat{M}, \\hat{C}\\dot{q}, \\hat{G}', meaning: 'Controller estimated inertia, velocity, and gravity models', unit: 'kg·m², N·m' },
        { symbol: '\\ddot{q}_d', meaning: 'Desired joint reference acceleration feedforward', unit: 'rad/s² or m/s²' },
      ],
      derivationSteps: [
        'Substitute τ into M q̈ + C q̇ + G + F = τ under perfect model match (M̂ = M, etc.).',
        'Observe exact cancellation M(q)(q̈ - q̈_d - Kd ė - Kp e) = 0 => linear decoupled error dynamics.',
        'Simulate 70% or 130% controller mass mismatch in Control Lab to observe residual error under uncertainty.',
      ],
      engineeringInterpretation:
        'Computed-Torque drastically slashes dynamic tracking lag over PID when payload mass is well known and actuators do not saturate—but loses exact decoupling if heavy unmodeled payloads are picked up.',
      commonMistakes: [
        'Omitting actuator saturation limits when comparing controller tracking in high-acceleration maneuvers.',
      ],
      practicalExample:
        'Run Compare All 3 in Control Lab at 100% nominal mass, then slide Model Mass Scale to 70% to compare robustness.',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-14',
      knowledgeCheck: {
        prompt: 'Under ideal matched model (M̂=M, Ĉ=C, Ĝ=G) and unsaturated actuators, what governs Computed-Torque tracking error e = q_d - q?',
        options: [
          'The linear decoupled differential equation e_ddot + Kd e_dot + Kp e = 0',
          'Cubic nonlinear drift',
          'Gravity sag G(q)/Kp',
          'Zero proportional feedback',
        ],
        correctIndex: 0,
        explanation: 'Inverse dynamics feedback linearization cancels nonlinear coupling, leaving linear second-order error dynamics.',
      },
    }),

    makeLesson('m7', 10, {
      title: 'Operational-Space Inertia Foundations Λ(q)',
      durationMin: 15,
      objectives: [
        'Derive the task-space reflected inertia matrix Λ(q) = [J(q) M(q)⁻¹ J(q)ᵀ]⁻¹.',
        'Explain why Λ(q) becomes ill-conditioned at kinematic singularities and requires regularization.',
      ],
      conceptExplanation:
        'To apply controlled forces F directly in Cartesian task space (such as polishing against a curved surface), the controller needs the apparent inertia felt at the end-effector along task axes—the Khatib operational-space kinetic energy matrix Λ(q).',
      mathLatex: String.raw`\Lambda(q) = \big[J(q)\,M(q)^{-1} J(q)^T\big]^{-1}, \qquad \tau = J(q)^T F`,
      variables: [
        { symbol: '\\Lambda(q)', meaning: 'Task-space reflected operational inertia matrix', unit: 'kg / kg·m²' },
        { symbol: 'J M^{-1} J^T', meaning: 'Task-space mobility (inverse inertia) matrix', unit: 'kg⁻¹' },
      ],
      derivationSteps: [
        'Relate task acceleration ẍ = J q̈ + J̇ q̇ with joint dynamics M q̈ = Jᵀ F - bias.',
        'Isolate ẍ = (J M⁻¹ Jᵀ) F + ..., identifying G(q) = J M⁻¹ Jᵀ as the symmetric mobility matrix.',
        'Invert G(q) cleanly when full rank; apply Tikhonov damping near singularities where min λ(G) -> 0.',
      ],
      engineeringInterpretation:
        'At kinematic singularities, J loses rank so the robot effectively has infinite inertia along the degenerate direction and zero mobility; damped pseudoinversion keeps computations bounded.',
      commonMistakes: [
        'Inverting J M⁻¹ Jᵀ blindly near singularities, yielding floating-point overflow or explosive Cartesian gains.',
      ],
      practicalExample:
        'Inspect Λ(q) in Control Lab at Ready Pose vs fully stretched Singular Pose (θ₂ = 0° on Planar 2R) to observe Regularized Damping activation.',
      visualizer: 'jacobian',
      relatedExperimentId: 'exp-14',
      knowledgeCheck: {
        prompt: 'What happens to the mobility matrix J M⁻¹ Jᵀ and Λ(q) as the manipulator approaches a kinematic singularity?',
        options: [
          'Minimum eigenvalue of J M⁻¹ Jᵀ drops toward zero, making unregularized Λ(q) blow up toward infinity',
          'Λ(q) always equals the identity matrix',
          'M(q) becomes zero',
          'Gravity disappears in task space',
        ],
        correctIndex: 0,
        explanation: 'Loss of rank in J makes J M⁻¹ Jᵀ singular along degenerate task directions.',
      },
    }),
  ],
};
