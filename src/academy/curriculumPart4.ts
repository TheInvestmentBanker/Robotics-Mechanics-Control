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

export const MODULE_8_COLLAB_AUTONOMY: LearningModule = {
  id: 'm8',
  order: 8,
  title: 'Multi-Robot Manipulation, Calibration & Autonomy',
  subtitle: 'Shared World Coordinates, Dual-Arm Handover, Grasp Geometry, Calibration, Impedance, Sensors & RRT/PRM',
  lessons: [
    makeLesson('m8', 1, {
      title: 'Multi-Robot Coordinate Systems',
      durationMin: 12,
      objectives: [
        'Unify multiple manipulator base frames under a single global World frame {W}.',
        'Distinguish local joint frames {0,k} from global task coordinates.',
      ],
      conceptExplanation:
        'When two arms share a workcell, single-robot base-relative positions clash because each robot defines its own local {0} origin. Introducing a fixed World reference {W} allows shared obstacles, manipulated parts, and end-effector poses to agree unambiguously.',
      mathLatex: String.raw`T_W^{i,k} = T_W^{0,k}\,T_{0,k}^{i,k}(q_k)`,
      variables: [
        { symbol: 'T_W^{0,k}', meaning: 'Rigid transformation placing Robot k base into World {W}', unit: 'SE(3) m / rad' },
        { symbol: 'T_{0,k}^{i,k}', meaning: 'Standard DH link transform in Robot k local frame', unit: 'SE(3)' },
      ],
      derivationSteps: [
        'Define shared right-handed World floor frame {W} with $Z_W$ pointing upward.',
        'Compute each robot base matrix $T_W^{0,k}$ from X/Y/Z base placement and Yaw/Pitch/Roll.',
        'Multiply world base transform on the left of every DH cumulative link matrix: $T_W^{i,k} = T_W^{0,k} T_{0,k}^{i,k}(q_k)$.',
      ],
      engineeringInterpretation:
        'Using one common World datum guarantees both Robot A FK, Robot B FK, manipulated objects, and obstacle checkers speak identical geometric coordinates.',
      commonMistakes: [
        'Sending World-frame pick coordinates directly into a local DH IK solver without premultiplying by $(T_W^{0})^{-1}$.',
      ],
      practicalExample:
        'Open the 2-Rob tab and compare Robot A at X = -0.50 m against Robot B at X = +0.50 m, Yaw = 180°.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-15',
      knowledgeCheck: {
        prompt: 'Which expression converts a desired World target pose $T_W^d$ into Robot B local base coordinates before solving IK?',
        options: [
          '$(T_W^{0,B})^{-1} T_W^d$',
          '$T_W^d \\, T_W^{0,B}$',
          '$T_W^{0,B} + T_W^d$',
          '$(T_W^d)^T$',
        ],
        correctIndex: 0,
        explanation: 'Premultiplying by $(T_W^{0,B})^{-1}$ maps World coordinates cleanly back into local base frame $\\{0,B\\}$.',
      },
    }),

    makeLesson('m8', 2, {
      title: 'World and Robot-Base Transformations',
      durationMin: 12,
      objectives: [
        'Evaluate how shifting and rotating T_W^{0,k} affects global reach without altering DH matrices.',
        'Convert world obstacles into robot-local collision queries cleanly.',
      ],
      conceptExplanation:
        'A robot arm assembled on a gantry rail, ceiling invert, or pedestal table keeps identical internal DH geometry while its T_W^0 placement transforms where joints, end-effector, and obstacles interact.',
      mathLatex: String.raw`p_{\text{local}} = R_{W}^{0\,T}(p_W - p_{\text{base}}), \qquad T_W^n = T_W^0\,A_1\cdots A_n`,
      variables: [
        { symbol: 'p_{\\text{base}}', meaning: 'Origin of Robot Base {0} in World {W}', unit: 'm' },
      ],
      derivationSteps: [
        'Form homogeneous rigid transform T_W^0 = Trans(p_base) RPY(roll, pitch, yaw).',
        'Invert rigidly using R^T and -R^T p.',
        'Transform world obstacles into local {0} before querying single-arm collision checkers.',
      ],
      engineeringInterpretation:
        'Separating base extrinsic placement from intrinsic DH tables allows the exact same robot model preset to serve dozens of cell layouts.',
      commonMistakes: [
        'Inverting T_W^0 by transposing the 4x4 matrix instead of computing the SE(3) rigid inverse.',
      ],
      practicalExample:
        'Modify Robot B base Yaw from 180 deg to 90 deg in 2-Rob tab and watch its local X/Y motion reorient in World {W}.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-15',
      knowledgeCheck: {
        prompt: 'Changing a robot instance base yaw by +90 deg shifts which property?',
        options: [
          'The world-frame orientation of its local DH X_0 axis relative to World {W}',
          'Its internal Standard DH link lengths a_i',
          'All joint rotation limits',
          'Gravity magnitude',
        ],
        correctIndex: 0,
        explanation: 'Extrinsic base placement rotates the local {0} frame inside World {W} while preserving internal DH geometry.',
      },
    }),

    makeLesson('m8', 3, {
      title: 'Collaborative Manipulation Architecture',
      durationMin: 13,
      objectives: [
        'Isolate independent robot instances so updating Robot A leaves Robot B joints untouched.',
        'Monitor inter-arm proximity clearance across shared workspaces.',
      ],
      conceptExplanation:
        'Dual-arm assembly cells coordinate two decoupled robot states sharing common objects and workspace zones. Clear state separation prevents cross-talk while computing pairwise inter-arm distances detects arm-to-arm interference.',
      mathLatex: String.raw`d_{AB} = \min_{i,j} \operatorname{dist}(\text{Link}_{A,i}^W,\, \text{Link}_{B,j}^W)`,
      variables: [
        { symbol: 'd_{AB}', meaning: 'Minimum surface clearance between Robot A and Robot B', unit: 'm' },
      ],
      derivationSteps: [
        'Maintain separate joint vectors q_A, q_B and transforms T_W^{0,A}, T_W^{0,B}.',
        'Project link midpoints/capsules of both arms into World {W}.',
        'Monitor min distance between all non-owned link pairs.',
      ],
      engineeringInterpretation:
        'Two arms sharing a central transfer zone require explicit time-sequencing or spatial separation zones so both wrists do not collide simultaneously.',
      commonMistakes: [
        'Allowing global single-robot sliders to overwrite secondary robot joint vectors.',
      ],
      practicalExample:
        'Select Robot B in 2-Rob tab, move Joint 1, and observe Robot A EE coordinates remain invariant.',
      visualizer: 'ik',
      relatedExperimentId: 'exp-15',
      knowledgeCheck: {
        prompt: 'Why should each RobotInstance store its own independent joint vector q and base transform T_W^0?',
        options: [
          'To allow independent actuation, collision queries, and trajectory execution without mutual state corruption',
          'Because PUMA 560 has 12 DOF per arm',
          'To force both robots to always move symmetrically',
          'To eliminate Three.js disposal',
        ],
        correctIndex: 0,
        explanation: 'Decoupled instance state guarantees moving Robot B never mutates Robot A.',
      },
    }),

    makeLesson('m8', 4, {
      title: 'Pick-and-Place Trajectory Sequencing',
      durationMin: 14,
      objectives: [
        'Structure deterministic 9-step pick, lift, transport, lower, and release phases.',
        'Use actual IK poses paired with quintic joint-space trajectories rather than instantaneous teleportation.',
      ],
      conceptExplanation:
        'Reliable pick-and-place never snaps an end-effector directly to a part sideways. Standard automation executes Pre-Grasp (offset above part) -> Approach -> Attach -> Lift -> Transport -> Pre-Place -> Lower -> Release -> Safe Retreat.',
      mathLatex: String.raw`T_W^{\text{pre}} = T_W^{\text{grasp}} \cdot \operatorname{Trans}(0, 0, -d_{\text{app}})`,
      variables: [
        { symbol: 'd_{\\text{app}}', meaning: 'Stand-off approach distance along negative tool Z axis', unit: 'm' },
      ],
      derivationSteps: [
        'Solve World IK for overhead pre-grasp, grasp, transport, pre-place, and drop poses.',
        'Generate smooth zero-jerk quintic splines between consecutive waypoints.',
        'Track discrete attachment and release events strictly on transition boundaries.',
      ],
      engineeringInterpretation:
        'Overhead pre-grasp and retreat motions ensure fingers clear object sides and fixturing pins vertically before lateral transit.',
      commonMistakes: [
        'Moving directly along diagonal chords from Ready pose into a part without a stand-off approach vector.',
      ],
      practicalExample:
        'Click Plan 9-Stage Task in 2-Rob tab and step stage-by-stage through Pre-Grasp, Grasp, Lift, and Release.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-15',
      knowledgeCheck: {
        prompt: 'Why is a pre-grasp stand-off pose included directly along -Z_ee before closing the gripper?',
        options: [
          'It aligns fingers above/in front of the object so linear final approach avoids knocking the object sideways',
          'It doubles link inertia',
          'It switches IK to Direct Matrix Mode',
          'It bypasses joint limits',
        ],
        correctIndex: 0,
        explanation: 'Controlled approach along tool Z clears object geometry cleanly prior to grasping.',
      },
    }),

    makeLesson('m8', 5, {
      title: 'Grasp Pose Geometry & Feasibility',
      durationMin: 14,
      objectives: [
        'Map object-relative Top-Down, Parallel-Jaw, and Side grasp frames into World {W}.',
        'Verify reachability, joint limits, approach/retreat clearance, and friction cone basics.',
      ],
      conceptExplanation:
        'Grasp frames attach cleanly to the object frame: T_W^{grasp} = T_W^{obj} T_{obj}^{grasp}. Geometric feasibility verifies IK existence and obstacle clearance along approach and retreat, while antipodal friction cones (half-angle arctan μ) introduce static stability concepts.',
      mathLatex: String.raw`T_{\text{ee}}^{\text{obj}} = (T_W^{\text{ee}})^{-1} T_W^{\text{obj}}, \qquad \alpha_f = \arctan(\mu), \quad F_{\text{grip}} \ge \frac{mg}{2\mu}`,
      variables: [
        { symbol: '\\mu', meaning: 'Simplified Coulomb contact friction coefficient', unit: 'dimensionless' },
        { symbol: '\\alpha_f', meaning: 'Friction cone half-angle', unit: 'rad or deg' },
      ],
      derivationSteps: [
        'Express grasp pose relative to object axes.',
        'Test World IK and collision proxies at pre-grasp, grasp, and retreat.',
        'Estimate required inward normal grip force from mass m and friction μ.',
      ],
      engineeringInterpretation:
        'Clearly distinguish geometric feasibility (arm can reach and approach cleanly) from physical grasp stability (friction, pad compliance, wrench closure).',
      commonMistakes: [
        'Assuming any reachable grasp frame guarantees slip-free physical lifting without checking friction limits.',
      ],
      practicalExample:
        'Test Top-Down vs Side grasps on the Payload Cube in the Grasp tab.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-16',
      knowledgeCheck: {
        prompt: 'Under simplified antipodal contact against gravity mg with friction coefficient μ, increasing μ does what to minimum grip force?',
        options: [
          'Reduces minimum required inward normal force N >= mg / (2μ)',
          'Forces N to zero',
          'Eliminates tool Z alignment',
          'Doubles mass inertia',
        ],
        correctIndex: 0,
        explanation: 'Higher friction supports larger shear force per unit normal clamping load.',
      },
    }),

    makeLesson('m8', 6, {
      title: 'Dual-Robot Handover Coordination',
      durationMin: 13,
      objectives: [
        'Coordinate transfer zone poses from opposing directions so wrists clear each other.',
        'Implement explicit object attachment ownership transfer A -> B.',
      ],
      conceptExplanation:
        'When Robot A holds an object top-down at a transfer point, Robot B enters horizontally from the side to engage unoccupied object faces. Explicit ownership transfers update T_{ee,B}^{obj} to match the object pose at the exact transfer instant before Robot A retreats.',
      mathLatex: String.raw`T_W^{\text{obj}} = T_W^{\text{ee},A} T_{\text{ee},A}^{\text{obj}} \;\longrightarrow\; T_{\text{ee},B}^{\text{obj}} = (T_W^{\text{ee},B})^{-1} T_W^{\text{obj}}`,
      variables: [
        { symbol: 'T_{\\text{ee},B}^{\\text{obj}}', meaning: 'New rigid attachment offset recorded upon Robot B ownership', unit: 'SE(3)' },
      ],
      derivationSteps: [
        'Freeze Robot A at the transfer pose while Robot B moves from pre-handover into side-grasp contact.',
        'Transfer attachment reference frame cleanly from Robot A EE to Robot B EE.',
        'Retreat Robot A back to Ready while Robot B moves to destination drop.',
      ],
      engineeringInterpretation:
        'Discrete rigid ownership handover captures kinematic transfer cleanly; physical dual-arm closed-chain force sharing requires compliant torque control and is documented separately.',
      commonMistakes: [
        'Releasing Robot A before Robot B engages, or moving Robot B onto the exact same occupied top face.',
      ],
      practicalExample:
        'Step to Stage 5 & 6 in the 2-Rob sequence and watch Owner transition free -> robot-a -> robot-b -> free.',
      visualizer: 'ik',
      relatedExperimentId: 'exp-15',
      knowledgeCheck: {
        prompt: 'What preserves the object continuous world pose across an A -> B rigid handover?',
        options: [
          'Evaluating T_W^{obj} from Robot A right at transfer and setting T_{ee,B}^{obj} = (T_W^{ee,B})^{-1} T_W^{obj}',
          'Resetting object pose to [0,0,0]',
          'Deleting Robot A DH parameters',
          'Applying zero gravity',
        ],
        correctIndex: 0,
        explanation: 'Re-anchoring the relative offset to Robot B EE at the handover pose eliminates pose jumps.',
      },
    }),

    makeLesson('m8', 7, {
      title: 'Robot Kinematic Calibration Fundamentals',
      durationMin: 13,
      objectives: [
        'Identify physical sources of static FK error: joint zero offsets, base shifts, and tool offsets.',
        'Separate nominal CAD/DH specifications from calibrated effective parameters.',
      ],
      conceptExplanation:
        'Manufacturing tolerances, gearbox assembly backlash, encoder zeroing errors, and pedestal mounting shifts leave nominal DH models off by millimeters at the tool tip. Static calibration fits small parameter corrections φ to match measured poses across diverse configurations.',
      mathLatex: String.raw`p_{\text{actual}}(q) = p_{\text{FK}}\!\left(q + \Delta\theta,\; T_{\text{base}} + \Delta b,\; t_{\text{tool}} + \Delta t\right)`,
      variables: [
        { symbol: '\\Delta\\theta', meaning: 'Joint encoder zero-offset vector', unit: 'rad or m' },
        { symbol: '\\Delta b, \\Delta t', meaning: 'Base and tool frame translational offsets', unit: 'm' },
      ],
      derivationSteps: [
        'Command N distinct joint configurations spanning the workspace.',
        'Measure end-effector Cartesian coordinates (here synthetically seeded for classroom testing).',
        'Define pose residuals r_k = p_meas^{(k)} - p_FK(q^{(k)}, φ).',
      ],
      engineeringInterpretation:
        'Even 1.5° joint offset on a 0.85 m arm produces > 22 mm end-effector positioning error—unacceptable for tight assembly.',
      commonMistakes: [
        'Treating synthetic simulation calibration runs as physical laser-tracker hardware measurements.',
      ],
      practicalExample:
        'Run Calib tab on PUMA 560 with 0.5 mm synthetic noise and compare Initial vs Calibrated RMS error.',
      visualizer: 'dh',
      relatedExperimentId: 'exp-17',
      knowledgeCheck: {
        prompt: 'A 0.02 rad (~1.15 deg) shoulder encoder offset on a 0.5 m radial arm causes roughly how much tip position error?',
        options: [
          '~10 mm (L * Delta theta = 0.5 * 0.02 = 0.010 m)',
          '0.01 mm',
          '1.0 m',
          'Zero error whenever q = 0',
        ],
        correctIndex: 0,
        explanation: 'Arc-length displacement scales linearly as L · Δθ = 0.010 m = 10 mm.',
      },
    }),

    makeLesson('m8', 8, {
      title: 'Parameter Estimation & Identifiability',
      durationMin: 15,
      objectives: [
        'Formulate damped Levenberg-Marquardt nonlinear least squares over calibration residuals.',
        'Diagnose unidentifiable or collinear parameters from parameter Jacobian singular values.',
      ],
      conceptExplanation:
        'Because FK is nonlinear in joint offsets, solving Δφ requires iterative Gauss-Newton steps damped by λI. Equally vital is identifiability analysis: position-only measurements cannot observe pure spin about a final spherical flange unless a non-zero radial tool offset breaks symmetry.',
      mathLatex: String.raw`(J_\phi^T J_\phi + \lambda I)\,\Delta\phi = J_\phi^T r(\phi), \qquad \operatorname{rank}(J_\phi) \le p`,
      variables: [
        { symbol: 'J_\\phi', meaning: 'Numerical parameter sensitivity Jacobian ∂p_FK/∂φ', unit: 'm/rad or 1' },
        { symbol: '\\lambda', meaning: 'Levenberg-Marquardt Tikhonov damping factor', unit: 'scalar' },
      ],
      derivationSteps: [
        'Assemble parameter Jacobian J_φ by finite perturbations across all calibration poses.',
        'Inspect eigenvalues of J_φ^T J_φ to count well-conditioned identifiable directions.',
        'Iterate damped steps until residual change and step norm converge.',
      ],
      engineeringInterpretation:
        'Reporting parameter condition number and identifiability warnings prevents overclaiming recovery of unobservable parameters.',
      commonMistakes: [
        'Using pure undamped (J^T J)^{-1} when collinear base-offset and joint-1 axes make J^T J singular.',
      ],
      practicalExample:
        'Toggle Est. Tool Offset OFF vs ON in Calib tab and notice Identifiable Modes & κ(J_φ) diagnostics update.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-17',
      knowledgeCheck: {
        prompt: 'Why is a small positive damping term λI added to J_φ^T J_φ in Levenberg-Marquardt calibration?',
        options: [
          'To stabilize matrix inversion when certain calibration parameters are weakly observable or collinear',
          'To inject artificial measurement noise',
          'To convert radians to millimeters',
          'To double joint velocities',
        ],
        correctIndex: 0,
        explanation: 'Tikhonov damping keeps steps bounded even when J_φ^T J_φ is near-singular.',
      },
    }),

    makeLesson('m8', 9, {
      title: 'Cartesian Impedance Control Foundations',
      durationMin: 15,
      objectives: [
        'Formulate task-space virtual mass-spring-damper dynamics M_d ẍ + B_d ẋ + K_d(x - x_d) = F_ext.',
        'Tune virtual stiffness Kd and damping Bd relative to natural frequency and damping ratio.',
      ],
      conceptExplanation:
        'Position controllers fight stiff environments rigidly—even 2 mm error against a 10^5 N/m surface spikes to 200 N! Impedance control specifies the desired dynamic relationship between position deflection and contact force as a programmable virtual spring-damper.',
      mathLatex: String.raw`M_d \ddot{x} + B_d \dot{x} + K_d(x - x_d) = F_{\mathrm{ext}}, \qquad \zeta = \frac{B_d}{2\sqrt{K_d M_d}}`,
      variables: [
        { symbol: 'M_d, B_d, K_d', meaning: 'Desired virtual inertia, damping, and stiffness matrices', unit: 'kg, N·s/m, N/m' },
        { symbol: 'F_{\\mathrm{ext}}', meaning: 'External interaction contact force acting on end-effector', unit: 'N' },
      ],
      derivationSteps: [
        'Specify virtual desired rest equilibrium x_d behind or on target surface.',
        'Assign positive-definite diagonal Md, Bd, Kd parameters.',
        'Integrate x(t) under net force using fixed-timestep RK4 with stability validation ω_n·Δt.',
      ],
      engineeringInterpretation:
        'Low Kd enables gentle human collaboration and contour following; high Kd gives stiffer free-space positioning.',
      commonMistakes: [
        'Setting Kd very high while keeping Bd low and dt large, causing violent oscillation or solver instability.',
      ],
      practicalExample:
        'In Imped tab, lower Bd from 35 to 4 N·s/m and observe underdamped contact bounce in Position & Contact Force plots.',
      visualizer: 'jacobian',
      relatedExperimentId: 'exp-18',
      knowledgeCheck: {
        prompt: 'In M_d ẍ + B_d ẋ + K_d(x - x_d) = F_ext with zero motion (ẋ = ẍ = 0), what force is felt at steady contact equilibrium?',
        options: [
          'F_ext = K_d (x - x_d), proportional to virtual spring deflection and desired stiffness K_d',
          'F_ext = M_d / K_d',
          'F_ext = infinity',
          'F_ext is independent of K_d',
        ],
        correctIndex: 0,
        explanation: 'At equilibrium, velocity and acceleration vanish so force equals Kd times deflection.',
      },
    }),

    makeLesson('m8', 10, {
      title: 'Force Interaction & Jᵀ Torque Mapping',
      durationMin: 13,
      objectives: [
        'Model unilateral virtual wall contact forces via spring-damper surface penalty.',
        'Convert task-space interaction forces F into equivalent joint torques via τ = J_v(q)ᵀ F.',
      ],
      conceptExplanation:
        'By virtual work conservation (τᵀ δq = Fᵀ δx = Fᵀ J δq), static wrench equilibrium binds joint efforts strictly to task forces through the transpose of the geometric Jacobian—requiring NO Jacobian inversion even near singularities.',
      mathLatex: String.raw`F_{\text{wall}} = \max\!\big(0,\; K_{\text{env}}\delta - B_{\text{env}}\dot{x}_n\big), \qquad \tau = J_v(q)^T F`,
      variables: [
        { symbol: '\\delta', meaning: 'Unilateral surface penetration depth (> 0 only during contact)', unit: 'm' },
        { symbol: 'J_v(q)^T', meaning: 'Transpose of linear velocity Jacobian mapping N -> N·m (or N)', unit: 'm or 1' },
      ],
      derivationSteps: [
        'Evaluate signed gap relative to virtual wall plane.',
        'Compute compressive contact force only when penetrating (zero tensile pull on separation).',
        'Map net impedance command force F to joint efforts via τ = J_vᵀ F.',
      ],
      engineeringInterpretation:
        'Unlike J^{-1} velocity control, τ = Jᵀ F stays finite at every kinematic singularity because Jᵀ contains no division.',
      commonMistakes: [
        'Forgetting max(0, ...) unilateral clamping, causing the virtual wall to pull/glue the tool when retreating.',
      ],
      practicalExample:
        'Toggle Virtual Surface Wall ON vs OFF in Imped tab and inspect Normal Contact Force F_ext.',
      visualizer: 'jacobian',
      relatedExperimentId: 'exp-18',
      knowledgeCheck: {
        prompt: 'Why does static wrench mapping τ = J(q)ᵀ F never diverge numerically at a kinematic singularity?',
        options: [
          'It relies purely on matrix-vector multiplication by Jᵀ rather than inverting J',
          'Jᵀ becomes diagonal zero',
          'Impedance control sets M_d = 0',
          'All forces vanish at singularities',
        ],
        correctIndex: 0,
        explanation: 'Forward torque mapping τ = Jᵀ F involves zero matrix inversion.',
      },
    }),

    makeLesson('m8', 11, {
      title: 'Sensor Noise, Bias, Quantization & Delay',
      durationMin: 12,
      objectives: [
        'Model realistic synthetic encoder imperfections: bias, Gaussian noise, finite quantization, sample interval, and delay.',
        'Predict velocity differentiation noise amplification under finite-difference Δq / Δt.',
      ],
      conceptExplanation:
        'Real joint encoders output discrete ticks delayed by fieldbus cycles rather than smooth floating-point angles. Dividing noisy or quantized differences by small Δt (e.g. 1/200 Hz = 5 ms) amplifies position quantization/noise by 200× in raw velocity estimates!',
      mathLatex: String.raw`z_k = \operatorname{round}\!\left(\frac{\theta_{\text{true}}(t_{k-d}) + b + \eta_k}{\Delta_q}\right)\Delta_q, \qquad \sigma_{\dot{\theta},\text{diff}} \approx \frac{\sqrt{2}\,\sigma_\theta}{\Delta t}`,
      variables: [
        { symbol: 'b', meaning: 'Constant encoder zero bias', unit: 'rad' },
        { symbol: '\\Delta_q', meaning: 'Encoder discrete quantization step', unit: 'rad/tick' },
      ],
      derivationSteps: [
        'Add bias and seeded Gaussian noise η_k ~ N(0, σ²) to true ground-truth angle.',
        'Apply discrete tick rounding and integer sample delay d.',
        'Compare measured error RMS against raw finite-difference velocity RMS.',
      ],
      engineeringInterpretation:
        'Raw finite-differenced velocity cannot feed high-gain derivative Kd terms cleanly without triggering severe motor chatter and heat.',
      commonMistakes: [
        'Increasing sampling rate to 1000 Hz with naive finite difference on low-resolution encoders, making raw velocity noise 10× worse.',
      ],
      practicalExample:
        'In Sens tab, change Rate from 100 Hz to 400 Hz with Noise σ = 0.012 and watch Raw Diff Vel RMS spike while Kalman stays smooth.',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-19',
      knowledgeCheck: {
        prompt: 'If position measurement noise has standard deviation σ_θ and Δt shrinks by half (2× higher rate), raw finite-difference velocity noise does what?',
        options: [
          'Doubles (scales proportionally to 1/Δt)',
          'Drops to zero',
          'Stays strictly constant',
          'Divides by 4',
        ],
        correctIndex: 0,
        explanation: 'Differentiating uncorrelated noise divides Δq error by Δt, amplifying high-frequency noise by f_s.',
      },
    }),

    makeLesson('m8', 12, {
      title: 'State Estimation & Constant-Velocity Kalman Filtering',
      durationMin: 15,
      objectives: [
        'Compare Moving-Average FIR, 1st-Order LPF, and 2-state Constant-Velocity Kalman Filters.',
        'Analyze the fundamental noise-reduction vs phase-delay tradeoff.',
      ],
      conceptExplanation:
        'A Moving Average or aggressive Low-Pass Filter smooths velocity noise at the cost of sluggish group delay that destabilizes closed-loop phase margin. A discrete linear Kalman Filter fuses a physical kinematic state model (x=[θ, θ̇]ᵀ) with noisy measurements to estimate smooth velocity with lower lag.',
      mathLatex: String.raw`\hat{x}_{k|k-1} = \begin{bmatrix}1 & \Delta t \\ 0 & 1\end{bmatrix} \hat{x}_{k-1|k-1}, \qquad K_k = P_{k|k-1} H^T (H P_{k|k-1} H^T + R)^{-1}`,
      variables: [
        { symbol: '\\hat{x}', meaning: 'Estimated joint state [angle, angular velocity]^T', unit: '[rad, rad/s]' },
        { symbol: 'K_k', meaning: 'Optimal time-varying Kalman innovation gain', unit: 'vector' },
      ],
      derivationSteps: [
        'Predict next position and velocity using constant-velocity transition F and process covariance Q.',
        'Compute measurement innovation z_k - H x_pred and scalar variance S = P_00 + R.',
        'Update state and covariance optimally; observe improved RMS velocity accuracy.',
      ],
      engineeringInterpretation:
        'Always verify explicit transition F, observation H, Q, and R assumptions when applying Kalman filtering; excessive process uncertainty loses smoothing, while too little Q lags behind rapid reversals.',
      commonMistakes: [
        'Ignoring filter phase lag (estimatedLagMs) when embedding low-pass filters inside fast PID loops.',
      ],
      practicalExample:
        'Adjust MA Win vs LPF Alpha in Sens tab and inspect Estimated Filter Lag (ms) vs Kalman Vel RMS.',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-19',
      knowledgeCheck: {
        prompt: 'What state vector is tracked by the Constant-Velocity Kalman Filter implemented in Sensors Lab?',
        options: [
          'x = [θ, θ̇]^T updated via transition F = [[1, Δt], [0, 1]] and encoder measurement H = [1, 0]',
          'x = [τ_1 .. τ_6] without velocity',
          'A 12-link CAD inertia tensor',
          'Direct Matrix quaternion only',
        ],
        correctIndex: 0,
        explanation: 'Position + velocity forms the minimal 2nd-order kinematic state observable from position encoder measurements.',
      },
    }),

    makeLesson('m8', 13, {
      title: 'RRT Sampling-Based Motion Planning',
      durationMin: 15,
      objectives: [
        'Implement Rapidly-exploring Random Trees (RRT) in n-DOF joint configuration space.',
        'Validate collision-free edges and shortcut path smoothing safely.',
      ],
      conceptExplanation:
        'When environment obstacles block straight-line joint or Cartesian chords, analytical interpolation fails. RRT grows a tree from Start inside free C-space by sampling random configurations (with goal bias), extending nearest nodes toward samples, and validating every edge against Collision Lab geometry.',
      mathLatex: String.raw`q_{\text{new}} = q_{\text{near}} + \min\!\left(\delta_{\text{step}}, \|q_{\text{rand}} - q_{\text{near}}\|\right) \frac{q_{\text{rand}} - q_{\text{near}}}{\|q_{\text{rand}} - q_{\text{near}}\|}`,
      variables: [
        { symbol: '\\delta_{\\text{step}}', meaning: 'Maximum joint-space steer extension step', unit: 'rad / m norm' },
      ],
      derivationSteps: [
        'Verify collision-free Start and Goal within DH joint limits.',
        'With probability goalBias sample Goal; otherwise sample uniformly in C-space bounds.',
        'Extend nearest tree node along bounded step, subdivide edge for collision checks, and smooth via validated shortcuts.',
      ],
      engineeringInterpretation:
        'RRT finds feasible obstacle-avoiding paths efficiently in high DOF but produces jagged raw trees that require shortcut smoothing—without claiming global shortest optimality.',
      commonMistakes: [
        'Applying shortcut smoothing without re-checking every intermediate subdivided configuration along the new chord.',
      ],
      practicalExample:
        'Place a sphere obstacle between Start and Goal in Collision tab, then run RRT in the RRT tab to watch 3D explored tree branches navigate around it.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-13',
      knowledgeCheck: {
        prompt: 'If RRT exhausts its iteration budget without connecting Goal (e.g., obstacle completely surrounds Goal), how must the planner behave?',
        options: [
          'Report failure honestly (success = false) with nodes explored and never claim a valid path',
          'Return the nearest failing node as a valid solution',
          'Disable collision checking automatically',
          'Skip Start-to-Goal obstacle checks',
        ],
        correctIndex: 0,
        explanation: 'Probabilistic planners must strictly reject unconnected runs rather than reporting partial invalid paths as complete.',
      },
    }),

    makeLesson('m8', 14, {
      title: 'Probabilistic Roadmaps (PRM) & Graph Search',
      durationMin: 14,
      objectives: [
        'Construct multi-query collision-free C-space roadmaps via k-NN edge validation and Dijkstra search.',
        'Compare single-query RRT exploration vs graph-based PRM connectivity and limitations.',
      ],
      conceptExplanation:
        'PRM pre-samples N collision-free configurations throughout C-space, connects each node to its k nearest collision-free neighbors, and runs Dijkstra shortest-path search between Start and Goal. Seeded sampling keeps experiments deterministic for classroom comparison.',
      mathLatex: String.raw`G = (V_{\text{free}}, E_{\text{free}}), \qquad \min_{p \in G} \sum_{(u,v) \in p} \|q_u - q_v\|_2`,
      variables: [
        { symbol: 'V_{\\text{free}}', meaning: 'Collision-free joint configuration nodes within bounds', unit: 'configurations' },
        { symbol: 'k', meaning: 'Nearest-neighbor connection degree in roadmap construction', unit: 'count' },
      ],
      derivationSteps: [
        'Filter random joint samples keeping only collision-free configurations.',
        'Connect k nearest neighbors whose subdivided edge is collision-free.',
        'Query Start -> Goal via Dijkstra and optionally shortcut-smooth with full re-validation.',
      ],
      engineeringInterpretation:
        'Increasing PRM samples or k improves narrow-passage connectivity at higher quadratic collision-check cost; finite samples are never guaranteed globally optimal.',
      commonMistakes: [
        'Setting max samples too low (< 15) in narrow passages and mistaking disconnected graphs for algorithmic bugs.',
      ],
      practicalExample:
        'Switch to PRM in the RRT tab, vary Roadmap Samples, and inspect Collision Checks vs Final Path Length.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-13',
      knowledgeCheck: {
        prompt: 'Which graph algorithm reconstructs the shortest roadmap sequence between Start and Goal in our PRM implementation?',
        options: [
          'Dijkstra weighted shortest-path search over Euclidean joint-space edge lengths',
          'Random walk without weights',
          'Inverse RNEA dynamics',
          'Quaternion SLERP',
        ],
        correctIndex: 0,
        explanation: 'Dijkstra minimizes summed Euclidean joint-space lengths across validated collision-free roadmap edges.',
      },
    }),
  ],
};
