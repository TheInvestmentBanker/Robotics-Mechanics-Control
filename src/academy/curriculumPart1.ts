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

export const MODULES_1_TO_3: LearningModule[] = [
  {
    id: 'm1',
    order: 1,
    title: 'Foundations of Robotics',
    subtitle: 'Mechanisms, degrees of freedom, coordinate frames & SE(3) rigid transforms',
    lessons: [
      makeLesson('m1', 1, {
        title: 'Introduction to Robotics',
        durationMin: 10,
        objectives: [
          'Define a serial robotic manipulator as an open kinematic chain of rigid links and actuated joints.',
          'Distinguish kinematics, differential kinematics, dynamics, and closed-loop control.',
        ],
        conceptExplanation:
          'A serial manipulator is a sequence of rigid bodies (links) connected by single-DOF joints (revolute R or prismatic P) from a fixed base Frame {0} to an end-effector Frame {n}. Robotics Mechanics studies how joint motions map to end-effector pose, velocity, and required actuator forces/torques.',
        mathLatex: String.raw`\text{Joint Space } q \in \mathbb{R}^n \xrightarrow{\text{FK}} T_0^n(q) \in SE(3) \xrightarrow{\text{Jacobian}} \mathcal{V} = J(q)\dot{q} \xrightarrow{\text{RNEA}} \tau`,
        variables: [
          { symbol: 'q', meaning: 'Vector of generalized joint coordinates', unit: 'rad (R) or m (P)' },
          { symbol: 'T_0^n', meaning: 'End-effector pose relative to base frame {0}', unit: 'm, dimensionless' },
          { symbol: 'J(q)', meaning: 'Geometric Jacobian mapping joint rates to spatial twist', unit: 'm/rad, 1' },
          { symbol: '\\tau', meaning: 'Generalized actuator torque or force vector', unit: 'N·m (R) or N (P)' },
        ],
        derivationSteps: [
          'Model each link i as a rigid body carrying a local orthonormal coordinate frame {i}.',
          'Compose relative joint transforms A_i(q_i) along the serial chain to obtain T_0^n(q).',
          'Differentiate pose with respect to time to form the geometric Jacobian J(q).',
          'Apply Newton-Euler or Lagrangian mechanics to relate acceleration and gravity to actuator effort tau.',
        ],
        engineeringInterpretation:
          'Separating geometry (kinematics) from inertia and forces (dynamics) lets engineers validate reachability and singularities before sizing motors and tuning controllers.',
        commonMistakes: [
          'Confusing joint-space dimension n with task-space dimension (6 in 3D SE(3)).',
          'Treating a visual CAD offset as a kinematic link length without updating the DH table.',
        ],
        practicalExample:
          'In pick-and-place assembly, a 4-DOF SCARA moves rapidly in XY using two vertical revolute joints, drops a vertical quill (P), and aligns part yaw (R).',
        visualizer: 'transforms',
        relatedExperimentId: 'exp-1',
        knowledgeCheck: {
          prompt: 'Which sequence correctly maps joint coordinates q through kinematics to required actuator effort?',
          options: [
            'q -> Forward Kinematics -> Jacobian -> Inverse Dynamics',
            'q -> Inverse Dynamics -> Forward Kinematics -> Jacobian',
            'Jacobian -> q -> Inverse Kinematics -> Forward Kinematics',
            'Workspace -> PID -> Forward Kinematics -> q',
          ],
          correctIndex: 0,
          explanation: 'FK determines link poses T_0^i(q), differential kinematics maps velocities via J(q), and inverse dynamics computes actuator effort tau.',
        },
      }),
      makeLesson('m1', 2, {
        title: 'Robot Configurations & Classifications',
        durationMin: 12,
        objectives: [
          'Classify manipulators by kinematic joint topology (Cartesian, Cylindrical, Spherical, SCARA, Articulated 6R).',
          'Match workspace geometry to typical industrial tasks.',
        ],
        conceptExplanation:
          'Serial manipulators are classified by their first three positioning joints: Planar 2R (R-R), Cylindrical (R-P-P), Spherical/Polar (R-R-P), SCARA (R-R-P-R), and Articulated Anthropomorphic 6R (such as the Unimation PUMA 560 with a 3-axis spherical wrist).',
        mathLatex: String.raw`\text{Planar 2R: } R\text{-}R \quad|\quad \text{Cylindrical: } R\text{-}P\text{-}P \quad|\quad \text{Spherical: } R\text{-}R\text{-}P \quad|\quad \text{SCARA: } R\text{-}R\text{-}P\text{-}R \quad|\quad \text{PUMA: } 6R`,
        variables: [
          { symbol: 'R', meaning: 'Revolute joint rotating about local z_{i-1} axis', unit: 'rad' },
          { symbol: 'P', meaning: 'Prismatic joint translating along local z_{i-1} axis', unit: 'm' },
        ],
        derivationSteps: [
          'Identify each joint type (R or P) from base {0} to wrist/tool {n}.',
          'Inspect relative z_{i-1} axis orientations (parallel vs intersecting vs orthogonal).',
          'Infer natural coordinate system: cylindrical (theta, z, r), spherical (theta1, theta2, r), or articulated.',
        ],
        engineeringInterpretation:
          'SCARA offers high vertical stiffness and horizontal compliance for PCB insertion; a 6R articulated arm maximizes dexterity in cluttered 3D cells.',
        commonMistakes: [
          'Assuming a 4-DOF SCARA can achieve arbitrary 3D roll and pitch.',
          'Ignoring shoulder/radial dead zones created by non-zero link offsets (e.g., RRP d_2 or PUMA d_3).',
        ],
        practicalExample:
          'The PUMA 560 pairs a 3R anthropomorphic arm with a 3R intersecting spherical wrist (d_5 = d_6 = 0) so position and orientation decouple analytically.',
        visualizer: 'dh',
        relatedExperimentId: 'exp-1',
        knowledgeCheck: {
          prompt: 'What is the joint sequence of a standard 4-axis SCARA robot from base to tool?',
          options: ['R-P-P-R', 'R-R-P-R', 'P-R-R-R', 'R-R-R-P'],
          correctIndex: 1,
          explanation: 'SCARA consists of two parallel vertical revolute joints (R-R), a vertical prismatic quill (P), and a tool roll revolute joint (R).',
        },
      }),
      makeLesson('m1', 3, {
        title: 'Degrees of Freedom (DOF)',
        durationMin: 10,
        objectives: [
          'Calculate spatial mobility using Gruebler-Kutzbach for open chains.',
          'Compare actuator DOF against the 6-DOF SE(3) task space.',
        ],
        conceptExplanation:
          'Each 1-DOF revolute or prismatic joint adds one independent generalized coordinate. An open serial chain of n single-DOF joints has n DOF. Full arbitrary 3D position (3) and orientation (3) requires at least 6 DOF.',
        mathLatex: String.raw`\text{DOF}_{\text{open}} = \sum_{i=1}^{n} f_i = n, \qquad \dim(SE(3)) = 6`,
        variables: [
          { symbol: 'n', meaning: 'Number of 1-DOF actuated joints in the serial chain', unit: 'dimensionless' },
          { symbol: 'f_i', meaning: 'Degrees of freedom permitted by joint i (1 for R or P)', unit: 'dimensionless' },
        ],
        derivationSteps: [
          'Start with m(N - 1 - g) + sum(f_i) where m = 6 in 3D spatial space.',
          'For an open chain of N = n + 1 bodies and g = n joints: 6(n + 1 - 1 - n) + n = n.',
          'Compare n against task constraints (e.g., 2 for planar XY, 4 for SCARA XYZ+yaw, 6 for spatial SE(3)).',
        ],
        engineeringInterpretation:
          'Robots with n < 6 are under-actuated relative to SE(3) and can only reach a lower-dimensional submanifold of poses; robots with n > 6 are kinematically redundant.',
        commonMistakes: [
          'Expecting a 3-DOF RRP or RPP manipulator to match arbitrary end-effector orientations independently of position.',
        ],
        practicalExample:
          'A Planar 2R manipulator has n = 2 DOF, so prescribing (x, y) completely determines its discrete elbow branches without free orientation control.',
        visualizer: 'ik',
        relatedExperimentId: 'exp-3',
        knowledgeCheck: {
          prompt: 'How many independent DOF are required to achieve an arbitrary 3D position AND arbitrary 3D orientation in SE(3)?',
          options: ['3 DOF', '4 DOF', '5 DOF', '6 DOF'],
          correctIndex: 3,
          explanation: 'SE(3) has 3 translational DOF and 3 rotational DOF, requiring at least 6 independent joints.',
        },
      }),
      makeLesson('m1', 4, {
        title: 'Coordinate Frames & Right-Hand Rule',
        durationMin: 10,
        objectives: [
          'Express points and unit basis vectors in right-handed orthonormal frames.',
          'Distinguish world/base frame {0} from local link frames {i}.',
        ],
        conceptExplanation:
          'A 3D coordinate frame {A} consists of an origin o_A and three mutually orthogonal unit vectors (x_A, y_A, z_A) obeying x_A x y_A = z_A. All robotics calculations express vectors explicitly relative to a named reference frame.',
        mathLatex: String.raw`\hat{x}_A \times \hat{y}_A = \hat{z}_A, \qquad {}^A p = \begin{bmatrix} p_x & p_y & p_z \end{bmatrix}^T \in \mathbb{R}^3`,
        variables: [
          { symbol: '\\hat{x}_A,\\hat{y}_A,\\hat{z}_A', meaning: 'Orthonormal unit basis vectors of frame {A}', unit: 'dimensionless' },
          { symbol: '{}^A p', meaning: 'Coordinates of point p expressed in frame {A}', unit: 'm' },
        ],
        derivationSteps: [
          'Verify unit length: ||x|| = ||y|| = ||z|| = 1.',
          'Verify orthogonality: x.y = y.z = z.x = 0.',
          'Verify right-handedness: det([x y z]) = +1 (not -1, which would be left-handed).',
        ],
        engineeringInterpretation:
          'Three.js renders in a Y-up world, whereas Standard DH uses Z-up in Frame {0}; our viewport applies a fixed rigid bridge Rot_x(-90 deg) to keep mathematics and graphics aligned.',
        commonMistakes: [
          'Adding vectors expressed in two different frames without rotating them into a common frame first.',
        ],
        practicalExample:
          'In Robotics Lab, Red = X, Green = Y, Blue = Z across all rendered coordinate triads.',
        visualizer: 'transforms',
        relatedExperimentId: 'exp-1',
        knowledgeCheck: {
          prompt: 'In a right-handed frame, what is the determinant of the 3x3 matrix [x_hat  y_hat  z_hat] formed by its orthonormal basis columns?',
          options: ['0', '-1', '+1', 'Depends on origin'],
          correctIndex: 2,
          explanation: 'Orthonormal columns give det = +/-1; right-handedness uniquely requires det = +1.',
        },
      }),
      makeLesson('m1', 5, {
        title: 'Position & Orientation (SO(3))',
        durationMin: 12,
        objectives: [
          'Represent 3D orientation with a 3x3 rotation matrix R in SO(3).',
          'Convert between Roll-Pitch-Yaw (ZYX Euler angles) and rotation matrices, including gimbal lock awareness.',
        ],
        conceptExplanation:
          'The Special Orthogonal group SO(3) is the set of 3x3 real matrices R satisfying R^T R = I and det(R) = +1. Columns of R are the body frame basis vectors expressed in the parent frame. ZYX Roll-Pitch-Yaw composes R = R_z(yaw) R_y(pitch) R_x(roll).',
        mathLatex: String.raw`SO(3) = \{ R \in \mathbb{R}^{3\times 3} \mid R^T R = I_3,\; \det(R) = +1 \}, \quad R = R_z(\psi) R_y(\theta) R_x(\phi)`,
        variables: [
          { symbol: 'R', meaning: '3x3 proper orthogonal rotation matrix', unit: 'dimensionless' },
          { symbol: '\\phi, \\theta, \\psi', meaning: 'Roll (X), Pitch (Y), Yaw (Z) angles', unit: 'rad' },
        ],
        derivationSteps: [
          'Project body axes (x_B, y_B, z_B) onto world axes (x_A, y_A, z_A) to form columns of R_A^B.',
          'Observe that orthogonality guarantees R^{-1} = R^T.',
          'Note gimbal lock at pitch = +/-90 deg where roll and yaw axes become collinear.',
        ],
        engineeringInterpretation:
          'Direct Matrix Mode validates ||R^T R - I||_F and det(R) so sheared or reflected matrices are flagged immediately rather than silently treated as rigid rotations.',
        commonMistakes: [
          'Assuming matrix multiplication of rotations is commutative (R_x R_z != R_z R_x).',
          'Ignoring the sign change at pitch = +pi/2 vs -pi/2 when extracting RPY angles at gimbal lock.',
        ],
        practicalExample:
          'Using Project SE(3) in Direct Matrix Mode computes the nearest proper rotation via polar decomposition.',
        visualizer: 'transforms',
        relatedExperimentId: 'exp-2',
        knowledgeCheck: {
          prompt: 'If det(R) = -1 while R^T R = I_3, what does R represent?',
          options: [
            'A valid rigid rotation',
            'An improper rotation (reflection)',
            'Pure translation',
            'Zero scale',
          ],
          correctIndex: 1,
          explanation: 'det(R) = -1 reverses handedness (a mirror reflection) and is outside SO(3).',
        },
      }),
      makeLesson('m1', 6, {
        title: 'Homogeneous Transformation Matrices (SE(3))',
        durationMin: 12,
        objectives: [
          'Combine 3D rotation R and translation p into a 4x4 matrix T in SE(3).',
          'Invert rigid transforms analytically using T^{-1} without 4x4 Gaussian elimination.',
        ],
        conceptExplanation:
          'A homogeneous transformation matrix T in SE(3) embeds R in SO(3) and p in R^3 into a single 4x4 linear operator with bottom row [0, 0, 0, 1], allowing rotations and translations to compose by standard matrix multiplication.',
        mathLatex: String.raw`T = \begin{bmatrix} R & p \\ 0_{1\times 3} & 1 \end{bmatrix} \in SE(3), \qquad T^{-1} = \begin{bmatrix} R^T & -R^T p \\ 0_{1\times 3} & 1 \end{bmatrix}`,
        variables: [
          { symbol: 'T', meaning: '4x4 homogeneous rigid transformation matrix', unit: 'm, dimensionless' },
          { symbol: 'p', meaning: 'Origin position vector [p_x, p_y, p_z]^T', unit: 'm' },
        ],
        derivationSteps: [
          'Represent point p in homogeneous coordinates as p_tilde = [p_x, p_y, p_z, 1]^T.',
          'Multiply T * p_tilde = [R p + p_0; 1].',
          'Verify T * T^{-1} = I_4 by block multiplication using R R^T = I_3.',
        ],
        engineeringInterpretation:
          'Pre-multiplying by T applies a transform in the global fixed frame; post-multiplying applies a transform in the current local body frame.',
        commonMistakes: [
          'Replacing the bottom row [0, 0, 0, 1] with non-zero perspective or scaling values and treating T as rigid.',
          'Inverting T by simply negating p without multiplying by -R^T.',
        ],
        practicalExample:
          'Click T^-1 in the Transformation Matrix Inspector to compare rigid analytical inverse vs general 4x4 Gauss-Jordan inverse.',
        visualizer: 'transforms',
        relatedExperimentId: 'exp-2',
        knowledgeCheck: {
          prompt: 'What is the translation block of the inverse rigid transformation T^{-1}?',
          options: ['-p', 'R p', '-R^T p', 'R^T p'],
          correctIndex: 2,
          explanation: 'Block multiplication of [R p; 0 1] with [R^T  -R^T p; 0 1] yields [I  -R R^T p + p; 0 1] = I_4.',
        },
      }),
    ],
  },

  {
    id: 'm2',
    order: 2,
    title: 'Robot Kinematics',
    subtitle: 'Standard Denavit-Hartenberg forward kinematics, analytical/DLS IK & workspace',
    lessons: [
      makeLesson('m2', 1, {
        title: 'Forward Kinematics',
        durationMin: 12,
        objectives: [
          'Compute end-effector pose T_0^n(q) from joint coordinates q.',
          'Interpret intermediate cumulative transforms T_0^i.',
        ],
        conceptExplanation:
          'Forward kinematics (FK) computes the position and orientation of every link frame and the end-effector uniquely from joint values q by multiplying consecutive link transformation matrices from base {0} to tool {n}.',
        mathLatex: String.raw`T_0^n(q) = \prod_{i=1}^{n} A_i(q_i) = A_1(q_1)\,A_2(q_2)\cdots A_n(q_n)`,
        variables: [
          { symbol: 'A_i(q_i)', meaning: 'Homogeneous transform from frame {i-1} to frame {i}', unit: 'm, dimensionless' },
          { symbol: 'T_0^n(q)', meaning: 'End-effector pose in base frame {0}', unit: 'm, dimensionless' },
        ],
        derivationSteps: [
          'Start with T_0^0 = I_4.',
          'For i = 1..n, evaluate A_i from effective joint parameter (theta_i for R, d_i for P).',
          'Update T_0^i = T_0^{i-1} A_i and extract origin o_i and joint axis z_i.',
        ],
        engineeringInterpretation:
          'FK always has a unique closed-form solution for serial manipulators, serving both for 3D rendering and for verifying IK candidates.',
        commonMistakes: [
          'Multiplying A_i matrices in reverse order (A_n ... A_1), which applies transforms in global rather than local frame order.',
        ],
        practicalExample:
          'On Planar 2R with a_1 = 0.48 m, a_2 = 0.36 m, q_1 = 32 deg, q_2 = 48 deg, FK yields (0.4696, 0.6089, 0) m.',
        visualizer: 'dh',
        relatedExperimentId: 'exp-1',
        knowledgeCheck: {
          prompt: 'How many valid end-effector poses does Forward Kinematics produce for a given serial joint vector q?',
          options: ['Zero', 'Exactly one unique pose', 'Two (elbow up/down)', 'Up to eight'],
          correctIndex: 1,
          explanation: 'FK is a single-valued function of q: each joint configuration yields one unique T_0^n(q).',
        },
      }),
      makeLesson('m2', 2, {
        title: 'Denavit-Hartenberg Convention',
        durationMin: 12,
        objectives: [
          'Distinguish Standard DH (SDH) from Modified DH (MDH).',
          'Apply the SDH frame-placement rules along common normals.',
        ],
        conceptExplanation:
          'Standard DH assigns Frame {i} at the distal end of Link i: z_{i-1} lies along Joint i axis, x_i lies along the common normal from z_{i-1} to z_i (pointing away from z_{i-1}), and y_i completes the right-handed frame.',
        mathLatex: String.raw`\text{SDH: } A_i = R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i)`,
        variables: [
          { symbol: '\\theta_i', meaning: 'Joint/link angle about z_{i-1} from x_{i-1} to x_i', unit: 'rad' },
          { symbol: 'd_i', meaning: 'Offset along z_{i-1} from o_{i-1} to intersection with x_i', unit: 'm' },
          { symbol: 'a_i', meaning: 'Link length along x_i between z_{i-1} and z_i', unit: 'm' },
          { symbol: '\\alpha_i', meaning: 'Link twist about x_i from z_{i-1} to z_i', unit: 'rad' },
        ],
        derivationSteps: [
          'Align x_{i-1} with x_i by rotating about z_{i-1} by theta_i.',
          'Translate along z_{i-1} by d_i to reach the common normal line x_i.',
          'Translate along x_i by link length a_i to reach origin o_i.',
          'Rotate about x_i by twist alpha_i to align z_{i-1} with z_i.',
        ],
        engineeringInterpretation:
          'Never mix Standard DH and Craig Modified DH parameters in the same chain—the order of (a, alpha) vs (d, theta) swaps link indices.',
        commonMistakes: [
          'Using Craig Modified DH parameters inside a Standard DH solver.',
          'Putting degrees directly into Math.sin/cos without converting to radians.',
        ],
        practicalExample:
          'Robotics Lab uses Standard DH uniformly across Planar 2R, RRP, RPP, SCARA, and Corke/Paul PUMA 560.',
        visualizer: 'dh',
        relatedExperimentId: 'exp-2',
        knowledgeCheck: {
          prompt: 'In Standard DH, which axis does joint i actuate about or along?',
          options: ['x_i', 'y_i', 'z_{i-1}', 'z_i'],
          correctIndex: 2,
          explanation: 'In Standard DH, Joint i rotates (theta_i) or translates (d_i) relative to the preceding axis z_{i-1}.',
        },
      }),
      makeLesson('m2', 3, {
        title: 'Standard DH Parameters',
        durationMin: 10,
        objectives: [
          'Identify which DH parameter is the joint variable for R vs P joints.',
          'Incorporate constant offsets theta_offset and d_offset cleanly.',
        ],
        conceptExplanation:
          'For a revolute joint, q_i adds to theta_offset while (d, a, alpha) remain constant. For a prismatic joint, q_i adds to d_offset while (theta_offset, a, alpha) remain constant.',
        mathLatex: String.raw`\text{Revolute: }\theta_i = q_i + \theta_{0,i},\qquad \text{Prismatic: } d_i = q_i + d_{0,i}`,
        variables: [
          { symbol: '\\theta_{0,i}', meaning: 'Fixed angular offset on joint i', unit: 'rad' },
          { symbol: 'd_{0,i}', meaning: 'Fixed axial offset on joint i', unit: 'm' },
        ],
        derivationSteps: [
          'Inspect jointType for row i.',
          'Substitute q_i into theta or d using effectiveDHValues().',
          'Enforce mechanical joint limits q_min <= q_i <= q_max.',
        ],
        engineeringInterpretation:
          'Zero-angle home offsets allow mechanical zero calibration to differ from kinematic DH zero without changing link geometry.',
        commonMistakes: [
          'Editing d on a revolute joint expecting prismatic motion, when d is actually a fixed shoulder/link offset.',
        ],
        practicalExample:
          'In PUMA 560, d_3 = 0.15005 m is a fixed shoulder lateral offset on revolute Joint 3.',
        visualizer: 'dh',
        relatedExperimentId: 'exp-2',
        knowledgeCheck: {
          prompt: 'For a prismatic joint in Standard DH, which parameter varies with the joint coordinate q_i?',
          options: ['a_i', 'alpha_i', 'd_i', 'theta_i'],
          correctIndex: 2,
          explanation: 'A prismatic joint translates along z_{i-1}, changing the link offset d_i = q_i + d_{0,i}.',
        },
      }),
      makeLesson('m2', 4, {
        title: 'Transformation Matrix Derivation',
        durationMin: 12,
        objectives: [
          'Expand the four elementary SDH transforms into the closed-form 4x4 A_i matrix.',
          'Verify elementary factor multiplication equals closed-form A_i.',
        ],
        conceptExplanation:
          'Multiplying Rot_z(theta) * Trans_z(d) * Trans_x(a) * Rot_x(alpha) yields the canonical 4x4 Standard DH matrix used in dhMatrix() and verified in the unit test suite.',
        mathLatex: String.raw`A_i = \begin{bmatrix} c\theta_i & -s\theta_i c\alpha_i & s\theta_i s\alpha_i & a_i c\theta_i \\ s\theta_i & c\theta_i c\alpha_i & -c\theta_i s\alpha_i & a_i s\theta_i \\ 0 & s\alpha_i & c\alpha_i & d_i \\ 0 & 0 & 0 & 1 \end{bmatrix}`,
        variables: [
          { symbol: 'c\\theta_i, s\\theta_i', meaning: 'cos(theta_i) and sin(theta_i)', unit: 'dimensionless' },
          { symbol: 'c\\alpha_i, s\\alpha_i', meaning: 'cos(alpha_i) and sin(alpha_i)', unit: 'dimensionless' },
        ],
        derivationSteps: [
          'Multiply Rot_z(theta) * Trans_z(d) (screw along z).',
          'Multiply Trans_x(a) * Rot_x(alpha) (screw along x).',
          'Take the matrix product of both 4x4 blocks to obtain A_i.',
        ],
        engineeringInterpretation:
          'Notice the 4th column [a cos(theta), a sin(theta), d, 1]^T depends only on (theta, d, a), independent of twist alpha.',
        commonMistakes: [
          'Flipping signs of +/- sin(alpha) in column 3 of A_i.',
        ],
        practicalExample:
          'Open Matrix Calculation in the Workbench Inspector to inspect the 4 elementary factors for any link.',
        visualizer: 'dh',
        relatedExperimentId: 'exp-2',
        knowledgeCheck: {
          prompt: 'In the Standard DH matrix A_i, what is the z-coordinate (row 3, col 4) of origin {i} relative to {i-1}?',
          options: ['a_i sin(alpha_i)', 'd_i', 'd_i cos(alpha_i)', '0'],
          correctIndex: 1,
          explanation: 'Translating d_i along z_{i-1} occurs before Rot_x(alpha_i), so row 3 col 4 of A_i is simply d_i.',
        },
      }),
      makeLesson('m2', 5, {
        title: 'Inverse Kinematics Problem',
        durationMin: 12,
        objectives: [
          'Define the Inverse Kinematics (IK) problem and its non-uniqueness.',
          'Understand wrist-center kinematic decoupling for 6-DOF arms.',
        ],
        conceptExplanation:
          'Inverse kinematics finds joint configurations q such that FK(q) equals a desired target pose T_d. Unlike FK, IK is nonlinear, may have multiple solutions, no solution (unreachable), or infinitely many solutions (singularities/redundancy).',
        mathLatex: String.raw`\text{Find } q \in [q_{\min}, q_{\max}] \quad \text{s.t.} \quad T_0^n(q) = T_{\text{target}}`,
        variables: [
          { symbol: 'T_{\\text{target}}', meaning: 'Desired end-effector pose (position + orientation)', unit: 'm, dimensionless' },
          { symbol: 'p_w', meaning: 'Wrist center: p_target - d_6 R_target e_3', unit: 'm' },
        ],
        derivationSteps: [
          'Compute wrist center p_w = p_target - d_6 R_target e_3 for spherical-wrist 6R arms.',
          'Solve joints 1-3 for wrist center position p_w.',
          'Compute R_0^3(q_1,q_2,q_3), then solve R_3^6 = (R_0^3)^T R_target for wrist joints 4-6.',
        ],
        engineeringInterpretation:
          'Always verify every IK candidate by re-evaluating FK(q) and checking joint limits and SO(3) geodesic error.',
        commonMistakes: [
          'Accepting a clamped joint vector without checking whether clamping moved the end-effector off target.',
        ],
        practicalExample:
          'In IK Lab, every solution displays its FK verification residual in mm and degrees.',
        visualizer: 'ik',
        relatedExperimentId: 'exp-3',
        knowledgeCheck: {
          prompt: 'For a 6R manipulator with a spherical wrist (axes 4, 5, 6 intersecting at a point), how does kinematic decoupling simplify IK?',
          options: [
            'It eliminates the need for trigonometry',
            'It separates 3-DOF wrist-center positioning (J1-J3) from 3-DOF orientation (J4-J6)',
            'It guarantees a single unique solution',
            'It forces J5 = 0',
          ],
          correctIndex: 1,
          explanation: 'Because J4-J6 do not translate the wrist center, J1-J3 position p_w and J4-J6 orient R_3^6.',
        },
      }),
      makeLesson('m2', 6, {
        title: 'Analytical vs Numerical IK',
        durationMin: 12,
        objectives: [
          'Compare closed-form analytical IK with iterative Damped Least Squares (DLS).',
          'Understand damping lambda near singularities.',
        ],
        conceptExplanation:
          'Analytical IK yields exact, fast, multi-branch solutions for specific geometries (Planar 2R, SCARA, PUMA 560). Numerical DLS (Levenberg-Marquardt) works for arbitrary DH tables by iteratively updating dq = J^T (J J^T + lambda^2 I)^{-1} e.',
        mathLatex: String.raw`\Delta q = J^T \left( J J^T + \lambda^2 I \right)^{-1} e, \qquad e = \begin{bmatrix} p_d - p(q) \\ e_o(R(q), R_d) \end{bmatrix}`,
        variables: [
          { symbol: '\\lambda', meaning: 'Damping factor preventing blow-up near singularities', unit: 'dimensionless' },
          { symbol: 'e', meaning: 'Task-space position and orientation error vector', unit: 'm, rad' },
        ],
        derivationSteps: [
          'Linearize pose error: e approx J(q) dq.',
          'Minimize ||J dq - e||^2 + lambda^2 ||dq||^2 to regularize singular directions.',
          'Step q <- clamp(q + dq, q_min, q_max) until residual < tolerance or maxIter reached.',
        ],
        engineeringInterpretation:
          'DLS converges reliably to a single local branch near initialQ, whereas analytical IK enumerates all geometric branches.',
        commonMistakes: [
          'Returning success from numerical IK when maxIter finishes far from an unreachable target.',
        ],
        practicalExample:
          'Editing a link length in the DH table switches the solver automatically to Numerical DLS fallback.',
        visualizer: 'ik',
        relatedExperimentId: 'exp-3',
        knowledgeCheck: {
          prompt: 'Why does Damped Least Squares add lambda^2 I to J J^T?',
          options: [
            'To increase link lengths',
            'To ensure invertibility and bound joint steps near singular configurations',
            'To convert radians to degrees',
            'To bypass joint limits',
          ],
          correctIndex: 1,
          explanation: 'Adding lambda^2 I shifts zero eigenvalues away from 0, preventing infinite joint steps when J is singular.',
        },
      }),
      makeLesson('m2', 7, {
        title: 'Multiple IK Solutions & Branches',
        durationMin: 10,
        objectives: [
          'Enumerate elbow, shoulder, and wrist-flip solution branches.',
          'Recognize how joint limits and singularities prune branches.',
        ],
        conceptExplanation:
          'A Planar 2R or SCARA arm typically has up to 2 branches (Elbow Up vs Elbow Down). A general PUMA 560 has up to 8 branches (2 Shoulder x 2 Elbow x 2 Wrist Flip), though joint limits or wrist singularities reduce the valid count.',
        mathLatex: String.raw`\text{PUMA Branches} \le 2_{\text{shoulder}} \times 2_{\text{elbow}} \times 2_{\text{wrist}} = 8`,
        variables: [
          { symbol: 's_1, s_3, s_5', meaning: 'Binary branch signs for shoulder, elbow, and wrist flip', unit: '+/-1' },
        ],
        derivationSteps: [
          'Solve +/- sqrt(r^2 - d_3^2) for Right vs Left shoulder.',
          'Solve +/- acos(K / R_{34}) for Elbow Up vs Down.',
          'Solve +/- s_5 for Non-Flip vs Wrist Flip; filter by joint limits.',
        ],
        engineeringInterpretation:
          'Choosing the branch closest to the current joint configuration minimizes travel time and avoids obstacle collisions.',
        commonMistakes: [
          'Hardcoding 8 solutions as always valid without testing joint limits or shoulder-offset reach.',
        ],
        practicalExample:
          'Test a reachable target on PUMA 560 in IK Lab and click between valid branches to see the elbow and wrist flip.',
        visualizer: 'ik',
        relatedExperimentId: 'exp-3',
        knowledgeCheck: {
          prompt: 'Why might a valid reachable target for PUMA 560 yield fewer than 8 valid IK solutions?',
          options: [
            'Forward kinematics fails',
            'Some geometric branches violate joint limits or coincide at singularities',
            'Three.js cannot render 8 poses',
            'Standard DH allows only 2 solutions',
          ],
          correctIndex: 1,
          explanation: 'Joint angle limits (such as J2 in [-110, 110] deg and J5 in [-100, 100] deg) prune out-of-range branches.',
        },
      }),
      makeLesson('m2', 8, {
        title: 'Workspace & Reachability',
        durationMin: 10,
        objectives: [
          'Distinguish reachable workspace from dexterous workspace.',
          'Understand deterministic Halton FK sampling vs exact analytical boundaries.',
        ],
        conceptExplanation:
          'The reachable workspace is the set of all 3D positions attainable by at least one valid joint configuration inside [q_min, q_max]. Sampling with low-discrepancy Halton sequences provides an accurate, reproducible point-cloud approximation.',
        mathLatex: String.raw`\mathcal{W}_R = \left\{ p(q) \in \mathbb{R}^3 \;\middle|\; q \in \prod_{i=1}^n [q_{i,\min}, q_{i,\max}] \right\}`,
        variables: [
          { symbol: '\\mathcal{W}_R', meaning: 'Reachable positional workspace of the end-effector', unit: 'm^3' },
          { symbol: 'r_{\\min}, r_{\\max}', meaning: 'Minimum and maximum radial reach from Base {0}', unit: 'm' },
        ],
        derivationSteps: [
          'Generate quasi-random Halton coordinates u_j in [0, 1] for each joint j.',
          'Map q_j = q_{j,min} + u_j (q_{j,max} - q_{j,min}).',
          'Evaluate FK(q) and record finite end-effector positions.',
        ],
        engineeringInterpretation:
          'Every point in the cloud comes from a real valid joint configuration; however, finite sampling approximates rather than traces exact analytical boundary surfaces.',
        commonMistakes: [
          'Treating a sparse sampled point cloud as proof that a gap inside the cloud is unreachable.',
        ],
        practicalExample:
          'For Planar 2R with unconstrained angles, the workspace is an annulus with inner radius |a_1 - a_2| and outer radius a_1 + a_2.',
        visualizer: 'ik',
        relatedExperimentId: 'exp-6',
        knowledgeCheck: {
          prompt: 'For a Planar 2R arm with a_1 = 0.48 m and a_2 = 0.36 m, what are its theoretical minimum and maximum planar radial reaches?',
          options: [
            '0.00 m and 0.48 m',
            '0.12 m and 0.84 m',
            '0.36 m and 0.48 m',
            '0.24 m and 0.96 m',
          ],
          correctIndex: 1,
          explanation: 'r_min = |a_1 - a_2| = 0.12 m and r_max = a_1 + a_2 = 0.84 m.',
        },
      }),
    ],
  },

  {
    id: 'm3',
    order: 3,
    title: 'Differential Kinematics',
    subtitle: 'Geometric Jacobians, velocity mapping, SVD & singularity classification',
    lessons: [
      makeLesson('m3', 1, {
        title: 'Joint Velocities & Configuration Space Rates',
        durationMin: 10,
        objectives: [
          'Express joint-space velocity vector q_dot with consistent SI units.',
          'Relate infinitesimal joint displacements dq to end-effector motion.',
        ],
        conceptExplanation:
          'Joint velocities q_dot = dq/dt measure the instantaneous rate of change of each joint coordinate: rad/s for revolute joints and m/s for prismatic joints.',
        mathLatex: String.raw`\dot{q} = \begin{bmatrix} \dot{q}_1 & \dot{q}_2 & \dots & \dot{q}_n \end{bmatrix}^T, \qquad \dot{q}_i \text{ in } \begin{cases} \text{rad/s} & (R) \\ \text{m/s} & (P) \end{cases}`,
        variables: [
          { symbol: '\\dot{q}_i', meaning: 'Joint i velocity', unit: 'rad/s (R) or m/s (P)' },
        ],
        derivationSteps: [
          'Differentiate each joint coordinate with respect to time t.',
          'Keep revolute rates in rad/s (never deg/s) when multiplying by geometric Jacobian columns.',
        ],
        engineeringInterpretation:
          'Because J_v for a revolute joint has units of meters (lever arm), multiplying m * rad/s yields exact linear velocity in m/s.',
        commonMistakes: [
          'Passing joint velocities in deg/s into J(q) q_dot, inflating linear velocity by 180/pi = 57.3x.',
        ],
        practicalExample:
          'At a 0.5 m lever arm, q_dot = 2 rad/s produces v = 1.0 m/s.',
        visualizer: 'jacobian',
        relatedExperimentId: 'exp-4',
        knowledgeCheck: {
          prompt: 'If a revolute joint rotates at 2.0 rad/s at a perpendicular lever arm of 0.4 m from the end-effector, what is the tip linear speed?',
          options: ['0.2 m/s', '0.8 m/s', '5.0 m/s', '45.8 m/s'],
          correctIndex: 1,
          explanation: '||v|| = ||omega x r|| = 2.0 rad/s * 0.4 m = 0.8 m/s.',
        },
      }),
      makeLesson('m3', 2, {
        title: 'End-Effector Linear & Angular Velocity (Twist)',
        durationMin: 10,
        objectives: [
          'Define the 6D spatial twist V = [v; omega] in Base Frame {0}.',
          'Distinguish linear velocity v (m/s) from angular velocity omega (rad/s).',
        ],
        conceptExplanation:
          'The instantaneous motion of the end-effector is represented by a 6x1 spatial velocity (twist) vector stacking linear velocity v in R^3 (top 3 rows) and angular velocity omega in R^3 (bottom 3 rows), both expressed in World/Base Frame {0}.',
        mathLatex: String.raw`\mathcal{V} = \begin{bmatrix} v \\ \omega \end{bmatrix} \in \mathbb{R}^6, \qquad v \text{ in m/s}, \quad \omega \text{ in rad/s}`,
        variables: [
          { symbol: 'v', meaning: 'End-effector origin linear velocity in Frame {0}', unit: 'm/s' },
          { symbol: '\\omega', meaning: 'End-effector angular velocity vector in Frame {0}', unit: 'rad/s' },
        ],
        derivationSteps: [
          'Compute linear velocity v = d(o_n)/dt.',
          'Extract angular velocity from skew(omega) = R_dot * R^T.',
        ],
        engineeringInterpretation:
          'Unlike RPY rates, spatial angular velocity omega is a true vector whose contributions from each joint simply add.',
        commonMistakes: [
          'Confusing RPY angle derivatives (roll_dot, pitch_dot, yaw_dot) with spatial angular velocity omega.',
        ],
        practicalExample:
          'In the Jacobian Lab, top 3 rows show v_x, v_y, v_z (m/s) and bottom 3 rows show omega_x, omega_y, omega_z (rad/s).',
        visualizer: 'jacobian',
        relatedExperimentId: 'exp-4',
        knowledgeCheck: {
          prompt: 'In the standard geometric Jacobian ordering used in Robotics Lab, which components occupy rows 4 to 6 of V = J(q) q_dot?',
          options: [
            'Linear velocity [vx, vy, vz]',
            'Angular velocity [omega_x, omega_y, omega_z]',
            'Joint accelerations',
            'Joint torques',
          ],
          correctIndex: 1,
          explanation: 'Rows 1-3 represent linear velocity v (m/s), and rows 4-6 represent angular velocity omega (rad/s).',
        },
      }),
      makeLesson('m3', 3, {
        title: 'Geometric Jacobian Construction',
        durationMin: 12,
        objectives: [
          'Construct the 6 x n geometric Jacobian directly from FK origins and z-axes.',
          'Verify analytical J(q) using central finite differences.',
        ],
        conceptExplanation:
          'Because all axes z_{i-1} and origins o_i are known from Forward Kinematics in Base Frame {0}, the 6 x n geometric Jacobian can be built directly column-by-column without differentiating trigonometric expressions.',
        mathLatex: String.raw`J(q) = \begin{bmatrix} J_{v,1} & \dots & J_{v,n} \\ J_{\omega,1} & \dots & J_{\omega,n} \end{bmatrix} \in \mathbb{R}^{6 \times n}`,
        variables: [
          { symbol: 'J_v', meaning: 'Top 3x n linear velocity Jacobian', unit: 'm/rad (R) or 1 (P)' },
          { symbol: 'J_\\omega', meaning: 'Bottom 3x n angular velocity Jacobian', unit: '1 (R) or 0 (P)' },
        ],
        derivationSteps: [
          'Run FK(q) to extract o_0..o_n and z_0..z_{n-1} in Base Frame {0}.',
          'For each joint i = 1..n, populate column i using o_{i-1}, z_{i-1}, and o_n.',
          'Verify column i numerically via (FK(q + h e_i) - FK(q - h e_i)) / (2h).',
        ],
        engineeringInterpretation:
          'The geometric Jacobian also maps end-effector wrenches F back to static joint torques via duality: tau = J(q)^T F.',
        commonMistakes: [
          'Using z_i instead of z_{i-1} in Standard DH (remember joint i acts about z_{i-1}!).',
        ],
        practicalExample:
          'Our test suite verifies both J_v and J_w against central finite differences across all 5 robots to < 1e-5.',
        visualizer: 'jacobian',
        relatedExperimentId: 'exp-4',
        knowledgeCheck: {
          prompt: 'In Standard DH, which axis and origin determine column i of the geometric Jacobian?',
          options: [
            'z_i and o_i',
            'z_{i-1} and o_{i-1}',
            'x_i and o_0',
            'y_{i-1} and o_n',
          ],
          correctIndex: 1,
          explanation: 'Joint i rotates/translates about z_{i-1} passing through o_{i-1}.',
        },
      }),
      makeLesson('m3', 4, {
        title: 'Revolute & Prismatic Jacobian Columns',
        durationMin: 10,
        objectives: [
          'Write the exact Jacobian column formulas for R vs P joints.',
          'Explain why prismatic joints produce zero angular velocity.',
        ],
        conceptExplanation:
          'A revolute joint i produces linear velocity z_{i-1} x (o_n - o_{i-1}) and angular velocity z_{i-1}. A prismatic joint translates purely along z_{i-1}, contributing z_{i-1} to linear velocity and 0 to angular velocity.',
        mathLatex: String.raw`J_i^{(R)} = \begin{bmatrix} z_{i-1} \times (o_n - o_{i-1}) \\ z_{i-1} \end{bmatrix}, \qquad J_i^{(P)} = \begin{bmatrix} z_{i-1} \\ 0_{3\times 1} \end{bmatrix}`,
        variables: [
          { symbol: 'o_n - o_{i-1}', meaning: 'Moment arm from joint i origin to end-effector', unit: 'm' },
          { symbol: 'z_{i-1}', meaning: 'Unit actuation axis of joint i in Frame {0}', unit: 'dimensionless' },
        ],
        derivationSteps: [
          'For R joint: v_i = omega_i x r = (q_dot_i z_{i-1}) x (o_n - o_{i-1}).',
          'For P joint: v_i = q_dot_i z_{i-1}, and link orientation does not rotate (omega_i = 0).',
        ],
        engineeringInterpretation:
          'In the Jacobian Lab, click any column header $J_i(R)$ or $J_i(P)$ to inspect its exact cross-product or pure-translation derivation.',
        commonMistakes: [
          'Crossing $z_{i-1}$ with $(o_n - o_{i-1})$ for a prismatic joint.',
        ],
        practicalExample:
          'In SCARA (R-R-P-R), column 3 (Quill Stroke P) equals $[0,\\,0,\\,-1,\\,0,\\,0,\\,0]^T$.',
        visualizer: 'jacobian',
        relatedExperimentId: 'exp-4',
        knowledgeCheck: {
          prompt: 'What are the bottom three rows ($J_\\omega$) of a prismatic joint column in the geometric Jacobian?',
          options: ['$z_{i-1}$', '$[0, 0, 1]^T$', '$[0, 0, 0]^T$', '$z_{i-1} \\times o_n$'],
          correctIndex: 2,
          explanation: 'A prismatic joint creates pure linear translation without rotating the end-effector, so $J_\\omega = 0$.',
        },
      }),
      makeLesson('m3', 5, {
        title: 'Manipulability & Singular Values',
        durationMin: 12,
        objectives: [
          'Compute singular values sigma_i of a task Jacobian via Gram matrix eigenvalues.',
          'Define Yoshikawa manipulability w and condition number kappa(J).',
        ],
        conceptExplanation:
          'Singular values sigma_1 >= ... >= sigma_m >= 0 measure velocity amplification along principal directions of the manipulability ellipsoid. Yoshikawa manipulability w = prod(sigma_i) vanishes at singularities; condition number kappa = sigma_max / sigma_min measures isotropy.',
        mathLatex: String.raw`\sigma_i = \sqrt{\lambda_i(J_{\text{task}} J_{\text{task}}^T)}, \qquad w = \prod_{i=1}^m \sigma_i, \qquad \kappa = \frac{\sigma_{\max}}{\sigma_{\min}}`,
        variables: [
          { symbol: '\\sigma_i', meaning: 'i-th singular value of task-space Jacobian', unit: 'm/rad or 1' },
          { symbol: 'w', meaning: 'Yoshikawa manipulability index', unit: 'product of sigma_i' },
          { symbol: '\\kappa', meaning: 'Jacobian condition number (>= 1; 1 = isotropic)', unit: 'dimensionless' },
        ],
        derivationSteps: [
          'Select task rows J_task matching robot capability (e.g. 2x2 XY for Planar 2R, 4x4 for SCARA, 6x6 for PUMA).',
          'Form symmetric PSD Gram matrix G = J_task J_task^T (or J^T J if m > n).',
          'Find eigenvalues via Jacobi rotations and take square roots for singular values.',
        ],
        engineeringInterpretation:
          'SVD handles square and rectangular Jacobians uniformly, avoiding invalid determinant tests on non-square matrices.',
        commonMistakes: [
          'Taking det(J) directly on a 6x2 or 6x4 rectangular Jacobian (determinant is undefined!).',
        ],
        practicalExample:
          'For Planar 2R, isotropic maximum manipulability occurs near |q_2| = 90 deg where link 1 and link 2 are perpendicular.',
        visualizer: 'jacobian',
        relatedExperimentId: 'exp-5',
        knowledgeCheck: {
          prompt: 'Why is SVD preferred over det(J) for general singularity analysis?',
          options: [
            'Determinants only apply to square matrices, whereas SVD works for any m x n Jacobian and reveals conditioning kappa',
            'SVD is always faster than addition',
            'Determinants are always zero for revolute joints',
            'SVD ignores prismatic joints',
          ],
          correctIndex: 0,
          explanation: 'Task Jacobians can be rectangular (e.g. 3x4 or 6x4), and SVD quantifies directional dexterity via sigma_max/sigma_min.',
        },
      }),
      makeLesson('m3', 6, {
        title: 'Kinematic Singularities',
        durationMin: 12,
        objectives: [
          'Classify Regular, Near-Singular, and Singular configurations using documented SVD thresholds.',
          'Identify boundary singularities vs internal (wrist/pole) singularities.',
        ],
        conceptExplanation:
          'At a kinematic singularity, J_task loses rank (sigma_min -> 0, kappa -> inf), meaning at least one task-space velocity direction becomes unattainable while small end-effector speeds demand huge joint rates.',
        mathLatex: String.raw`\text{Singular if } \text{rank}(J_{\text{task}}) < m \;\lor\; \sigma_{\min} < 10^{-3} \;\lor\; \kappa > 200`,
        variables: [
          { symbol: '\\sigma_{\\min}', meaning: 'Smallest singular value', unit: 'm/rad or 1' },
          { symbol: '\\kappa', meaning: 'Condition number sigma_max / sigma_min', unit: 'dimensionless' },
        ],
        derivationSteps: [
          'Planar 2R & SCARA: theta_2 = 0 or pi aligns both arms, losing radial velocity.',
          'PUMA 560 wrist singularity: theta_5 = 0 aligns z_3 and z_5, losing 1 rotational DOF.',
          'RPP/PRP axis singularity: d_3 -> 0 collapses yaw moment arm to zero.',
        ],
        engineeringInterpretation:
          'Near-singular zones (kappa > 35 or sigma_min < 0.03) trigger amber warnings before full rank loss occurs.',
        commonMistakes: [
          'Commanding straight-line Cartesian paths right through a wrist or elbow singularity without damped IK.',
        ],
        practicalExample:
          'Move Planar 2R J2 toward 0 deg in Experiment 5 to watch kappa jump and the viewport flag Singular.',
        visualizer: 'jacobian',
        relatedExperimentId: 'exp-5',
        knowledgeCheck: {
          prompt: 'At what wrist pitch angle theta_5 does the PUMA 560 spherical wrist enter a wrist singularity?',
          options: ['theta_5 = 90 deg', 'theta_5 = 0 deg', 'theta_5 = 45 deg', 'theta_5 = -90 deg'],
          correctIndex: 1,
          explanation: 'At theta_5 = 0 deg, axes z_3 (J4) and z_5 (J6) become collinear, causing rank loss.',
        },
      }),
      makeLesson('m3', 7, {
        title: 'Velocity Mapping & Static Force Duality',
        durationMin: 10,
        objectives: [
          'Compute end-effector twist V = J(q) q_dot.',
          'Relate differential motion V to virtual work static torque tau = J(q)^T F.',
        ],
        conceptExplanation:
          'Forward velocity kinematics linearly maps joint rates q_dot to spatial velocity V = J(q) q_dot. By the principle of virtual work, static end-effector wrench F requires joint efforts tau = J(q)^T F.',
        mathLatex: String.raw`\mathcal{V} = J(q)\dot{q}, \qquad \delta W = \tau^T \delta q = \mathcal{F}^T \delta x \implies \tau = J(q)^T \mathcal{F}`,
        variables: [
          { symbol: '\\mathcal{F}', meaning: '6D end-effector force/moment wrench [f; m]', unit: 'N, N·m' },
          { symbol: '\\tau', meaning: 'Static joint torques/forces balancing wrench F', unit: 'N·m, N' },
        ],
        derivationSteps: [
          'Equate virtual work in joint space and Cartesian space: $\\tau^T \\delta q = F^T (J\\,\\delta q)$.',
          'Since $\\delta q$ is arbitrary, transpose to obtain $\\tau = J(q)^T F$.',
        ],
        engineeringInterpretation:
          'Near singularities where $J$ loses velocity capability along a direction, the robot can theoretically resist infinite static force along that locked structural direction.',
        commonMistakes: [
          'Forgetting the transpose in $\\tau = J^T F$ (using $J$ instead of $J^T$ fails dimensionally!).',
        ],
        practicalExample:
          'In Experiment 4, adjust $\\dot{q}$ sliders and inspect linear $\\|v\\|$ and angular $\\|\\omega\\|$ magnitudes.',
        visualizer: 'jacobian',
        relatedExperimentId: 'exp-4',
        knowledgeCheck: {
          prompt: 'Which equation maps an applied 6D end-effector wrench $F$ to static joint torques/forces $\\tau$?',
          options: ['$\\tau = J F$', '$\\tau = J^T F$', '$\\tau = J^{-1} F$', '$F = J^T \\tau$'],
          correctIndex: 1,
          explanation: 'By virtual work duality, $\\tau = J(q)^T F$.',
        },
      }),
    ],
  },
];
