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

export const MODULE_9_MOBILE_AUTONOMY: LearningModule = {
  id: 'm9',
  order: 9,
  title: 'Mobile Robotics & Autonomous Navigation',
  subtitle: 'Differential Drive, LiDAR Perception, Log-Odds Mapping, A* & Pure Pursuit, EKF Localization & Mobile Manipulation',
  lessons: [
    makeLesson('m9', 1, {
      title: 'Mobile Robotics Fundamentals',
      durationMin: 12,
      objectives: [
        'Contrast floating-base nonholonomic mobile platforms with fixed-base serial manipulators.',
        'Identify unicycle velocity constraints $(v, \\omega)$ in the planar World frame $\\{W\\}$.',
      ],
      conceptExplanation:
        'Unlike fixed-base manipulators whose link coordinates map directly from joint angles $q$, a wheeled mobile robot moves across an unbounded 2D workspace with state $x_k = [x, y, \\theta]^T \\in SE(2)$ subject to a nonholonomic no-lateral-slip constraint: instantaneous body velocity cannot point purely sideways.',
      mathLatex: String.raw`\dot{x}\sin\theta - \dot{y}\cos\theta = 0, \qquad \mathbf{q}_b = \begin{bmatrix} x & y & \theta \end{bmatrix}^T \in SE(2)`,
      variables: [
        { symbol: 'x, y', meaning: 'Robot chassis center position in World floor frame {W}', unit: 'm' },
        { symbol: '\\theta', meaning: 'Robot heading angle from +X_W axis', unit: 'rad' },
      ],
      derivationSteps: [
        'Express lateral wheel velocity $v_y = -\\dot{x}\\sin\\theta + \\dot{y}\\cos\\theta$ in body frame $\\{B\\}$.',
        'Enforce pure rolling without side-slip ($v_y = 0$), yielding the nonholonomic Pfaffian constraint.',
        'Recognize that the system remains globally controllable across $(x, y, \\theta)$ using only two inputs $(v, \\omega)$.',
      ],
      engineeringInterpretation:
        'Nonholonomic constraints forbid sideways translation directly, requiring coordinated forward arcs or spin-then-drive maneuvers—unlike holonomic omnidirectional platforms.',
      commonMistakes: [
        'Assuming $\\dot{x}$ and $\\dot{y}$ can be commanded independently like Cartesian gantry axes.',
      ],
      practicalExample:
        'Open the `Mob` tab and notice pressing `A`/`D` spins the heading $\\theta$ in place while `W`/`S` drives strictly along heading $\\theta$.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-20',
      knowledgeCheck: {
        prompt: 'What physical assumption creates the nonholonomic constraint $\\dot{x}\\sin\\theta - \\dot{y}\\cos\\theta = 0$ on a differential-drive robot?',
        options: [
          'Wheels roll without sideways slip along their axle direction',
          'Gravity vanishes along $Z_W$',
          'Left and right wheels are rigidly welded together',
          'The chassis has zero inertia',
        ],
        correctIndex: 0,
        explanation: 'Pure lateral tire constraint prevents instantaneous motion perpendicular to the forward wheel heading.',
      },
    }),

    makeLesson('m9', 2, {
      title: 'Differential-Drive Kinematics',
      durationMin: 14,
      objectives: [
        'Derive forward linear speed $v$ and angular rate $\\omega$ from left and right wheel angular speeds.',
        'Invert body twist $(v, \\omega)$ into wheel velocities $(\\omega_L, \\omega_R)$ for actuator control.',
      ],
      conceptExplanation:
        'A differential-drive chassis carries two independently driven wheels of radius $r$ separated by track width $L$. Superposing rolling speeds $v_R = r\\omega_R$ and $v_L = r\\omega_L$ yields center linear speed $v$ and turning yaw rate $\\omega$.',
      mathLatex: String.raw`v = \frac{r}{2}\left(\omega_R + \omega_L\right), \qquad \omega = \frac{r}{L}\left(\omega_R - \omega_L\right), \qquad \begin{bmatrix}\dot{x} \\ \dot{y} \\ \dot{\theta}\end{bmatrix} = \begin{bmatrix}v\cos\theta \\ v\sin\theta \\ \omega\end{bmatrix}`,
      variables: [
        { symbol: 'r', meaning: 'Wheel outer radius', unit: 'm' },
        { symbol: 'L', meaning: 'Wheel track separation distance', unit: 'm' },
        { symbol: '\\omega_L, \\omega_R', meaning: 'Left & right drive wheel angular velocities', unit: 'rad/s' },
      ],
      derivationSteps: [
        'Compute rim ground speeds $v_R = r\\omega_R$ and $v_L = r\\omega_L$.',
        'Average wheel velocities for chassis center speed: $v = \\frac{1}{2}(v_R + v_L)$.',
        'Divide speed difference by axle separation for yaw rate: $\\omega = (v_R - v_L) / L$.',
      ],
      engineeringInterpretation:
        'When $\\omega_R = \\omega_L$, the robot moves straight ($\\omega = 0$); when $\\omega_R = -\\omega_L$, it spins in place ($v = 0$) around its midpoint.',
      commonMistakes: [
        'Swapping the subtraction order $\\omega_L - \\omega_R$, which reverses CCW/CW yaw sign under right-handed $Z_W$ up.',
      ],
      practicalExample:
        'In `Mob` tab, set $\\omega_L = -4\\text{ rad/s}$, $\\omega_R = +4\\text{ rad/s}$ and observe pure counterclockwise rotation.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-20',
      knowledgeCheck: {
        prompt: 'For $r = 0.1\\text{ m}$, $L = 0.4\\text{ m}$, $\\omega_L = 5\\text{ rad/s}$, $\\omega_R = 5\\text{ rad/s}$, what is $(v, \\omega)$?',
        options: [
          '$(0.5\\text{ m/s},\\; 0\\text{ rad/s})$',
          '$(0\\text{ m/s},\\; 2.5\\text{ rad/s})$',
          '$(1.0\\text{ m/s},\\; 0.5\\text{ rad/s})$',
          '$(0.25\\text{ m/s},\\; 1.0\\text{ rad/s})$',
        ],
        correctIndex: 0,
        explanation: '$v = \\frac{0.1}{2}(5 + 5) = 0.5\\text{ m/s}$ and $\\omega = \\frac{0.1}{0.4}(5 - 5) = 0$.',
      },
    }),

    makeLesson('m9', 3, {
      title: 'Wheel Odometry & Integration Drift',
      durationMin: 12,
      objectives: [
        'Integrate encoder increments into discrete pose updates.',
        'Explain why heading bias produces quadratic open-loop position drift over distance.',
      ],
      conceptExplanation:
        'Wheel odometry sums incremental arc distance $\\Delta s$ and heading rotation $\\Delta\\theta$ measured from wheel encoders. Because errors integrate cumulatively without external reference, even a small wheel radius mismatch or encoder bias continuously grows pose drift.',
      mathLatex: String.raw`x_{k+1} = x_k + \Delta s\,\cos\!\left(\theta_k + \frac{\Delta\theta}{2}\right), \qquad y_{k+1} = y_k + \Delta s\,\sin\!\left(\theta_k + \frac{\Delta\theta}{2}\right)`,
      variables: [
        { symbol: '\\Delta s', meaning: 'Measured forward arc step during $\\Delta t$', unit: 'm' },
        { symbol: '\\Delta \\theta', meaning: 'Measured heading increment during $\\Delta t$', unit: 'rad' },
      ],
      derivationSteps: [
        'Read noisy left and right wheel rates $\\tilde{\\omega}_L, \\tilde{\\omega}_R$ from encoders.',
        'Evaluate midpoint angle $\\theta_k + \\frac{1}{2}\\Delta\\theta$ for second-order arc integration.',
        'Observe that an initial heading bias $\\delta\\theta$ bends subsequent path segments laterally at rate $v\\,\\delta\\theta$.',
      ],
      engineeringInterpretation:
        'Midpoint odometry reduces trapezoidal discretization error relative to forward Euler, yet dead-reckoning alone cannot bound global uncertainty over long trajectories.',
      commonMistakes: [
        'Expecting higher encoder sample rates to eliminate systematic tire-radius bias drift.',
      ],
      practicalExample:
        'Open the `EKF` tab with $-3.5\\%$ left wheel bias and inspect the diverging amber dashed odometry curve.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-23',
      knowledgeCheck: {
        prompt: 'Why can pure wheel odometry never remain globally bounded over long distances?',
        options: [
          'Integration continuously accumulates heading and slip errors without external feedback',
          'Euler integration forces $v = 0$',
          'Wheel radii always shrink to zero',
          'Encoder counts cannot measure reverse spin',
        ],
        correctIndex: 0,
        explanation: 'Open-loop integration accumulates additive noise and calibration bias with zero corrective observation.',
      },
    }),

    makeLesson('m9', 4, {
      title: 'Coordinate Frames for Mobile Robots',
      durationMin: 10,
      objectives: [
        'Compose World $\\{W\\}$, Mobile Base $\\{B\\}$, and LiDAR Sensor $\\{S\\}$ transformations cleanly.',
      ],
      conceptExplanation:
        'Multi-sensor autonomous vehicles track explicit rigid transforms linking World coordinates $\\{W\\}$, chassis body frame $\\{B\\}$, and mounted sensors $\\{S\\}$ so rays, obstacles, and onboard arm bases share consistent geometry.',
      mathLatex: String.raw`T_W^S = T_W^B(\mathbf{x}_b)\,T_B^S, \qquad p_W = T_W^B\,T_B^S\,p_S`,
      variables: [
        { symbol: 'T_W^B', meaning: 'Mobile base $SE(3)$ pose on the floor plane', unit: 'SE(3)' },
        { symbol: 'T_B^S', meaning: 'Rigid sensor mounting offset on the chassis', unit: 'SE(3)' },
      ],
      derivationSteps: [
        'Place chassis frame $\\{B\\}$ at $(x_b, y_b, 0)$ rotated by yaw $\\theta_b$.',
        'Offset LiDAR frame $\\{S\\}$ by mounting vector $(dx_s, dy_s, dz_s)$ inside $\\{B\\}$.',
        'Transform ray origins into World $\\{W\\}$ before ray casting against walls.',
      ],
      engineeringInterpretation:
        'Extrinsic mounting errors in $T_B^S$ distort obstacle positions globally even when chassis localization $(x, y, \\theta)$ is exact.',
      commonMistakes: [
        'Adding local LiDAR mounting offset $(dx_s, dy_s)$ to $(x_b, y_b)$ without rotating by $\\cos\\theta_b, \\sin\\theta_b$.',
      ],
      practicalExample:
        'Check the `LiDAR` tab turret offset and watch the beam origin sit forward of the wheel axis along heading $\\theta$.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-21',
      knowledgeCheck: {
        prompt: 'How do you find World sensor origin $(x_s, y_s)$ when LiDAR sits at forward offset $d_x$ in chassis frame $\\{B\\}$?',
        options: [
          '$x_s = x + d_x\\cos\\theta,\\; y_s = y + d_x\\sin\\theta$',
          '$x_s = x + d_x,\\; y_s = y + d_x$',
          '$x_s = d_x\\cos\\theta,\\; y_s = d_x\\sin\\theta$',
          '$x_s = x - d_x\\sin\\theta,\\; y_s = y + d_x\\cos\\theta$',
        ],
        correctIndex: 0,
        explanation: 'A forward body offset rotates into World coordinates via $R_z(\\theta)[d_x, 0]^T$.',
      },
    }),

    makeLesson('m9', 5, {
      title: 'LiDAR Fundamentals',
      durationMin: 11,
      objectives: [
        'Relate angular resolution, FOV, maximum range, noise $\\sigma$, and missed dropouts.',
        'Convert polar scan beams $(r_i, \\alpha_i)$ to Cartesian hit points $(x_i, y_i)$.',
      ],
      conceptExplanation:
        'Planar 2D LiDAR sweeps discrete laser angles $\\alpha_i$ across a configured field of view (FOV), measuring time-of-flight ranges $r_i \\in [r_{\\min}, r_{\\max}]$ plus real-world Gaussian jitter and occasional invalid missed returns.',
      mathLatex: String.raw`p_{W,i} = \begin{bmatrix} x_s + r_i \cos(\theta + \alpha_i) \\ y_s + r_i \sin(\theta + \alpha_i) \end{bmatrix}, \qquad \Delta\alpha = \frac{\text{FOV}}{N - 1}`,
      variables: [
        { symbol: 'r_i', meaning: 'Measured range along beam $i$', unit: 'm' },
        { symbol: '\\alpha_i', meaning: 'Local beam angle relative to sensor heading', unit: 'rad' },
      ],
      derivationSteps: [
        'Generate $N$ evenly spaced angles $\\alpha_i$ spanning $[-\\text{FOV}/2, +\\text{FOV}/2]$.',
        'Add world heading $\\theta_s$ to determine world beam vector $d_i$.',
        'Reconstruct Cartesian wall points solely from valid ($\\text{valid} = \\text{true}$) hits.',
      ],
      engineeringInterpretation:
        'Narrow beam counts speed simulation but leave wide blind gaps at far range ($\\Delta s \\approx r\\Delta\\alpha$); noisy or dropped beams require probabilistic filtering rather than trusting a single hit.',
      commonMistakes: [
        'Plotting `maxRange` non-hit beams as wall obstacle points during mapping.',
      ],
      practicalExample:
        'Open `LiDAR` tab, reduce Rays to 24 or set Noise $\\sigma = 80\\text{ mm}$, and export `lidar-scan.csv`.',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-21',
      knowledgeCheck: {
        prompt: 'Why must a mapping pipeline distinguish a `MAX` range reading ($r = r_{\\max},\\;\\text{hit}=\\text{false}$) from an obstacle hit?',
        options: [
          'A non-hit ray clears free space along the beam without marking an occupied wall at $r_{\\max}$',
          'Non-hit rays represent negative coordinates',
          'Occupied cells cannot exist near walls',
          'Both behave identically in log-odds updates',
        ],
        correctIndex: 0,
        explanation: 'No reflected return means free space up to $r_{\\max}$, not an obstacle standing at $r_{\\max}$.',
      },
    }),

    makeLesson('m9', 6, {
      title: 'Ray Casting & Sensor Geometry',
      durationMin: 12,
      objectives: [
        'Compute exact analytic ray intersections against walls, boxes, and circular pillars.',
      ],
      conceptExplanation:
        'Simulated LiDAR casts parameterized rays $\\mathbf{p}(t) = \\mathbf{o} + t\\mathbf{d}$ ($t \\ge 0$) against every environment primitive, keeping the smallest valid distance $t_{\\min} \\in [r_{\\min}, r_{\\max}]$ to account properly for occlusion.',
      mathLatex: String.raw`t^* = \min\big\{ t \in [r_{\min}, r_{\max}] \;:\; \mathbf{o} + t\mathbf{d} \in \partial\mathcal{O}_j \big\}`,
      variables: [
        { symbol: '\\mathbf{o}, \\mathbf{d}', meaning: 'World ray origin and unit direction vector', unit: 'm, —' },
        { symbol: '\\partial\\mathcal{O}_j', meaning: 'Boundary of 2D segment, rectangle, or circle obstacle $j$', unit: 'm' },
      ],
      derivationSteps: [
        'Solve linear determinant test for finite wall segments.',
        'Evaluate axis-aligned X/Y interval overlap (slab method) for rectangular blocks.',
        'Solve quadratic discriminant $b^2 - 4c \\ge 0$ for circular pillars and retain nearest root.',
      ],
      engineeringInterpretation:
        'Testing every primitive independently and taking $\\min(t)$ automatically models realistic occlusion behind pillars and dividing walls.',
      commonMistakes: [
        'Accepting negative $t < 0$ intersections behind the sensor origin.',
      ],
      practicalExample:
        'Drive the mobile robot behind the center baffle in `LiDAR` tab and observe unseen shadow regions beyond the wall.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-21',
      knowledgeCheck: {
        prompt: 'When a LiDAR ray intersects a circle at roots $t_1 = -1.2\\text{ m}$ and $t_2 = 0.8\\text{ m}$, what does this geometry mean physically?',
        options: [
          'The sensor origin lies inside the circle, leaving valid forward boundary at $t_2 = 0.8\\text{ m}$',
          'No intersection occurred',
          'Both roots must be averaged',
          'The beam hit behind the sensor',
        ],
        correctIndex: 0,
        explanation: 'A negative root lies behind the ray origin; forward intersection is the smallest non-negative $t$.',
      },
    }),

    makeLesson('m9', 7, {
      title: 'Occupancy-Grid Representation',
      durationMin: 11,
      objectives: [
        'Discretize continuous 2D space into fixed-resolution grid indices $(g_x, g_y)$.',
      ],
      conceptExplanation:
        'An occupancy grid partitions the planar floor starting at origin $(x_0, y_0)$ into cells of uniform side length $\\Delta$ (e.g. $0.10\\text{ m}$). Every cell stores belief about whether it is free, occupied, or unobserved unknown space.',
      mathLatex: String.raw`g_x = \left\lfloor \frac{x - x_0}{\Delta} \right\rfloor, \qquad g_y = \left\lfloor \frac{y - y_0}{\Delta} \right\rfloor`,
      variables: [
        { symbol: '\\Delta', meaning: 'Grid cell side resolution', unit: 'm/cell' },
        { symbol: 'g_x, g_y', meaning: 'Integer grid column and row indices', unit: 'cells' },
      ],
      derivationSteps: [
        'Subtract grid origin $(x_0, y_0)$ and divide by resolution $\\Delta$.',
        'Apply floor indexing so every cell spans $[x_0 + g_x\\Delta,\\, x_0 + (g_x+1)\\Delta)$.',
        'Recover cell center in World coordinates via $x_0 + (g_x + 0.5)\\Delta$.',
      ],
      engineeringInterpretation:
        'Halving cell resolution $\\Delta$ quadruples cell count and A* memory/runtime—balancing geometric fidelity against real-time responsiveness.',
      commonMistakes: [
        'Forgetting the $+0.5\\Delta$ cell-center offset when converting grid paths back to World meters.',
      ],
      practicalExample:
        'Compare the 2D mini-map in `LiDAR` tab against the 3D floor map texture.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-21',
      knowledgeCheck: {
        prompt: 'What is the World X center of cell $g_x = 10$ for $x_0 = -3.8\\text{ m}$ and $\\Delta = 0.1\\text{ m}$?',
        options: ['$-2.75\\text{ m}$', '$-2.80\\text{ m}$', '$+1.00\\text{ m}$', '$-3.70\\text{ m}$'],
        correctIndex: 0,
        explanation: '$x_c = -3.8 + (10 + 0.5)(0.1) = -3.8 + 1.05 = -2.75\\text{ m}$.',
      },
    }),

    makeLesson('m9', 8, {
      title: 'Inverse Sensor Models (Log-Odds)',
      durationMin: 13,
      objectives: [
        'Apply log-odds Bayesian updates to fuse noisy repeated LiDAR scans stably.',
      ],
      conceptExplanation:
        'Updating raw probabilities $p(m_i) \\in [0, 1]$ suffers floating-point underflow near 0 and 1. Transforming belief into log-odds $l(m_i) = \\ln\\frac{p(m_i)}{1 - p(m_i)}$ reduces Bayesian binary sensor fusion to simple bounded addition along Bresenham ray cells.',
      mathLatex: String.raw`l_t(m_i) = \operatorname{clamp}\!\big(l_{t-1}(m_i) + \ell_{\text{inv}}(m_i, z_t),\, l_{\min},\, l_{\max}\big), \qquad p(m_i) = \frac{1}{1 + e^{-l_t(m_i)}}`,
      variables: [
        { symbol: 'l_t(m_i)', meaning: 'Clamped log-odds occupancy belief of cell $i$', unit: 'nats' },
        { symbol: '\\ell_{\\text{inv}}', meaning: 'Inverse model increment ($\\ell_{\\text{free}} < 0$ or $\\ell_{\\text{occ}} > 0$)', unit: 'nats' },
      ],
      derivationSteps: [
        'Trace discrete grid cells between sensor cell and ray endpoint using Bresenham rasterization.',
        'Add $\\ell_{\\text{free}} < 0$ along all interior free-space cells.',
        'Add $\\ell_{\\text{occ}} > 0$ at valid hit endpoints and clamp within $[l_{\\min}, l_{\\max}]$ so future changes remain adaptively updatable.',
      ],
      engineeringInterpretation:
        'Clamping $l(m_i)$ prevents an infinite number of static scans from permanently freezing a cell if an obstacle later moves.',
      commonMistakes: [
        'Marking the beam endpoint occupied even when a ray expired at `maxRange` with no return.',
      ],
      practicalExample:
        'Click `Build Multi-Scan Map` in `LiDAR` tab and see unknown gray space clear into crisp cyan hallways and coral walls.',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-21',
      knowledgeCheck: {
        prompt: 'What probability corresponds to prior log-odds $l(m_i) = 0$?',
        options: ['$p = 0.50$ (maximum uncertainty)', '$p = 0.00$ (definitely free)', '$p = 1.00$ (definitely occupied)', '$p = 0.10$'],
        correctIndex: 0,
        explanation: '$p = 1 / (1 + e^0) = 0.50$.',
      },
    }),

    makeLesson('m9', 9, {
      title: 'A* Path Planning & Corner-Cutting Prevention',
      durationMin: 14,
      objectives: [
        'Implement admissible Octile/Manhattan heuristics and C-space obstacle inflation.',
        'Prevent 8-connected diagonal moves from clipping solid obstacle corners.',
      ],
      conceptExplanation:
        'A* expands grid nodes by lowest estimated total cost $f(n) = g(n) + h(n)$. Inflating obstacles by robot footprint radius converts the finite chassis into a point particle in C-space, while guarding adjacent cardinal cells forbids illegal diagonal corner slicing.',
      mathLatex: String.raw`f(n) = g(n) + h(n), \qquad h_{\text{octile}}(\Delta x, \Delta y) = \Delta x + \Delta y + (\sqrt{2} - 2)\min(\Delta x, \Delta y)`,
      variables: [
        { symbol: 'g(n)', meaning: 'Accumulated exact travel cost from start cell', unit: 'cells' },
        { symbol: 'h(n)', meaning: 'Admissible lower-bound heuristic distance to goal', unit: 'cells' },
      ],
      derivationSteps: [
        'Compute binary C-space mask blocking occupied cells within footprint radius $R_{\\text{robot}}$ plus unknown policy.',
        'Verify start and goal cells are inside bounds and free before searching.',
        'For any diagonal transition $(dx, dy)$, check both cardinal neighbors $(x+dx, y)$ and $(x, y+dy)$ are traversable.',
      ],
      engineeringInterpretation:
        'Under an admissible heuristic ($h(n) \\le h^*(n)$), A* guarantees a shortest discrete grid route cleanly around baffles and pillars.',
      commonMistakes: [
        'Allowing diagonal steps between two diagonally touching obstacle cells, clipping the robot body corner.',
      ],
      practicalExample:
        'Open `Nav/A*`, build the arena map, and toggle Unknown Policy (`Allow` vs `Block Unknown`) around explored corridors.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-22',
      knowledgeCheck: {
        prompt: 'To permit a diagonal step from $(x, y)$ to $(x+1, y+1)$ safely without corner cutting, which cells MUST be traversable?',
        options: [
          '$(x+1, y+1)$, $(x+1, y)$, AND $(x, y+1)$',
          'Only $(x+1, y+1)$',
          'Only $(x-1, y-1)$',
          'Any cell at distance 2',
        ],
        correctIndex: 0,
        explanation: 'Blocking either shared cardinal edge prevents the robot from squeezing diagonally across touching corners.',
      },
    }),

    makeLesson('m9', 10, {
      title: 'Path Smoothing & Re-Validation',
      durationMin: 11,
      objectives: [
        'Simplify zig-zag grid paths using collision-revalidated line-of-sight shortcuts.',
      ],
      conceptExplanation:
        'Discrete 4- or 8-connected grid paths exhibit staircase artifacts that force unnecessary steering oscillations. Iterative line-of-sight shortcutting removes redundant intermediate vertices ONLY when dense sub-segment collision checks confirm clearance across the entire C-space mask.',
      mathLatex: String.raw`\text{Accept shortcut } \overline{p_i p_j} \iff \forall s \in [0, 1],\; \mathbf{p}(s) \notin \mathcal{C}_{\text{obs}}`,
      variables: [
        { symbol: '\\mathcal{C}_{\\text{obs}}', meaning: 'Inflated configuration-space obstacle region', unit: 'set' },
      ],
      derivationSteps: [
        'Anchor at path vertex $p_i$.',
        'Scan backward from final goal $p_k$ toward $p_{i+1}$ for the farthest direct segment passing dense sub-cell checks.',
        'Keep every verified corner waypoint until the route reaches the goal.',
      ],
      engineeringInterpretation:
        'Smoothing preserves safety only when every candidate chord undergoes sub-cell clearance checks against inflated obstacles.',
      commonMistakes: [
        'Dropping waypoints without sampling along the continuous chord, slicing right into obstacle corners.',
      ],
      practicalExample:
        'Compare the thin amber jagged raw A* polyline against the bright emerald smoothed route in the 3D viewport.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-22',
      knowledgeCheck: {
        prompt: 'What invariant must never be violated during grid path smoothing?',
        options: [
          'Every smoothed straight segment must be re-validated against the inflated obstacle grid',
          'Total path length must double',
          'Start and goal positions may move into walls',
          'All curves must become purely vertical',
        ],
        correctIndex: 0,
        explanation: 'Unvalidated shortcuts destroy obstacle avoidance guarantees established by A*.',
      },
    }),

    makeLesson('m9', 11, {
      title: 'Pure Pursuit Path Following',
      durationMin: 13,
      objectives: [
        'Derive signed geometric curvature $\\kappa = 2 y_{\\text{local}} / L_d^2$ to steer onto a path.',
        'Analyze stability vs cutting corners as lookahead distance $L_d$ varies.',
      ],
      conceptExplanation:
        'Pure Pursuit computes a circular arc connecting the robot rear/center origin to a forward lookahead target $(x_L, y_L)$ placed distance $L_d$ ahead along the path. Transforming that target into robot lateral coordinate $y_{\\text{local}}$ immediately gives exact steering curvature.',
      mathLatex: String.raw`y_{\text{local}} = -\sin\theta\,(x_L - x) + \cos\theta\,(y_L - y), \qquad \kappa = \frac{2\,y_{\text{local}}}{L_d^2}, \qquad \omega = \kappa\,v`,
      variables: [
        { symbol: 'L_d', meaning: 'Lookahead distance along planned route', unit: 'm' },
        { symbol: '\\kappa', meaning: 'Desired instantaneous path curvature ($1/R$)', unit: 'm⁻¹' },
      ],
      derivationSteps: [
        'Project robot pose onto nearest segment to guarantee strictly forward progress along the route.',
        'Intersect circle of radius $L_d$ with forward path segments to locate $(x_L, y_L)$.',
        'Compute $\\omega = \\kappa v$ and apply smooth velocity slowdown near the goal and sharp turns.',
      ],
      engineeringInterpretation:
        'Short $L_d$ hugs corners tightly but oscillates at high speed; long $L_d$ drives smoothly but cuts inside sharp turns.',
      commonMistakes: [
        'Selecting the backward circle intersection root on an earlier path segment, spinning the robot backward.',
      ],
      practicalExample:
        'In `Nav/A*`, test $L_d = 0.25\\text{ m}$ vs $L_d = 0.90\\text{ m}$ and compare Cross-Track Error.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-22',
      knowledgeCheck: {
        prompt: 'According to $\\kappa = 2 y_{\\text{local}} / L_d^2$, how does doubling lookahead $L_d$ affect commanded curvature for a fixed lateral offset?',
        options: [
          'Curvature drops by a factor of $4$ (smoother steering)',
          'Curvature doubles',
          'Curvature becomes infinite',
          'Curvature does not depend on $L_d$',
        ],
        correctIndex: 0,
        explanation: 'Curvature scales inversely with $L_d^2$.',
      },
    }),

    makeLesson('m9', 12, {
      title: 'Mobile Robot Localization',
      durationMin: 12,
      objectives: [
        'Distinguish dead-reckoning odometry, map-based pose estimation, and ground truth.',
      ],
      conceptExplanation:
        'Localization estimates where the robot is ($\\hat{\\mathbf{x}} = [\\hat{x}, \\hat{y}, \\hat{\\theta}]^T$) inside a known map given noisy internal motion commands and sparse external landmark observations.',
      mathLatex: String.raw`e_{\text{pos}} = \sqrt{(\hat{x} - x_{\text{true}})^2 + (\hat{y} - y_{\text{true}})^2}, \qquad e_\theta = \operatorname{wrap}(\hat{\theta} - \theta_{\text{true}})`,
      variables: [
        { symbol: 'e_{\\text{pos}}', meaning: 'Euclidean localization error', unit: 'm' },
        { symbol: 'e_\\theta', meaning: 'Wrapped heading error in $(-\\pi, \\pi]$', unit: 'rad' },
      ],
      derivationSteps: [
        'Propagate noisy wheel encoder motion to observe pure open-loop drift.',
        'Observe range and bearing toward known beacon landmarks.',
        'Evaluate RMS position and wrapped angle residuals across the full patrol.',
      ],
      engineeringInterpretation:
        'Without angle wrapping ($\\operatorname{wrap}(\\Delta\\theta) \\in (-\\pi, \\pi]$), crossing $\\pm\\pi$ triggers huge spurious $360^\\circ$ estimation jumps.',
      commonMistakes: [
        'Subtracting angles naively without modulo $2\\pi$ wrapping.',
      ],
      practicalExample:
        'Open `EKF` tab and watch the purple EKF ring lock cleanly onto the robot while the amber odometry ring drifts away.',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-23',
      knowledgeCheck: {
        prompt: 'Why must all heading innovations $\\nu_\\theta = z_\\theta - \\hat{z}_\\theta$ be wrapped into $(-\\pi, \\pi]$?',
        options: [
          'To handle angle discontinuity cleanly at $\\pm\\pi$ radians',
          'To make matrix determinants zero',
          'Because wheel speeds are always negative',
          'To eliminate need for a Jacobian',
        ],
        correctIndex: 0,
        explanation: 'Angle wrapping prevents an error of $+2^\\circ$ across $\\pm 180^\\circ$ from appearing as $-358^\\circ$.',
      },
    }),

    makeLesson('m9', 13, {
      title: 'Extended Kalman Filtering (EKF)',
      durationMin: 15,
      objectives: [
        'Linearize nonlinear unicycle kinematics $F_k$ and range-bearing measurements $H_k$.',
        'Preserve symmetric positive semi-definite covariance via Joseph form.',
      ],
      conceptExplanation:
        'Because differential-drive motion ($\\cos\\theta, \\sin\\theta$) and range-bearing geometry ($\\sqrt{\\Delta x^2 + \\Delta y^2}, \\operatorname{atan2}$) are nonlinear, the EKF computes local Jacobians $F_k$ and $H_k$ around the current estimate to propagate covariance $P_k$ and fuse sensor innovations.',
      mathLatex: String.raw`P_{k|k-1} = F_k P_{k-1} F_k^T + Q_k, \qquad K_k = P_{k|k-1} H_k^T (H_k P_{k|k-1} H_k^T + R)^{-1}`,
      variables: [
        { symbol: 'F_k, H_k', meaning: 'Motion and range-bearing Jacobian matrices', unit: '—' },
        { symbol: 'P_k', meaning: '3×3 pose error covariance matrix', unit: 'm², rad²' },
        { symbol: 'K_k', meaning: 'Kalman gain balancing prediction vs measurement trust', unit: '—' },
      ],
      derivationSteps: [
        'Predict $\\hat{x}_{k|k-1}$ and grow uncertainty $P_{k|k-1} = F_k P_{k-1} F_k^T + Q_k$.',
        'Compute range-bearing prediction $\\hat{z} = [\\hat{r},\\, \\hat{\\phi}]^T$ toward visible landmark $(L_x, L_y)$.',
        'Apply gain $K_k$ and Joseph covariance update $(I - K H)P(I - K H)^T + K R K^T$.',
      ],
      engineeringInterpretation:
        'Joseph-form covariance updates guarantee symmetry and non-negative variances even under floating-point rounding.',
      commonMistakes: [
        'Accepting `NaN` or large outlier range readings without gating before updating state.',
      ],
      practicalExample:
        'Run the 12 s EKF Benchmark in `EKF` tab with `-5%` wheel bias and inspect RMS reduction vs raw odometry.',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-23',
      knowledgeCheck: {
        prompt: 'What happens to covariance diagonal entries $\\sigma_x^2, \\sigma_y^2$ during valid landmark updates?',
        options: [
          'They shrink as external observations reduce pose uncertainty',
          'They diverge exponentially to infinity',
          'They become strictly negative',
          'They remain identical to open-loop drift',
        ],
        correctIndex: 0,
        explanation: 'Information gain $K_k H_k P_{k|k-1}$ contracts state uncertainty during valid observations.',
      },
    }),

    makeLesson('m9', 14, {
      title: 'SLAM Foundations vs. Full SLAM',
      durationMin: 12,
      objectives: [
        'Explain why Simultaneous Localization and Mapping couples robot pose and map uncertainty.',
        'Distinguish known-pose occupancy mapping + known-map EKF from complete SLAM.',
      ],
      conceptExplanation:
        'Full SLAM simultaneously estimates BOTH the robot trajectory AND unknown landmark/occupancy map geometry while resolving loop closures across correlated state covariances. Running occupancy mapping with known pose OR EKF localization with a known map builds the mathematical foundations without solving joint map-pose optimization.',
      mathLatex: String.raw`p(\mathbf{x}_{1:t}, \mathbf{m} \mid \mathbf{z}_{1:t}, \mathbf{u}_{1:t}) \neq p(\mathbf{x}_{1:t} \mid \mathbf{z}, \mathbf{m}_{\text{known}}) \times p(\mathbf{m} \mid \mathbf{z}, \mathbf{x}_{\text{known}})`,
      variables: [
        { symbol: '\\mathbf{x}_{1:t}', meaning: 'Full robot trajectory history', unit: 'SE(2)' },
        { symbol: '\\mathbf{m}', meaning: 'Jointly estimated environment map', unit: '—' },
      ],
      derivationSteps: [
        'Study known-pose Occupancy Mapping (Feature D).',
        'Study known-map EKF Localization (Feature F).',
        'Recognize that real SLAM couples both problems via joint state estimation, data association, and loop-closure optimization.',
      ],
      engineeringInterpretation:
        'Honest engineering distinguishes modular foundations (mapping or localization alone) from coupled loop-closing SLAM systems.',
      commonMistakes: [
        'Labeling an occupancy grid updated with ground-truth poses as "SLAM".',
      ],
      practicalExample:
        'Compare `LiDAR` (mapping) vs `EKF` (localization) tabs to see how each assumes the other quantity as known reference.',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-23',
      knowledgeCheck: {
        prompt: 'Why is updating an occupancy grid using ground-truth poses NOT full SLAM?',
        options: [
          'Full SLAM must localize without ground-truth poses while simultaneously constructing an initially unknown map and closing loops',
          'Occupancy grids cannot use LiDAR rays',
          'SLAM forbids differential-drive robots',
          'EKF cannot compute cosines',
        ],
        correctIndex: 0,
        explanation: 'SLAM solves the coupled chicken-and-egg problem where neither pose nor map is initially known exactly.',
      },
    }),

    makeLesson('m9', 15, {
      title: 'Mobile Manipulation ($T_W^{\\text{tool}}$ Composition)',
      durationMin: 14,
      objectives: [
        'Compose mobile base pose, arm mount transform, and 6-DOF manipulator FK.',
        'Plan integrated navigate $\\to$ grasp $\\to$ transport $\\to$ place sequences.',
      ],
      conceptExplanation:
        'Mounting a 6R manipulator onto a mobile platform extends end-effector reach over an entire room. Forward kinematics multiplies the dynamic mobile base matrix $T_W^{\\text{base}}(x_b, y_b, \\theta_b)$ by static chassis mount $T_{\\text{base}}^0$ and arm chain $T_0^6(q_{\\text{arm}})$.',
      mathLatex: String.raw`T_W^{\text{tool}}(\mathbf{x}_b, q) = T_W^{\text{base}}(x_b, y_b, \theta_b)\,T_{\text{base}}^0\,T_0^6(q_{\text{arm}})`,
      variables: [
        { symbol: 'T_W^{\\text{base}}', meaning: 'Moving chassis base pose on World floor', unit: 'SE(3)' },
        { symbol: 'T_{\\text{base}}^0', meaning: 'Fixed chassis mounting pedestal offset to PUMA 560 shoulder', unit: 'SE(3)' },
      ],
      derivationSteps: [
        'Drive mobile base cleanly to workstation approach coordinates.',
        'Transform World object pick pose into onboard arm local base via $(T_W^{\\text{base}} T_{\\text{base}}^0)^{-1} T_W^{\\text{pick}}$.',
        'Solve World IK, bind $T_{\\text{ee}}^{\\text{obj}}$, retract arm, navigate to destination, and release.',
      ],
      engineeringInterpretation:
        'Carrying loads in a compact stowed arm configuration lowers base tipping moments and avoids corridor collisions during transit.',
      commonMistakes: [
        'Planning arm motion while assuming base frame $\\{0\\}$ stays frozen at the room origin.',
      ],
      practicalExample:
        'Open `MobArm` tab, click `Plan 7-Stage Mobile Pick & Place`, and scrub through stages 1–7.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-24',
      knowledgeCheck: {
        prompt: 'If the mobile base drives $+1.0\\text{ m}$ along $X_W$ while arm joints $q$ stay locked, how does end-effector World coordinate $p_{W,x}^{\\text{tool}}$ change?',
        options: [
          'It shifts identically by $+1.0\\text{ m}$',
          'It remains stationary',
          'It shifts by $-1.0\\text{ m}$',
          'It scales exponentially',
        ],
        correctIndex: 0,
        explanation: 'Pure world base translation adds directly to all attached arm link world coordinates.',
      },
    }),

    makeLesson('m9', 16, {
      title: 'Autonomous Navigation Experiments',
      durationMin: 12,
      objectives: [
        'Synthesize mapping, C-space planning, Pure Pursuit tracking, and EKF diagnostics end-to-end.',
      ],
      conceptExplanation:
        'Reliable autonomous navigation integrates four live subsystems: physical wheel-chassis kinematics, noisy LiDAR sensing into a log-odds grid, obstacle-inflated A* routing with shortcut validation, and bounded-curvature Pure Pursuit control.',
      mathLatex: String.raw`\text{Sense } (\mathbf{z}_t) \;\longrightarrow\; \text{Map } (l_t) \;\longrightarrow\; \text{Plan } (A^*) \;\longrightarrow\; \text{Control } (\kappa = 2 y_{\text{local}}/L_d^2)`,
      variables: [
        { symbol: '\\mathbf{z}_t', meaning: 'Planar LiDAR scan measurements', unit: 'm, rad' },
        { symbol: 'A^*', meaning: 'Optimal discrete C-space path search', unit: '—' },
      ],
      derivationSteps: [
        'Collect scans while moving to explore free space and detect walls.',
        'Inflate obstacles safely beyond robot radius $R_{\\text{robot}}$.',
        'Command Pure Pursuit along the verified smoothed route and monitor cross-track error.',
      ],
      engineeringInterpretation:
        'Weakness in any single link (e.g., high LiDAR noise, uninflated map, or oversized $L_d$) cascades directly into navigation collisions or goal misses.',
      commonMistakes: [
        'Commanding navigation before building sufficient map coverage under `Block Unknown` policy.',
      ],
      practicalExample:
        'Run Experiment 22 end-to-end across `LiDAR` and `Nav/A*` tabs and export a JSON/CSV lab report.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-22',
      knowledgeCheck: {
        prompt: 'Why might A* fail on a partially mapped arena when `Block Unknown` is active?',
        options: [
          'Unobserved corridors between start and goal remain classified as blocked obstacles until scanned',
          'Pure Pursuit forces infinite velocity',
          'Log-odds values cannot be negative',
          'LiDAR beams are always infinite',
        ],
        correctIndex: 0,
        explanation: 'Strict unknown-as-obstacle policies forbid traversing unscanned regions for safety.',
      },
    }),
  ],
};
