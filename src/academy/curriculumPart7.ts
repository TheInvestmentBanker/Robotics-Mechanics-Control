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

export const MODULE_11_SMART_FACTORY: LearningModule = {
  id: 'm11',
  order: 11,
  title: 'Industrial Robotics, Digital Twins & Smart Manufacturing',
  subtitle: 'Factory Layout Geometry, Multi-Robot Workstations, Conveyors, Discrete-Event Simulation, Scheduling, Quality, OEE, Faults & Workflows',
  lessons: [
    makeLesson('m11', 1, {
      title: 'Industrial Automation Fundamentals',
      durationMin: 11,
      objectives: [
        'Distinguish isolated single-robot kinematics from synchronized factory workcell automation.',
        'Identify sensing, actuation, buffering, and supervisory control layers cleanly.',
      ],
      conceptExplanation:
        'Modern manufacturing integrates individual robot manipulators into coordinated production lines combining material transport conveyors, photo-eye triggers, vision inspection arches, assembly cells, and supervisory dispatching. Separating continuous physical kinematics from discrete material-flow scheduling keeps cells modular, diagnosable, and scalable.',
      mathLatex: String.raw`\text{Line} = \langle \mathcal{F}_{\text{layout}},\; \{\text{WS}_j\},\; \{\text{Conv}_k\},\; \mathcal{Q}_{\text{events}},\; \pi_{\text{sched}} \rangle`,
      variables: [
        { symbol: '\\mathcal{F}_{\\text{layout}}', meaning: 'Shared factory floor coordinate frame and entity placement', unit: 'm, rad' },
        { symbol: '\\pi_{\\text{sched}}', meaning: 'Dispatching policy allocating ready operations to idle stations', unit: 'policy' },
      ],
      derivationSteps: [
        'Model physical stations and conveyors in a shared Factory World frame $\\{F\\}$.',
        'Decouple low-level continuous joint interpolation $q(t)$ from discrete start/completion event timestamps.',
        'Measure system-wide throughput and OEE directly from accumulated event counters.',
      ],
      engineeringInterpretation:
        'A fast robot arm mounted next to a starved or jammed conveyor cannot increase line throughput—factory engineering optimizes the complete flow bottleneck.',
      commonMistakes: [
        'Equating faster single-arm joint speed directly with higher plant output without analyzing upstream/downstream buffers.',
      ],
      practicalExample:
        'Switch to `Factory Studio -> Overview`, start the Smart Manufacturing Line, and watch stations, belts, sensors, and AGVs operate synchronously.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-30',
      knowledgeCheck: {
        prompt: 'Why must continuous robot trajectory execution be paired with discrete material-flow scheduling inside a smart factory?',
        options: [
          'Coordinating when parts arrive, pass inspection, and claim shared workstations determines line throughput and prevents starved or jammed buffers',
          'Discrete events eliminate the need for forward kinematics',
          'Conveyors automatically calibrate camera focal length',
          'Stations can teleport parts across belts without geometry',
        ],
        correctIndex: 0,
        explanation: 'Line output depends on coordinating discrete arrivals, buffering, and robot availability alongside real continuous motion.',
      },
    }),

    makeLesson('m11', 2, {
      title: 'Manufacturing Cells & Plant Topology',
      durationMin: 11,
      objectives: [
        'Compare linear sorting lines, U-shaped assembly cells, and AGV-fed job shops.',
        'Evaluate tradeoffs between dedicated hard automation and reprogrammable robot cells.',
      ],
      conceptExplanation:
        'Workcell topology governs both reachability and floor-space efficiency. A serial infeed-sort-assemble-QC-outfeed line streamlines unidirectional material flow with low buffer clutter, while adding an autonomous ground vehicle (AGV) links raw storage racks and manual rework stations dynamically across open aisles.',
      mathLatex: String.raw`\text{Cell Cycle Time } C_{\text{line}} = \max_{j=1..M} C_j \ge \frac{1}{\text{Throughput}_{\max}}`,
      variables: [
        { symbol: 'C_j', meaning: 'Effective cycle time per part at workstation $j$', unit: 's' },
        { symbol: 'C_{\\text{line}}', meaning: 'Paced bottleneck cycle time governing steady-state line rate', unit: 's/unit' },
      ],
      derivationSteps: [
        'Evaluate processing time at each serial station along the routing sequence.',
        'Identify the maximum-cycle station setting overall line pace.',
        'Compare template cells (Pick-Place, Sorting, Multi-Robot, Mobile Handling, Smart Line).',
      ],
      engineeringInterpretation:
        'Balancing processing times across SCARA sorting and PUMA assembly cells prevents excessive queueing ahead of any single robot.',
      commonMistakes: [
        'Designing workstations outside safety perimeter zones or beyond nominal manipulator reach radii.',
      ],
      practicalExample:
        'Cycle through all 5 starter templates in `Factory Studio -> Overview` and inspect spatial workstation topology.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-30',
      knowledgeCheck: {
        prompt: 'In an unbalanced serial flow line whose three stations take $2\\text{ s}$, $5\\text{ s}$, and $3\\text{ s}$ per part, what steady-state cycle time caps throughput?',
        options: ['$5\\text{ s/unit}$ ($12\\text{ units/min}$ max)', '$2\\text{ s/unit}$', '$10\\text{ s/unit}$', '$3.33\\text{ s/unit}$'],
        correctIndex: 0,
        explanation: 'A strictly serial line cannot complete finished items faster than its slowest ($5\\text{ s}$) bottleneck station.',
      },
    }),

    makeLesson('m11', 3, {
      title: 'Factory Coordinate Systems & Rigid Floor Registration',
      durationMin: 12,
      objectives: [
        'Map workstation, conveyor, and sensor coordinates cleanly via $T_F^{\\text{ent}} \\in SE(3)$.',
        'Enforce grid snapping and overlap validation in planar layouts.',
      ],
      conceptExplanation:
        'Every cell entity—pedestals, belts, racks, vision portals, safety borders—shares one Z-up right-handed Factory Frame $\\{F\\}$. Rotating a workstation pedestal by heading $\\theta_w$ maps its robot tool coordinates into factory space via $T_F^E = T_F^{\\text{ws}}(x_w, y_w, z_w, \\theta_w)\\,T_{\\text{ws}}^0\\,T_0^n(q)$, ensuring robot end-effectors meet conveyor lanes accurately.',
      mathLatex: String.raw`T_F^{\text{ws}} = \begin{bmatrix} R_z(\theta_w) & \mathbf{p}_w^F \\ \mathbf{0}^T & 1 \end{bmatrix}, \qquad \mathbf{p}_{\text{tool}}^F = T_F^{\text{ws}}\,T_{\text{ws}}^0\,T_0^n(q)\,[0,0,0,1]^T`,
      variables: [
        { symbol: '\\mathbf{p}_w^F', meaning: 'Workstation mount location on factory floor', unit: 'm' },
        { symbol: '\\theta_w', meaning: 'Workstation base orientation yaw about $+Z_F$', unit: 'rad' },
      ],
      derivationSteps: [
        'Snap planar entity positions $(x_w, y_w)$ cleanly to grid step $\\Delta g$.',
        'Apply $R_z(\\theta_w)$ before translating by workstation mount offset $T_{\\text{ws}}^0$.',
        'Verify pairwise footprint clearance and boundary limits in `validateFactoryLayout`.',
      ],
      engineeringInterpretation:
        'Consistent homogeneous transforms eliminate ad-hoc sign flips between belt objects and articulated arm endpoints.',
      commonMistakes: [
        'Rotating the pedestal visually in Three.js while leaving kinematic pickup offsets unrotated.',
      ],
      practicalExample:
        'Open `Factory Studio -> Designer`, move and rotate a workstation with Grid Snap enabled, then export & reload Layout JSON.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-30',
      knowledgeCheck: {
        prompt: 'Why must a factory digital twin compose pedestal rotation $R_z(\\theta_w)$ directly inside kinematic base transform $T_F^{\\text{ws}}$?',
        options: [
          'Rotating a robot pedestal physically rotates its joint-1 forward direction inside World coordinates',
          'Rotation matrix $R_z$ computes conveyor belt speed',
          'Grid snapping ignores entity orientations',
          'Pedestal rotation eliminates DH joint limits',
        ],
        correctIndex: 0,
        explanation: 'Articulated robot endpoints align with external belts only when base orientation is applied mathematically before DH FK.',
      },
    }),

    makeLesson('m11', 4, {
      title: 'Industrial Robot Workstations & Trajectory Execution',
      durationMin: 12,
      objectives: [
        'Configure any supported robot architecture (`Planar 2R`, `RRP`, `RPP`, `SCARA`, `PUMA 560`) inside factory cells.',
        'Trace finite workstation operating states (`Ready`, `Executing`, `Waiting`, `Blocked`, `Fault`, `Maintenance`).',
      ],
      conceptExplanation:
        'A production workstation wraps a physical manipulator with its envelope, compatible task capabilities, gripper ownership state, operating state machine, and planned joint-space trajectories $q(t)$. Rather than teleporting between poses, each task executes smooth continuous cubic joint segments computed from real DH kinematics.',
      mathLatex: String.raw`R_{\text{env}} \approx \sum_{i=1}^n \sqrt{a_i^2 + d_{i,\max}^2}, \qquad q(t) \in [q_{\min}, q_{\max}]`,
      variables: [
        { symbol: 'R_{\\text{env}}', meaning: 'Nominal workstation reach envelope radius', unit: 'm' },
        { symbol: 'q(t)', meaning: 'Continuous trajectory joint vector sampled per timestep', unit: 'rad / m' },
      ],
      derivationSteps: [
        'Select manipulator kinematics preset and transform conveyor pickup targets into station local frame.',
        'Verify reach & collision guard (`checkWorkstationReachAndCollision`) before gripping.',
        'Generate smooth joint trajectory $q(t)$ and interpolate strictly without teleportation.',
      ],
      engineeringInterpretation:
        'High-DOF PUMA 560 arms suit complex multi-axis assembly, whereas fast 4-DOF SCARA cells excel at vertical Z-quill pick-and-place sorting.',
      commonMistakes: [
        'Tele-snapping parts immediately to bins without waiting through station cycle duration and joint motion.',
      ],
      practicalExample:
        'In `Stations/Belt`, swap the Sorting robot between SCARA and PUMA 560 and toggle workstation Maintenance/Ready states.',
      visualizer: 'ik',
      relatedExperimentId: 'exp-31',
      knowledgeCheck: {
        prompt: 'Why is assigning a high-speed 4-DOF SCARA arm to vertical pick-and-sort stations common in electronics manufacturing?',
        options: [
          'Planar compliance and fast vertical prismatic quill actuation speed repetitive tabletop pick-and-place cycles',
          'SCARA robots possess 12 redundant joints',
          'SCARA arms require zero forward kinematics',
          'SCARA joints cannot encounter singularities anywhere',
        ],
        correctIndex: 0,
        explanation: 'SCARA geometry combines fast rotary horizontal reach with decoupled vertical Z insertion.',
      },
    }),

    makeLesson('m11', 5, {
      title: 'Conveyor Kinematics & Fixed-Timestep Belt Motion',
      durationMin: 12,
      objectives: [
        'Advance material positions $s(t + \\Delta t) = s(t) \\pm v_{\\text{belt}}\\Delta t$ deterministically in World frame.',
        'Support forward/reverse drives, speed adjustment, and minimum physical spacing between queued items.',
      ],
      conceptExplanation:
        'Each conveyor segment parameterizes one-dimensional travel $s \\in [0, L]$ mapped through its World start point $\\mathbf{p}_0$ and heading $\\theta_c$ onto 3D coordinates $\\mathbf{p}^F(s)$. Updating belt coordinates via fixed-timestep Euler progression with anti-overlap leading-item spacing keeps product queues realistic regardless of browser frame rate.',
      mathLatex: String.raw`s_k(t+\Delta t) = \min\!\big(s_k(t) + v_{\text{belt}}\,\Delta t,\; s_{k-1}(t+\Delta t) - d_{\min}\big)`,
      variables: [
        { symbol: 's_k', meaning: 'Metric distance of part $k$ from belt entry', unit: 'm' },
        { symbol: 'd_{\\min}', meaning: 'Minimum collision-free centerline spacing between parts', unit: 'm' },
      ],
      derivationSteps: [
        'Sort active belt items from leading exit toward trailing entry.',
        'Advance positions along heading $(\\cos\\theta_c, \\sin\\theta_c)$ scaled by belt direction (`+1 / -1 / 0`).',
        'Hold trailing items whenever downstream buffer is full or exit gate is blocked.',
      ],
      engineeringInterpretation:
        'Separating belt kinematics from React timers guarantees repeatable travel times under Pause, Single-Step, and 4x simulation speed.',
      commonMistakes: [
        'Driving belt motion with raw `requestAnimationFrame` deltas uncoupled from simulation time $t$.',
      ],
      practicalExample:
        'Open `Stations/Belt`, reverse a conveyor mid-run, watch items move backward safely to $s_{\\min}$, then resume forward drive.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-31',
      knowledgeCheck: {
        prompt: 'What prevents two parts on the same conveyor from overlapping into the same point when the downstream station blocks the exit?',
        options: [
          'Enforcing minimum inter-item spacing $s_{k-1} - d_{\\min}$ behind each leading item',
          'Deleting older products silently',
          'Doubling belt velocity automatically',
          'Disabling collision sensors',
        ],
        correctIndex: 0,
        explanation: 'Spacing bounds cause items to accumulate cleanly into an ordered queue instead of intersecting.',
      },
    }),

    makeLesson('m11', 6, {
      title: 'Material Handling, Photo-Eye Sensors & Routing',
      durationMin: 12,
      objectives: [
        'Trigger entry, presence, exit, and jam photo-eye sensors from actual object coordinates $s_k$.',
        'Validate connected straight/branched/merged conveyor topologies.',
      ],
      conceptExplanation:
        'Physical material-handling systems detect part passage using localized photo-eyes rather than omniscient pointers. Placing entry, midpoint object-detect, exit, and jam sensors at known belt coordinates $s_{\\text{sens}}$ triggers rising-edge simulation events whenever $|s_k - s_{\\text{sens}}| \\le \\delta$ or belt occupancy exceeds capacity.',
      mathLatex: String.raw`\text{Trigger}(t) \iff \exists\,k:\; |s_k(t) - s_{\text{sens}}| \le \delta_{\text{beam}} \;\land\; \neg\text{PrevTriggered}`,
      variables: [
        { symbol: 's_{\\text{sens}}', meaning: 'Fixed sensor mounting offset along conveyor belt', unit: 'm' },
        { symbol: '\\delta_{\\text{beam}}', meaning: 'Effective optical beam detection half-width', unit: 'm' },
      ],
      derivationSteps: [
        'Project simulated part coordinate $s_k$ against every belt sensor zone.',
        'Detect rising beam-break transitions to emit clean `SENSOR_TRIGGERED` discrete events.',
        'Route parts selectively across downstream accept vs reject branch gates.',
      ],
      engineeringInterpretation:
        'Rising-edge debouncing ensures one part triggers each sensor event cleanly once per passage rather than flooding logs every tick.',
      commonMistakes: [
        'Forgetting capacity/exit-free checks before transferring parts onto connected downstream segments.',
      ],
      practicalExample:
        'Observe the green photo-eye LEDs along conveyors flash amber in 3D as each colored block crosses entry, mid, and exit sensors.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-31',
      knowledgeCheck: {
        prompt: 'Why should photo-eye sensor events emit on rising-edge beam breaks rather than continuously on every simulation frame?',
        options: [
          'Emits one clean arrival/exit trigger per object crossing instead of flooding the discrete-event log continuously',
          'Allows negative simulation timestamps',
          'Removes the need for conveyor belts',
          'Increases robot payload mass automatically',
        ],
        correctIndex: 0,
        explanation: 'Edge-triggered sensing cleanly marks the instant an item enters a detection window.',
      },
    }),

    makeLesson('m11', 7, {
      title: 'Discrete-Event Simulation Architecture',
      durationMin: 13,
      objectives: [
        'Compare fixed-step hybrid simulation + priority event queues ordered by $(t, \\text{seq})$.',
        'Enforce bounded event loops, explicit cancellation, and seeded reproducibility.',
      ],
      conceptExplanation:
        'A discrete-event digital twin models instantaneous state changes (`PRODUCT_ARRIVED`, `ROBOT_TASK_STARTED`, `INSPECTION_REJECTED`) ordered strictly in a priority queue by timestamp $t$ and sequence tie-breaker $\\text{seq}$. Pairing this bounded queue (`MAX_EVENTS_PER_STEP`) with seeded PRNG guarantees exact reproducibility across identical seeds.',
      mathLatex: String.raw`e_a \prec e_b \iff (t_a < t_b) \;\lor\; \big(t_a = t_b \land \text{seq}_a < \text{seq}_b\big)`,
      variables: [
        { symbol: 't_a, \\text{seq}_a', meaning: 'Scheduled execution timestamp and monotonic tie-breaking ID', unit: 's, int' },
      ],
      derivationSteps: [
        'Reject past or non-finite event timestamps on insertion.',
        'Pop all non-cancelled events with $t_{\\text{event}} \\le t_{\\text{sim}}$ up to a strict per-step cap.',
        'Log state transitions with entity IDs so Pause, Single-Step, and Cancel behave deterministically.',
      ],
      engineeringInterpretation:
        'Deterministic tie-breaking prevents browser execution jitter from reordering simultaneous station completions.',
      commonMistakes: [
        'Using `Math.random()` or wall-clock `Date.now()` inside event timings, destroying experimental repeatability.',
      ],
      practicalExample:
        'Reset and step two runs with identical seed `2026` in `Overview` and verify identical completion timestamps.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-30',
      knowledgeCheck: {
        prompt: 'What protects a discrete-event factory simulation against accidental infinite zero-delay feedback loops?',
        options: [
          'Strict monotonic timestamps combined with a bounded `MAX_EVENTS_PER_STEP` execution cap',
          'Allowing negative event timestamps',
          'Removing priority ordering from the event queue',
          'Disabling cancellation support',
        ],
        correctIndex: 0,
        explanation: 'Capping per-step event pops and rejecting invalid timestamps guarantees bounded runtime.',
      },
    }),

    makeLesson('m11', 8, {
      title: 'Production Job Modeling & Product Catalogs',
      durationMin: 11,
      objectives: [
        'Define product variants with required components, ideal cycle time, and operation templates.',
        'Track job queues (`queued`, `waiting`, `active`, `completed`, `blocked`, `failed`).',
      ],
      conceptExplanation:
        'Manufacturing plants rarely run one identical item forever. Modeling distinct product types (`widget-alpha`, `sensor-beta`, `housing-amber`) pairs each part geometry and color with custom operation recipes, release dates, priorities, due times, and accumulated waiting vs processing times.',
      mathLatex: String.raw`\text{Flow Time } F_i = t_{i,\text{done}} - r_i = W_i + \sum_{m \in \text{Ops}(i)} p_{i,m}`,
      variables: [
        { symbol: 'r_i, t_{i,\\text{done}}', meaning: 'Job release time and final completion timestamp', unit: 's' },
        { symbol: 'W_i', meaning: 'Cumulative queue & block waiting duration for job $i$', unit: 's' },
      ],
      derivationSteps: [
        'Instantiate product jobs with priority and due window $d_i$.',
        'Monitor accumulated wait time whenever ready operations cannot claim an available resource.',
        'Verify completion status across all child operations before incrementing finished goods.',
      ],
      engineeringInterpretation:
        'Large ratios $W_i / F_i$ indicate queue congestion or workstation starvation rather than slow robot arm motion.',
      commonMistakes: [
        'Marking a job complete upon first pick instead of after final inspection and packaging.',
      ],
      practicalExample:
        'Queue custom urgent priority jobs mid-run in `Jobs/Sched` and inspect live progress bars and waiting times.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-32',
      knowledgeCheck: {
        prompt: 'If a job finishes at $t = 22.0\\text{ s}$ after releasing at $r_i = 4.0\\text{ s}$ with $7.0\\text{ s}$ total machining time, what was its flow time and waiting time?',
        options: [
          'Flow time $= 18.0\\text{ s}$, Waiting time $= 11.0\\text{ s}$',
          'Flow time $= 7.0\\text{ s}$, Waiting time $= 18.0\\text{ s}$',
          'Flow time $= 26.0\\text{ s}$, Waiting time $= 4.0\\text{ s}$',
          'Flow time $= 11.0\\text{ s}$, Waiting time $= 15.0\\text{ s}$',
        ],
        correctIndex: 0,
        explanation: '$F_i = 22 - 4 = 18\\text{ s}$, of which $18 - 7 = 11\\text{ s}$ was spent waiting/blocked.',
      },
    }),

    makeLesson('m11', 9, {
      title: 'Operation Dependencies & Predecessor Gating',
      durationMin: 12,
      objectives: [
        'Enforce directed acyclic precedence graphs across manufacturing steps.',
        'Prevent downstream assembly or QC execution before prerequisite steps succeed.',
      ],
      conceptExplanation:
        'Manufacturing steps follow strict causal order: raw inspection must precede robotic pick/sort, which precedes fixture assembly, final QC inspection, and packaging. Representing each job as a precedence DAG (`predecessorIds`) guarantees that no downstream workstation claims an operation prematurely.',
      mathLatex: String.raw`\text{Ready}(o) \iff \forall\,u \in \text{Pred}(o):\; \text{Status}(u) = \text{completed}`,
      variables: [
        { symbol: '\\text{Pred}(o)', meaning: 'Set of immediate prerequisite operation IDs for step $o$', unit: 'set' },
      ],
      derivationSteps: [
        'Initialize operations with `pending` or `ready` status depending on whether $\\text{Pred}(o) = \\emptyset$.',
        'Re-evaluate readiness only when a predecessor emits `ROBOT_TASK_COMPLETED`.',
        'Block dependent operations cleanly whenever upstream hardware faults occur.',
      ],
      engineeringInterpretation:
        'Strict predecessor gating eliminates race conditions where a packaging robot reaches into an empty bin.',
      commonMistakes: [
        'Dispatching operations solely by global step index instead of tracking per-job predecessor completion.',
      ],
      practicalExample:
        'Inspect how `pick-sort` remains locked until `vision-inspect` finishes in `Jobs/Sched`.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-32',
      knowledgeCheck: {
        prompt: 'Under strict predecessor gating, when may an `assemble` operation transition from `pending` to `ready`?',
        options: [
          'Only once all prerequisite operations (`pick-sort`, inspection) have status `completed`',
          'Immediately when the factory template loads',
          'Whenever any unrelated job completes',
          'Only after a conveyor jam occurs',
        ],
        correctIndex: 0,
        explanation: 'Every operation remains `pending` until 100% of its `predecessorIds` succeed.',
      },
    }),

    makeLesson('m11', 10, {
      title: 'Scheduling Policies: FCFS, SPT, EDD & Priority',
      durationMin: 13,
      objectives: [
        'Implement and contrast First-Come First-Served (`FCFS`), Shortest Processing Time (`SPT`), Earliest Due Date (`EDD`), and `PRIORITY` rules.',
        'Measure tradeoffs between average flow time, waiting time, and on-time delivery percentage.',
      ],
      conceptExplanation:
        'When multiple ready jobs compete for one scarce robot workstation, dispatching order shapes performance dramatically. `FCFS` preserves arrival fairness; `SPT` minimizes mean flow and waiting time empirically; `EDD` minimizes maximum lateness against deadlines $d_i$; `PRIORITY` guarantees urgent jobs pre-empt low-priority backlog.',
      mathLatex: String.raw`\pi_{\text{SPT}}: \min p_i, \qquad \pi_{\text{EDD}}: \min d_i, \qquad \pi_{\text{PRIO}}: \max w_i`,
      variables: [
        { symbol: 'p_i', meaning: 'Estimated operation processing duration', unit: 's' },
        { symbol: 'd_i', meaning: 'Committed due timestamp for job $i$', unit: 's' },
      ],
      derivationSteps: [
        'Collect all `ready` operations across waiting/active jobs.',
        'Sort deterministically using the active rule plus `(releaseTime, jobId)` tie-breakers.',
        'Run controlled 4-policy comparison studies over the identical layout and random seed.',
      ],
      engineeringInterpretation:
        'No single rule dominates all objectives simultaneously: SPT cuts average wait, whereas EDD raises on-time SLA compliance under tight deadlines.',
      commonMistakes: [
        'Changing seed or defect rates across runs when comparing scheduling policies.',
      ],
      practicalExample:
        'Click `Run 4-Policy Study` inside `Jobs/Sched` to benchmark all four algorithms across the same seed.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-32',
      knowledgeCheck: {
        prompt: 'Which classic single-machine dispatching rule provably minimizes mean flow time and average waiting time across static batches?',
        options: ['Shortest Processing Time (`SPT`)', 'First-Come First-Served (`FCFS`)', 'Longest Processing Time (`LPT`)', 'Random Shuffle'],
        correctIndex: 0,
        explanation: 'Dispatching shorter operations first frees the shared machine faster, cutting cumulative wait across remaining jobs.',
      },
    }),

    makeLesson('m11', 11, {
      title: 'Resource Allocation & Capability Matching',
      durationMin: 11,
      objectives: [
        'Match job task requirements against workstation capabilities and live occupancy.',
        'Load-balance multiple ready stations cleanly by accumulated busy time.',
      ],
      conceptExplanation:
        'Workstations cannot perform arbitrary tasks blindly: assembly operations require valid tooling/reach, whereas high-speed sorting operations target SCARA pickers. When multiple stations share capability, breaking ties toward the station with lower accumulated busy time balances wear and reduces queue spikes.',
      mathLatex: String.raw`j^* = \arg\min_{j \in \mathcal{W}_{\text{avail}}(o)} \text{BusyTime}(j)`,
      variables: [
        { symbol: '\\mathcal{W}_{\\text{avail}}(o)', meaning: 'Ready, unallocated workstations capable of operation $o$', unit: 'set' },
      ],
      derivationSteps: [
        'Filter workstations strictly to `state === ready` and `activeJobId === null`.',
        'Verify task capability match (with safe fallback when single-cell templates lack specialists).',
        'Assign least-busy compatible robot atomically.',
      ],
      engineeringInterpretation:
        'Mutual-exclusion locks (`activeJobId`) guarantee no two concurrent jobs ever command conflicting joint trajectories on one arm.',
      commonMistakes: [
        'Overwriting an executing workstation trajectory before its current pick-and-place releases the part.',
      ],
      practicalExample:
        'Check `Stations/Belt` busy times on parallel cells to see load distribution across runs.',
      visualizer: 'ik',
      relatedExperimentId: 'exp-31',
      knowledgeCheck: {
        prompt: 'Why should resource allocators strictly require `ws.state === ready` and `ws.activeJobId === null` before assigning a new operation?',
        options: [
          'Prevents mid-trajectory collisions, double ownership, and executing tasks on faulted or maintenance arms',
          'Doubles conveyor speed automatically',
          'Replaces safety zone boundaries',
          'Turns rejected parts back into accepted parts',
        ],
        correctIndex: 0,
        explanation: 'Mutual exclusion prevents corrupting an ongoing pick/transfer or issuing motion during maintenance.',
      },
    }),

    makeLesson('m11', 12, {
      title: 'Workstation Utilization & Bottleneck Analysis',
      durationMin: 12,
      objectives: [
        'Compute per-station utilization $U_j = T_{\\text{busy}, j} / T_{\\text{sim}}$.',
        'Identify active bottlenecks caused by slow cycle times or parallel faults.',
      ],
      conceptExplanation:
        'Utilization measures the fraction of simulated clock time a workstation actively executes manufacturing work versus sitting idle or faulted. When one station exhibits noticeably higher utilization alongside waiting upstream queues, it forms the active production bottleneck.',
      mathLatex: String.raw`U_j = \frac{T_{\text{busy}, j}}{T_{\text{sim}}} \times 100\%, \qquad j_{\text{bottle}} = \arg\max_j U_j`,
      variables: [
        { symbol: 'T_{\\text{busy}, j}', meaning: 'Total active execution seconds on workstation $j$', unit: 's' },
        { symbol: 'U_j', meaning: 'Workstation busy utilization percentage', unit: '%' },
      ],
      derivationSteps: [
        'Integrate `busyTimeS`, `idleTimeS`, and `downTimeS` per fixed step $\\Delta t$.',
        'Rank workstations by $U_j$ alongside waiting job count.',
        'Diagnose whether bottleneck stems from cycle duration vs faulted upstream capacity.',
      ],
      engineeringInterpretation:
        'Targeting $100\\%$ utilization blindly causes unbounded waiting delays once random defects or slight delays occur.',
      commonMistakes: [
        'Ignoring blocked/waiting downstream starved time when tuning robot cycle times.',
      ],
      practicalExample:
        'Adjust Cycle Scale in `Overview` and observe how the `Bottleneck Analysis` callout shifts dynamically in `Jobs/Sched`.',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-32',
      knowledgeCheck: {
        prompt: 'If workstation A accumulates $15.0\\text{ s}$ busy time during a $20.0\\text{ s}$ simulation run while workstation B sits at $8.0\\text{ s}$, what is workstation A utilization?',
        options: ['$75.0\\%$', '$40.0\\%$', '$133.3\\%$', '$50.0\\%$'],
        correctIndex: 0,
        explanation: '$U_A = 15.0 / 20.0 \\times 100\\% = 75.0\\%$.',
      },
    }),

    makeLesson('m11', 13, {
      title: 'Production Throughput & Flow Rate Physics (Little’s Law)',
      durationMin: 12,
      objectives: [
        'Calculate line throughput $\\text{TH} = N_{\\text{accepted}} / T_{\\text{sim}} \\times 60$ (units/min).',
        'Relate Work-In-Process ($\\text{WIP}$), throughput, and cycle time via Little’s Law.',
      ],
      conceptExplanation:
        'Little’s Law links three core factory metrics across steady-state operation: $\\text{WIP} = \\text{TH} \\times \\text{CT}$, meaning releasing excess raw parts faster than capacity does not boost throughput—it simply swells queued Work-In-Process and inflates cycle times.',
      mathLatex: String.raw`\text{WIP} = \text{TH} \times \text{CT}, \qquad \text{TH}_{\text{min}} = \frac{N_{\text{accepted}}}{T_{\text{sim}}} \times 60\;\;[\text{units/min}]`,
      variables: [
        { symbol: '\\text{TH}', meaning: 'Completed accepted output rate per minute', unit: 'units/min' },
        { symbol: '\\text{WIP}', meaning: 'Average items currently active inside the factory line', unit: 'units' },
      ],
      derivationSteps: [
        'Track instantaneous parts entering the conveyor vs completed accepted exits.',
        'Plot cumulative output and throughput/min across fixed time windows.',
        'Verify that increasing defect reject rate lowers good throughput proportionally.',
      ],
      engineeringInterpretation:
        'Controlling WIP levels keeps cycle times predictable and minimizes belt jam likelihood.',
      commonMistakes: [
        'Counting rejected scrap units inside good throughput KPIs.',
      ],
      practicalExample:
        'Inspect the live cyan output trend plot in `Twin/OEE` across varying conveyor speeds.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-34',
      knowledgeCheck: {
        prompt: 'By Little’s Law ($\\text{WIP} = \\text{TH} \\times \\text{CT}$), if a bottleneck caps throughput at $10\\text{ units/min}$ while WIP rises from $5$ to $10$ items, what happens to average cycle time $\\text{CT}$?',
        options: ['Doubles from $0.5\\text{ min}$ to $1.0\\text{ min}$', 'Halves to $0.25\\text{ min}$', 'Drops to zero', 'Unchanged'],
        correctIndex: 0,
        explanation: '$\\text{CT} = \\text{WIP} / \\text{TH}$; doubling inventory at fixed bottleneck capacity doubles lead time.',
      },
    }),

    makeLesson('m11', 14, {
      title: 'Cycle Time vs Makespan Tradeoffs',
      durationMin: 11,
      objectives: [
        'Distinguish individual job cycle time from total batch makespan $C_{\\max}$.',
        'Measure how priority scheduling shifts tail completion latencies.',
      ],
      conceptExplanation:
        'While average cycle time measures how quickly a typical job flows from arrival to storage, batch makespan $C_{\\max} = \\max_i C_i$ captures the wall-clock instant when the final job completes—crucial for batch shift scheduling and changeovers.',
      mathLatex: String.raw`C_{\max} = \max_{i=1..N} t_{i,\text{done}}, \qquad \overline{\text{CT}} = \frac{1}{N} \sum_{i=1}^N (t_{i,\text{done}} - t_{i,\text{start}})`,
      variables: [
        { symbol: 'C_{\\max}', meaning: 'Total makespan across an entire job batch', unit: 's' },
        { symbol: '\\overline{\\text{CT}}', meaning: 'Mean unit cycle time from first process to finish', unit: 's' },
      ],
      derivationSteps: [
        'Record `startedAtS` and `completedAtS` on every production job.',
        'Evaluate mean cycle time alongside batch makespan and on-time deadline count.',
      ],
      engineeringInterpretation:
        'Pipelines allow short average cycle spacing between successive units even when total makespan exceeds 30 seconds.',
      commonMistakes: [
        'Confusing makespan of 6 pipelined jobs with 6× a single unit’s cycle time.',
      ],
      practicalExample:
        'Compare individual job start/finish durations in the JSON Production Report exported from `Overview`.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-34',
      knowledgeCheck: {
        prompt: 'What quantity does batch Makespan ($C_{\\max}$) measure?',
        options: [
          'Total elapsed simulation time until the last job in the batch finishes completion',
          'Fastest single conveyor speed in meters/sec',
          'Camera horizontal field of view',
          'Percentage of rejected defects',
        ],
        correctIndex: 0,
        explanation: 'Makespan marks the final completion timestamp of the entire queued batch.',
      },
    }),

    makeLesson('m11', 15, {
      title: 'Vision Quality Inspection & Defect Honesty Model',
      durationMin: 12,
      objectives: [
        'Connect synthetic camera HSV color + shape verification directly into conveyor quality gates.',
        'Separate true simulated geometric vision checks from configurable synthetic defect probability.',
      ],
      conceptExplanation:
        'Quality gates evaluate each product at two distinct checkpoints: initial vision presence/color/shape verification via pinhole rendering + HSV segmentation + 8-connected components, and downstream quality acceptance sorting (`accepted`, `rework`, `rejected`). Any injected synthetic defect rate is explicitly logged as a configurable educational parameter rather than real physical surface inspection.',
      mathLatex: String.raw`\text{Quality Yield } Q = \frac{N_{\text{accepted}}}{N_{\text{accepted}} + N_{\text{rejected}} + N_{\text{rework}}}`,
      variables: [
        { symbol: 'Q', meaning: 'First-pass good unit ratio entering OEE calculation', unit: 'ratio [0..1]' },
      ],
      derivationSteps: [
        'Run HSV + blob geometry detection when parts reach vision portals.',
        'Evaluate configurable seeded defect gate for QC accept/rework/reject branching.',
        'Divert rejected units visibly into the Red Reject Bin (`bin-reject`).',
      ],
      engineeringInterpretation:
        'Rework vs scrap routing changes cost dramatically in real plants; explicitly modeling both builds systems intuition.',
      commonMistakes: [
        'Presenting randomized defect injection as real micro-fracture computer vision.',
      ],
      practicalExample:
        'Open `QC/Faults`, sweep Synthetic Defect Rate to 40%, and watch red units divert cleanly to Reject Bin.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-33',
      knowledgeCheck: {
        prompt: 'Why should an educational factory digital twin separate deterministic HSV color/shape detection from configurable defect injection probability?',
        options: [
          'Ensures technical honesty by clearly separating verified 3D projection/HSV geometry from synthetic surface-defect probabilities',
          'Forces every item into Reject Bin automatically',
          'Disables quality percentage metrics inside OEE',
          'Replaces connected components with cloud APIs',
        ],
        correctIndex: 0,
        explanation: 'Explicitly documenting synthetic defect rates avoids overclaiming industrial AOI scratch inspection.',
      },
    }),

    makeLesson('m11', 16, {
      title: 'OEE Fundamentals (Availability × Performance × Quality)',
      durationMin: 13,
      objectives: [
        'Compute Availability, Performance, Quality, and Overall Equipment Effectiveness (`OEE`) strictly from simulation data.',
        'Diagnose which of the Three Losses hurts OEE most during specific experiments.',
      ],
      conceptExplanation:
        'Overall Equipment Effectiveness decomposes manufacturing efficiency into three clear ratios: **Availability** (operating time vs planned time minus downtime), **Performance** (actual output rate vs ideal cycle time), and **Quality** (accepted units vs total units). Any station fault, slow belt, or high defect rate drives its corresponding pillar down multiplicatively.',
      mathLatex: String.raw`\text{OEE} = A \times P \times Q = \left(\frac{T_{\text{run}}}{T_{\text{plan}}}\right) \times \left(\frac{C_{\text{ideal}}\,N_{\text{tot}}}{T_{\text{run,net}}}\right) \times \left(\frac{N_{\text{acc}}}{N_{\text{tot}}}\right)`,
      variables: [
        { symbol: 'A, P, Q', meaning: 'Availability, Performance, and Quality factors bounded in $[0, 1]$', unit: 'ratio' },
      ],
      derivationSteps: [
        'Accumulate total downtime $T_{\\text{down}}$ across faulted/blocked stations.',
        'Compare processed units against theoretical ideal unit cycle time.',
        'Multiply $A \\times P \\times Q$ and inspect time-series OEE evolution in `Twin/OEE`.',
      ],
      engineeringInterpretation:
        'Because OEE is multiplicative, losing $20\\%$ on Availability, $20\\%$ on Performance, and $20\\%$ on Quality yields $0.8^3 = 51.2\\%$ OEE—far worse than any single loss suggests.',
      commonMistakes: [
        'Reporting simulated educational OEE numbers as validated physical factory benchmarks.',
      ],
      practicalExample:
        'Monitor `Twin/OEE` gauges while injecting a 10-second workstation fault and observe Availability pull OEE downward.',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-34',
      knowledgeCheck: {
        prompt: 'A simulated factory cell runs at Availability $= 90\\%$, Performance $= 80\\%$, and Quality $= 90\\%$. What is its OEE?',
        options: ['$64.8\\%$', '$86.7\\%$', '$80.0\\%$', '$72.0\\%$'],
        correctIndex: 0,
        explanation: '$\\text{OEE} = 0.90 \\times 0.80 \\times 0.90 = 0.648 = 64.8\\%$.',
      },
    }),

    makeLesson('m11', 17, {
      title: 'Industrial Fault Management & Recovery Mechanics',
      durationMin: 12,
      objectives: [
        'Analyze system impact of conveyor jams, station faults, sensor failures, material shortages, and controller comm drops.',
        'Verify material preservation, job blocking, reassignment, and safe recovery.',
      ],
      conceptExplanation:
        'Industrial reliability requires explicit fault containment: when a conveyor jams or a workstation drive faults, affected operations halt without dropping material state, dependent operations block cleanly, pending station events cancel safely, and eligible tasks reroute or resume immediately after technician reset recovery.',
      mathLatex: String.raw`\text{Fault}(e) \implies \text{Hold}(e),\;\text{PreserveMaterial},\;\text{CancelEvents}(e) \xrightarrow{\text{Reset}} \text{Ready}(e)`,
      variables: [
        { symbol: '\\text{CancelEvents}(e)', meaning: 'Atomic removal of stale scheduled completion events for faulted entity $e$', unit: 'events' },
      ],
      derivationSteps: [
        'Transition affected asset to `fault` / `jammed` state and record fault ledger entry.',
        'Return interrupted operation safely to `ready` and re-attach workpiece onto conveyor.',
        'Execute `recoverFactoryFault` to clear fault state and unblock queued jobs.',
      ],
      engineeringInterpretation:
        'Cancelling stale scheduled events prevents phantom completion notifications after a machine faults mid-operation.',
      commonMistakes: [
        'Leaving scheduled completion timers active after tripping an emergency fault on a robot station.',
      ],
      practicalExample:
        'Inject `Workstation Fault` and `Conveyor Jam` in `QC/Faults`, observe waiting/downtime grow, then click `Recover All`.',
      visualizer: 'collision' === 'collision' ? 'dynamics' : 'dynamics',
      relatedExperimentId: 'exp-33',
      knowledgeCheck: {
        prompt: 'When a workstation enters `FAULT` mid-pick, what must happen to its pending scheduled `ROBOT_TASK_COMPLETED` event?',
        options: [
          'Cancel the stale completion event and preserve/return the workpiece so it is not falsely marked completed',
          'Let the phantom timer complete the part while faulted',
          'Delete the entire job record permanently',
          'Reset simulation clock back to 0.0 s automatically',
        ],
        correctIndex: 0,
        explanation: 'Cancelling stale future events prevents phantom completions and keeps digital twin state truthful.',
      },
    }),

    makeLesson('m11', 18, {
      title: 'Executable Workflow Graphs & DAG Validation',
      durationMin: 12,
      objectives: [
        'Design production pipelines visually using typed nodes (`Start`, `Input`, `Belt`, `Inspect`, `Robot`, `Assembly`, `Sort`, `Storage`, `End`).',
        'Detect structural faults (missing links, unreachable nodes, cycles, invalid stations) before compiling to simulation ops.',
      ],
      conceptExplanation:
        'Graphical production workflows must not be passive drawing toys. Validating node connectivity via topological cycle checking (Kahn’s algorithm) and reachability traversal ensures every workflow either surfaces exact diagnostics or compiles deterministically into executable predecessor-gated `ProductionOperationTemplate` steps inside the live engine.',
      mathLatex: String.raw`\text{Workflow } G=(V,E) \xrightarrow{\text{Validate DAG + Assign}} \{\text{Op}_1, \dots, \text{Op}_m\} \hookrightarrow \text{FactorySim}`,
      variables: [
        { symbol: 'G=(V,E)', meaning: 'Directed production graph of typed station nodes and edges', unit: 'DAG' },
      ],
      derivationSteps: [
        'Verify single `Start`, at least one `End`, no outgoing dead-ends, and reachable nodes.',
        'Run Kahn’s topological sort to reject forbidden cyclic dependencies cleanly.',
        'Compile ordered steps directly into active factory job templates.',
      ],
      engineeringInterpretation:
        'Topological compilation closes the loop cleanly between visual engineering design and discrete-event simulation execution.',
      commonMistakes: [
        'Rendering static node diagrams decoupled from the simulator execution queue.',
      ],
      practicalExample:
        'Open `Factory Studio -> Workflow`, add a custom node, connect it into the graph, click `Validate, Compile & Apply`, and run jobs.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-35',
      knowledgeCheck: {
        prompt: 'Why does the visual workflow compiler run Kahn’s topological sort before compiling nodes into production operations?',
        options: [
          'To detect invalid cyclic dependency loops and produce a valid causal execution ordering',
          'To compute 3D forward kinematics joint angles',
          'To calibrate camera intrinsic matrix $K$',
          'To inject random defects',
        ],
        correctIndex: 0,
        explanation: 'A cyclic operation dependency can never satisfy all predecessors; topological sort detects cycles immediately.',
      },
    }),

    makeLesson('m11', 19, {
      title: 'Digital Twin Synchronization & Real-Time Architecture',
      durationMin: 12,
      objectives: [
        'Separate pure mathematical simulation state (`src/simulation/`) cleanly from WebGL rendering and React dashboards.',
        'Trace telemetry propagation from events to live charts and 3D entities.',
      ],
      conceptExplanation:
        'A responsive industrial Digital Twin isolates authoritative physics/discrete-event logic cleanly from browser render loops. Each WebGL frame queries the simulation state for updated workstation poses $q(t)$, conveyor belt coordinates, sensor LED states, AGV position, and OEE metrics—preserving deterministic outputs regardless of GPU FPS drops.',
      mathLatex: String.raw`\text{Pure Engine } \xrightarrow{\text{Snapshot State}} \text{Three.js Scene } + \text{ KPI Telemetry}`,
      variables: [
        { symbol: '\\text{Pure Engine}', meaning: 'Frame-rate-independent fixed-timestep discrete-event state machine', unit: 'TS module' },
      ],
      derivationSteps: [
        'Keep `src/math/factory/` and `src/simulation/` completely free of Three.js/React/DOM imports.',
        'Dispose GPU buffers/materials deterministically across tab transitions.',
        'Drive charts strictly from recorded `metricHistory` telemetry rather than hardcoded curves.',
      ],
      engineeringInterpretation:
        'Pure separation lets automated offline tests run hundred-second manufacturing benchmarks in milliseconds without a browser.',
      commonMistakes: [
        'Putting conveyor movement or OEE math directly inside React component `useEffect` timers.',
      ],
      practicalExample:
        'Pause the 3D simulation, click `Step` repeatedly, and watch OEE, 3D arms, sensors, and charts advance synchronously step-by-step.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-34',
      knowledgeCheck: {
        prompt: 'What key software engineering benefit comes from keeping `src/math/factory/` and `src/simulation/` free of React and Three.js imports?',
        options: [
          'Deterministic simulation behavior can be verified directly via headless unit tests independent of browser FPS or DOM state',
          'Disables WebGL 3D rendering in the browser',
          'Requires external cloud servers for kinematics',
          'Eliminates conveyor speed limits',
        ],
        correctIndex: 0,
        explanation: 'Decoupling math and simulation allows ultra-fast, reproducible automated verification and clean 3D visualization.',
      },
    }),

    makeLesson('m11', 20, {
      title: 'Integrated Smart Factory Production & Engineering Boundaries',
      durationMin: 13,
      objectives: [
        'Run and audit an end-to-end automated manufacturing & sorting line uniting vision, robotics, conveyors, scheduling, and OEE.',
        'Articulate clear engineering boundaries between educational simulation and physical PLC hardware cells.',
      ],
      conceptExplanation:
        'Bringing everything together, our centerpiece Automated Component Manufacturing & Sorting Line simulates raw material arrival, entry/mid/exit photo-eyes, HSV vision inspection, SCARA sorting, PUMA 560 assembly, QC accept/rework/reject routing, packaging, AGV transport, and OEE analytics—all deterministically at ₹0 offline cost, without falsely claiming industrial OPC-UA/PLC safety certification.',
      mathLatex: String.raw`\text{Arrival} \to \text{Belt} \to \text{Vision} \to \text{SCARA} \to \text{PUMA} \to \text{QC} \to \text{Package} \to \text{KPI/Report}`,
      variables: [
        { symbol: '\\text{Report}', meaning: 'Auditable JSON telemetry capturing jobs, faults, bottlenecks & OEE', unit: 'JSON' },
      ],
      derivationSteps: [
        'Configure batch size, conveyor speed, scheduling rule, and synthetic defect rate.',
        'Execute full smart line end-to-end and verify completed jobs + reject bin counts balance.',
        'Export structured JSON Production Report documenting all parameters and results.',
      ],
      engineeringInterpretation:
        'Understanding both capabilities and modeling boundaries—simulated physics without hard real-time PLC fieldbus determinism or force press-fit—is the hallmark of mature robotics systems design.',
      commonMistakes: [
        'Overclaiming simulated OEE scores or kinematic collision proxies as ISO safety-certified industrial validation.',
      ],
      practicalExample:
        'Run the full `Automated Component Manufacturing & Sorting Line` in `Factory Studio`, compare FCFS vs SPT, and export the final Production Report.',
      visualizer: 'ik',
      relatedExperimentId: 'exp-35',
      knowledgeCheck: {
        prompt: 'Which honest distinction should always be documented when presenting this educational Smart Factory Studio?',
        options: [
          'It models deterministic discrete-event flows, kinematics, and OEE educationally—not certified PLC fieldbus communication or physical force press-fit physics',
          'It prohibits conveyor speed adjustments',
          'It requires proprietary paid CAD models',
          'It only runs kinematics for 1 robot arm',
        ],
        correctIndex: 0,
        explanation: 'Transparent documentation clearly separates validated kinematics/discrete-event math from physical plant PLC hardware.',
      },
    }),
  ],
};
