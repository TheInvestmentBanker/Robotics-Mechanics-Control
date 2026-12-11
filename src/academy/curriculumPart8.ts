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

export const MODULE_12_PLC_AUTOMATION: LearningModule = {
  id: 'm12',
  order: 12,
  title: 'Industrial PLC Programming & Automation Control',
  subtitle: 'Virtual PLC Scan Cycles, Digital/Analog I/O, Ladder Logic, Timers/Counters, FBD, SFC, Interlocks, Robot Sequencing & HMI/Alarms',
  lessons: [
    makeLesson('m12', 1, {
      title: 'Industrial Control System Fundamentals',
      durationMin: 11,
      objectives: [
        'Contrast supervisory manufacturing scheduling with cyclic real-time PLC automation control.',
        'Identify field sensors, discrete actuators, analog drives, and operator HMIs.',
      ],
      conceptExplanation:
        'Industrial workcells rely on Programmable Logic Controllers (PLCs) to read discrete photo-eyes and safety interlocks cyclically, evaluate deterministic Boolean and timing logic, and command conveyor drives, diverter gates, and robot cycle triggers reliably without manual intervention.',
      mathLatex: String.raw`\mathbf{u}_k = \mathcal{P}\!\left(\mathbf{x}_k^{\text{snap}},\,\mathbf{m}_{k-1},\,\Delta t_{\text{scan}}\right)`,
      variables: [
        { symbol: '\\mathbf{x}_k^{\\text{snap}}', meaning: 'Frozen input image snapshot sampled at scan start', unit: 'bool/real' },
        { symbol: '\\Delta t_{\\text{scan}}', meaning: 'Fixed virtual controller scan interval', unit: 's' },
      ],
      derivationSteps: [
        'Sample plant sensor inputs (`%IX`, `%IW`) into an immutable scan snapshot.',
        'Evaluate sequential ladder rungs and function blocks deterministically.',
        'Commit permitted outputs (`%QX`, `%QW`) to physical/simulated cell equipment.',
      ],
      engineeringInterpretation:
        'Using one deterministic clock shared between the virtual PLC and Smart Factory prevents timing drift across pause, step, and fast-forward modes.',
      commonMistakes: [
        'Assuming browser `setTimeout` triggers approximate deterministic industrial scan cycles.',
      ],
      practicalExample:
        'Open `PLC Studio -> HMI Panel`, click `Start Automated Cell`, and watch live controller scans orchestrate `Factory Studio`.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-36',
      knowledgeCheck: {
        prompt: 'Why must a deterministic educational PLC runtime read inputs into a frozen snapshot before evaluating rungs?',
        options: [
          'So mid-scan field changes never cause contradictory true/false evaluations of the same contact on different rungs',
          'To force conveyors to run permanently backward',
          'To skip alarm logging',
          'To replace inverse kinematics',
        ],
        correctIndex: 0,
        explanation: 'A frozen scan snapshot guarantees consistent Boolean logic across every rung in that scan.',
      },
    }),

    makeLesson('m12', 2, {
      title: 'Virtual PLC Architecture & Controller Modes',
      durationMin: 11,
      objectives: [
        'Inspect PLC memory tables (`%IX` inputs, `%QX` outputs, `%MX` internal bits, timers, counters).',
        'Enforce clean mode transitions across `STOP`, `RUN`, `PAUSE`, and `FAULT`.',
      ],
      conceptExplanation:
        'Every controller owns isolated image tables, validation diagnostics, and operating modes. Transitioning to `STOP` or `FAULT` immediately halts program execution and clears active actuator coils cleanly; recovering from `FAULT` strictly requires resetting through `STOP` before re-entering `RUN`.',
      mathLatex: String.raw`\text{FAULT} \xrightarrow{\text{Reset Only}} \text{STOP} \xrightarrow{\text{Permissive}} \text{RUN}`,
      variables: [
        { symbol: '\\text{Mode}', meaning: 'Controller lifecycle state (`STOP | RUN | PAUSE | FAULT`)', unit: 'enum' },
      ],
      derivationSteps: [
        'Verify program syntax and conflicting coil assignments prior to `RUN`.',
        'Disallow direct `FAULT -> RUN` transitions without explicit reset through `STOP`.',
      ],
      engineeringInterpretation:
        'Mandatory `STOP` clearing prevents unexpected machinery jumps the instant a transient fault self-clears.',
      commonMistakes: [
        'Leaving `%QX` motor outputs latched `true` after switching a PLC to `STOP`.',
      ],
      practicalExample:
        'Toggle `RUN / PAUSE / STOP` in the top PLC Studio toolbar and observe output clearing behavior.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-36',
      knowledgeCheck: {
        prompt: 'What must happen to active actuator coils when a virtual PLC enters `STOP` or `FAULT`?',
        options: [
          'Execution halts immediately and non-retentive motor/actuator outputs are cleared safely',
          'Conveyors accelerate to double speed',
          'Alarms delete automatically from history',
          'Analog ranges invert sign',
        ],
        correctIndex: 0,
        explanation: 'A stopped or faulted PLC never executes rungs or keeps motor drive coils energized.',
      },
    }),

    makeLesson('m12', 3, {
      title: 'The Deterministic PLC Scan Cycle',
      durationMin: 12,
      objectives: [
        'Trace all 7 ordered scan phases: Read Snapshot -> Execute Ladder -> Update Timers/Counters -> FBD/SFC -> Interlock Gate -> Robot Seq -> Diagnostics.',
        'Contrast sequential left-to-right/top-to-bottom scan execution with event-driven software.',
      ],
      conceptExplanation:
        'Unlike concurrent GUI callbacks, a PLC executes sequentially top-to-bottom every fixed interval $\\Delta t_{\\text{scan}}$. Because rung $k+1$ sees internal `%MX` updates written by rung $k$ immediately while `%IX` remains locked to the start-of-scan snapshot, ordering rungs intentionally produces predictable seal-in and fault behavior.',
      mathLatex: String.raw`t_{s+1} = t_s + \Delta t_{\text{scan}}, \qquad \text{Scan} = (\text{Snap} \to \text{Ladder} \to \text{FBD/SFC} \to \text{Interlocks} \to \text{Outputs})`,
      variables: [
        { symbol: 't_s', meaning: 'Discrete scan timestamp synchronized with factory clock', unit: 's' },
      ],
      derivationSteps: [
        'Step `Scan 1x` in PLC Studio while watching diagnostics scan counter increment monotonically.',
        'Trace seal-in `%MX0.0` propagating from Rung 1 immediately into Rung 2 (`%QX0.0`) within the same scan.',
      ],
      engineeringInterpretation:
        'Coupling fixed PLC scans cleanly inside the existing factory simulation clock avoids dual non-synchronized loops.',
      commonMistakes: [
        'Assuming timers run continuously in wall-clock time while paused in scan debugging.',
      ],
      practicalExample:
        'Use `Scan 1x` and `Step Coupled (0.2s)` to inspect single-scan state progression deterministically.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-36',
      knowledgeCheck: {
        prompt: 'Within a single scan cycle, when can Rung 2 observe a memory bit `%MX0.0` set by Rung 1?',
        options: [
          'Immediately in the very same scan because rungs execute sequentially top-to-bottom',
          'Never until 10 seconds later',
          'Only after power cycling the browser',
          'Only if `%MX0.0` is an analog voltage',
        ],
        correctIndex: 0,
        explanation: 'Internal `%MX` memory updates sequentially from rung to rung inside each scan.',
      },
    }),

    makeLesson('m12', 4, {
      title: 'Digital Inputs, Outputs & Input Forcing',
      durationMin: 11,
      objectives: [
        'Configure discrete `%IX` inputs and `%QX` outputs bound to virtual sensors and motors.',
        'Distinguish **SIMULATED** live field states from **FORCED** manual test overrides.',
      ],
      conceptExplanation:
        'Digital channels map physical switches, photo-eyes, guard doors, start/stop buttons, motor starters, and stack lights to boolean addresses (`%IX0.0`, `%QX0.0`). During troubleshooting, engineers temporarily **Force** inputs `TRUE` or `FALSE` to isolate sensor wiring from program logic—always flagging forced points visibly.',
      mathLatex: String.raw`\text{Snap}[a] = \begin{cases} \text{ForceVal}[a] & \text{if Forced}[a] = \text{true} \\ \text{FieldSim}[a] & \text{otherwise} \end{cases}`,
      variables: [
        { symbol: '\\text{Forced}[a]', meaning: 'Explicit test override flag distinguishing diagnostic forcing from live plant signals', unit: 'bool' },
      ],
      derivationSteps: [
        'Inspect natural factory sensor transitions in `I/O & Analog`.',
        'Force `%IX0.3` (`Entry_Part_Sensor`) TRUE and verify timer `T1` starts accumulating in Ladder.',
        'Unforce afterward to restore true simulation feedback.',
      ],
      engineeringInterpretation:
        'Remembering to remove diagnostic forces prevents running equipment blind to broken sensors.',
      commonMistakes: [
        'Leaving forced bits unnoticed, masking real factory photo-eye triggers.',
      ],
      practicalExample:
        'Toggle `Force` and `Flip` on `%IX0.3` in `I/O & Analog` while watching `PLC & Ladder` highlight green.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-37',
      knowledgeCheck: {
        prompt: 'Why should an HMI/PLC I/O monitor clearly display `FORCED` badges next to overridden points?',
        options: [
          'So operators never confuse artificial diagnostic overrides with authentic field sensor measurements',
          'To delete analog signals automatically',
          'To disable Start buttons permanently',
          'To skip timer accumulation',
        ],
        correctIndex: 0,
        explanation: 'Explicit force badges safeguard troubleshooting integrity by showing overridden vs live signals.',
      },
    }),

    makeLesson('m12', 5, {
      title: 'Analog I/O: 0–10 V, 4–20 mA & Engineering Scaling',
      durationMin: 12,
      objectives: [
        'Convert simulated raw voltage (`0–10 V`) and current (`4–20 mA`) signals into engineering units (m/s, A).',
        'Explain why live-zero `4–20 mA` detects open-wire breaks (`< 3.6 mA`).',
      ],
      conceptExplanation:
        'Analog channels map continuous sensor measurements linearly from raw electrical span `[rawMin, rawMax]` into physical units `[engMin, engMax]`. Unlike `0–10 V` where $0\\text{ V}$ could mean either zero speed or a cut wire, `4–20 mA` live-zero transmitters drop below $3.6\\text{ mA}$ cleanly to flag wire-break faults.',
      mathLatex: String.raw`y_{\text{eng}} = y_{\min} + \frac{\operatorname{clamp}(x_{\text{raw}}, x_{\min}, x_{\max}) - x_{\min}}{x_{\max} - x_{\min}}\,(y_{\max} - y_{\min})`,
      variables: [
        { symbol: 'x_{\\text{raw}}', meaning: 'Simulated electrical transmitter signal ($0$–$10\\text{ V}$ or $4$–$20\\text{ mA}$)', unit: 'V / mA' },
        { symbol: 'y_{\\text{eng}}', meaning: 'Scaled process engineering quantity (speed, current)', unit: 'm/s / A' },
      ],
      derivationSteps: [
        'Normalize raw signal to $[0, 1]$ after range validation ($x_{\\max} > x_{\\min}$).',
        'Flag open-loop wire-break alarm whenever a `4–20 mA` channel drops below $3.6\\text{ mA}$.',
      ],
      engineeringInterpretation:
        'Current loops tolerate long factory cable voltage drops cleanly and self-diagnose open circuits via live-zero thresholds.',
      commonMistakes: [
        'Using `rawMin >= rawMax` or skipping clamping on out-of-range inputs.',
      ],
      practicalExample:
        'Slide `%IW1` (`Drive_Current_mA`) below $3.6\\text{ mA}$ in `I/O & Analog` to observe immediate `WIRE BREAK` alarm diagnostics.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-37',
      knowledgeCheck: {
        prompt: 'A `4–20 mA` motor load channel scales linearly to `0–16 A`. What load current corresponds to $12.0\\text{ mA}$ raw signal?',
        options: ['$8.0\\text{ A}$', '$12.0\\text{ A}$', '$4.0\\text{ A}$', '$16.0\\text{ A}$'],
        correctIndex: 0,
        explanation: 'Normalized fraction $= (12 - 4) / (20 - 4) = 0.5$, giving $0.5 \\times 16 = 8.0\\text{ A}$.',
      },
    }),

    makeLesson('m12', 6, {
      title: 'Relay Logic Origins & Normally-Open vs Normally-Closed Contacts',
      durationMin: 11,
      objectives: [
        'Trace physical electromechanical relay coils to programmable NO/NC ladder contacts.',
        'Explain why physical Stop pushbuttons and E-Stops wire Normally Closed (NC) for fail-safe broken-wire detection.',
      ],
      conceptExplanation:
        'Ladder logic evolved directly from physical relay schematics: vertical power rails feed horizontal rungs through series and parallel contact networks to output coils. Critical Stop and E-Stop buttons are wired **fail-safe**: healthy unpressed state supplies `TRUE` to PLC input `%IX0.1` / `%IX1.1`, so any broken cable drops power automatically.',
      mathLatex: String.raw`\text{NO}(x) = x, \qquad \text{NC}(x) = \neg x`,
      variables: [
        { symbol: '\\text{NO}(x)', meaning: 'Conducts power when boolean operand $x = 1$', unit: 'bool' },
        { symbol: '\\text{NC}(x)', meaning: 'Conducts power when boolean operand $x = 0$', unit: 'bool' },
      ],
      derivationSteps: [
        'Inspect `%IX0.1 Stop_PB_NC` and `%IX1.1 EStop_Healthy_NC` defaulting `TRUE` (`1`) in Rung 1.',
        'Trace how breaking either circuit drops seal-in coil `%MX0.0` cleanly.',
      ],
      engineeringInterpretation:
        'Double inversion between NC field buttons and NO ladder contacts ensures broken sensor wires fail safely toward stop rather than unsafe start.',
      commonMistakes: [
        'Wiring a Stop button Normally Open so an unplugged cable prevents stopping the machine.',
      ],
      practicalExample:
        'Press `STOP PB` in `HMI Panel` and watch Rung 1 lose power-flow illumination immediately.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-36',
      knowledgeCheck: {
        prompt: 'Why is a physical Stop pushbutton typically wired Normally Closed (`TRUE` when unpressed) into a PLC input evaluated with an `NO` contact?',
        options: [
          'If the Stop button wire breaks or disconnects, the input drops `FALSE`, stopping the seal-in circuit fail-safely',
          'Because NO contacts consume less computer RAM',
          'Because Stop buttons cannot conduct current',
          'To bypass conveyor jam alarms',
        ],
        correctIndex: 0,
        explanation: 'Fail-safe wiring drops signal to `0` on wire loss so interruption always triggers Stop.',
      },
    }),

    makeLesson('m12', 7, {
      title: 'Ladder Diagram Fundamentals & Power-Flow Evaluation',
      durationMin: 12,
      objectives: [
        'Parse ladder programs into typed rungs (`series`, `parallel`, `contact`, `timer`, `counter`, `coil`).',
        'Trace live energized vs inactive paths cleanly left-to-right.',
      ],
      conceptExplanation:
        'Modern Ladder IDEs separate visual diagram layout cleanly from compiled executable syntax trees. Each rung receives `powerIn = true` from the left supply rail `$L+$` and propagates conductivity monotonically through series (`AND`) and parallel (`OR`) contact branches toward right-hand output coils.',
      mathLatex: String.raw`P_{\text{series}} = \bigwedge_i P_i, \qquad P_{\text{parallel}} = \bigvee_j P_j`,
      variables: [
        { symbol: 'P_{\\text{rung}}', meaning: 'Resulting boolean rung continuity driving output coils', unit: 'bool' },
      ],
      derivationSteps: [
        'Inspect Rungs 1–6 in `PLC & Ladder` while `Auto Latch` is active.',
        'Trace green highlighted conducted paths vs dark unpowered rails.',
      ],
      engineeringInterpretation:
        'Keeping execution decoupled in `src/math/plc/ladder.ts` guarantees headless simulation correctness independent of React rendering.',
      commonMistakes: [
        'Attaching logic evaluation directly inside JSX click handlers instead of a pure scan loop.',
      ],
      practicalExample:
        'Select Rung 3 in `PLC & Ladder` and insert series contacts to observe immediate AST re-validation.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-38',
      knowledgeCheck: {
        prompt: 'Why must a PLC ladder diagram editor compile rungs into a typed data model executed independently of React components?',
        options: [
          'Ensures deterministic fixed-step scan evaluation and automated verification independent of UI frame renders',
          'Allows invalid syntax to run silently',
          'Replaces `%QX` coils with CSS classes',
          'Prevents timers from counting',
        ],
        correctIndex: 0,
        explanation: 'Separating typed AST data from UI guarantees deterministic engineering semantics.',
      },
    }),

    makeLesson('m12', 8, {
      title: 'Coils, Internal Memory Bits & Conflicting Coil Hazards',
      durationMin: 12,
      objectives: [
        'Contrast standard (`COIL`), negated (`NEG_COIL`), Set (`SET`), and Reset (`RESET`) coils.',
        'Diagnose why multiple standard coils writing to the same address cause last-rung-wins bugs.',
      ],
      conceptExplanation:
        'Standard coils overwrite their target every scan (`true` when rung is true, `false` when false). If Rung 2 writes `( ) %QX0.0` true and Rung 4 writes `( ) %QX0.0` false, Rung 4 blindly overwrites Rung 2 every scan (`CONFLICTING_COILS` hazard). Use Set/Reset coils or merge parallel branches into a single standard coil.',
      mathLatex: String.raw`\text{COIL}: Q \leftarrow P_{\text{rung}}, \qquad \text{SET}: P \implies Q \leftarrow 1, \qquad \text{RESET}: P \implies Q \leftarrow 0`,
      variables: [
        { symbol: 'Q', meaning: 'Target output coil or `%MX` memory bit', unit: 'bool' },
      ],
      derivationSteps: [
        'Verify `validateLadderProgram` catches duplicate standard coils writing to `%QX0.0`.',
        'Merge start branches cleanly with Parallel `OR` into one coil.',
      ],
      engineeringInterpretation:
        'Duplicate-coil detection is one of the highest-value static checks every professional PLC compiler provides.',
      commonMistakes: [
        'Assigning two separate rungs with standard `( ) %QX0.0` coils for manual vs auto mode instead of OR-branching one rung.',
      ],
      practicalExample:
        'Point a second rung primary coil at `%QX0.0` in `PLC & Ladder` and inspect the immediate `CONFLICTING_COILS` error.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-38',
      knowledgeCheck: {
        prompt: 'What bug occurs when two different rungs both drive standard `( ) %QX0.0` coils unconditionally?',
        options: [
          'Double-coil overwrite ("last rung wins"), erasing the earlier rung decision on every scan',
          'Automatic speed doubling',
          'Infinite counter increment',
          'Valid parallel OR synthesis',
        ],
        correctIndex: 0,
        explanation: 'Standard coils write `0` when inactive, wiping out prior rungs unless merged via OR branch or SET/RESET.',
      },
    }),

    makeLesson('m12', 9, {
      title: 'Boolean Ladder Synthesis & Start-Stop Seal-In Circuits',
      durationMin: 12,
      objectives: [
        'Design industrial Start/Stop seal-in latches with momentary pushbuttons.',
        'Combine parallel seal-in paths with series safety/jam permissives cleanly.',
      ],
      conceptExplanation:
        'Momentary Start pushbuttons stay closed only briefly while an operator holds the button. Placing coil feedback `%MX0.0` in parallel OR with Start `%IX0.0`, followed in series AND by Stop `%IX0.1` and permissives, sustains operation after button release until Stop or Fault drops the chain.',
      mathLatex: String.raw`M_0^{+} = (S_{\text{start}} \lor M_0) \land \text{Stop}_{\text{NC}} \land \text{EStop}_{\text{NC}} \land \neg\text{Jam}`,
      variables: [
        { symbol: 'M_0', meaning: 'Auto seal-in latch bit `%MX0.0`', unit: 'bool' },
      ],
      derivationSteps: [
        'Trace scan 1 with `Start=1, StopNC=1`: `%MX0.0` turns `1`.',
        'Trace scan 2 with `Start=0, StopNC=1`: parallel latch `%MX0.0` sustains `1`.',
      ],
      engineeringInterpretation:
        'Notice that `%QX0.0` (belt run) only energizes when `%MX0.0` stays latched AND reverse is false.',
      commonMistakes: [
        'Putting Stop outside the series gate so pressing Stop fails to drop the seal-in latch.',
      ],
      practicalExample:
        'Inspect Rung 1 (`r1-seal`) in `PLC & Ladder`, press `START PB` in HMI, then `STOP PB`.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-36',
      knowledgeCheck: {
        prompt: 'In Rung 1 (`(Start OR %MX0.0) AND Stop_NC AND NOT Jam -> %MX0.0`), why does the cell keep running after releasing Start?',
        options: [
          'The parallel `%MX0.0` feedback contact maintains conductivity once latched until Stop or Jam breaks series flow',
          'Because `Start_PB` sticks permanently true in hardware',
          'Because timers ignore Stop buttons',
          'Because outputs execute before inputs',
        ],
        correctIndex: 0,
        explanation: 'Parallel feedback seals around the momentary Start contact cleanly.',
      },
    }),

    makeLesson('m12', 10, {
      title: 'Edge Detection Contacts (P_TRIG & N_TRIG)',
      durationMin: 12,
      objectives: [
        'Distinguish level-sensitive contacts (`NO`, `NC`) from one-scan rising/falling edge pulses (`P_TRIG`, `N_TRIG`).',
        'Trace previous-scan state memory `prevContactStates` per node.',
      ],
      conceptExplanation:
        'Counting items or triggering single-shot handshakes requires firing strictly once when a sensor flips from `0 -> 1` (`P_TRIG`) or `1 -> 0` (`N_TRIG`), rather than firing repeatedly across dozens of scans while a part stays in front of the beam.',
      mathLatex: String.raw`P_{\uparrow}(t_k) = x(t_k) \land \neg x(t_{k-1}), \qquad N_{\downarrow}(t_k) = \neg x(t_k) \land x(t_{k-1})`,
      variables: [
        { symbol: 'x(t_{k-1})', meaning: 'Operand state stored cleanly from immediately prior PLC scan', unit: 'bool' },
      ],
      derivationSteps: [
        'Track per-node `prevContactStates` across scans.',
        'Verify `P_TRIG` emits `true` for strictly 1 scan even if sensor input stays `true` for 20 scans.',
      ],
      engineeringInterpretation:
        'Without edge detection, a 1-second sensor block at 20 Hz scans would count 20 fake parts instead of 1.',
      commonMistakes: [
        'Sharing one single edge memory slot globally across different rungs reading the same address.',
      ],
      practicalExample:
        'Inspect Rung 5 (`P_TRIG %IX0.6`) incrementing cycle counter `C1` cleanly once per completion.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-38',
      knowledgeCheck: {
        prompt: 'If input `%IX0.6` stays continuously `TRUE` for 10 consecutive PLC scans (`20 ms` scan), how many scans does `P_TRIG %IX0.6` evaluate `TRUE`?',
        options: ['Strictly 1 scan (on the rising $0 \\to 1$ transition)', 'All 10 scans', '0 scans', '9 scans'],
        correctIndex: 0,
        explanation: 'Positive-edge detection fires strictly on the single scan where `current && !previous`.',
      },
    }),

    makeLesson('m12', 11, {
      title: 'On-Delay Timers (TON) & Dwell Sequencing',
      durationMin: 12,
      objectives: [
        'Trace exact `TON` timing equations (`IN`, `PT`, `ET`, `Q`, reset on `IN=0`).',
        'Apply debouncing delays on photo-eye part stabilization.',
      ],
      conceptExplanation:
        'An On-Delay Timer (`TON`) accumulates simulated elapsed time `ET` while its input `IN` stays continuously `TRUE`. The done bit `Q` energizes strictly when `ET >= PT`, and dropping `IN = FALSE` resets `ET = 0` and `Q = FALSE` immediately.',
      mathLatex: String.raw`\text{ET}_{k} = \begin{cases} \min(\text{PT},\,\text{ET}_{k-1} + \Delta t) & \text{if IN}=1 \\ 0 & \text{if IN}=0 \end{cases}, \qquad Q = (\text{ET} \ge \text{PT} \land \text{IN})`,
      variables: [
        { symbol: '\\text{PT}, \\text{ET}', meaning: 'Preset duration and accumulated elapsed simulated seconds', unit: 's' },
      ],
      derivationSteps: [
        'Step `stepTON` across sequential fixed $\\Delta t$ increments up to boundary $\\text{PT}$.',
        'Verify early drop (`IN=0` before `PT`) zeroes `ET` cleanly without pulsing `Q`.',
      ],
      engineeringInterpretation:
        'TON filters brief optical dust/vibration flickers so the SCARA sorter only acts after a component settles inside the inspection window.',
      commonMistakes: [
        'Using `setTimeout` inside JS instead of accumulating deterministic scan `dt`.',
      ],
      practicalExample:
        'Watch `TON (T1)` in Rung 3 accumulate from `0.00s` to `0.40s` when part arrival engages `%IX0.3`.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-39',
      knowledgeCheck: {
        prompt: 'A `TON` timer (`PT = 1.0 s`) has input `IN = TRUE` for `0.6 s`, then `IN = FALSE` for `0.1 s`, then `IN = TRUE` again. What is `ET` at the moment `IN` drops?',
        options: ['Resets immediately to `0.0 s` (`Q = FALSE`)', 'Freezes at `0.6 s` forever', 'Jumps immediately to `1.0 s`', 'Becomes negative'],
        correctIndex: 0,
        explanation: 'Standard non-retentive TON clears `ET = 0` immediately whenever `IN` drops false.',
      },
    }),

    makeLesson('m12', 12, {
      title: 'Off-Delay (TOF) & Pulse (TP) Timers',
      durationMin: 12,
      objectives: [
        'Contrast `TOF` (holds output true for `PT` seconds after `IN` turns off) with `TP` (fixed non-retriggerable pulse on rising edge).',
        'Design conveyor coast-down clear timers and solenoid eject pulses.',
      ],
      conceptExplanation:
        'An Off-Delay Timer (`TOF`) turns `Q = TRUE` immediately when `IN = TRUE` (`ET = 0`) and sustains `Q = TRUE` for exact preset duration `PT` after `IN` falls `FALSE`. Conversely, a Pulse Timer (`TP`) starts a fixed `PT`-width pulse upon a rising edge regardless of how briefly `IN` stays high, ignoring re-triggers until the pulse finishes.',
      mathLatex: String.raw`\text{TOF}: Q = \text{IN} \lor (\text{ET}_{\text{off}} < \text{PT}), \qquad \text{TP}: \text{Edge}_{\uparrow} \implies Q=1 \text{ for } \text{PT}`,
      variables: [
        { symbol: '\\text{ET}_{\\text{off}}', meaning: 'Time accumulated after falling edge on `TOF`', unit: 's' },
      ],
      derivationSteps: [
        'Verify `TOF` immediately turns `Q=1` on `IN=1` and sustains through falling delay `PT`.',
        'Verify `TP` holds exact pulse duration `PT` even if `IN` drops immediately or toggles mid-pulse.',
      ],
      engineeringInterpretation:
        'TOF keeps vacuum suction/purge valves active briefly after belt exit, while TP fires clean fixed pneumatic diverter blasts.',
      commonMistakes: [
        'Confusing TOF off-delay behavior with TON start-delay behavior.',
      ],
      practicalExample:
        'Insert a `TON` or analyze `timersCounters.ts` unit boundary waveforms across `TON`, `TOF`, and `TP`.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-39',
      knowledgeCheck: {
        prompt: 'Which timer guarantees a diverter solenoid activates for strictly `0.5 s` from the rising edge of a brief `0.05 s` part trigger, ignoring bouncing while active?',
        options: ['Pulse Timer (`TP`)', 'On-Delay Timer (`TON`)', 'Off-Delay Timer (`TOF`)', 'Count-Down (`CTD`)'],
        correctIndex: 0,
        explanation: '`TP` outputs a fixed-width non-retriggerable `PT` pulse triggered cleanly on the rising edge.',
      },
    }),

    makeLesson('m12', 13, {
      title: 'Industrial Counters (CTU, CTD & CTUD)',
      durationMin: 12,
      objectives: [
        'Trace Count-Up (`CTU`), Count-Down (`CTD`), and Reversible (`CTUD`) edge-triggered logic.',
        'Configure Preset Value (`PV`), Current Value (`CV`), `QU`/`QD` outputs, and synchronous Reset/Load.',
      ],
      conceptExplanation:
        'Counters track batch quantities, bin fill levels, and buffer inventory using strictly edge-triggered increments (`CTU`) or decrements (`CTD`). Reversible `CTUD` counters simultaneously increment on box entry edges (`CU`) and decrement on exit edges (`CD`) to monitor exact live work-in-process buffer inventory.',
      mathLatex: String.raw`\text{QU} = (\text{CV} \ge \text{PV}), \qquad \text{QD} = (\text{CV} \le 0), \qquad \text{Reset} \implies \text{CV} \leftarrow 0`,
      variables: [
        { symbol: '\\text{PV}, \\text{CV}', meaning: 'Target batch preset and current edge-triggered count', unit: 'count' },
      ],
      derivationSteps: [
        'Step `CTU` on rising edge pulses and assert `QU=1` at `CV >= PV`.',
        'Verify `CTD` loads `CV = PV` on `LD` and asserts `QD=1` upon reaching zero.',
      ],
      engineeringInterpretation:
        'Pairing `P_TRIG` with `CTU` stops packaging stations cleanly once pallet lot count `PV` is reached.',
      commonMistakes: [
        'Forgetting reset priority (`Reset` clears `CV` to 0 even if `CU` is held high).',
      ],
      practicalExample:
        'Watch Counter `C1` (`PV = 6`) increment in Rung 5 as automated cycles complete and reset cleanly on HMI `RESET LATCH`.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-39',
      knowledgeCheck: {
        prompt: 'On a `CTUD` counter tracking WIP buffer inventory (`PV = 5`, `CV = 2`), one rising edge arrives on `CU` and two separate-scan rising edges arrive on `CD`. What is final `CV`?',
        options: ['`CV = 1` (`QU = FALSE`, `QD = FALSE`)', '`CV = 4`', '`CV = 0`', '`CV = 5`'],
        correctIndex: 0,
        explanation: '$\\text{CV} = 2 + 1 - 2 = 1$.',
      },
    }),

    makeLesson('m12', 14, {
      title: 'Typed Function-Block Diagrams (FBD Subset)',
      durationMin: 12,
      objectives: [
        'Wire typed `bool` and `real` blocks (`AND`, `OR`, `SCALE`, `GT`, `LIMIT`) into DAG execution graphs.',
        'Enforce pin data-type checking and acyclic topological sorting.',
      ],
      conceptExplanation:
        'Function-Block Diagrams excel where continuous analog scaling meets boolean logic: scaling raw `0–10V` `%IW0` potentiometer voltage to `0.1–1.5 m/s` belt speed (`SCALE`), comparing against minimum speed threshold (`GT`), clamping limits (`LIMIT`), and gating run readiness (`AND`). Validating pin types catches `real -> bool` wiring bugs upfront.',
      mathLatex: String.raw`\text{FBD}: b_j = f_j\!\left(\text{Pin}_1, \text{Pin}_2\right) \xrightarrow{\text{Topo Sort}} \text{WriteBack}(\%\text{MX}/\%\text{QW})`,
      variables: [
        { symbol: 'b_j', meaning: 'Typed scalar (`bool` or `real`) block output updated in DAG order', unit: 'bool/real' },
      ],
      derivationSteps: [
        'Inspect type validation rejecting connecting a `SCALE (real)` output directly to an `AND (bool)` input.',
        'Trace Kahn’s topological ordering inside `Function Blocks` tab.',
      ],
      engineeringInterpretation:
        'Documenting our exact 17-block educational subset explicitly prevents misleading claims of full industrial IEC 61131-3 ST/CFC certification.',
      commonMistakes: [
        'Feeding an analog unscaled `real` signal directly into a boolean logic gate without a comparator (`GT`/`LT`).',
      ],
      practicalExample:
        'Open `Function Blocks`, inspect live `SCALE -> GT` chain outputs while sliding `%IW0` potentiometer.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-37',
      knowledgeCheck: {
        prompt: 'Why does the FBD validator reject wiring a `SCALE` block output directly into pin 1 of an `AND` block?',
        options: [
          'Type mismatch: `SCALE` produces a `real` numeric engineering value while `AND` requires a `bool` operand (insert a `GT`/`LT` comparator first)',
          '`SCALE` only runs inside Behavior Trees',
          '`AND` requires 3 real inputs',
          'Wires cannot connect left-to-right',
        ],
        correctIndex: 0,
        explanation: 'Comparators (`GT`, `LT`, `EQ`) convert continuous `real` quantities cleanly into `bool` truth values.',
      },
    }),

    makeLesson('m12', 15, {
      title: 'PLC-to-Factory Integration & Command Arbitration',
      durationMin: 13,
      objectives: [
        'Map `%IX` sensors from conveyor photo-eyes/stations and write `%QX` commands back cleanly.',
        'Prevent split-brain actuator conflicts via explicit single-owner command arbitration.',
      ],
      conceptExplanation:
        'Connecting PLC logic cleanly into Smart Factory simulations requires an explicit adapter boundary (`factoryAdapter.ts`) enforcing strict command ownership: when `PLC Controls Factory` is active, PLC `%QX0.0` (belt forward), `%QX0.1` (reverse), `%QX0.2` (sorting branch), and `%QW0` (speed) own conveyor hardware strictly under interlock gating—never overwritten by background scripts.',
      mathLatex: String.raw`\text{Factory Inputs } \xrightarrow{\text{syncInputs}} \text{PLC Scan} \xrightarrow{\text{applyOutputs}(\text{Auth})} \text{Belts \& Stations}`,
      variables: [
        { symbol: '\\text{Auth}', meaning: 'Explicit command-authority flag preventing dual competing actuator writers', unit: 'bool' },
      ],
      derivationSteps: [
        'Verify conveyor `start/stop/reverse` responds immediately when toggling PLC outputs or `HMI Panel`.',
        'Verify both PLC and Factory advance strictly under one synchronized `simTimeS` clock.',
      ],
      engineeringInterpretation:
        'Clean adapter separation avoids circular `factory <-> plc` module dependencies while guaranteeing total determinism.',
      commonMistakes: [
        'Letting React UI buttons and PLC scans both mutate conveyor speed asynchronously on separate timers.',
      ],
      practicalExample:
        'Turn ON `PLC Controls Factory`, click `HMI Start`, switch immediately via `View 3D Factory`, and see belts/arms execute live.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-40',
      knowledgeCheck: {
        prompt: 'Why must PLC-to-Factory integration define explicit single-owner command arbitration (`plcAuthorityActive`)?',
        options: [
          'Prevents conflicting asynchronous writes to the same conveyor motor or diverter gate from separate subsystems',
          'Disables 3D graphics automatically',
          'Deletes job queues',
          'Requires external network sockets',
        ],
        correctIndex: 0,
        explanation: 'Single clear ownership prevents competing controllers from overriding start/stop/interlock commands.',
      },
    }),

    makeLesson('m12', 16, {
      title: 'Operational Interlocks, Permissives & Simulated Safety Boundaries',
      durationMin: 12,
      objectives: [
        'Implement hard-gated permissives (`eStopHealthy`, `guardDoorClosed`, `!conveyorJam`, `stationReady`).',
        'Distinguish educational software interlocks strictly from certified safety PLCs/hardware.',
      ],
      conceptExplanation:
        'Operational interlocks keep production machinery coherent: jammed belts cannot restart, open guard doors inhibit motion, and downstream transfers wait on upstream completion. When tripped, latches stay locked until the physical hazard clears **and** an operator presses `RESET`. Crucially, software interlocks here teach control architecture only—never certified industrial SIL/PL safety hardware.',
      mathLatex: String.raw`\text{Permissive} = \text{EStop}_{\text{NC}} \land \text{GuardClosed} \land \neg\text{ShutdownLatch} \land \neg\text{FaultLatch}`,
      variables: [
        { symbol: '\\text{ShutdownLatch}', meaning: 'Retained interlock bit cleared only on valid Reset with healthy field state', unit: 'bool' },
      ],
      derivationSteps: [
        'Activate `SIMULATED E-STOP` in HMI -> verify `Shutdown Latched` goes `TRUE` and conveyors halt.',
        'Release E-Stop -> verify conveyors remain blocked until explicit `RESET LATCH` is pressed.',
      ],
      engineeringInterpretation:
        'Requiring manual Reset after releasing an E-Stop prevents sudden unexpected startups the moment a switch twists back.',
      commonMistakes: [
        'Allowing automatic self-restart on E-Stop release or letting Manual mode override an active E-Stop.',
      ],
      practicalExample:
        'Inspect `SFC & Interlocks`, toggle Guard Door / Simulated E-Stop, and observe locked truth table readouts.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-40',
      knowledgeCheck: {
        prompt: 'After tripping and releasing the `Simulated E-Stop`, why does the cell remain inhibited until `Reset` is pressed?',
        options: [
          'Reset-required fault latching prevents dangerous unexpected automatic restart when the E-Stop mushroom releases',
          'Timers permanently freeze at zero forever',
          'PLC switches into programming syntax mode',
          'Alarms delete history entries',
        ],
        correctIndex: 0,
        explanation: 'Safety & interlock design requires deliberate operator Reset after fault causes clear before re-enabling motion.',
      },
    }),

    makeLesson('m12', 17, {
      title: 'Sequential Control & Sequential Function Charts (SFC)',
      durationMin: 12,
      objectives: [
        'Design deterministic `Step -> Transition -> Step` sequences (`S0_IDLE .. S5_QC_OUT`, `S9_FAULT`).',
        'Enforce exclusive priority transition firing per scan to eliminate race jumps.',
      ],
      conceptExplanation:
        'Complex multi-stage cycles become cluttered in flat relay ladder alone. Sequential Function Charts (SFC) structure batch operation cleanly into numbered steps (`S1_INFEED -> S2_VISION -> S3_SORT -> S4_ASM -> S5_QC_OUT`) separated by guard transitions. Evaluating at most one priority-ordered enabled transition per scan eliminates simultaneous double-step race conditions.',
      mathLatex: String.raw`\text{Step}_k \xrightarrow{\text{Priority Min Guard } g(t)=\text{true}} \text{Step}_{k+1}`,
      variables: [
        { symbol: 'g(t)', meaning: 'Transition boolean guard evaluated deterministically per scan', unit: 'bool' },
      ],
      derivationSteps: [
        'Monitor `SFC & Interlocks` active step badge stepping `S0 -> S1 -> S2 -> S3 -> S4 -> S5 -> S0`.',
        'Verify fault transitions have highest priority (`priority = 1`) preempting normal step flow immediately.',
      ],
      engineeringInterpretation:
        'Isolating fault transitions into an explicit `S9_FAULT` sink state guarantees clean orderly shutdown from every sequence stage.',
      commonMistakes: [
        'Allowing a chain of transitions to cascade multiple steps inside one scan when guards share true states.',
      ],
      practicalExample:
        'Click `Step 0.4s` repeatedly in `SFC & Interlocks` and observe sequential transitions and cycle counters increment.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-40',
      knowledgeCheck: {
        prompt: 'Why should an SFC engine fire at most ONE enabled highest-priority outgoing transition per scan step?',
        options: [
          'Prevents unobservable instant multi-step cascading race jumps through intermediate steps on a single scan',
          'Disables fault recovery transitions',
          'Allows negative elapsed time',
          'Bypasses sensor inputs',
        ],
        correctIndex: 0,
        explanation: 'Single-transition firing per scan ensures every step cleanly holds for at least one scan before advancing.',
      },
    }),

    makeLesson('m12', 18, {
      title: 'Educational Robot Controller Programming & Trajectory Coordination',
      durationMin: 13,
      objectives: [
        'Trace `MOVEJ`, `MOVEL`, `WAIT_DI`, `SET_DO`, `GRIP_OPEN`, `GRIP_CLOSE`, `DELAY`, `CALL_SUB` execution.',
        'Coordinate PLC `%IX/%QX` handshakes without bypassing collision validation or trajectory planning.',
      ],
      conceptExplanation:
        'Industrial workcells run dedicated robot motion programs alongside PLC cell logic. Our educational robot interpreter executes `MOVEJ` via real cubic joint planning + path collision validation (`validatePathCollisions`) and `MOVEL` via Cartesian linear SLERP planning (`planCartesianTrajectory`), pausing cleanly whenever `WAIT_DI` or PLC `cellPermissive` drops.',
      mathLatex: String.raw`\text{PC}_{k+1} = \begin{cases} \text{PC}_k & \text{if WAIT\_DI blocked or }\neg\text{Permissive} \\ \text{Next}(\text{Instr}_k) & \text{when trajectory/condition done} \end{cases}`,
      variables: [
        { symbol: '\\text{PC}', meaning: 'Instruction program counter index inside active subroutine call stack', unit: 'int' },
      ],
      derivationSteps: [
        'Inspect `Robot Prog` tab while `%IX0.3` gates instruction `00 WAIT_DI`.',
        'Step instructions smoothly across `MOVEJ`, `MOVEL` Cartesian descend, `GRIP_CLOSE`, `CALL_SUB`, and `END`.',
      ],
      engineeringInterpretation:
        'Labeling this explicitly as an educational robotics language ensures clarity versus proprietary vendor RAPID/KRL dialects.',
      commonMistakes: [
        'Teleporting joint vector directly on `MOVEJ`/`MOVEL` lines instead of interpolating validated trajectory samples.',
      ],
      practicalExample:
        'Force `%IX0.3` TRUE in `I/O & Analog`, then step `Step Instr` inside `Robot Prog` and observe smooth EE motion.',
      visualizer: 'cartesian' === 'cartesian' ? 'trajectory' : 'trajectory',
      relatedExperimentId: 'exp-41',
      knowledgeCheck: {
        prompt: 'What happens inside the educational robot interpreter when `cellPermissive` becomes `FALSE` while executing `MOVEJ`?',
        options: [
          'Execution transitions immediately to `paused-interlock` without advancing joint motion until permissive restores',
          'Robot jumps immediately to target coordinates',
          'Call stack clears and jumps to arbitrary random memory',
          'Collision checking switches off permanently',
        ],
        correctIndex: 0,
        explanation: 'PLC permissive interlocks hold robot execution cleanly without teleportation.',
      },
    }),

    makeLesson('m12', 19, {
      title: 'Human-Machine Interface (HMI) Design Principles',
      durationMin: 11,
      objectives: [
        'Design responsive dark-themed operator panels exposing Start/Stop, Auto/Manual, Stack Tower, Counters, and Alarms.',
        'Enforce interlock protection so Manual mode never bypasses active faults silently.',
      ],
      conceptExplanation:
        'An operator HMI translates dense internal PLC registers (`%MX0.0`, `%QX0.6`, `%IX1.1`) into clear actionable visuals: high-contrast Start/Stop buttons, explicit E-Stop control, stack-light lamps, live production tallies, and alarm banners—strictly honoring underlying controller interlocks.',
      mathLatex: String.raw`\text{Manual Action Permitted} \iff (\text{EStopHealthy} \land \neg\text{Jam} \land (\text{ManualOverride}))`,
      variables: [
        { symbol: '\\text{StackLight}', meaning: 'Three-tier status beacon (Green Run / Amber Idle / Red Alarm)', unit: 'bool^3' },
      ],
      derivationSteps: [
        'Verify `Stack Green` mirrors `%QX0.6` and `Stack Red` mirrors `%QX0.7`.',
        'Confirm operator manual mode toggle obeys E-Stop and fault latches.',
      ],
      engineeringInterpretation:
        'Good HMI design prioritizes calm situational awareness—highlighting faults only when abnormal, avoiding gratuitous clutter.',
      commonMistakes: [
        'Wiring HMI screen buttons to bypass PLC validation or fault interlocks directly.',
      ],
      practicalExample:
        'Operate the full `HMI Panel` across Start, Stop, Jam Injection, Alarm Ack, Reset, and Recovery.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-40',
      knowledgeCheck: {
        prompt: 'What rule must an industrial Manual Mode control follow when an active plant fault or simulated E-Stop is tripped?',
        options: [
          'Manual controls must honor PLC fault interlocks and prohibit actuator start unless an explicit safe recovery clears faults',
          'Manual mode ignores all E-Stop conditions automatically',
          'Manual buttons erase alarm logs silently',
          'HMI toggles disconnect scan clocks',
        ],
        correctIndex: 0,
        explanation: 'HMIs serve as interfaces to the PLC controller—never backdoors around fault protection.',
      },
    }),

    makeLesson('m12', 20, {
      title: 'Centralized Industrial Alarm & Event Lifecycle',
      durationMin: 11,
      objectives: [
        'Track alarm transitions across `active -> acknowledged -> cleared` with timestamps.',
        'Audit complete alarm history without deleting records upon fault clearance.',
      ],
      conceptExplanation:
        'Operators need full forensic visibility into plant interruptions. Every fault raises a timestamped alarm (`active`). Operator acknowledgement records accountability (`acknowledged`) while the condition persists, and physical fault clearance marks `cleared`—preserving every historical record permanently in the audit log.',
      mathLatex: String.raw`\text{Active}(t_{\text{on}}) \xrightarrow{\text{Operator Ack}} \text{Acknowledged}(t_{\text{ack}}) \xrightarrow{\text{Fault Cleared}} \text{Cleared}(t_{\text{off}})`,
      variables: [
        { symbol: 't_{\\text{on}}, t_{\\text{ack}}, t_{\\text{off}}', meaning: 'Lifecycle audit timestamps retained across factory resets', unit: 's' },
      ],
      derivationSteps: [
        'Inject a conveyor jam and inspect active critical alarm `ALM-0001`.',
        'Acknowledge, recover jam, and verify alarm transitions cleanly to `CLEARED` while staying visible under `ALL`/`CLEARED` filters.',
      ],
      engineeringInterpretation:
        'Preserving cleared alarms lets reliability engineers uncover recurring micro-stoppages reducing shift OEE.',
      commonMistakes: [
        'Popping/deleting alarms from history arrays the instant a sensor resets.',
      ],
      practicalExample:
        'Filter alarms across `ALL`, `ACTIVE`, `ACKNOWLEDGED`, and `CLEARED` in `Alarms & Diag`.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-40',
      knowledgeCheck: {
        prompt: 'After a technician repairs a jammed conveyor sensor and clears the plant fault, what happens inside the Alarm Manager history?',
        options: [
          'The alarm transitions to `cleared` with its clearance timestamp while staying permanently preserved in alarm history',
          'The alarm record is deleted permanently so 0 records remain',
          'The alarm changes into a Counter preset',
          'PLC switches into permanently locked STOP mode',
        ],
        correctIndex: 0,
        explanation: 'Never erasing alarm logs on recovery is essential for industrial root-cause diagnostics.',
      },
    }),

    makeLesson('m12', 21, {
      title: 'Virtual PLC Scan Diagnostics & Determinism',
      durationMin: 11,
      objectives: [
        'Monitor Scan Count, Fixed Scan Interval, Virtual Execution Proxy, and Active I/O tallies.',
        'Articulate clear boundaries between deterministic simulation proxies and physical hardware PLC jitter.',
      ],
      conceptExplanation:
        'Diagnostic counters track scan integrity (`scanCount`), deterministic execution budget, active input/output bit counts, and compilation validation warnings. Labeling timing proxies clearly as virtual metrics avoids implying physical FPGA/RTOS bench profiling.',
      mathLatex: String.raw`T_{\text{sim}} \approx N_{\text{scans}} \cdot \Delta t_{\text{scan}}`,
      variables: [
        { symbol: 'N_{\\text{scans}}', meaning: 'Cumulative monotonic PLC scan counter', unit: 'scans' },
      ],
      derivationSteps: [
        'Run `Step Coupled (0.2s)` 5 times ($1.0\\text{ s}$ total) at $\\Delta t_{\\text{scan}} = 0.05\\text{ s}$.',
        'Confirm `scanCount` increases by $20$ deterministic scans.',
      ],
      engineeringInterpretation:
        'Linear scaling between scan count and simulation time verifies frame-rate independence.',
      commonMistakes: [
        'Citing simulated microsecond formula estimates as measured Siemens/Allen-Bradley CPU cycle benchmarks.',
      ],
      practicalExample:
        'Inspect `Alarms & Diag -> Virtual PLC Scan Diagnostics` after stepping coupled simulation.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-36',
      knowledgeCheck: {
        prompt: 'Running coupled simulation for `1.0 s` with fixed scan period `50 ms` produces how many PLC scans cleanly?',
        options: ['`20 scans` ($1.0 / 0.05 = 20$)', '`5 scans`', '`100 scans`', 'Variable based on browser monitor Hz'],
        correctIndex: 0,
        explanation: 'Scan execution advances strictly by simulated clock elapsed divided by scan interval.',
      },
    }),

    makeLesson('m12', 22, {
      title: 'Signature System: PLC-Controlled Automated Sorting & Assembly Cell',
      durationMin: 14,
      objectives: [
        'Trace full closed-loop cooperation across HMI Start, PLC Ladder, Smart Factory belts, vision classification, SCARA sorting, PUMA assembly, and QC.',
        'Verify production counters increment strictly from completed cycle events.',
      ],
      conceptExplanation:
        'Our signature cell brings Milestones 12 and 13 together: pressing Start engages seal-in `%MX0.0`, PLC energizes conveyor `%QX0.0`, part arrival trips `%IX0.3` and starts `TON T1`, vision classifies color (`%IX1.0`), SCARA sorts (`%QX0.3`), PUMA assembles (`%QX0.4`), QC tallies Accepted/Rejected output, and rising edge `%IX0.6` steps counter `C1`.',
      mathLatex: String.raw`\text{HMI Start} \to \text{Ladder}(\%\text{MX0.0}) \to \text{Belt}(\%\text{QX0.0}) \to \text{Vision/SCARA/PUMA} \to \text{CTU}(C1)`,
      variables: [
        { symbol: 'C1', meaning: 'Cycle completion counter (`PV = 6`) driven by rising completion edge', unit: 'units' },
      ],
      derivationSteps: [
        'Run `Start Automated Cell` inside `HMI Panel` and jump to `View 3D Factory`.',
        'Verify robots articulate along real trajectories while PLC scan count, SFC step, and counters update synchronously.',
      ],
      engineeringInterpretation:
        'Every signal across sensors, PLC coils, SFC steps, and 3D belts traces directly to explicit simulation state.',
      commonMistakes: [
        'Hardcoding production counters or UI progress instead of counting real completed cycles.',
      ],
      practicalExample:
        'Execute the full Signature Demo end-to-end inside `PLC Studio -> HMI Panel` paired with `View 3D Factory`.',
      visualizer: 'ik',
      relatedExperimentId: 'exp-40',
      knowledgeCheck: {
        prompt: 'In the integrated sorting and assembly cell, what triggers `SCARA_Sort_Req (%QX0.3)` inside Ladder Rung 3?',
        options: [
          'Active Auto Seal-In `%MX0.0`, Entry/Part Sensor `%IX0.3`, and settled dwell `TON T1 >= 0.4s`',
          'Simulated E-Stop pressed',
          'Conveyor Jam active',
          'PLC in STOP mode',
        ],
        correctIndex: 0,
        explanation: 'Rung 3 checks Auto permissive, part presence, and TON settling dwell before requesting sort.',
      },
    }),

    makeLesson('m12', 23, {
      title: 'Conveyor Jam Detection, Fault Interlock & Recovery Drill',
      durationMin: 12,
      objectives: [
        'Observe deterministic jam shutdown (`%IX0.2` NC breaks seal-in, raises `%QX0.7` Alarm, stalls conveyor, logs Alarm).',
        'Execute disciplined Ack -> Clear Fault -> Reset -> Resume recovery.',
      ],
      conceptExplanation:
        'During automated execution, injecting a Conveyor Jam flips `%IX0.2` high. Instantly in the next PLC scan: NC contact `%IX0.2` drops `%MX0.0` seal-in, `%QX0.0` conveyor drive stops, `%QX0.7` Alarm Lamp illuminates, SFC enters `S9_FAULT`, and `AlarmManager` creates `ALM-0001`. Clearing requires acknowledging the alarm and clearing/resetting safely.',
      mathLatex: String.raw`\text{Jam}(\%\text{IX0.2}=1) \implies \neg\text{NC}(\%\text{IX0.2}) \implies \%\text{MX0.0}=0,\; \%\text{QX0.0}=0,\; \%\text{QX0.7}=1`,
      variables: [
        { symbol: '\\%\\text{QX0.7}', meaning: 'Stack Red Alarm output energized by Rung 6 fault branch', unit: 'bool' },
      ],
      derivationSteps: [
        'Click `Inject Conveyor Jam` in HMI Panel while production runs.',
        'Verify immediate belt stop, Red stack lamp, SFC `S9_FAULT`, and active Alarm record.',
        'Click `Ack & Recover Line` and confirm resumed production without losing existing parts.',
      ],
      engineeringInterpretation:
        'Rehearsing fault drills verifies interlocking reliability before deploying physical conveyor drives.',
      commonMistakes: [
        'Forgetting to clear mechanical jam before resetting electrical fault latches.',
      ],
      practicalExample:
        'Perform the complete Jam -> Ack -> Recover drill in `HMI Panel` and audit `Alarms & Diag`.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-40',
      knowledgeCheck: {
        prompt: 'Why does injecting a conveyor jam drop Auto Seal-In `%MX0.0` immediately on the next PLC scan?',
        options: [
          'Because Normally-Closed contact `%IX0.2` lies in series inside Rung 1 seal-in, opening the latch circuit the moment Jam turns `1`',
          'Because conveyor jams shut down Three.js rendering',
          'Because analog voltages go infinite',
          'Because `CTU` resets `Rung 2` only',
        ],
        correctIndex: 0,
        explanation: 'Placing NC fault contacts directly inside seal-in Rung 1 ensures instantaneous fault drop-out.',
      },
    }),

    makeLesson('m12', 24, {
      title: 'PLC Program Validation, Diagnostics & Safe Persistence',
      durationMin: 11,
      objectives: [
        'Validate imported and edited programs cleanly prior to `RUN` execution.',
        'Eliminate unsafe `eval()` by interpreting strict structured JSON Ladder ASTs cleanly.',
      ],
      conceptExplanation:
        'Allowing students to edit, save, and reload Ladder programs demands strong static safety gates: checking duplicate rung IDs, missing operands, `%IX` coil targets, negative timer presets, and conflicting dual coils—plus strict JSON parsing with zero arbitrary code execution (`eval`).',
      mathLatex: String.raw`\text{Valid}(P) \iff \text{SyntaxOK}(P) \land \text{NoConflictingCoils}(P) \land \text{ValidPT/PV}(P)`,
      variables: [
        { symbol: '\\text{Valid}(P)', meaning: 'Gate permitting controller transition into `RUN` mode', unit: 'bool' },
      ],
      derivationSteps: [
        'Export Ladder JSON cleanly from `PLC & Ladder`.',
        'Verify invalid programs trip `validationIssues` and prevent unsafe `RUN` execution.',
      ],
      engineeringInterpretation:
        'Strict AST typing protects educational labs completely against malformed or hostile imported program payloads.',
      commonMistakes: [
        'Executing uploaded JSON scripts dynamically using `Function()` or `eval()`.',
      ],
      practicalExample:
        'Export and re-import your customized Ladder program JSON inside `PLC & Ladder`.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-38',
      knowledgeCheck: {
        prompt: 'Why must imported Ladder JSON programs pass structural validation and run purely through a typed interpreter instead of `eval()`?',
        options: [
          'Prevents arbitrary untrusted code execution and rejects conflicting coils, missing operands, and negative presets before running',
          'Allows invalid syntax to run faster',
          'Converts JSON automatically into OPC-UA hardware packets',
          'Eliminates variable monitoring',
        ],
        correctIndex: 0,
        explanation: 'Typed AST interpretation provides complete security and crisp diagnostic feedback.',
      },
    }),

    makeLesson('m12', 25, {
      title: 'Scope, Educational Boundaries & Industrial Control Honesty',
      durationMin: 12,
      objectives: [
        'Review full automation stack capabilities: Virtual PLC, Ladder, FBD, Timers/Counters, Analog, SFC, Robot Lang, HMI, Alarms, Factory Twin.',
        'State clear distinctions vs commercial PLCs, IEC 61131-3, real-time fieldbuses, and certified functional safety.',
      ],
      conceptExplanation:
        'At **₹0** offline cost, this platform models authentic deterministic scan cycles, relay/ladder semantics, timers, counters, analog scaling, interlocks, SFC sequencing, trajectory-backed robot programs, and factory integration cleanly. With engineering honesty, we document that it implements an educational subset—never full IEC 61131-3 ST/IL, physical EtherCAT/Profinet I/O, or ISO 13849 safety certification.',
      mathLatex: String.raw`\text{Educational Automation Suite}: \text{PLC} \leftrightarrow \text{Smart Factory} \leftrightarrow \text{3D Kinematics/Dynamics}`,
      variables: [
        { symbol: '\\text{Scope}', meaning: 'Clearly documented offline virtual learning platform without hardware claims', unit: 'spec' },
      ],
      derivationSteps: [
        'Review all documentation boundaries in `README.md`, `ARCHITECTURE.md`, and `MATHEMATICAL_MODELS.md`.',
        'Verify offline execution without external runtime APIs or network calls.',
      ],
      engineeringInterpretation:
        'Clear honesty boundaries empower students to showcase verifiable software/control prototypes responsibly.',
      commonMistakes: [
        'Claiming simulated educational E-Stops or scan proxies as UL/TÜV certified safety hardware.',
      ],
      practicalExample:
        'Compare all diagnostic telemetry across `PLC Studio`, `Factory Studio`, and Academy Export Reports.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-41',
      knowledgeCheck: {
        prompt: 'Which transparent statement accurately reflects this PLC & Industrial Automation Studio?',
        options: [
          'Provides a deterministic virtual educational subset (Ladder, FBD, Timers/Counters, SFC, Robot Seq, HMI, Alarms) integrated with Factory Twin at ₹0—not certified safety PLCs or physical EtherCAT hardware',
          'Replaces certified dual-channel hardware safety relays in factories',
          'Implements 100% of IEC 61131-3 Structured Text & Instruction List',
          'Requires paid cloud licenses',
        ],
        correctIndex: 0,
        explanation: 'Technical integrity requires documenting both verified educational math/semantics and hardware boundaries accurately.',
      },
    }),
  ],
};
