import type { LearningModule, Lesson, VisualizerKind } from './types';

function makeM13Lesson(params: {
  num: number;
  title: string;
  durationMin: number;
  conceptExplanation: string;
  mathLatex: string;
  variables: Array<{ symbol: string; meaning: string; unit: string }>;
  derivationSteps: string[];
  engineeringInterpretation: string;
  commonMistakes: string[];
  practicalExample: string;
  visualizer: VisualizerKind;
  relatedExperimentId: string;
  prompt: string;
  options: string[];
  correctIndex: number;
  explanation: string;
}): Lesson {
  return {
    id: `m13-l${params.num}`,
    moduleId: 'm13',
    order: params.num,
    title: params.title,
    durationMin: params.durationMin,
    objectives: [
      `Master the formal theory and industrial behavior behind ${params.title.toLowerCase()}.`,
      `Apply deterministic network modeling to distributed PLC and SCADA operations.`,
    ],
    conceptExplanation: params.conceptExplanation,
    mathLatex: params.mathLatex,
    variables: params.variables,
    derivationSteps: params.derivationSteps,
    engineeringInterpretation: params.engineeringInterpretation,
    commonMistakes: params.commonMistakes,
    practicalExample: params.practicalExample,
    visualizer: params.visualizer,
    relatedExperimentId: params.relatedExperimentId,
    knowledgeCheck: {
      prompt: params.prompt,
      options: params.options,
      correctIndex: params.correctIndex,
      explanation: params.explanation,
    },
  };
}

export const MODULE_13_NETWORKS_SCADA: LearningModule = {
  id: 'm13',
  order: 13,
  title: 'Module 13 — Industrial Communication Networks, SCADA & Distributed Systems',
  subtitle:
    'Industrial Ethernet topologies, IPv4 subnetting, Modbus TCP/RTU & CRC-16, OPC UA models, SCADA quality & historians, distributed PLC handshakes, failover, and defensive OT cybersecurity',
  lessons: [
    makeM13Lesson({
      num: 1,
      title: 'Purdue Model & Industrial Network Architecture',
      durationMin: 14,
      conceptExplanation:
        'Modern automated factories organize devices across hierarchical functional levels (Level 0 field sensors/actuators, Level 1 PLCs/robot controllers, Level 2 SCADA/HMI supervision, and Level 3 factory historians/MES). Isolating time-critical control traffic from supervisory and enterprise networks prevents broadcast storms and improves fault containment.',
      mathLatex: 'T_{\\text{loop}} = T_{\\text{sense}} + T_{\\text{net,in}} + T_{\\text{PLC}} + T_{\\text{net,out}} < T_{\\text{dead}}',
      variables: [
        { symbol: 'T_{\\text{loop}}', meaning: 'Total end-to-end closed-loop control delay', unit: '\\text{ms}' },
        { symbol: 'T_{\\text{net,in/out}}', meaning: 'Industrial network transport latency', unit: '\\text{ms}' },
        { symbol: 'T_{\\text{PLC}}', meaning: 'Controller deterministic scan duration', unit: '\\text{ms}' },
        { symbol: 'T_{\\text{dead}}', meaning: 'Allowable control deadline before interlock hold', unit: '\\text{ms}' },
      ],
      derivationSteps: [
        'Decompose control path into sensor acquisition, ingress packet delay, PLC scan, and actuator command egress.',
        'Sum worst-case delays along the shortest valid network route.',
        'Verify margin against the watchdog timeout before triggering safe hold.',
      ],
      engineeringInterpretation:
        'Every hop through switches, gateways, or serial converters adds bounded latency that must stay well below distributed interlock watchdogs.',
      commonMistakes: [
        'Connecting Level 3 workstations directly to fieldbus I/O without segmentation or routing rules.',
        'Assuming average Internet throughput guarantees millisecond industrial determinism.',
      ],
      practicalExample:
        'In the Net / SCADA Studio, PLC-1/2/3 reside on an OT-CELL switch while SCADA Server and Historian sit on the Supervisory Core Switch.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-42',
      prompt: 'In the Purdue automation hierarchy, where do PLCs (`PLC-1`, `PLC-2`) and robot controllers primarily reside?',
      options: [
        'Level 1 (Basic Control), bridged upward to Level 2 SCADA Supervision',
        'Level 4 Enterprise ERP only',
        'Level 0 passive mechanical mounting brackets',
        'Outside the local subnet completely',
      ],
      correctIndex: 0,
      explanation: 'PLCs and motion controllers form Level 1 control, communicating with Level 0 I/O below and Level 2 SCADA above.',
    }),
    makeM13Lesson({
      num: 2,
      title: 'Star, Line, Ring, Bus & Hierarchical Topologies',
      durationMin: 16,
      conceptExplanation:
        'Physical and logical link graphs determine hop count, fault tolerance, and single points of failure. Star relies on a central switch, Line/Daisy-chain passes traffic station-to-station, Ring supplies an alternate closed loop backup path, Bus models shared-medium delay, and Hierarchical clusters switches by cell.',
      mathLatex: '\\kappa_E(G) = \\min \\{|F| : G - F \\text{ is disconnected}\\}',
      variables: [
        { symbol: 'G=(V,E)', meaning: 'Graph of network devices and wired links', unit: '-' },
        { symbol: '\\kappa_E(G)', meaning: 'Edge connectivity (minimum link cuts to partition)', unit: '\\text{links}' },
      ],
      derivationSteps: [
        'In a tree, star, or line graph without redundant links, edge connectivity equals 1.',
        'In a biconnected Ring graph, every single link failure leaves an alternate path open, raising connectivity to 2.',
        'Shortest-path routing re-computes routes excluding severed primary links and prefers active lowest-latency routes.',
      ],
      engineeringInterpretation:
        'Ring or dual-homed Hierarchical topologies protect critical PLC handshakes against single cable cuts when backup failover routing is enabled.',
      commonMistakes: [
        'Using unswitched Line daisy chains for critical interlocks without recognizing downstream isolation on cable cut.',
        'Creating Layer-2 rings without loop management or backup link weighting.',
      ],
      practicalExample:
        'Switch between `Star`, `Line`, `Ring`, and `Hierarchical` presets in `Net / SCADA -> Topology & IP` and cut a link to inspect partition behavior.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-42',
      prompt: 'Why does a managed `Ring` topology survive a single broken cable between two adjacent PLCs whereas a simple `Line` topology partitions?',
      options: [
        'A ring provides edge connectivity 2, allowing shortest-path routing to fail over in the reverse direction around the ring',
        'Ring cables transmit packets wirelessly through free air',
        'Line topologies encrypt packets twice',
        'Ring devices do not require IP addresses',
      ],
      correctIndex: 0,
      explanation: 'With two disjoint routes around a ring, severing one link leaves the alternate loop intact for failover recovery.',
    }),
    makeM13Lesson({
      num: 3,
      title: 'IPv4 Addressing, 32-Bit Representation & MAC Identity',
      durationMin: 15,
      conceptExplanation:
        'Each Ethernet node holds a hardware-level MAC address (`AA:BB:CC:DD:EE:FF`) and a logical IPv4 32-bit address written as four octets (`a.b.c.d`). Validating octets `[0..255]` prevents configuration ambiguity in industrial switches.',
      mathLatex: 'I = o_3 \\cdot 2^{24} + o_2 \\cdot 2^{16} + o_1 \\cdot 2^{8} + o_0',
      variables: [
        { symbol: 'o_k', meaning: 'Unsigned 8-bit IPv4 octet (0..255)', unit: '-' },
        { symbol: 'I', meaning: 'Unsigned 32-bit integer representation', unit: '-' },
      ],
      derivationSteps: [
        'Parse each dot-separated token strictly as an integer in `[0, 255]` without trailing characters.',
        'Shift octets left by 24, 16, 8, and 0 bits using unsigned bitwise arithmetic (`>>> 0`).',
        'Enforce uniqueness of both IPv4 and Unit ID/address assignments on every device registry update.',
      ],
      engineeringInterpretation:
        'Duplicate IP addresses on two PLCs cause intermittent ARP conflicts and silent control drop-outs.',
      commonMistakes: [
        'Assigning duplicate static IP addresses while cloning PLC projects.',
        'Using malformed octets outside `0..255` or forgetting gateway validation.',
      ],
      practicalExample:
        'Try setting two devices to the same IP in the Device Inspector to trigger automatic IPv4 conflict detection.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-42',
      prompt: 'What 32-bit unsigned value corresponds to IPv4 `192.168.10.21` in octet arithmetic?',
      options: [
        '$192\\cdot 2^{24} + 168\\cdot 2^{16} + 10\\cdot 2^{8} + 21$',
        '$192 + 168 + 10 + 21$',
        '$192\\cdot 10^6 + 168\\cdot 10^4 + 10\\cdot 10^2 + 21$',
        '$21\\cdot 2^{24} + 10\\cdot 2^{16} + 168\\cdot 2^{8} + 192$',
      ],
      correctIndex: 0,
      explanation: 'Each dot-separated octet shifts by multiples of 8 bits from MSB (`o_3`) to LSB (`o_0`).',
    }),
    makeM13Lesson({
      num: 4,
      title: 'Subnet Masks, CIDR Prefix, Network & Broadcast Math',
      durationMin: 16,
      conceptExplanation:
        'A CIDR prefix `/p` separates the `p` network bits from `(32 - p)` host bits. Bitwise AND with the subnet mask extracts the network ID, while filling all host bits with `1` yields the subnet broadcast address.',
      mathLatex: 'N = I \\land M_p, \\qquad B = N \\lor (\\neg M_p), \\qquad H_{\\text{usable}} = 2^{32-p} - 2',
      variables: [
        { symbol: 'M_p', meaning: '32-bit subnet mask with p leading 1-bits', unit: '-' },
        { symbol: 'N', meaning: 'Network address', unit: '-' },
        { symbol: 'B', meaning: 'Broadcast address', unit: '-' },
        { symbol: 'H_{\\text{usable}}', meaning: 'Number of assignable host addresses for p <= 30', unit: '\\text{hosts}' },
      ],
      derivationSteps: [
        'Construct mask $M_p = (\\text{0xFFFFFFFF} \\ll (32-p)) \\ggg 0$ for $1 \\le p \\le 32$.',
        'Verify host IP sits strictly between $N+1$ and $B-1$ when $p \\le 30$.',
        'Check gateway compatibility via $(I_{\\text{host}} \\land M_p) == (I_{\\text{gw}} \\land M_p)$.',
      ],
      engineeringInterpretation:
        'Two devices share a Layer-2 IP broadcast domain only if both compute the identical network address under their configured CIDR masks.',
      commonMistakes: [
        'Setting a default gateway outside the host subnet mask range.',
        'Mixing `/24` on SCADA with `/16` on a PLC without consistent routing.',
      ],
      practicalExample:
        'Inspect `Subnet & Mask Calculator` in `Topology & IP` on `192.168.10.21/24` to verify Net `192.168.10.0`, Broadcast `192.168.10.255`, and `254` usable hosts.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-42',
      prompt: 'For host `192.168.10.21/24`, what are the network address, broadcast address, and usable host count?',
      options: [
        '`192.168.10.0`, `192.168.10.255`, `254` usable hosts',
        '`192.168.0.0`, `192.168.255.255`, `65534` usable hosts',
        '`192.168.10.1`, `192.168.10.254`, `256` usable hosts',
        '`192.168.10.16`, `192.168.10.31`, `14` usable hosts',
      ],
      correctIndex: 0,
      explanation: 'A `/24` mask (`255.255.255.0`) leaves 8 host bits: `0` is network, `255` is broadcast, leaving `2^8 - 2 = 254` hosts.',
    }),
    makeM13Lesson({
      num: 5,
      title: 'Deterministic Latency, Jitter, Packet Loss & Retries',
      durationMin: 15,
      conceptExplanation:
        'Real-time industrial messaging faces variable queueing delay (jitter), transient drops, and finite timeout thresholds. Deterministic seeded PRNG modeling enables reproducible testing of retry schedules before missed heartbeats trip safety holds.',
      mathLatex: '\\Delta t_i = L_{\\text{path}} + L_{\\text{boost}} + U_i(-J, +J), \\qquad P_{\\text{fail}}^{(r)} = p_{\\text{loss}}^{r+1}',
      variables: [
        { symbol: 'L_{\\text{path}}', meaning: 'Sum of physical link propagation delays', unit: '\\text{ms}' },
        { symbol: 'J', meaning: 'Bound on symmetric network jitter', unit: '\\text{ms}' },
        { symbol: 'r', meaning: 'Maximum configured retry attempts', unit: '-' },
      ],
      derivationSteps: [
        'Accumulate static switch/cable delays along the selected route.',
        'Sample bounded deterministic jitter using the seeded Mulberry32 PRNG.',
        'Trigger bounded retry backoff on simulated packet drop until `retries > maxRetries` or `elapsed > timeoutS`.',
      ],
      engineeringInterpretation:
        'Controlled retries recover isolated frame loss, whereas excessive retries amplify congestion and mask hard link breaks.',
      commonMistakes: [
        'Using non-seeded `Math.random()`, breaking repeatable debugging of intermittent timeouts.',
        'Configuring watchdog timeouts shorter than `retryCount * maxLatency`.',
      ],
      practicalExample:
        'Adjust Packet Loss (30%) and Latency Spike (+200ms) sliders in `Diagnostics & Security` while monitoring delivery ratios in `Traffic Monitor`.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-47',
      prompt: 'If a single packet drop probability is $p = 0.2$ and 1 automatic retry is allowed independently, what is the probability that both attempts drop?',
      options: ['0.04 (4%)', '0.40 (40%)', '0.20 (20%)', '0.008 (0.8%)'],
      correctIndex: 0,
      explanation: 'Two independent drops have probability $p^2 = 0.2^2 = 0.04$.',
    }),
    makeM13Lesson({
      num: 6,
      title: 'Bounded Queues, Deduplication & Overload Protection',
      durationMin: 14,
      conceptExplanation:
        'An unbounded network queue or unbounded message history exhausts memory during link partitions. Bounded queues enforce capacity limits (dropping or flagging oldest excess frames cleanly) and deduplication sequence tracking blocks replay/duplicate bursts.',
      mathLatex: '\\text{QueueLen}(t) \\le Q_{\\max} = 256, \\qquad |\\text{History}(t)| \\le H_{\\max} = 240',
      variables: [
        { symbol: 'Q_{\\max}', meaning: 'Hard upper bound on inflight simulated packets', unit: '\\text{msgs}' },
        { symbol: 'H_{\\max}', meaning: 'Ring buffer limit for delivered packet audit trace', unit: '\\text{msgs}' },
      ],
      derivationSteps: [
        'Assign a monotonic sequence key `(source, target, seq)` to every message.',
        'Check `seenDedupKeys` before committing packet effects to PLC registers.',
        'Enforce hard `Q_max` admission control and cap per-tick queue drain (`<= 128` msgs/step).',
      ],
      engineeringInterpretation:
        'Explicit queue caps guarantee UI responsiveness and deterministic execution even when PLC poll rates exceed broken bandwidth.',
      commonMistakes: [
        'Storing unbounded arrays of diagnostic packets over multi-hour runs.',
        'Double-counting parts sorted if a duplicate packet is delivered twice without dedup checking.',
      ],
      practicalExample:
        'Watch Queue Occupancy and Duplicate Blocked counters inside `Net / SCADA -> Traffic Monitor`.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-47',
      prompt: 'Why must a deterministic network simulator enforce both `Q_max` admission bounds and duplicate sequence keys?',
      options: [
        'To prevent unbounded memory growth under congestion and protect discrete PLC handshakes from duplicate packet double-execution',
        'To erase Modbus RTU CRC checks',
        'To bypass VLAN isolation rules',
        'To make packets travel faster than Ethernet line speed',
      ],
      correctIndex: 0,
      explanation: 'Bounded queues protect runtime stability while deduplication prevents duplicated writes/counters during retries.',
    }),
    makeM13Lesson({
      num: 7,
      title: 'Modbus Data Model: Coils, Discrete Inputs, Input & Holding Registers',
      durationMin: 15,
      conceptExplanation:
        'Modbus organizes PLC and I/O memory into four logical tables: Coils (`0x`, 1-bit RW), Discrete Inputs (`1x`, 1-bit RO), Input Registers (`3x`, 16-bit RO), and Holding Registers (`4x`, 16-bit RW). Mapping physical sensors to RO tables and operator setpoints to RW tables enforces safety boundaries.',
      mathLatex: '\\text{Reg}_{16} \\in [0,\\, 65535], \\qquad \\text{Bit}_{1} \\in \\{\\text{FALSE},\\, \\text{TRUE}\\}',
      variables: [
        { symbol: '0x', meaning: 'Read/Write boolean Coils', unit: 'bit' },
        { symbol: '1x', meaning: 'Read-Only boolean Discrete Inputs', unit: 'bit' },
        { symbol: '3x', meaning: 'Read-Only 16-bit analog Input Registers', unit: 'word' },
        { symbol: '4x', meaning: 'Read/Write 16-bit Holding Registers', unit: 'word' },
      ],
      derivationSteps: [
        'Separate live physical feedback into read-only Discrete Input / Input Register banks.',
        'Store writable motor speed setpoints or cycle commands in Holding Registers (`4x`).',
        'Map 0-based protocol offsets (`addr = 0`) consistently to industrial reference numbers (`40001`).',
      ],
      engineeringInterpretation:
        'Confusing 0-based wire addresses with 1-based reference numbers (`40001`) causes classic off-by-one PLC bugs.',
      commonMistakes: [
        'Attempting FC06 writes to read-only `3x` input registers.',
        'Off-by-one indexing between PDU offset `0` and Modbus table notation `40001`.',
      ],
      practicalExample:
        'Inspect the Live Register Table inside `Modbus TCP / RTU` for Unit 1 (`PLC-1`) and Unit 4 (`Remote I/O`).',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-43',
      prompt: 'Which Modbus table stores 16-bit signed/unsigned values that external SCADA masters can both read (FC03) and write (FC06/FC16)?',
      options: [
        'Holding Registers (`4x`)',
        'Discrete Inputs (`1x`)',
        'Input Registers (`3x`)',
        'Physical RS-485 Parity Bits',
      ],
      correctIndex: 0,
      explanation: 'Holding Registers (`4x`) support read/write 16-bit access via FC03, FC06, and FC16.',
    }),
    makeM13Lesson({
      num: 8,
      title: 'Modbus TCP Framing: MBAP Header, Function Codes & Exceptions',
      durationMin: 16,
      conceptExplanation:
        'Modbus TCP encapsulates the Modbus PDU inside a 7-byte MBAP header: Transaction ID (2B), Protocol ID (`0x0000`, 2B), Length (2B), and Unit ID (1B). Invalid function codes or out-of-range registers return exception code `FC | 0x80` paired with diagnostics (`0x01`, `0x02`, `0x03`, `0x04`).',
      mathLatex: '\\text{ADU}_{\\text{TCP}} = [\\text{TxID}_{2}\\mid \\text{Proto}=0_{2}\\mid \\text{Len}_{2}\\mid \\text{Unit}_{1}\\mid \\text{FC}_{1}\\mid \\text{Data}_{k}]',
      variables: [
        { symbol: '\\text{TxID}', meaning: '2-byte client request/response matching tag', unit: '-' },
        { symbol: '\\text{Unit}', meaning: 'Slave/Controller Unit Identifier', unit: '-' },
        { symbol: '0x02', meaning: 'Illegal Data Address Exception Code', unit: '-' },
      ],
      derivationSteps: [
        'Pack big-endian `TxID`, `0x0000`, remaining `Length = 1 + PDU.length`, and `UnitID`.',
        'Decode `FC` (`01..06`, `15`, `16`) and verify `startAddr + qty <= bankSize`.',
        'Return `FC | 0x80` with `0x02` if address bounds fail or `0x04` if target is write-protected.',
      ],
      engineeringInterpretation:
        'Inspecting hex MBAP+PDU frames lets automation engineers distinguish network timeout from explicit PLC exception rejections (`0x02` vs `0x0B`).',
      commonMistakes: [
        'Ignoring Transaction IDs when multiplexing multiple asynchronous polling loops.',
        'Treating exception `0x02` (bad register address) as a physical wire disconnection.',
      ],
      practicalExample:
        'Send `FC03 Start=0 Qty=4` to `plc-1` and `FC06 Start=999` in `Modbus TCP / RTU` to contrast valid responses against Exception `0x02`.',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-43',
      prompt: 'When a Modbus TCP slave receives a request for register `startAddress = 999` beyond its 64-register map, which exception code does it return?',
      options: [
        '`0x02` (Illegal Data Address)',
        '`0x01` (Illegal Function)',
        '`0x06` (Acknowledge Only)',
        '`0x00` (Success Zero)',
      ],
      correctIndex: 0,
      explanation: 'Out-of-bounds register or coil ranges trigger standard Modbus Exception `0x02` (Illegal Data Address).',
    }),
    makeM13Lesson({
      num: 9,
      title: 'Modbus RTU Serial Framing & T3.5 Inter-Frame Silence',
      durationMin: 15,
      conceptExplanation:
        'Unlike TCP length headers, Modbus RTU delineates frames purely by silent idle gaps of at least `3.5` character times (`T3.5`) over serial lines. Bit count per character depends on start bit, 8 data bits, optional parity bit (`even/odd/none`), and stop bits (`1` or `2`).',
      mathLatex: 't_{\\text{char}} = \\frac{1 + N_{\\text{data}} + N_{\\text{parity}} + N_{\\text{stop}}}{R_{\\text{baud}}}, \\qquad T_{3.5} = \\max(3.5\\,t_{\\text{char}},\\, 1.75\\text{ ms})',
      variables: [
        { symbol: 'R_{\\text{baud}}', meaning: 'Serial baud rate (`9600..115200`)', unit: '\\text{bps}' },
        { symbol: 't_{\\text{char}}', meaning: 'Transmission time of one serial UART frame', unit: '\\text{ms}' },
        { symbol: 'T_{3.5}', meaning: 'Minimum end-of-frame silence boundary', unit: '\\text{ms}' },
      ],
      derivationSteps: [
        'Count total serial frame bits (`11` bits for 8E1 or 8N2, `10` bits for 8N1).',
        'Divide bits per character by baud rate to determine single-character duration.',
        'Clamp `T3.5` to `1.75 ms` for baud rates above `19200 bps` per Modbus Serial Line spec.',
      ],
      engineeringInterpretation:
        'Matching baud rate, parity, and stop bits (`8E1` vs `8N1`) across master and RS-485 fieldbus devices is essential before serial polling can succeed.',
      commonMistakes: [
        'Omitting a 2nd stop bit on `8N2` or mismatching `Even` vs `None` parity across slave nodes.',
        'Confusing simulated serial timing equations with physical UART COM port hardware drivers.',
      ],
      practicalExample:
        'Test `9600 bps 8E1` vs `115200 bps` in `Modbus RTU Serial Simulator` and observe calculated `T3.5` and frame transmission milliseconds.',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-43',
      prompt: 'For `19200 bps` with `8E1` framing (`11` bits per byte), what is one character duration $t_{\\text{char}}$ and $T_{3.5}$?',
      options: [
        '$t_{\\text{char}} \\approx 0.573\\text{ ms}$, $T_{3.5} \\approx 2.005\\text{ ms}$',
        '$t_{\\text{char}} \\approx 5.0\\text{ ms}$, $T_{3.5} \\approx 17.5\\text{ ms}$',
        '$t_{\\text{char}} \\approx 0.01\\text{ ms}$, $T_{3.5} \\approx 0.035\\text{ ms}$',
        '$t_{\\text{char}} \\approx 1.0\\text{ ms}$, $T_{3.5} \\approx 1.0\\text{ ms}$',
      ],
      correctIndex: 0,
      explanation: '$11 / 19200 \\approx 0.5729\\text{ ms}$, and $3.5 \\times 0.5729 \\approx 2.005\\text{ ms}$.',
    }),
    makeM13Lesson({
      num: 10,
      title: 'CRC-16/MODBUS (Polynomial 0xA001) Integrity Verification',
      durationMin: 16,
      conceptExplanation:
        'Every Modbus RTU frame appends a 2-byte cyclic redundancy check computed bit-by-bit in reflected polynomial `0xA001` (from `x^16 + x^15 + x^2 + 1`), transmitted little-endian (`CRC_Lo`, `CRC_Hi`). Any single-bit electrical disturbance breaks CRC verification and forces frame rejection.',
      mathLatex: '\\text{CRC}_{k+1} = \\begin{cases} (\\text{CRC}_k \\gg 1) \\oplus \\text{0xA001} & \\text{if } (\\text{CRC}_k \\land 1) = 1 \\\\ \\text{CRC}_k \\gg 1 & \\text{otherwise} \\end{cases}',
      variables: [
        { symbol: '\\text{0xFFFF}', meaning: 'Initial CRC accumulator seed', unit: '-' },
        { symbol: '\\text{0xA001}', meaning: 'Reflected generator polynomial', unit: '-' },
      ],
      derivationSteps: [
        'Initialize `crc = 0xFFFF`.',
        'For each byte in `[SlaveAddr, FC, ...PDU]`, XOR into low byte of `crc` and shift right 8 bits conditionally XORing `0xA001`.',
        'Append `[crc & 0xFF, (crc >> 8) & 0xFF]` in little-endian byte order.',
      ],
      engineeringInterpretation:
        'Rejecting corrupted RTU frames before parsing prevents electrical noise from flipping PLC actuator coils spuriously.',
      commonMistakes: [
        'Appending CRC bytes big-endian (`Hi`, `Lo`) instead of Modbus little-endian (`Lo`, `Hi`).',
        'Forgetting initial `0xFFFF` preset, producing broken non-standard CRCs.',
      ],
      practicalExample:
        'Enable `Corrupt Frame CRC-16 (Fault Test)` in `Modbus RTU Serial Simulator` and verify explicit CRC mismatch rejection.',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-43',
      prompt: 'In Modbus RTU wire transmission order, how is the 16-bit CRC placed at the end of the serial frame?',
      options: [
        'Little-endian: Low byte (`crc & 0xFF`) first, then High byte (`(crc >> 8) & 0xFF`)',
        'Big-endian: High byte first, then Low byte',
        'Inserted before Slave Address byte 0',
        'Transmitted as ASCII decimal digits',
      ],
      correctIndex: 0,
      explanation: 'Unlike big-endian Modbus data words, the RTU CRC-16 checksum is always transmitted little-endian (`Lo`, `Hi`).',
    }),
    makeM13Lesson({
      num: 11,
      title: 'OPC UA Information Modeling vs Flat Register Maps',
      durationMin: 15,
      conceptExplanation:
        'OPC UA moves beyond numeric register guesses (`40001`) by organizing factory systems into self-describing Objects, Variables, Properties, and typed references (`Organizes`, `HasComponent`, `HasProperty`). Clients browse namespaces dynamically rather than relying solely on static spreadsheets.',
      mathLatex: '\\text{Node} = \\langle \\text{NodeId},\\; \\text{NodeClass},\\; \\text{DataType},\\; \\text{Access},\\; \\text{Quality},\\; t \\rangle',
      variables: [
        { symbol: '\\text{NodeId}', meaning: 'Unique namespace-qualified identifier e.g. `ns=2;s=Line.OEE_Pct`', unit: '-' },
        { symbol: '\\text{Quality}', meaning: 'OPC UA variable status (`Good`, `Uncertain`, `Bad`)', unit: '-' },
      ],
      derivationSteps: [
        'Organize root folder (`ns=0;s=Objects`) into subsystem objects (`PLC_Controller`, `Conveyor_System`, `Robot_Workstations`).',
        'Attach strongly typed `Boolean`, `Int32`, `Double`, and `String` variables beneath each object.',
        'Track value, source timestamp, and quality atomically.',
      ],
      engineeringInterpretation:
        'Self-describing namespaces dramatically shorten multi-vendor cell commissioning across robots, vision systems, and PLCs.',
      commonMistakes: [
        'Conflating an educational OPC UA tree simulator with a binary encrypted IEC 62541 server runtime.',
        'Exposing all configuration properties as blindly writable (`RW`).',
      ],
      practicalExample:
        'Expand `Root Objects` inside `OPC UA Model` to browse live telemetry across Robots, Conveyors, Inspection, and Energy Monitors.',
      visualizer: 'dh',
      relatedExperimentId: 'exp-44',
      prompt: 'What is the primary architectural advantage of an OPC UA Address Space over raw Modbus Holding Registers?',
      options: [
        'Nodes carry self-describing browse names, hierarchy, strict data types, access levels, timestamps, and quality metadata',
        'OPC UA eliminates IP addresses completely',
        'OPC UA only transmits 1-bit coils',
        'OPC UA does not track timestamps',
      ],
      correctIndex: 0,
      explanation: 'OPC UA embeds semantic structure, types, quality, timestamps, and access levels directly in the server model.',
    }),
    makeM13Lesson({
      num: 12,
      title: 'OPC UA Read/Write Attributes & `Bad_NotWritable` Guards',
      durationMin: 13,
      conceptExplanation:
        'Variables declare `RO` (Read-Only) for physical measurements/KPIs or `RW` (Read-Write) for authorized operator setpoints. Attempting to write a read-only node immediately returns `Bad_NotWritable` while leaving plant measurements untouched.',
      mathLatex: '\\text{Write}(v_{\\text{new}}) \\Rightarrow \\begin{cases} \\text{Commit } v \\leftarrow v_{\\text{new}} & \\text{if Access} = \\text{RW} \\\\ \\text{Bad\\_NotWritable} & \\text{if Access} = \\text{RO} \\end{cases}',
      variables: [
        { symbol: '\\text{RO/RW}', meaning: 'Variable node access privilege attribute', unit: '-' },
      ],
      derivationSteps: [
        'Validate `nodeClass` is Variable or Property (not Object folder).',
        'Verify `accessLevel === "RW"`.',
        'Update value, refresh `timestampS`, and set status `Good`.',
      ],
      engineeringInterpretation:
        'Protecting derived OEE counters and sensor states with `RO` prevents buggy HMI scripts from fabricating quality metrics.',
      commonMistakes: [
        'Leaving computed production counts writable so external clients can spoof KPIs.',
      ],
      practicalExample:
        'Try writing `ns=2;s=Line.OEE_Pct` (`RO` -> `Bad_NotWritable`) vs `ns=2;s=Line.TargetSpeed` (`RW` -> Write OK).',
      visualizer: 'dh',
      relatedExperimentId: 'exp-44',
      prompt: 'What happens when a client writes a value to an OPC UA node whose `accessLevel` is `RO` (for instance `Line.OEE_Pct`)?',
      options: [
        'The write is rejected with `Bad_NotWritable` and the node value remains unchanged',
        'The node silently upgrades itself to `RW`',
        'All child variables reset to 0',
        'Modbus Unit ID changes automatically',
      ],
      correctIndex: 0,
      explanation: 'Server attribute enforcement rejects writes to `RO` nodes cleanly with `Bad_NotWritable`.',
    }),
    makeM13Lesson({
      num: 13,
      title: 'OPC UA Monitored Items, Sampling & Publishing Lifetimes',
      durationMin: 15,
      conceptExplanation:
        'Rather than hammering controllers with tight synchronous polls, OPC UA Subscriptions decouple fast `samplingIntervalS` detection from periodic `publishingIntervalS` notification bundles and track keep-alive `lifetimeS` expiration if communication goes silent.',
      mathLatex: 't - t_{\\text{pub,last}} \\ge T_{\\text{pub}}, \\qquad t - t_{\\text{active}} > T_{\\text{life}} \\Rightarrow \\text{Expired}',
      variables: [
        { symbol: 'T_{\\text{pub}}', meaning: 'Subscription notification publish period', unit: '\\text{s}' },
        { symbol: 'T_{\\text{life}}', meaning: 'Maximum silent lifetime before expiry', unit: '\\text{s}' },
      ],
      derivationSteps: [
        'Poll monitored nodes internally at `samplingIntervalS` and queue value changes.',
        'At each `publishingIntervalS` boundary, emit changed values as `DataChangeNotification` entries.',
        'Mark subscription `expired = true` if inactivity surpasses `lifetimeS`.',
      ],
      engineeringInterpretation:
        'Publish-on-change cuts industrial WAN/LAN bandwidth dramatically while flagging silent network drops via subscription expiry.',
      commonMistakes: [
        'Setting `lifetimeS` shorter than `publishingIntervalS`, causing continuous false expirations.',
      ],
      practicalExample:
        'Click `Step Publish Interval` in `OPC UA Model` while conveyor speed or throughput updates to view live DataChange notifications.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-44',
      prompt: 'In an OPC UA subscription, what distinguishes `samplingIntervalS` from `publishingIntervalS`?',
      options: [
        'Sampling checks the node locally for changes, whereas publishing periodically packages queued changes for the client',
        'Sampling encrypts data while publishing formats CSVs',
        'They must always equal zero',
        'Publishing disables monitored items',
      ],
      correctIndex: 0,
      explanation: 'Sampling captures value transitions cleanly, while publishing batches notifications over the network at a controlled cadence.',
    }),
    makeM13Lesson({
      num: 14,
      title: 'SCADA Architecture & Single Shared Simulation Clocks',
      durationMin: 14,
      conceptExplanation:
        'Supervisory Control and Data Acquisition (SCADA) sits at Level 2 above field PLCs. In integrated simulation, SCADA, Distributed PLCs, Network queues, and the 3D Smart Factory must advance on ONE single synchronized time step `dt` so production counts, historian timestamps, and alarms never drift apart.',
      mathLatex: 't_{k+1} = t_k + \\Delta t_{\\text{shared}} \\implies \\text{Factory}(t_{k+1}),\\; \\text{PLCs}(t_{k+1}),\\; \\text{Net}(t_{k+1}),\\; \\text{SCADA}(t_{k+1})',
      variables: [
        { symbol: '\\Delta t_{\\text{shared}}', meaning: 'Single coupled deterministic time step across all subsystems', unit: '\\text{s}' },
      ],
      derivationSteps: [
        'Advance factory physical workpieces and stations by `dt`.',
        'Scan PLC-1/2/3 reading hardware inputs and queued network handshakes.',
        'Drain inflight network packets up to `simTimeS`, then refresh SCADA tags, OPC UA, and Historian at the exact same clock instant.',
      ],
      engineeringInterpretation:
        'Running independent timers between SCADA UI and Factory 3D leads to phantom faults and irreproducible analytics.',
      commonMistakes: [
        'Using separate `setInterval` timers in 3D canvas vs PLC/SCADA modules.',
      ],
      practicalExample:
        'Start the Coupled Clock in `Net / SCADA`, then click `View 3D Factory` — notice `t` matches smoothly between both views.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-45',
      prompt: 'Why must Factory physics, PLC scans, Network queues, and SCADA tags advance under one shared simulation clock?',
      options: [
        'To guarantee causal consistency, synchronized timestamps across alarms/historian, and repeatable deterministic experiments',
        'To double the conveyor belt velocity illegally',
        'To bypass React component rendering',
        'To turn off Modbus TCP Port 502',
      ],
      correctIndex: 0,
      explanation: 'A single coupled clock keeps physical workpieces, PLC handshakes, network latencies, and historian logs perfectly synchronized.',
    }),
    makeM13Lesson({
      num: 15,
      title: 'SCADA Tag Quality Propagation: Good, Uncertain, Bad & Stale',
      durationMin: 15,
      conceptExplanation:
        'An engineering number in SCADA is dangerous without trustworthiness metadata. Each tag tracks explicit quality: `Good` (fresh validated comms), `Uncertain` (borderline or held during warning), `Stale` (communication silent past `staleTimeoutS`), and `Bad` (unreachable/device fault/offline link).',
      mathLatex: 'Q(\\tau) = \\begin{cases} \\text{Bad} & \\text{if !reachable or sourceFault} \\\\ \\text{Stale} & \\text{if } (t - t_{\\text{upd}}) > T_{\\text{stale}} \\\\ \\text{Good} & \\text{otherwise} \\end{cases}',
      variables: [
        { symbol: 'T_{\\text{stale}}', meaning: 'Maximum allowable age without fresh packet update', unit: '\\text{s}' },
        { symbol: 'Q(\\tau)', meaning: 'Evaluated runtime quality status', unit: '-' },
      ],
      derivationSteps: [
        'Check network reachability and online device health for the tag source node.',
        'Compare `(simTimeS - lastUpdatedS)` against configured `staleTimeoutS`.',
        'Render distinct quality badges (`BAD`, `STALE`, `GOOD`) prominently in SCADA Overview & Process Graphics.',
      ],
      engineeringInterpretation:
        'Freezing an old numerical value (`20 parts/min`) as `Good` when a PLC cable breaks misleads operators into trusting dead telemetry.',
      commonMistakes: [
        'Displaying cached sensor numbers with green indicators during communication blackouts.',
      ],
      practicalExample:
        'Click `Partition PLC-1 <-> PLC-2`, step clock past 2.5s, and watch `Conveyor Speed` and `PLC2 Busy` flip explicitly to `BAD` / `STALE`.',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-45',
      prompt: 'When communication to `PLC-2` stays silent past a tag’s `staleTimeoutS`, how must SCADA classify that tag?',
      options: [
        'Transition quality away from `Good` to `Stale` or `Bad` instead of pretending cached data is live',
        'Delete the tag permanently from memory',
        'Force the tag value to `+99999` silently',
        'Ignore the link outage and display green `Good` forever',
      ],
      correctIndex: 0,
      explanation: 'Explicit `Stale`/`Bad` indicators alert operators immediately that displayed telemetry is no longer live.',
    }),
    makeM13Lesson({
      num: 16,
      title: 'SCADA Overview vs Interactive Process Graphics',
      durationMin: 13,
      conceptExplanation:
        'Overview screens prioritize dense numeric tabular visibility across all tags, whereas Process Graphics map plant equipment (`Conveyor`, `Robot-A/B`, `Inspection`, `Tank/Buffer`) spatially with High/Low alarm thresholds and situational color cues.',
      mathLatex: '\\text{Alert}(x) = (x > H_{\\text{lim}}) \\lor (x < L_{\\text{lim}}) \\lor (Q \\neq \\text{Good})',
      variables: [
        { symbol: 'H_{\\text{lim}}, L_{\\text{lim}}', meaning: 'Configured high/low engineering warning limits', unit: 'EU' },
      ],
      derivationSteps: [
        'Bind each graphical equipment block to its primary SCADA tag ID.',
        'Evaluate alarm thresholds and quality flags every UI cycle.',
        'Permit engineering tuning of labels, visibility, and alarm thresholds in the symbol editor.',
      ],
      engineeringInterpretation:
        'High-performance HMI/SCADA uses muted normal backgrounds and reserved bright hues strictly for abnormal or bad-quality states.',
      commonMistakes: [
        'Using bright neon red for normal stopped motors or flashing rainbows across non-alarm labels.',
      ],
      practicalExample:
        'Open `Process Graphics`, select `Conveyor Buffer Fill` or `Cycle Conveyor` symbol, and adjust its High Threshold limit.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-45',
      prompt: 'Why should bright saturated red/amber alerts in SCADA Process Graphics be reserved for faults, threshold breaches, and `Bad/Stale` quality?',
      options: [
        'So abnormal deviations stand out immediately without operator visual fatigue (ISA-101 high-performance HMI principle)',
        'Because CSS cannot render dark colors on SVG elements',
        'Because red graphics reduce Ethernet packet loss',
        'So PLCs run twice as fast',
      ],
      correctIndex: 0,
      explanation: 'Reserving bright alarm colors for genuine abnormalities cuts operator reaction time significantly.',
    }),
    makeM13Lesson({
      num: 17,
      title: 'Supervisory Commands & Communication-Mediated Actuation',
      durationMin: 14,
      conceptExplanation:
        'Operator clicks (`START_PRODUCTION`, `STOP_PRODUCTION`, `ACK_ALARMS`, `RESUME_RECOVERY`) in a distributed factory must travel as explicit `SCADA_CMD` packets across the network queue to `PLC-1`. If the supervisory link is severed, the command fails delivery rather than cheating via local memory.',
      mathLatex: '\\text{Cmd}_{\\text{SCADA}} \\xrightarrow{\\text{Route(scada-srv}\\to\\text{plc-1)}} \\text{Enqueue} \\xrightarrow{\\Delta t \\ge T_{\\text{net}}} \\text{Execute}',
      variables: [
        { symbol: 'T_{\\text{net}}', meaning: 'Actual routed packet delay before PLC command executes', unit: '\\text{ms}' },
      ],
      derivationSteps: [
        'Construct authorized `SCADA_CMD` packet from `scada-srv` toward `plc-1`.',
        'Route via switch fabric; reject immediately if link partition breaks reachability.',
        'Upon delivery, latch supervisory mode into PLC-1 and mirror state into Factory Twin.',
      ],
      engineeringInterpretation:
        'Testing supervisory Start/Stop under network partition verifies that physical remote links—not shared UI state—actually govern control.',
      commonMistakes: [
        'Mutating downstream PLC outputs directly in React onClick handlers without passing through the simulated network queue.',
      ],
      practicalExample:
        'Cut the Core Switch -> OT-CELL link in `Topology & IP`, click `SCADA Start Line`, and observe packet drop protection.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-45',
      prompt: 'In an honest distributed network simulator, what should happen if you click SCADA `Start Production` while the Core Switch link to `PLC-1` is broken?',
      options: [
        'The command packet fails routing/delivery and `PLC-1` does NOT start until communications are restored',
        'The conveyor teleports into running state anyway',
        'Modbus CRC-16 turns off automatically',
        'The historian deletes previous samples',
      ],
      correctIndex: 0,
      explanation: 'Strict network mediation means severed links genuinely block remote supervisory commands.',
    }),
    makeM13Lesson({
      num: 18,
      title: 'In-Memory Historian vs Persistent Time-Series Databases',
      durationMin: 13,
      conceptExplanation:
        'Educational simulations capture bounded in-memory time-series buffers (`<= 200` samples/tag) for live charting, min/max/avg queries, and offline CSV/JSON export. Production plants deploy persistent multi-terabyte disk historians (e.g., Timescale/PI) beyond browser session memory.',
      mathLatex: '\\bar{x}_{[t_1,t_2]} = \\frac{1}{N}\\sum_{k=1}^N x_k, \\qquad N \\le N_{\\max}',
      variables: [
        { symbol: 'N_{\\max}', meaning: 'Bounded circular sample cap per tag', unit: '\\text{samples}' },
        { symbol: '\\bar{x}', meaning: 'Windowed sample mean over query interval', unit: 'EU' },
      ],
      derivationSteps: [
        'Append `[seq, simTimeS, tagId, value, numericValue, quality]` when sampling criteria trigger.',
        'Evict oldest element when per-tag array exceeds `maxSamplesPerTag`.',
        'Filter records over `[t_start, t_end]` for Min/Max/Avg and CSV/JSON export.',
      ],
      engineeringInterpretation:
        'Explicitly distinguishing in-memory circular retention from disk TSDB durability avoids false production assumptions.',
      commonMistakes: [
        'Claiming browser-memory arrays provide multi-year persistent SQL historian retention.',
      ],
      practicalExample:
        'Collect 30 seconds of telemetry in `Historian & Trends` and click `Export CSV` and `Export JSON` to inspect sample metadata.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-46',
      prompt: 'How is this platform’s Historian accurately classified in real-world engineering terms?',
      options: [
        'An in-memory session historian with bounded circular retention, query stats, and CSV/JSON export (not external SQL/TSDB storage)',
        'A distributed 100-node petabyte SQL cluster',
        'An analog magnetic tape drive',
        'A compiler for C++ robotics firmware',
      ],
      correctIndex: 0,
      explanation: 'Honest architectural boundaries keep browser session buffers distinct from persistent industrial time-series databases.',
    }),
    makeM13Lesson({
      num: 19,
      title: 'Periodic Sampling vs Change-of-Value (COV) Deadband Compression',
      durationMin: 15,
      conceptExplanation:
        'Periodic logging captures points every fixed `Delta t_samp` regardless of signal activity. Change-of-Value (COV) logging records new points only when `|x(t) - x_last| >= D` (deadband) or quality changes, radically shrinking archive size on steady variables.',
      mathLatex: '\\text{Store}(t) \\iff |x(t) - x_{\\text{last}}| \\ge D_{\\text{deadband}} \\;\\lor\\; Q(t) \\neq Q_{\\text{last}}',
      variables: [
        { symbol: 'D_{\\text{deadband}}', meaning: 'Numeric deadband threshold before archival', unit: 'EU' },
      ],
      derivationSteps: [
        'In `Periodic` mode, trigger whenever `simTimeS - lastSampleTime >= samplingIntervalS`.',
        'In `COV` mode, evaluate absolute delta from `lastSampleVal` (and store immediately on discrete state/quality transitions).',
        'Quantify storage compression ratio as `(N_periodic - N_cov) / N_periodic`.',
      ],
      engineeringInterpretation:
        'Choosing `D_deadband` balances storage savings against quantization ripple; quality transitions must ALWAYS bypass deadbands.',
      commonMistakes: [
        'Setting COV deadband larger than normal process variation, hiding critical drift.',
        'Suppressing `Good -> Bad` quality alerts due to identical last numerical values.',
      ],
      practicalExample:
        'Switch Historian Sampling Mode between `Periodic` (`0.5s`) and `COV Deadband` (`0.5`) during steady vs varying runs.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-46',
      prompt: 'In `COV Deadband` mode with `deadband = 0.5`, if `Conveyor Speed` changes from `1.20` to `1.22` (`Good -> Good`), should the historian record a sample?',
      options: [
        'No — `|1.22 - 1.20| = 0.02 < 0.5`, so COV suppresses redundant unchanged storage',
        'Yes — every sub-millimeter change is stored every millisecond',
        'Only if Modbus RTU fails',
        'It deletes previous samples instead',
      ],
      correctIndex: 0,
      explanation: 'Changes smaller than `deadband` without quality change are suppressed to conserve historian space.',
    }),
    makeM13Lesson({
      num: 20,
      title: 'Distributed Multi-PLC Coordination (`PLC-1`, `PLC-2`, `PLC-3`)',
      durationMin: 16,
      conceptExplanation:
        'Large automated lines distribute responsibilities across multiple controllers: `PLC-1` owns Conveyor & Infeed, `PLC-2` owns Robot Sorting & Assembly, and `PLC-3` owns Quality Inspection & Packaging. Coordination uses deterministic request/busy/complete/consumed handshake tokens sent over the network.',
      mathLatex: '\\text{PLC-1}(\\text{ReadyReq}) \\xrightarrow{\\text{Net}} \\text{PLC-2}(\\text{Busy}\\to\\text{Complete}) \\xrightarrow{\\text{Net}} \\text{PLC-3}(\\text{QCValid}\\to\\text{Consumed})',
      variables: [
        { symbol: '\\text{ReadyReq}', meaning: 'Part arrival & upstream readiness signal from PLC-1', unit: 'bool' },
        { symbol: '\\text{SortAck/Complete}', meaning: 'Cycle handoff flags emitted by PLC-2', unit: 'bool' },
      ],
      derivationSteps: [
        'Wait for upstream material presence on infeed PLC-1.',
        'Transmit `MATERIAL_READY_REQ` packet across the network to PLC-2.',
        'Hold PLC-1 index feed whenever PLC-2 reports busy or handshake comm drops.',
      ],
      engineeringInterpretation:
        'Distributed multi-PLC lines require explicit four-state request/acknowledge protocols rather than shared memory variables.',
      commonMistakes: [
        'Triggering downstream actuators blindly on time delays instead of closed-loop handshake acknowledgments.',
      ],
      practicalExample:
        'Open `Net / SCADA -> Distributed PLCs` while clicking `Start Distributed Smart Factory` to trace PLC-1 -> PLC-2 -> PLC-3 handshakes.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-45',
      prompt: 'What prevents `PLC-1` from advancing raw parts endlessly into `PLC-2` during a robot sort cycle or communication failure?',
      options: [
        'The explicit network-mediated Ready/Ack/Busy handshake and communication timeout hold logic',
        'Turning off the OPC UA root object',
        'Disabling CRC-16 checks',
        'Increasing Historian deadband to 100',
      ],
      correctIndex: 0,
      explanation: 'Closed-loop handshakes plus comm watchdog holds keep upstream infeed interlocked with downstream availability.',
    }),
    makeM13Lesson({
      num: 21,
      title: 'Conveyor-Robot-QC Station Synchronization & Modbus Mapping',
      durationMin: 14,
      conceptExplanation:
        'Field devices update local I/O scans (`25ms`) while publishing summary registers (`Modbus Unit 1/2/3/4`) and OPC UA telemetry asynchronously. Mapping PLC coils (`%QX0.0`) and registers (`4x00`) maintains coherent visibility between Ladder scans and Modbus clients.',
      mathLatex: '\\text{PLC}_{k}.Q[0] \\mapsto \\text{Modbus}[\\text{Unit } k].\\text{Coil}[0], \\qquad \\text{Count}_k \\mapsto 4\\text{x}[0]',
      variables: [
        { symbol: 'Q[0]', meaning: 'PLC primary output coil', unit: 'bit' },
        { symbol: '4\\text{x}[0]', meaning: 'Modbus holding register word 0', unit: 'word' },
      ],
      derivationSteps: [
        'Execute local PLC scan logic reading sensors and setting coils.',
        'Synchronize live PLC registers to dedicated Unit 1/2/3 Modbus banks.',
        'Serve queued Modbus TCP reads and permitted writes faithfully from each unit bank.',
      ],
      engineeringInterpretation:
        'Mapping each physical controller to a clean Modbus Unit ID preserves modular decoupling across stations.',
      commonMistakes: [
        'Overwriting read-only `3x`/`1x` feedback registers instead of updating inputs strictly from physical simulation state.',
      ],
      practicalExample:
        'Inspect Unit 1, Unit 2, and Unit 3 live registers updating synchronously while running the Distributed Smart Factory.',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-43',
      prompt: 'When `Unit 1` corresponds to `PLC-1`, `Unit 2` to `PLC-2`, and `Unit 3` to `PLC-3`, why is assigning unique `Unit IDs` helpful?',
      options: [
        'It cleanly addresses distinct PLC register maps behind Modbus TCP/RTU gateways without address collision',
        'It converts Ethernet into 9600 bps copper wire',
        'It disables HMI Stop buttons',
        'It forces Historian CSV export every 1ms',
      ],
      correctIndex: 0,
      explanation: 'Unique Unit IDs isolate separate device register spaces even behind shared IP gateways or serial buses.',
    }),
    makeM13Lesson({
      num: 22,
      title: 'Network Partitions, Watchdog Timeouts & Safe Hold States',
      durationMin: 16,
      conceptExplanation:
        'When a cut cable or switch outage partitions `PLC-1` from `PLC-2`, handshake heartbeats stop arriving. Watchdog logic (`elapsed - lastHandshake > 2.5s`) forces `commTimeoutHoldActive = true`, pausing conveyors cleanly in safe hold, marking dependent SCADA tags `Bad`/`Stale`, and emitting an alarm.',
      mathLatex: 't - t_{\\text{lastAck}} > T_{\\text{watchdog}} \\implies \\text{Hold} = 1,\\; \\text{TagQual} = \\text{Bad}',
      variables: [
        { symbol: 'T_{\\text{watchdog}}', meaning: 'Communication timeout period (`2.5 s`)', unit: '\\text{s}' },
      ],
      derivationSteps: [
        'Monitor reachability across critical link edges connecting PLC-1, PLC-2, and PLC-3.',
        'Trigger `NETWORK_PARTITION` fault in Factory Twin once heartbeat timeout expires.',
        'Halt material advance while preserving last known clean counts until link restoration.',
      ],
      engineeringInterpretation:
        'A safe industrial automation network MUST degrade into deterministic stopped/hold operation on partition rather than colliding parts blindly.',
      commonMistakes: [
        'Allowing conveyors to keep feeding material when downstream cell status goes unknown.',
      ],
      practicalExample:
        'Trigger `Partition PLC-1 <-> PLC-2`, step `3.0s`, confirm timeout hold + `Bad` tags, then click `Restore Network` and watch recovery.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-45',
      prompt: 'In the Distributed Smart Factory simulation, what safe behavior occurs after `PLC-1 <-> PLC-2` communication drops past `2.5s`?',
      options: [
        'The system activates communication timeout hold, pauses conveyor motion safely, flags `Bad/Stale` SCADA tags, and resumes cleanly upon link restoration',
        'Conveyors run backward at double speed forever',
        'All robots drop payloads immediately inside the cage',
        'Historian deletes previous records',
      ],
      correctIndex: 0,
      explanation: 'Watchdog timeouts pause material transport safely and preserve telemetry integrity until verified recovery.',
    }),
    makeM13Lesson({
      num: 23,
      title: 'Redundant Ring / Backup Path Failover Mathematics',
      durationMin: 15,
      conceptExplanation:
        'Mission-critical Ethernet topologies supply secondary backup links (`isBackup = true`, e.g., switch-to-switch ring chords). Routing algorithms evaluate primary links first and transparently traverse online backup links only when primary links fail, keeping `PLCs` online with an explicit `[BACKUP]` failover indicator.',
      mathLatex: 'd(u,v) = \\min_{P: u\\to v} \\sum_{e \\in P} \\big(L_e + w_{\\text{backup}}(e)\\big)',
      variables: [
        { symbol: 'L_e', meaning: 'Nominal link propagation delay', unit: '\\text{ms}' },
        { symbol: 'w_{\\text{backup}}', meaning: 'Penalty favoring primary paths over standby rings', unit: '\\text{ms}' },
      ],
      derivationSteps: [
        'Assign small penalty to standby backup edges so nominal traffic follows deterministic primary trunks.',
        'Run Dijkstra/shortest-latency route discovery skipping links where `available === false` or endpoint devices are offline.',
        'Increment `failoverEventsCount` whenever delivered path includes `usedBackupLink`.',
      ],
      engineeringInterpretation:
        'Redundant failover distinguishes resilient managed switches from fragile single-cable topologies without pretending zero latency overhead.',
      commonMistakes: [
        'Assuming backup paths carry zero additional hop latency or switchover delay.',
      ],
      practicalExample:
        'Load the `Ring` preset in `Topology & IP`, cut the direct `PLC-1 <-> PLC-2` link, and Ping `plc-1 -> plc-2` to verify `(BACKUP PATH)` failover.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-47',
      prompt: 'How does shortest-latency routing select the primary path nominally while switching to backup links only during link failure?',
      options: [
        'Backup links remain standby/penalized until primary link availability turns `false`, prompting automatic failover rerouting',
        'Backup links randomly drop 50% of normal packets',
        'It deletes IP addresses from the routing table',
        'It uses CRC-16 corruption as a routing metric',
      ],
      correctIndex: 0,
      explanation: 'Cost weighting plus availability filtering guarantees clean primary preference and immediate backup failover upon link break.',
    }),
    makeM13Lesson({
      num: 24,
      title: 'Ping Diagnostics, Route Tracing & Queue Bottleneck Analysis',
      durationMin: 13,
      conceptExplanation:
        'Structured commissioning starts with reachability and RTT (`2 * pathLatencyMs + 2 * latencyBoostMs`) checks plus hop-by-hop link tracing before troubleshooting high-level SCADA tags or Modbus exceptions.',
      mathLatex: '\\text{RTT}_{u,v} = 2 \\cdot \\left(\\sum_{e \\in P^*} L_e + L_{\\text{boost}}\\right)',
      variables: [
        { symbol: '\\text{RTT}', meaning: 'Simulated round-trip echo delay', unit: '\\text{ms}' },
      ],
      derivationSteps: [
        'Resolve shortest path `u -> v` through current topology graph.',
        'If unreachable, surface the exact broken topology/partition diagnostic (`UNREACHABLE`).',
        'If reachable, report path nodes, RTT ms, and whether backup link routing was engaged.',
      ],
      engineeringInterpretation:
        'Testing Layer-3 ping reachability isolates physical cable cuts and VLAN blocks in seconds before diving into ladder rungs.',
      commonMistakes: [
        'Debugging Modbus register numbers before verifying IP connectivity via Ping.',
      ],
      practicalExample:
        'Run `Ping / Trace Route` between `scada-srv` and `plc-2` in `Diagnostics & Security` both nominally and during link faults.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-47',
      prompt: 'If one-way routed path latency between `scada-srv` and `plc-2` is `6 ms` with `latencyBoostMs = 10 ms`, what is the nominal simulated Ping RTT?',
      options: ['`32 ms`', '`16 ms`', '`6 ms`', '`10 ms`'],
      correctIndex: 0,
      explanation: 'Round-Trip Time doubles one-way delay + boost: $2 \\times (6 + 10) = 32\\text{ ms}$.',
    }),
    makeM13Lesson({
      num: 25,
      title: 'Defensive OT Cybersecurity: Auth Tokens, Write Permissions & Audit Logs',
      durationMin: 15,
      conceptExplanation:
        'Legacy control protocols lacked authentication, letting rogue hosts write coils indiscriminately. Modern OT defense enforces explicit write permissions (`allowRemoteWrite`), cryptographic/session device tokens, and immutable timestamped security audit logs — taught strictly from a defensive engineering standpoint.',
      mathLatex: '\\text{Authorize}(m) = \\text{ValidToken}(m) \\land (\\neg \\text{WriteOp}(m) \\lor \\text{CanWrite}(dst)) \\land \\text{VlanAllow}(src,dst)',
      variables: [
        { symbol: '\\text{CanWrite}(dst)', meaning: 'Device/register write enable flag', unit: 'bool' },
      ],
      derivationSteps: [
        'Verify source device token matches its provisioned credential when `enforceAuthTokens` is active.',
        'Verify remote write privilege when attempting coils/registers or SCADA stop commands.',
        'Record every allowed/denied authorization check into `securityLogs` with severity `critical` for blocks.',
      ],
      engineeringInterpretation:
        'Security education focuses strictly on defending PLCs, verifying tokens, and detecting anomalous remote write attempts—never exploiting systems.',
      commonMistakes: [
        'Leaving `allowRemoteWrite = true` on read-only remote I/O blocks and sensor nodes.',
        'Failing to log denied writes for incident triage.',
      ],
      practicalExample:
        'Run `Test Unauthorized Write` (`rio-1` RO guard) and `Test Invalid Device Token` inside `Diagnostics & Security` and inspect the Audit Trail.',
      visualizer: 'dynamics',
      relatedExperimentId: 'exp-47',
      prompt: 'What happens when `vis-sens` attempts an unauthorized Modbus `FC06` write to write-protected `rio-1`?',
      options: [
        'The write is blocked (`DENIED` / write-protected guard), device registers stay unchanged, and a critical audit event is logged',
        'All PLCs shut down permanently',
        'OPC UA converts to Modbus RTU',
        'VLAN enforcement turns off',
      ],
      correctIndex: 0,
      explanation: 'Defensive write-permission enforcement protects registers and emits clear security audit telemetry.',
    }),
    makeM13Lesson({
      num: 26,
      title: 'VLAN Segmentation Between Supervisory & Field Cell Networks',
      durationMin: 14,
      conceptExplanation:
        'Virtual LANs (`OT-SUPERVISORY`, `OT-CELL`) isolate engineering workstations and historian traffic from deterministic controller-to-controller traffic unless routed explicitly through an approved switch/gateway (`scada-srv` supervisory server).',
      mathLatex: '\\text{VlanAllow}(u,v) \\iff \\text{VLAN}(u) = \\text{VLAN}(v) \\;\\lor\\; u \\in \\{\\text{scada-srv},\\text{core-sw},\\text{cell-sw}\\}',
      variables: [
        { symbol: '\\text{VLAN}(u)', meaning: 'Configured security zone for device u', unit: 'string' },
      ],
      derivationSteps: [
        'Assign switches (`core-sw`, `cell-sw`), SCADA (`scada-srv`), and PLC/I/O nodes to explicit VLAN IDs.',
        'When VLAN segmentation is enforced, block direct unrouted cross-VLAN writes from unprivileged nodes (`eng-ws -> plc-1`).',
        'Audit blocked cross-VLAN attempts for defense-in-depth verification.',
      ],
      engineeringInterpretation:
        'Segmentation contains lateral movement if an engineering laptop is compromised while allowing vetted supervisory paths.',
      commonMistakes: [
        'Placing engineering laptops, cameras, historians, and safety-related interlock PLCs inside one flat unsegmented broadcast domain.',
      ],
      practicalExample:
        'Run `Test Cross-VLAN Segmentation` in `Diagnostics & Security` (`eng-ws -> plc-1`) and verify the `OT-SUPERVISORY -> OT-CELL` block log.',
      visualizer: 'transforms',
      relatedExperimentId: 'exp-47',
      prompt: 'When strict VLAN segmentation is enabled, why is a direct unrouted write from `eng-ws` (`OT-SUPERVISORY`) to `plc-1` (`OT-CELL`) denied?',
      options: [
        'Enforcing OT zone isolation prevents arbitrary unrouted supervisory hosts from writing directly to field cell controllers',
        'Because `eng-ws` does not have an IPv4 address',
        'Because PLCs cannot understand Ethernet cables',
        'Because Modbus uses 32-bit coils',
      ],
      correctIndex: 0,
      explanation: 'Defense-in-depth VLAN policies restrict direct field-cell writes strictly to authorized cell peers and supervisory gateways.',
    }),
    makeM13Lesson({
      num: 27,
      title: 'System Commissioning & Honest Educational Protocol Scope',
      durationMin: 12,
      conceptExplanation:
        'Engineering mastery includes stating exactly what a simulation models versus real industrial hardware. This laboratory simulates TCP/RTU packet framing, CRC-16, OPC UA tree hierarchies, SCADA quality states, circular in-memory historians, distributed PLC handshakes, and failover deterministically offline at zero cost—WITHOUT pretending to be real hardware NICs, physical RS-485 UARTs, certified IEC 62541 servers, external SQL TSDBs, or offensive security scanners.',
      mathLatex: '\\text{Model Fidelity} = \\text{Deterministic Protocol Math} + \\text{Explicit Boundary Transparency}',
      variables: [
        { symbol: '\\text{Budget}', meaning: 'Zero paid cloud/license operational dependencies', unit: '\\text{₹}0' },
      ],
      derivationSteps: [
        'Audit all protocol parsers (MBAP, PDU, CRC-16 `0xA001`) against synthetic test vectors.',
        'Verify end-to-end distributed runs from Factory -> PLCs -> Network -> SCADA -> Historian.',
        'Document real-world hardware gaps honestly for industrial engineering transitions.',
      ],
      engineeringInterpretation:
        'Clear system boundaries empower students to transition seamlessly to physical PLCs (TIA Portal/Codesys/Ignition/Kepware) with sound protocol intuition.',
      commonMistakes: [
        'Deploying browser-level educational protocol code directly onto live industrial safety PLCs or real high-voltage lines.',
      ],
      practicalExample:
        'Execute the full Signature Demo (`Start Distributed Smart Factory` -> inspect Modbus/OPC UA/Historian -> trigger `Partition` -> `Restore`) as a final capstone.',
      visualizer: 'trajectory',
      relatedExperimentId: 'exp-45',
      prompt: 'Which statement accurately reflects the technical boundary of this Milestone 14 Net / SCADA Studio?',
      options: [
        'Deterministic in-browser educational simulator of topologies, IPv4, Modbus TCP/RTU CRC-16, OPC UA tree/subscriptions, SCADA quality, and in-memory historian—not live physical RS-485, certified IEC 62541, or external TSDBs',
        'Directly flashes Allen-Bradley and Siemens physical PLC EPROMs over USB',
        'A commercial cloud SCADA SaaS requiring paid API tokens',
        'An offensive penetration-testing scanner for live factory subnets',
      ],
      correctIndex: 0,
      explanation: 'Stating educational boundaries transparently builds trustworthy, mathematically grounded robotics and automation engineering habits.',
    }),
  ],
};
