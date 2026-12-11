import {
  AlertTriangle,
  CheckCircle2,
  GitBranch,
  Pause,
  Play,
  RotateCcw,
  SkipForward,
  Square,
  Workflow,
} from 'lucide-react';
import {
  AssemblyScenarioId,
  DEFAULT_ASSEMBLY_COMPONENTS,
  getAssemblyScenarioMeta,
} from '../math/assembly';
import { MissionFaultPreset } from '../math/robotMission';
import { FSMRuntime, FSMTransition, stepFSM } from '../math/behaviorTree';
import { useLabStore } from '../store/useLabStore';
import { EquationBlock } from './MathTex';

type CompanionFsmState = 'IDLE' | 'PERCEIVE' | 'NAVIGATE' | 'MANIPULATE' | 'COMPLETE' | 'FAULT';

function deriveCompanionFsmSnapshot(
  status: string,
  completedSteps: string[],
  tick: number
): { state: CompanionFsmState; transitionsFired: string[] } {
  const bb = { status, completedSteps, tick };
  const rt: FSMRuntime<CompanionFsmState, typeof bb> = {
    currentState: 'IDLE',
    history: [],
    stepCount: 0,
    blackboard: bb,
  };
  const transitions: FSMTransition<CompanionFsmState, typeof bb>[] = [
    { from: 'IDLE', to: 'FAULT', label: 'Fault@Idle', guard: (b) => b.status === 'failure' || b.status === 'cancelled' },
    { from: 'IDLE', to: 'PERCEIVE', label: 'StartScan', guard: (b) => b.tick > 0 || b.completedSteps.length > 0 },
    { from: 'PERCEIVE', to: 'FAULT', label: 'Fault@Perceive', guard: (b) => b.status === 'failure' || b.status === 'cancelled' },
    { from: 'PERCEIVE', to: 'NAVIGATE', label: 'Detected->Nav', guard: (b) => b.completedSteps.includes('perceive') },
    { from: 'NAVIGATE', to: 'FAULT', label: 'Fault@Nav', guard: (b) => b.status === 'failure' || b.status === 'cancelled' },
    { from: 'NAVIGATE', to: 'MANIPULATE', label: 'AtWorkstation->IK', guard: (b) => b.completedSteps.includes('drive-pick') },
    { from: 'MANIPULATE', to: 'FAULT', label: 'Fault@Manip', guard: (b) => b.status === 'failure' || b.status === 'cancelled' },
    { from: 'MANIPULATE', to: 'COMPLETE', label: 'VerifiedDone', guard: (b) => b.completedSteps.includes('place-verify') },
  ];
  for (let i = 0; i < 6; i++) {
    const res = stepFSM(rt, transitions);
    if (!res.moved) break;
  }
  return { state: rt.currentState, transitionsFired: rt.history.map((h) => h.label) };
}

const BT_STATUS_COLORS: Record<string, string> = {
  success: 'bg-emerald-500/20 text-emerald-300 border-emerald-500/45',
  running: 'bg-[#71899B]/30 text-[#E8E9E2] border-[#71899B]',
  failure: 'bg-rose-500/20 text-rose-300 border-rose-500/50',
  cancelled: 'bg-amber-500/20 text-amber-200 border-amber-500/45',
  idle: 'bg-slate-800/60 text-slate-400 border-slate-700',
};

export function TaskPlannerPanel() {
  const missionRuntime = useLabStore((s) => s.missionRuntime);
  useLabStore((s) => s.missionVersion);
  const initMissionAction = useLabStore((s) => s.initMissionAction);
  const stepMissionAction = useLabStore((s) => s.stepMissionAction);

  const ctx = missionRuntime?.ctx;
  const statuses = ctx?.statuses ?? {};
  const history = ctx?.history ?? [];

  const btNodes = [
    { id: 'mission-root', label: 'Sequence: Autonomous Mission', kind: 'SEQ' },
    { id: 'step-perceive', label: '1. Camera & HSV Localization', kind: 'ACT' },
    { id: 'step-plan-nav-pick', label: '2. A* Route to Workstation', kind: 'ACT' },
    { id: 'step-drive-pick', label: '3. Pure Pursuit to Pickup', kind: 'ACT' },
    { id: 'step-plan-ik-pick', label: '4. World IK & Collision Guard', kind: 'ACT' },
    { id: 'step-execute-pick', label: '5. Grasp & Stow Payload', kind: 'ACT' },
    { id: 'step-plan-nav-drop', label: '6. Plan Delivery A* Route', kind: 'ACT' },
    { id: 'step-drive-drop', label: '7. Transport to Destination', kind: 'ACT' },
    { id: 'step-place-verify', label: '8. Place & Verify Tolerance', kind: 'ACT' },
  ];

  return (
    <div className="space-y-3">
      <EquationBlock
        compact
        variant="derivation"
        title="Behavior Tree vs. Finite-State Machine"
        math={String.raw`\mathcal{T}_{\text{tick}}(u) \in \{\text{Idle},\,\text{Running},\,\text{Success},\,\text{Failure},\,\text{Cancelled}\}`}
        explanation="Behavior Trees compose hierarchical reactivity (`Sequence`, `Selector`, `Retry`, `Timeout`) cleanly without combinatorial state transitions found in flat FSMs."
      />

      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2 text-[10px]">
        <div className="flex items-center justify-between">
          <span className="font-semibold text-slate-200 flex items-center gap-1">
            <GitBranch className="w-3.5 h-3.5 text-[#B2C1C5]" />
            Live Behavior Tree Execution
          </span>
          <div className="flex gap-1">
            <button
              type="button"
              onClick={() => initMissionAction()}
              className="px-2 py-0.5 bg-[#26394D] border border-slate-700 hover:border-[#71899B] rounded text-slate-200 cursor-pointer"
            >
              Init Tree
            </button>
            <button
              type="button"
              onClick={() => stepMissionAction()}
              className="px-2 py-0.5 bg-[#71899B] hover:bg-[#B2C1C5] text-slate-950 font-semibold rounded cursor-pointer"
            >
              Tick
            </button>
          </div>
        </div>

        <div className="space-y-1">
          {btNodes.map((n) => {
            const st = statuses[n.id] ?? 'idle';
            const cls = BT_STATUS_COLORS[st] ?? BT_STATUS_COLORS.idle;
            return (
              <div
                key={n.id}
                className="flex items-center justify-between gap-2 px-2 py-1 rounded bg-[#26394D] border border-slate-800/80"
              >
                <span className="text-slate-200 truncate">
                  <span className="font-mono text-[9px] text-[#B2C1C5] mr-1.5">[{n.kind}]</span>
                  {n.label}
                </span>
                <span className={`px-1.5 py-0.5 rounded border font-mono text-[8.5px] uppercase ${cls}`}>
                  {st}
                </span>
              </div>
            );
          })}
        </div>

        {ctx?.failureReason && (
          <div className="p-2 rounded bg-rose-950/30 border border-rose-500/45 text-rose-200 text-[9.5px]">
            <strong>Failure Diagnostic:</strong> {ctx.failureReason}
          </div>
        )}
      </div>

      {/* Companion Finite-State Machine (FSM) Readout */}
      {(() => {
        const fsm = deriveCompanionFsmSnapshot(
          missionRuntime?.status ?? 'idle',
          ctx?.blackboard.completedSteps ?? [],
          ctx?.tick ?? 0
        );
        const fsmStates: CompanionFsmState[] = ['IDLE', 'PERCEIVE', 'NAVIGATE', 'MANIPULATE', 'COMPLETE', 'FAULT'];
        return (
          <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1.5 text-[10px]">
            <div className="flex items-center justify-between">
              <span className="font-semibold text-slate-200 flex items-center gap-1">
                <Workflow className="w-3.5 h-3.5 text-amber-400" />
                Companion Finite-State Machine (FSM)
              </span>
              <span
                className={`px-1.5 py-0.5 rounded border font-mono text-[9px] font-semibold ${
                  fsm.state === 'COMPLETE'
                    ? 'bg-emerald-500/20 border-emerald-500/45 text-emerald-300'
                    : fsm.state === 'FAULT'
                    ? 'bg-rose-500/20 border-rose-500/45 text-rose-300'
                    : fsm.state === 'IDLE'
                    ? 'bg-slate-800/70 border-slate-700 text-slate-400'
                    : 'bg-amber-500/20 border-amber-500/45 text-amber-200'
                }`}
              >
                {fsm.state}
              </span>
            </div>
            <div className="flex flex-wrap gap-1">
              {fsmStates.map((stName) => {
                const active = fsm.state === stName;
                return (
                  <span
                    key={stName}
                    className={`px-1.5 py-0.5 rounded font-mono text-[8.5px] border ${
                      active
                        ? stName === 'FAULT'
                          ? 'bg-rose-500/25 border-rose-400 text-rose-200 font-semibold'
                          : 'bg-amber-500/20 border-amber-400/70 text-amber-200 font-semibold'
                        : 'bg-[#26394D] border-slate-800 text-slate-500'
                    }`}
                  >
                    {stName}
                  </span>
                );
              })}
            </div>
            <div className="text-[9px] text-slate-400">
              Edges fired: <span className="font-mono text-slate-300">{fsm.transitionsFired.length > 0 ? fsm.transitionsFired.join(' → ') : 'None (at IDLE)'}</span>
            </div>
          </div>
        );
      })()}

      {/* Trace History */}
      {history.length > 0 && (
        <div className="p-2 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1 text-[9.5px]">
          <span className="font-semibold text-slate-300 block">Tick History (Last 8 Events)</span>
          <div className="max-h-32 overflow-y-auto space-y-1 font-mono">
            {history.slice(-8).map((h, i) => (
              <div key={i} className="text-slate-400">
                <span className="text-[#B2C1C5]">t={h.tick}</span> · {h.label} →{' '}
                <span className="text-slate-200">{h.status}</span>
                {h.detail ? ` (${h.detail})` : ''}
              </div>
            ))}
          </div>
        </div>
      )}
    </div>
  );
}

export function AssemblyMissionPanel() {
  const missionScenarioId = useLabStore((s) => s.missionScenarioId);
  const missionFaultPreset = useLabStore((s) => s.missionFaultPreset);
  const missionRuntime = useLabStore((s) => s.missionRuntime);
  const missionPlaying = useLabStore((s) => s.missionPlaying);
  useLabStore((s) => s.missionVersion);

  const initMissionAction = useLabStore((s) => s.initMissionAction);
  const stepMissionAction = useLabStore((s) => s.stepMissionAction);
  const setMissionPlaying = useLabStore((s) => s.setMissionPlaying);
  const cancelMissionAction = useLabStore((s) => s.cancelMissionAction);

  const meta = getAssemblyScenarioMeta(missionScenarioId);
  const bb = missionRuntime?.ctx.blackboard;
  const status = missionRuntime?.status ?? 'idle';

  return (
    <div className="space-y-3">
      <EquationBlock
        compact
        variant="governing"
        title="Integrated Autonomous Mission"
        math={String.raw`\text{Camera } \to \text{HSV } \to \mathbf{p}_W \to A^* \to T_W^{\text{tool}}(\mathbf{x}_b, q) \to \text{Verify}`}
        explanation="Connects real synthetic camera perception, A* mobile navigation, PUMA 560 World IK, collision checks & geometric placement tolerances (not force press-fit)."
      />

      {/* Scenario & Fault Injection Controls */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2 text-[10px]">
        <div className="flex items-center gap-1.5 font-semibold text-slate-200">
          <Workflow className="w-3.5 h-3.5 text-amber-400" />
          <span>Assembly &amp; Automation Scenario</span>
        </div>

        <select
          aria-label="Assembly scenario"
          value={missionScenarioId}
          onChange={(e) => initMissionAction(e.target.value as AssemblyScenarioId, missionFaultPreset)}
          className="w-full px-1.5 py-1 bg-[#26394D] border border-slate-700 rounded text-slate-100"
        >
          <option value="vision-pick-place">1. Vision-Guided Pick &amp; Place (Red Block)</option>
          <option value="color-sorting">2. Color Sorting (Cyan Module to Zone B)</option>
          <option value="multi-step-assembly">3. Multi-Step Assembly (Stacked Target)</option>
        </select>

        <p className="text-[9.5px] text-slate-400 leading-snug">{meta.description}</p>

        <label className="block">
          <span className="text-slate-400 block mb-0.5">Reliability &amp; Fault Test Mode</span>
          <select
            aria-label="Mission fault injection"
            value={missionFaultPreset}
            onChange={(e) => initMissionAction(missionScenarioId, e.target.value as MissionFaultPreset)}
            className="w-full px-1.5 py-1 bg-[#26394D] border border-slate-700 rounded text-slate-200"
          >
            <option value="nominal">Nominal Run (Full Automation)</option>
            <option value="fault-perception">Test Perception Failure (Miss Target)</option>
            <option value="fault-unreachable">Test Unreachable Grasp (IK Reject)</option>
            <option value="fault-collision">Test Obstacle Collision Block</option>
          </select>
        </label>

        {/* Execution Toolbar */}
        <div className="flex items-center gap-1 pt-1">
          <button
            type="button"
            onClick={() => setMissionPlaying(!missionPlaying)}
            className="flex-1 flex items-center justify-center gap-1 py-1.5 font-semibold bg-[#71899B] hover:bg-[#B2C1C5] text-slate-950 rounded cursor-pointer"
          >
            {missionPlaying ? <Pause className="w-3 h-3" /> : <Play className="w-3 h-3" />}
            <span>{missionPlaying ? 'Pause' : 'Run Mission'}</span>
          </button>
          <button
            type="button"
            onClick={() => stepMissionAction()}
            className="p-1.5 bg-[#26394D] border border-slate-700 rounded text-slate-200 cursor-pointer"
            title="Step Single Tick"
          >
            <SkipForward className="w-3.5 h-3.5" />
          </button>
          <button
            type="button"
            onClick={() => initMissionAction(missionScenarioId, missionFaultPreset)}
            className="p-1.5 bg-[#26394D] border border-slate-700 rounded text-slate-200 cursor-pointer"
            title="Restart Mission"
          >
            <RotateCcw className="w-3.5 h-3.5" />
          </button>
          <button
            type="button"
            onClick={() => cancelMissionAction()}
            className="p-1.5 bg-rose-950/35 border border-rose-500/45 rounded text-rose-300 cursor-pointer"
            title="Cancel & Safe Stow"
          >
            <Square className="w-3.5 h-3.5" />
          </button>
        </div>
      </div>

      {/* Live Mission State & Timeline */}
      {bb && (
        <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2 text-[10px]">
          <div className="flex items-center justify-between">
            <span className="font-semibold text-[#E8E9E2]">{bb.currentPhaseLabel}</span>
            <span className={`px-1.5 py-0.5 rounded border font-mono text-[9px] uppercase ${BT_STATUS_COLORS[status]}`}>
              {status}
            </span>
          </div>

          {bb.verification && (
            <div
              className={`p-2 rounded border flex items-start gap-1.5 text-[9.5px] ${
                bb.verification.passed
                  ? 'bg-emerald-950/25 border-emerald-500/45 text-emerald-200'
                  : 'bg-rose-950/25 border-rose-500/45 text-rose-200'
              }`}
            >
              {bb.verification.passed ? (
                <CheckCircle2 className="w-3.5 h-3.5 shrink-0 mt-0.5" />
              ) : (
                <AlertTriangle className="w-3.5 h-3.5 shrink-0 mt-0.5" />
              )}
              <span>{bb.verification.reason}</span>
            </div>
          )}

          {missionRuntime?.ctx.failureReason && status === 'failure' && (
            <div className="p-2 rounded bg-rose-950/30 border border-rose-500/45 text-rose-200 text-[9.5px]">
              <strong>Stopped Safely:</strong> {missionRuntime.ctx.failureReason}
            </div>
          )}

          <div className="max-h-36 overflow-y-auto space-y-1 font-mono text-[9px]">
            {bb.timeline.map((ev, idx) => (
              <div
                key={idx}
                className={`p-1 rounded border ${
                  ev.status === 'error'
                    ? 'bg-rose-950/20 border-rose-500/35 text-rose-200'
                    : ev.status === 'ok'
                    ? 'bg-emerald-950/15 border-emerald-500/30 text-emerald-200'
                    : 'bg-[#26394D] border-slate-800 text-slate-300'
                }`}
              >
                <span className="text-[#B2C1C5]">[{ev.phase}]</span> {ev.message}
              </div>
            ))}
          </div>
        </div>
      )}

      {/* Assembly Parts Summary */}
      <div className="p-2 rounded bg-[#141E2B] border border-slate-800/85 text-[9px] text-slate-400">
        Workstation Components:{' '}
        {DEFAULT_ASSEMBLY_COMPONENTS.map((c) => c.label).join(' · ')}
      </div>
    </div>
  );
}
