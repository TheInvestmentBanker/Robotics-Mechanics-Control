import { AlertOctagon, CheckCircle2, Play, RotateCcw, ShieldAlert, StepForward } from 'lucide-react';
import { useState } from 'react';
import type { RobotInstructionKind } from '../../math/plc/robotProgram';
import { useFactoryStore } from '../../store/useFactoryStore';
import { usePlcStore } from '../../store/usePlcStore';

export function SfcInterlocksPanel() {
  const plc = usePlcStore((s) => s.plc);
  usePlcStore((s) => s.plcVersion);
  const pressHmiStart = usePlcStore((s) => s.pressHmiStart);
  const pressHmiReset = usePlcStore((s) => s.pressHmiReset);
  const stepFactoryWithPlcOnce = usePlcStore((s) => s.stepFactoryWithPlcOnce);

  const st = plc.interlockStatus;

  return (
    <div className="grid grid-cols-1 lg:grid-cols-2 gap-3 text-[11px] max-w-6xl mx-auto">
      {/* Sequential Function Chart */}
      <div className="p-3 rounded-md bg-[#26394D] border border-slate-800 space-y-2.5">
        <div className="flex items-center justify-between">
          <span className="font-semibold text-slate-200">
            Sequential Function Chart (SFC) · Cycles: {plc.sfcRuntime.completedCycles}
          </span>
          <div className="flex gap-1 text-[10px]">
            <button
              type="button"
              onClick={pressHmiStart}
              className="px-2 py-0.5 rounded bg-emerald-400 text-slate-950 font-semibold cursor-pointer"
            >
              Start Sequence
            </button>
            <button
              type="button"
              onClick={() => stepFactoryWithPlcOnce(0.4)}
              className="px-2 py-0.5 rounded bg-[#141E2B] border border-slate-700 text-[#E8E9E2] cursor-pointer"
            >
              Step 0.4s
            </button>
          </div>
        </div>

        <div className="space-y-1.5">
          {plc.sfcSteps.map((step) => {
            const active = plc.sfcRuntime.activeStepId === step.id;
            return (
              <div
                key={step.id}
                className={`p-2 rounded border flex items-center justify-between text-[10px] ${
                  active
                    ? step.role === 'fault'
                      ? 'bg-rose-500/20 border-rose-400 text-rose-100 font-semibold'
                      : 'bg-[#71899B]/30 border-[#71899B] text-[#E8E9E2] font-semibold'
                    : 'bg-[#141E2B] border-slate-800 text-slate-400'
                }`}
              >
                <div>
                  <span className="font-mono">{step.name}</span>
                  <div className="text-[9px] opacity-75">Actions: {step.actions.join(', ')}</div>
                </div>
                {active && (
                  <span className="font-mono text-[9.5px] px-1.5 py-0.5 rounded bg-black/30">
                    ACTIVE ({plc.sfcRuntime.stepElapsedS.toFixed(1)}s)
                  </span>
                )}
              </div>
            );
          })}
        </div>
      </div>

      {/* Industrial Operational Interlocks & Latches */}
      <div className="p-3 rounded-md bg-[#26394D] border border-slate-800 space-y-2.5">
        <div className="flex items-center justify-between">
          <span className="font-semibold text-amber-300 flex items-center gap-1">
            <ShieldAlert className="w-3.5 h-3.5" />
            Operational Interlocks & Fault Latches
          </span>
          <button
            type="button"
            onClick={pressHmiReset}
            className="px-2 py-0.5 rounded bg-[#141E2B] border border-slate-700 hover:border-emerald-500/50 text-emerald-300 text-[10px] cursor-pointer"
          >
            Reset Latches
          </button>
        </div>

        <div className="grid grid-cols-2 gap-1.5 font-mono text-[10px]">
          {[
            ['Cell Permissive', st.cellPermissive],
            ['Conveyor Permitted', st.conveyorStartPermitted],
            ['Sorting Gate Permitted', st.sortingGatePermitted],
            ['Workstation Permitted', st.workstationStartPermitted],
            ['Shutdown Latched', st.shutdownLatched],
            ['Fault Latched', st.faultLatched],
          ].map(([label, ok]) => (
            <div
              key={String(label)}
              className="flex items-center justify-between px-2 py-1.5 rounded bg-[#141E2B] border border-slate-800"
            >
              <span className="text-slate-300 font-sans">{label}</span>
              <span className={ok ? 'text-emerald-300' : 'text-rose-300'}>
                {ok ? 'TRUE' : 'FALSE'}
              </span>
            </div>
          ))}
        </div>

        <div className="p-2 rounded bg-amber-950/20 border border-amber-500/35 text-[9.5px] text-amber-200">
          {st.disclaimer}
        </div>
      </div>
    </div>
  );
}

export function RobotProgramPanel() {
  const plc = usePlcStore((s) => s.plc);
  usePlcStore((s) => s.plcVersion);
  const stepRobotProgramOnce = usePlcStore((s) => s.stepRobotProgramOnce);
  const resetRobotProgram = usePlcStore((s) => s.resetRobotProgram);
  const addRobotInstruction = usePlcStore((s) => s.addRobotInstruction);

  const [newOp, setNewOp] = useState<RobotInstructionKind>('MOVEJ');
  const [newOperand, setNewOperand] = useState('%IX0.3');

  const rt = plc.robotInterpreter;

  return (
    <div className="space-y-3 text-[11px] max-w-5xl mx-auto">
      <div className="p-3 rounded-md bg-[#26394D] border border-slate-800 space-y-2.5">
        <div className="flex flex-wrap items-center justify-between gap-2">
          <div>
            <span className="font-semibold text-slate-200">
              Educational Robot Sequencer ({rt.robotId.toUpperCase()})
            </span>
            <div className="text-[9.5px] text-slate-400">
              Executes MoveJ (cubic trajectory + collision check) & MoveL (Cartesian SLERP + IK), synchronized with PLC interlocks—educational pseudocode, not vendor RAPID/KRL.
            </div>
          </div>
          <div className="flex gap-1.5 text-[10px]">
            <button
              type="button"
              onClick={stepRobotProgramOnce}
              className="flex items-center gap-1 px-2.5 py-1 rounded bg-[#71899B] text-slate-950 font-semibold cursor-pointer"
            >
              <StepForward className="w-3 h-3" /> Step Instr
            </button>
            <button
              type="button"
              onClick={resetRobotProgram}
              className="flex items-center gap-1 px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200 cursor-pointer"
            >
              <RotateCcw className="w-3 h-3" /> Reset PC
            </button>
          </div>
        </div>

        {/* Diagnostics Strip */}
        <div className="grid grid-cols-2 sm:grid-cols-4 gap-2 font-mono text-[10px]">
          <div className="p-1.5 rounded bg-[#141E2B] border border-slate-800">
            <span className="text-slate-400 block text-[9px]">Program Counter</span>
            <span className="text-[#E8E9E2] font-semibold">PC = {rt.pc}</span>
          </div>
          <div className="p-1.5 rounded bg-[#141E2B] border border-slate-800">
            <span className="text-slate-400 block text-[9px]">Execution State</span>
            <span className="text-amber-300 font-semibold uppercase">{rt.status}</span>
          </div>
          <div className="p-1.5 rounded bg-[#141E2B] border border-slate-800">
            <span className="text-slate-400 block text-[9px]">Gripper</span>
            <span className="text-slate-200">{rt.gripperClosed ? 'CLOSED' : 'OPEN'}</span>
          </div>
          <div className="p-1.5 rounded bg-[#141E2B] border border-slate-800">
            <span className="text-slate-400 block text-[9px]">Live EE XYZ (m)</span>
            <span className="text-emerald-300">
              [{rt.eePos.map((v) => v.toFixed(2)).join(', ')}]
            </span>
          </div>
        </div>

        {rt.waitingReason && (
          <div className="p-2 rounded bg-amber-950/25 border border-amber-500/40 text-amber-200 text-[10px]">
            Waiting: {rt.waitingReason}
          </div>
        )}
        {rt.faultReason && (
          <div className="p-2 rounded bg-rose-950/25 border border-rose-500/40 text-rose-200 text-[10px]">
            Fault: {rt.faultReason}
          </div>
        )}

        {/* Program Instruction Listing */}
        <div className="max-h-56 overflow-y-auto space-y-1 font-mono text-[10px]">
          {plc.robotProgram.map((ins, idx) => (
            <div
              key={ins.id}
              className={`flex items-center justify-between px-2 py-1 rounded border ${
                idx === rt.pc
                  ? 'bg-[#71899B]/30 border-[#71899B] text-[#E8E9E2]'
                  : 'bg-[#141E2B] border-slate-800 text-slate-300'
              }`}
            >
              <span>
                <span className="text-slate-500 mr-2">{String(idx).padStart(2, '0')}</span>
                <strong className="text-amber-300 mr-2">{ins.op}</strong>
                {ins.operand ?? (ins.targetPoseW ? `[${ins.targetPoseW.join(', ')}]` : ins.delayS ? `${ins.delayS}s` : '')}
              </span>
              <span className="text-slate-500 font-sans text-[9.5px]">{ins.comment}</span>
            </div>
          ))}
        </div>

        {/* Add Instruction */}
        <div className="flex gap-1.5 text-[10px]">
          <select
            value={newOp}
            onChange={(e) => setNewOp(e.target.value as RobotInstructionKind)}
            className="px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200 font-mono"
          >
            {['MOVEJ', 'MOVEL', 'WAIT_DI', 'SET_DO', 'GRIP_OPEN', 'GRIP_CLOSE', 'DELAY', 'END'].map((o) => (
              <option key={o} value={o}>
                {o}
              </option>
            ))}
          </select>
          <input
            value={newOperand}
            onChange={(e) => setNewOperand(e.target.value)}
            className="w-28 px-2 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200 font-mono"
          />
          <button
            type="button"
            onClick={() => addRobotInstruction(newOp, newOperand)}
            className="px-3 py-1 rounded bg-[#141E2B] border border-[#71899B] text-[#E8E9E2] cursor-pointer"
          >
            + Append Instruction
          </button>
        </div>
      </div>
    </div>
  );
}

export function HmiOperatorPanel() {
  const plc = usePlcStore((s) => s.plc);
  usePlcStore((s) => s.plcVersion);
  const sim = useFactoryStore((s) => s.sim);
  useFactoryStore((s) => s.simVersion);

  const pressHmiStart = usePlcStore((s) => s.pressHmiStart);
  const pressHmiStop = usePlcStore((s) => s.pressHmiStop);
  const toggleHmiEStop = usePlcStore((s) => s.toggleHmiEStop);
  const toggleGuardDoor = usePlcStore((s) => s.toggleGuardDoor);
  const pressHmiReset = usePlcStore((s) => s.pressHmiReset);
  const setHmiAutoMode = usePlcStore((s) => s.setHmiAutoMode);
  const triggerSignatureDemoStart = usePlcStore((s) => s.triggerSignatureDemoStart);
  const triggerSignatureJamFault = usePlcStore((s) => s.triggerSignatureJamFault);
  const acknowledgeAndRecoverJam = usePlcStore((s) => s.acknowledgeAndRecoverJam);

  const eStopHealthy = Boolean(plc.inputSnapshot['%IX1.1']);
  const guardClosed = Boolean(plc.inputSnapshot['%IX0.7']);
  const stackGreen = Boolean(plc.outputImage['%QX0.6']);
  const stackRed = Boolean(plc.outputImage['%QX0.7']);

  return (
    <div className="space-y-3 text-[11px] max-w-6xl mx-auto">
      {/* Integrated Scenario Banner */}
      <div className="p-3 rounded-md bg-[#141E2B] border border-[#71899B] flex flex-wrap items-center justify-between gap-2">
        <div>
          <span className="font-semibold text-[#E8E9E2] block">
            Signature Automation Demo: PLC-Controlled Automated Sorting &amp; Assembly Cell
          </span>
          <span className="text-[10px] text-slate-300">
            Executes HMI Start → Permissive Check → Conveyor → Sensor → Vision → SCARA Sort → PUMA Assemble → Jam Interlock &amp; Recovery on live plant state.
          </span>
        </div>
        <div className="flex flex-wrap gap-1.5 text-[10px]">
          <button
            type="button"
            onClick={triggerSignatureDemoStart}
            className="flex items-center gap-1 px-2.5 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-slate-950 font-semibold cursor-pointer"
          >
            <Play className="w-3 h-3" /> Start Automated Cell
          </button>
          <button
            type="button"
            onClick={triggerSignatureJamFault}
            className="px-2.5 py-1.5 rounded bg-rose-500/20 border border-rose-500/55 text-rose-200 cursor-pointer"
          >
            Inject Conveyor Jam
          </button>
          <button
            type="button"
            onClick={acknowledgeAndRecoverJam}
            className="px-2.5 py-1.5 rounded bg-emerald-400 text-slate-950 font-semibold cursor-pointer"
          >
            Ack &amp; Recover Line
          </button>
        </div>
      </div>

      {/* Main HMI Desk */}
      <div className="grid grid-cols-1 lg:grid-cols-3 gap-3">
        {/* Pushbuttons & Safety-Demo Interlocks */}
        <div className="p-3 rounded-md bg-[#26394D] border border-slate-800 space-y-2.5">
          <span className="font-semibold text-slate-200 block">Operator Controls</span>
          <div className="grid grid-cols-2 gap-2 text-[10.5px]">
            <button
              type="button"
              onClick={pressHmiStart}
              className="py-2 rounded bg-emerald-500 hover:bg-emerald-400 text-slate-950 font-bold cursor-pointer"
            >
              START PB (%IX0.0)
            </button>
            <button
              type="button"
              onClick={pressHmiStop}
              className="py-2 rounded bg-slate-700 hover:bg-slate-600 text-slate-100 font-bold cursor-pointer"
            >
              STOP PB (%IX0.1)
            </button>
            <button
              type="button"
              onClick={toggleHmiEStop}
              className={`col-span-2 py-2.5 rounded font-bold border flex items-center justify-center gap-1.5 cursor-pointer ${
                eStopHealthy
                  ? 'bg-rose-950/40 border-rose-500/60 text-rose-200 hover:bg-rose-900/50'
                  : 'bg-rose-500 border-rose-300 text-slate-950'
              }`}
            >
              <AlertOctagon className="w-4 h-4" />
              {eStopHealthy ? 'PRESS SIMULATED E-STOP' : 'RELEASE SIMULATED E-STOP'}
            </button>
            <button
              type="button"
              onClick={pressHmiReset}
              className="py-1.5 rounded bg-amber-500/20 border border-amber-500/50 text-amber-200 font-semibold cursor-pointer"
            >
              RESET LATCH
            </button>
            <button
              type="button"
              onClick={toggleGuardDoor}
              className="py-1.5 rounded bg-[#141E2B] border border-slate-700 text-slate-200 cursor-pointer"
            >
              Door: {guardClosed ? 'CLOSED' : 'OPEN'}
            </button>
          </div>

          <div className="flex items-center justify-between pt-1 text-[10px] border-t border-slate-800">
            <span className="text-slate-300">Cell Mode:</span>
            <div className="flex gap-1">
              <button
                type="button"
                onClick={() => setHmiAutoMode(true)}
                className={`px-2 py-0.5 rounded border cursor-pointer ${
                  plc.hmiAutoMode ? 'bg-[#71899B]/30 border-[#71899B] text-[#E8E9E2]' : 'border-slate-700 text-slate-400'
                }`}
              >
                AUTO
              </button>
              <button
                type="button"
                onClick={() => setHmiAutoMode(false, false)}
                className={`px-2 py-0.5 rounded border cursor-pointer ${
                  !plc.hmiAutoMode ? 'bg-amber-500/20 border-amber-400 text-amber-200' : 'border-slate-700 text-slate-400'
                }`}
              >
                MANUAL
              </button>
            </div>
          </div>
        </div>

        {/* Stack Light & Live Plant Status */}
        <div className="p-3 rounded-md bg-[#26394D] border border-slate-800 space-y-2.5">
          <span className="font-semibold text-slate-200 block">Live Machine &amp; Stack Tower</span>
          <div className="flex items-center gap-4">
            <div className="flex flex-col gap-1 p-1.5 rounded bg-[#141E2B] border border-slate-700">
              <span className={`w-6 h-6 rounded-full border ${stackRed ? 'bg-rose-500 border-rose-200' : 'bg-rose-950/40 border-slate-800'}`} />
              <span className={`w-6 h-6 rounded-full border ${plc.mode === 'PAUSE' || !plc.hmiAutoMode ? 'bg-amber-400 border-amber-200' : 'bg-amber-950/40 border-slate-800'}`} />
              <span className={`w-6 h-6 rounded-full border ${stackGreen ? 'bg-emerald-400 border-emerald-200' : 'bg-emerald-950/40 border-slate-800'}`} />
            </div>
            <div className="space-y-1 font-mono text-[10px]">
              <div>PLC MODE: <strong className="text-[#E8E9E2]">{plc.mode}</strong></div>
              <div>SFC STEP: <strong className="text-amber-300">{plc.sfcRuntime.activeStepId}</strong></div>
              <div>BELT CMD: <strong className="text-slate-200">{plc.outputImage['%QX0.0'] ? 'RUN FWD' : 'STOPPED'}</strong></div>
              <div>FACTORY t: <strong className="text-emerald-300">{sim.simTimeS.toFixed(1)} s</strong></div>
            </div>
          </div>

          <div className="grid grid-cols-3 gap-1.5 font-mono text-center text-[10px]">
            <div className="p-1.5 rounded bg-[#141E2B] border border-slate-800">
              <div className="text-slate-400 text-[9px]">Accepted</div>
              <div className="text-emerald-300 font-semibold">{sim.acceptedUnits}</div>
            </div>
            <div className="p-1.5 rounded bg-[#141E2B] border border-slate-800">
              <div className="text-slate-400 text-[9px]">Rejected</div>
              <div className="text-rose-300 font-semibold">{sim.rejectedUnits}</div>
            </div>
            <div className="p-1.5 rounded bg-[#141E2B] border border-slate-800">
              <div className="text-slate-400 text-[9px]">Cycle C1</div>
              <div className="text-[#E8E9E2] font-semibold">{plc.ladderMem.counters['C1']?.currentValue ?? 0}</div>
            </div>
          </div>
        </div>

        {/* Active HMI Alarms */}
        <div className="p-3 rounded-md bg-[#26394D] border border-slate-800 space-y-2">
          <span className="font-semibold text-slate-200 block">
            Active Plant Alarms ({plc.alarms.getUnresolved().length})
          </span>
          {plc.alarms.getUnresolved().length === 0 ? (
            <div className="flex items-center gap-1.5 text-emerald-300 text-[10px]">
              <CheckCircle2 className="w-4 h-4" /> All operational permissives healthy.
            </div>
          ) : (
            <div className="space-y-1 max-h-40 overflow-y-auto text-[9.5px]">
              {plc.alarms.getUnresolved().map((a) => (
                <div key={a.id} className="p-1.5 rounded bg-rose-950/25 border border-rose-500/45 text-rose-200">
                  <strong className="font-mono">{a.id}</strong> [{a.state.toUpperCase()}]: {a.description}
                </div>
              ))}
            </div>
          )}
        </div>
      </div>
    </div>
  );
}
