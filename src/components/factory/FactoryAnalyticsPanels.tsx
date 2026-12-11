import { AlertTriangle, CheckCircle2, ShieldAlert, Workflow } from 'lucide-react';
import { useState } from 'react';
import type { FactoryFaultType } from '../../math/factory/faults';
import type { WorkflowNodeType } from '../../math/factory/workflow';
import { useFactoryStore } from '../../store/useFactoryStore';
import { EquationBlock } from '../MathTex';

export function QualityFaultsPanel() {
  const sim = useFactoryStore((s) => s.sim);
  useFactoryStore((s) => s.simVersion);
  const injectFault = useFactoryStore((s) => s.injectFault);
  const recoverFault = useFactoryStore((s) => s.recoverFault);
  const recoverAllFaults = useFactoryStore((s) => s.recoverAllFaults);

  const faultButtons: Array<[FactoryFaultType, string]> = [
    ['conveyor-jam', 'Inject Conveyor Jam'],
    ['workstation-fault', 'Inject Station Fault'],
    ['collision-warning', 'Collision Warning'],
    ['sensor-failure', 'Sensor Failure'],
    ['material-shortage', 'Material Shortage'],
    ['comm-loss', 'Controller Comm Loss'],
    ['rejected-component', 'Boost Defect Reject'],
  ];

  return (
    <div className="space-y-3 text-[11px]">
      {/* Quality & Vision Inspection Counters */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <span className="font-semibold text-slate-200 block">
          Vision Quality Inspection & Sorting
        </span>
        <div className="grid grid-cols-4 gap-1.5 font-mono text-center text-[10px]">
          <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
            <div className="text-slate-400 text-[9px]">Inspected</div>
            <div className="text-slate-100 font-semibold">{sim.kpis.inspectedUnits}</div>
          </div>
          <div className="p-1.5 rounded bg-emerald-950/30 border border-emerald-500/40">
            <div className="text-emerald-300 text-[9px]">Accepted</div>
            <div className="text-emerald-200 font-semibold">{sim.acceptedUnits}</div>
          </div>
          <div className="p-1.5 rounded bg-rose-950/30 border border-rose-500/40">
            <div className="text-rose-300 text-[9px]">Rejected</div>
            <div className="text-rose-200 font-semibold">{sim.rejectedUnits}</div>
          </div>
          <div className="p-1.5 rounded bg-amber-950/30 border border-amber-500/40">
            <div className="text-amber-300 text-[9px]">Rework</div>
            <div className="text-amber-200 font-semibold">{sim.reworkUnits}</div>
          </div>
        </div>
        <div className="text-[9.5px] text-slate-400">
          Combines synthetic pinhole HSV + connected-component geometry verification with configurable synthetic defect injection ({(sim.config.syntheticDefectRate * 100).toFixed(0)}%) — educational model, not industrial AOI.
        </div>

        {sim.inspectionLogs.length > 0 && (
          <div className="max-h-28 overflow-y-auto space-y-1 font-mono text-[9.5px]">
            {sim.inspectionLogs.slice(-6).reverse().map((l, idx) => (
              <div key={idx} className="flex justify-between px-2 py-1 rounded bg-[#26394D] border border-slate-800/70">
                <span className="text-slate-300">
                  {l.materialId} ({l.visionDetectedColor}/{l.visionDetectedShape})
                </span>
                <span
                  className={
                    l.outcome === 'accepted'
                      ? 'text-emerald-300'
                      : l.outcome === 'rework'
                      ? 'text-amber-300'
                      : 'text-rose-300'
                  }
                >
                  {l.outcome.toUpperCase()}
                </span>
              </div>
            ))}
          </div>
        )}
      </div>

      {/* Industrial Fault Injection & Safe Recovery */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="flex items-center justify-between">
          <span className="font-semibold text-slate-200 flex items-center gap-1">
            <ShieldAlert className="w-3.5 h-3.5 text-rose-400" />
            Industrial Fault Injection
          </span>
          {sim.activeFaults.length > 0 && (
            <button
              type="button"
              onClick={recoverAllFaults}
              className="px-2 py-0.5 rounded bg-emerald-500 text-slate-950 font-semibold text-[9.5px] cursor-pointer"
            >
              Recover All ({sim.activeFaults.length})
            </button>
          )}
        </div>

        <div className="flex flex-wrap gap-1">
          {faultButtons.map(([ftype, label]) => (
            <button
              key={ftype}
              type="button"
              onClick={() => injectFault(ftype)}
              className="px-2 py-1 rounded bg-rose-950/35 border border-rose-500/45 hover:bg-rose-900/40 text-rose-200 text-[9.5px] cursor-pointer"
            >
              {label}
            </button>
          ))}
        </div>

        {sim.activeFaults.length > 0 ? (
          <div className="space-y-1.5">
            {sim.activeFaults.map((f) => (
              <div key={f.id} className="p-2 rounded bg-rose-950/25 border border-rose-500/50 space-y-1 text-[9.5px]">
                <div className="flex items-center justify-between">
                  <span className="font-semibold text-rose-200 flex items-center gap-1">
                    <AlertTriangle className="w-3 h-3" /> {f.id}: {f.type}
                  </span>
                  <button
                    type="button"
                    onClick={() => recoverFault(f.id)}
                    className="px-2 py-0.5 rounded bg-emerald-400 text-slate-950 font-semibold cursor-pointer"
                  >
                    Reset & Recover
                  </button>
                </div>
                <div className="text-slate-300">{f.description}</div>
                <div className="text-slate-400">Req: {f.recoveryRequirement}</div>
              </div>
            ))}
          </div>
        ) : (
          <div className="flex items-center gap-1.5 text-[10px] text-emerald-300">
            <CheckCircle2 className="w-3.5 h-3.5" /> No active plant faults; all interlocks healthy.
          </div>
        )}
      </div>
    </div>
  );
}

export function DigitalTwinDashboardPanel() {
  const sim = useFactoryStore((s) => s.sim);
  useFactoryStore((s) => s.simVersion);

  const k = sim.kpis;
  const hist = sim.metricHistory;
  const maxT = Math.max(10, hist[hist.length - 1]?.timeS ?? 10);
  const maxUnits = Math.max(4, ...hist.map((h) => h.completedUnits));

  const throughputPts = hist
    .map((h) => `${((h.timeS / maxT) * 260).toFixed(1)},${(74 - (h.completedUnits / maxUnits) * 62).toFixed(1)}`)
    .join(' ');
  const oeePts = hist
    .map((h) => `${((h.timeS / maxT) * 260).toFixed(1)},${(74 - (h.oeePct / 100) * 62).toFixed(1)}`)
    .join(' ');

  return (
    <div className="space-y-3 text-[11px]">
      <EquationBlock
        compact
        variant="equation"
        title="Educational OEE Breakdown"
        math={String.raw`\text{OEE} = \text{Availability} \times \text{Performance} \times \text{Quality}`}
        explanation={k.oee.educationalDisclaimer}
      />

      {/* KPI Grid */}
      <div className="grid grid-cols-3 gap-1.5 font-mono text-[10px]">
        <div className="p-2 rounded bg-[#141E2B] border border-slate-800">
          <div className="text-slate-400 text-[9px]">OEE Score</div>
          <div className="text-amber-300 text-sm font-semibold">{k.oee.oeePct.toFixed(1)}%</div>
        </div>
        <div className="p-2 rounded bg-[#141E2B] border border-slate-800">
          <div className="text-slate-400 text-[9px]">Throughput</div>
          <div className="text-[#E8E9E2] text-sm font-semibold">{k.throughputUnitsPerMin.toFixed(1)}/m</div>
        </div>
        <div className="p-2 rounded bg-[#141E2B] border border-slate-800">
          <div className="text-slate-400 text-[9px]">Utilization</div>
          <div className="text-emerald-300 text-sm font-semibold">{k.avgWorkstationUtilPct.toFixed(1)}%</div>
        </div>
      </div>

      {/* OEE Factors */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1.5 text-[10px]">
        {[
          ['Availability', k.oee.availabilityPct, 'bg-emerald-400'],
          ['Performance', k.oee.performancePct, 'bg-[#71899B]'],
          ['Quality', k.oee.qualityPct, 'bg-amber-400'],
        ].map(([label, val, barColor]) => (
          <div key={String(label)} className="space-y-0.5">
            <div className="flex justify-between font-mono text-slate-300">
              <span>{label}</span>
              <span>{Number(val).toFixed(1)}%</span>
            </div>
            <div className="w-full h-1.5 bg-slate-800 rounded overflow-hidden">
              <div className={`h-full ${String(barColor)}`} style={{ width: `${Math.min(100, Number(val))}%` }} />
            </div>
          </div>
        ))}
      </div>

      {/* Live SVG Chart: Units Completed (Cyan) & OEE% (Amber) over Time */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1">
        <div className="flex justify-between text-[9.5px] text-slate-300">
          <span>Production Output vs OEE Trend</span>
          <span className="font-mono text-[#E8E9E2]">Done {k.completedJobs}/{sim.jobs.length}</span>
        </div>
        <svg viewBox="0 0 264 80" className="w-full h-24 bg-[#141E2B] rounded border border-slate-800/80">
          <line x1="0" y1="74" x2="264" y2="74" stroke="#405B72" strokeWidth="1" />
          <line x1="0" y1="38" x2="264" y2="38" stroke="#405B72" strokeDasharray="3,3" strokeWidth="1" />
          {hist.length > 1 && (
            <>
              <polyline fill="none" stroke="#22d3ee" strokeWidth="2" points={throughputPts} />
              <polyline fill="none" stroke="#f59e0b" strokeWidth="1.6" strokeDasharray="4,2" points={oeePts} />
            </>
          )}
        </svg>
        <div className="flex justify-between text-[9px] text-slate-400 font-mono">
          <span>Cyan: Accepted Units</span>
          <span>Amber: OEE %</span>
        </div>
      </div>

      {/* Event Timeline */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1">
        <span className="font-semibold text-slate-200 block">Discrete Event Log (Latest 10)</span>
        <div className="max-h-36 overflow-y-auto space-y-1 font-mono text-[9px]">
          {sim.eventLog.slice(-10).reverse().map((ev) => (
            <div key={ev.id} className="text-slate-400 border-b border-slate-800/50 pb-0.5">
              <span className="text-[#B2C1C5]">{ev.timeS.toFixed(1)}s</span>{' '}
              <span className="text-amber-300">[{ev.type}]</span> {ev.detail}
            </div>
          ))}
        </div>
      </div>
    </div>
  );
}

export function WorkflowDesignerPanel() {
  const workflowGraph = useFactoryStore((s) => s.workflowGraph);
  const workflowErrors = useFactoryStore((s) => s.workflowErrors);
  const workflowApplied = useFactoryStore((s) => s.workflowApplied);
  const sim = useFactoryStore((s) => s.sim);

  const addWorkflowNode = useFactoryStore((s) => s.addWorkflowNode);
  const connectWorkflowNodes = useFactoryStore((s) => s.connectWorkflowNodes);
  const removeWorkflowNode = useFactoryStore((s) => s.removeWorkflowNode);
  const validateAndCompileWorkflow = useFactoryStore((s) => s.validateAndCompileWorkflow);
  const resetDefaultWorkflow = useFactoryStore((s) => s.resetDefaultWorkflow);

  const [newType, setNewType] = useState<WorkflowNodeType>('robot-op');
  const [newLabel, setNewLabel] = useState('Extra Robot Pick');
  const [fromId, setFromId] = useState(workflowGraph.nodes[0]?.id ?? 'n-start');
  const [toId, setToId] = useState(workflowGraph.nodes[workflowGraph.nodes.length - 1]?.id ?? 'n-end');

  return (
    <div className="space-y-3 text-[11px]">
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="flex items-center justify-between">
          <span className="font-semibold text-slate-200 flex items-center gap-1">
            <Workflow className="w-3.5 h-3.5 text-[#B2C1C5]" />
            Executable Workflow Designer
          </span>
          <button
            type="button"
            onClick={resetDefaultWorkflow}
            className="text-[9.5px] text-slate-400 hover:text-[#E8E9E2] cursor-pointer"
          >
            Reset Default
          </button>
        </div>

        {/* Visual SVG Graph */}
        <svg viewBox="0 0 1050 165" className="w-full h-28 bg-[#141E2B] border border-slate-800 rounded">
          {workflowGraph.edges.map((ed) => {
            const a = workflowGraph.nodes.find((n) => n.id === ed.fromNodeId);
            const b = workflowGraph.nodes.find((n) => n.id === ed.toNodeId);
            if (!a || !b) return null;
            return (
              <line
                key={ed.id}
                x1={a.x + 36}
                y1={a.y}
                x2={b.x - 36}
                y2={b.y}
                stroke={ed.branch === 'pass' ? '#10b981' : '#38bdf8'}
                strokeWidth="2.2"
              />
            );
          })}
          {workflowGraph.nodes.map((n) => (
            <g key={n.id} transform={`translate(${n.x}, ${n.y})`}>
              <rect
                x="-38"
                y="-16"
                width="76"
                height="32"
                rx="6"
                fill={n.type === 'start' || n.type === 'end' ? '#405B72' : '#26394D'}
                stroke={n.type === 'condition' ? '#f59e0b' : '#22d3ee'}
                strokeWidth="1.5"
              />
              <text
                x="0"
                y="3"
                textAnchor="middle"
                fill="#E8E9E2"
                fontSize="10"
                fontFamily="monospace"
              >
                {n.label.slice(0, 12)}
              </text>
            </g>
          ))}
        </svg>

        {/* Add Node & Connect */}
        <div className="grid grid-cols-3 gap-1 text-[10px]">
          <select
            value={newType}
            onChange={(e) => setNewType(e.target.value as WorkflowNodeType)}
            className="px-1.5 py-1 rounded bg-[#26394D] border border-slate-700 text-slate-200"
          >
            <option value="robot-op">Robot Op</option>
            <option value="inspection">Inspection</option>
            <option value="assembly">Assembly</option>
            <option value="sorting">Sorting</option>
            <option value="delay">Delay</option>
            <option value="storage">Storage</option>
          </select>
          <input
            value={newLabel}
            onChange={(e) => setNewLabel(e.target.value)}
            className="px-1.5 py-1 rounded bg-[#26394D] border border-slate-700 text-slate-200"
            placeholder="Label"
          />
          <button
            type="button"
            onClick={() => addWorkflowNode(newType, newLabel, sim.workstations[0]?.id)}
            className="px-2 py-1 rounded bg-[#26394D] border border-[#71899B] text-[#E8E9E2] cursor-pointer"
          >
            + Add Node
          </button>
        </div>

        <div className="grid grid-cols-3 gap-1 text-[10px]">
          <select
            value={fromId}
            onChange={(e) => setFromId(e.target.value)}
            className="px-1.5 py-1 rounded bg-[#26394D] border border-slate-700 text-slate-200"
          >
            {workflowGraph.nodes.map((n) => (
              <option key={n.id} value={n.id}>
                From: {n.label}
              </option>
            ))}
          </select>
          <select
            value={toId}
            onChange={(e) => setToId(e.target.value)}
            className="px-1.5 py-1 rounded bg-[#26394D] border border-slate-700 text-slate-200"
          >
            {workflowGraph.nodes.map((n) => (
              <option key={n.id} value={n.id}>
                To: {n.label}
              </option>
            ))}
          </select>
          <button
            type="button"
            onClick={() => connectWorkflowNodes(fromId, toId)}
            className="px-2 py-1 rounded bg-[#26394D] border border-slate-700 hover:border-amber-500/50 text-amber-200 cursor-pointer"
          >
            Connect Edge
          </button>
        </div>

        {/* Compile & Execute */}
        <button
          type="button"
          onClick={validateAndCompileWorkflow}
          className="w-full py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-slate-950 font-semibold cursor-pointer"
        >
          Validate, Compile & Apply to Factory Sim
        </button>

        {workflowApplied && workflowErrors.length === 0 && (
          <div className="p-1.5 rounded bg-emerald-950/30 border border-emerald-500/45 text-emerald-200 text-[9.5px]">
            Workflow compiled & live in discrete-event simulator.
          </div>
        )}
        {workflowErrors.length > 0 && (
          <div className="p-1.5 rounded bg-rose-950/30 border border-rose-500/45 text-rose-200 text-[9.5px]">
            {workflowErrors.map((err, i) => (
              <div key={i}>• {err}</div>
            ))}
          </div>
        )}

        <div className="flex flex-wrap gap-1 pt-1">
          {workflowGraph.nodes
            .filter((n) => n.type !== 'start' && n.type !== 'end')
            .map((n) => (
              <button
                key={n.id}
                type="button"
                onClick={() => removeWorkflowNode(n.id)}
                title={`Remove ${n.label}`}
                className="px-1.5 py-0.5 rounded bg-[#26394D] border border-slate-800 hover:border-rose-500/50 text-[9px] text-slate-400 hover:text-rose-300 cursor-pointer"
              >
                × {n.label}
              </button>
            ))}
        </div>
      </div>
    </div>
  );
}
