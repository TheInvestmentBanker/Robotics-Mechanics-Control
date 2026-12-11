import { useState } from 'react';
import {
  Activity,
  Box,
  Copy,
  Download,
  Eye,
  EyeOff,
  Pause,
  Play,
  Plus,
  RotateCcw,
  SkipForward,
  Trash2,
  Upload,
} from 'lucide-react';
import {
  FactoryEntityKind,
  FactoryTemplateId,
  validateFactoryLayout,
} from '../../math/factory/layout';
import { DEFAULT_PRODUCT_CATALOG, getJobProgressFraction } from '../../math/factory/production';
import type { SchedulingPolicy } from '../../math/factory/scheduling';
import type { WorkstationState } from '../../math/factory/workstation';
import { ROBOT_PRESETS, type RobotId } from '../../math/robots';
import { useFactoryStore } from '../../store/useFactoryStore';
import { EquationBlock } from '../MathTex';

export function FactoryOverviewPanel() {
  const sim = useFactoryStore((s) => s.sim);
  useFactoryStore((s) => s.simVersion);
  const templateId = useFactoryStore((s) => s.templateId);
  const playing = useFactoryStore((s) => s.playing);
  const jobQuantity = useFactoryStore((s) => s.jobQuantity);
  const conveyorSpeedMps = useFactoryStore((s) => s.conveyorSpeedMps);
  const stationCycleMultiplier = useFactoryStore((s) => s.stationCycleMultiplier);
  const schedulingPolicy = useFactoryStore((s) => s.schedulingPolicy);
  const syntheticDefectRate = useFactoryStore((s) => s.syntheticDefectRate);
  const simSpeed = useFactoryStore((s) => s.simSpeed);
  const seed = useFactoryStore((s) => s.seed);

  const loadTemplate = useFactoryStore((s) => s.loadTemplate);
  const setSimConfig = useFactoryStore((s) => s.setSimConfig);
  const startOrResume = useFactoryStore((s) => s.startOrResume);
  const pauseSimulation = useFactoryStore((s) => s.pauseSimulation);
  const resetSimulation = useFactoryStore((s) => s.resetSimulation);
  const stepOnce = useFactoryStore((s) => s.stepOnce);
  const exportLayoutJSON = useFactoryStore((s) => s.exportLayoutJSON);
  const importLayoutJSON = useFactoryStore((s) => s.importLayoutJSON);
  const exportProductionReportJSON = useFactoryStore((s) => s.exportProductionReportJSON);

  const [layoutStatus, setLayoutStatus] = useState<string | null>(null);

  const downloadFile = (filename: string, content: string) => {
    const blob = new Blob([content], { type: 'application/json' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    a.click();
    URL.revokeObjectURL(url);
  };

  return (
    <div className="space-y-3 text-[11px]">
      <EquationBlock
        compact
        variant="governing"
        title="Smart Factory Discrete-Event Loop"
        math={String.raw`t_{k+1} = t_k + \Delta t, \quad \mathcal{E}(t) \xrightarrow{\text{Dispatch}(\pi)} \text{WS}_j \xrightarrow{\text{QC}} \text{OEE}`}
        explanation="Fixed-timestep simulation advances belts, photo-eye sensors, FK/IK trajectories, vision inspection, and scheduling deterministically from seed."
      />

      {/* Playback Controls */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="flex items-center justify-between">
          <span className="font-semibold text-slate-200 flex items-center gap-1.5">
            <Activity className="w-3.5 h-3.5 text-amber-400" />
            Discrete-Event Simulation Clock
          </span>
          <span className="font-mono text-[#E8E9E2]">t = {sim.simTimeS.toFixed(1)} s</span>
        </div>

        <div className="grid grid-cols-4 gap-1.5">
          {playing ? (
            <button
              type="button"
              onClick={pauseSimulation}
              className="flex items-center justify-center gap-1 py-1.5 rounded bg-amber-500 text-slate-950 font-semibold cursor-pointer"
            >
              <Pause className="w-3 h-3" /> Pause
            </button>
          ) : (
            <button
              type="button"
              onClick={startOrResume}
              className="flex items-center justify-center gap-1 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-slate-950 font-semibold cursor-pointer"
            >
              <Play className="w-3 h-3" /> {sim.simTimeS > 0 ? 'Resume' : 'Start'}
            </button>
          )}
          <button
            type="button"
            onClick={() => stepOnce(0.25)}
            className="flex items-center justify-center gap-1 py-1.5 rounded bg-[#26394D] border border-slate-700 hover:border-[#71899B] text-slate-200 cursor-pointer"
          >
            <SkipForward className="w-3 h-3" /> Step
          </button>
          <button
            type="button"
            onClick={resetSimulation}
            className="flex items-center justify-center gap-1 py-1.5 rounded bg-[#26394D] border border-slate-700 hover:border-amber-500/50 text-slate-200 cursor-pointer"
          >
            <RotateCcw className="w-3 h-3" /> Reset
          </button>
          <select
            aria-label="Simulation speed"
            value={simSpeed}
            onChange={(e) => setSimConfig({ simSpeed: Number(e.target.value) })}
            className="px-1.5 py-1 rounded bg-[#26394D] border border-slate-700 text-slate-200 text-[10.5px]"
          >
            <option value={0.5}>0.5x</option>
            <option value={1}>1.0x</option>
            <option value={2}>2.0x</option>
            <option value={4}>4.0x</option>
          </select>
        </div>
      </div>

      {/* Starter Factory Templates */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <span className="font-semibold text-slate-200 block">Starter Factory Templates</span>
        <select
          aria-label="Factory template"
          value={templateId}
          onChange={(e) => loadTemplate(e.target.value as FactoryTemplateId)}
          className="w-full px-2 py-1.5 rounded bg-[#26394D] border border-slate-700 text-slate-200 text-[10.5px]"
        >
          <option value="smart-factory-line">5. Complete Automated Production & Sorting Line</option>
          <option value="pick-place-cell">1. Simple Pick-and-Place Cell</option>
          <option value="sorting-line">2. Robotic Vision Sorting Line</option>
          <option value="multi-robot-assembly">3. Multi-Robot Collaborative Assembly Cell</option>
          <option value="mobile-material-handling">4. Mobile Robot Material Handling Floor</option>
        </select>

        {/* Parameters */}
        <div className="grid grid-cols-2 gap-2 pt-1 text-[10px]">
          <label className="space-y-0.5 text-slate-400">
            <span>Jobs Qty ({jobQuantity})</span>
            <input
              type="range"
              min={2}
              max={16}
              step={1}
              value={jobQuantity}
              onChange={(e) => setSimConfig({ jobQuantity: Number(e.target.value) })}
              className="w-full accent-[#71899B]"
            />
          </label>
          <label className="space-y-0.5 text-slate-400">
            <span>Belt Speed ({conveyorSpeedMps.toFixed(2)} m/s)</span>
            <input
              type="range"
              min={0.15}
              max={1.4}
              step={0.05}
              value={conveyorSpeedMps}
              onChange={(e) => setSimConfig({ conveyorSpeedMps: Number(e.target.value) })}
              className="w-full accent-[#71899B]"
            />
          </label>
          <label className="space-y-0.5 text-slate-400">
            <span>Cycle Scale ({stationCycleMultiplier.toFixed(1)}x)</span>
            <input
              type="range"
              min={0.4}
              max={2.2}
              step={0.1}
              value={stationCycleMultiplier}
              onChange={(e) => setSimConfig({ stationCycleMultiplier: Number(e.target.value) })}
              className="w-full accent-amber-400"
            />
          </label>
          <label className="space-y-0.5 text-slate-400">
            <span>Synth Defect Rate ({(syntheticDefectRate * 100).toFixed(0)}%)</span>
            <input
              type="range"
              min={0}
              max={0.5}
              step={0.05}
              value={syntheticDefectRate}
              onChange={(e) => setSimConfig({ syntheticDefectRate: Number(e.target.value) })}
              className="w-full accent-rose-400"
            />
          </label>
        </div>

        <div className="grid grid-cols-2 gap-2 pt-1 text-[10px]">
          <label className="space-y-0.5 text-slate-400">
            <span>Scheduling Policy</span>
            <select
              value={schedulingPolicy}
              onChange={(e) => setSimConfig({ schedulingPolicy: e.target.value as SchedulingPolicy })}
              className="w-full px-1.5 py-1 rounded bg-[#26394D] border border-slate-700 text-slate-200"
            >
              <option value="FCFS">FCFS (First Come)</option>
              <option value="SPT">SPT (Shortest Op)</option>
              <option value="EDD">EDD (Earliest Due)</option>
              <option value="PRIORITY">Highest Priority</option>
            </select>
          </label>
          <label className="space-y-0.5 text-slate-400">
            <span>Reproducible Seed</span>
            <input
              type="number"
              value={seed}
              onChange={(e) => setSimConfig({ seed: Math.max(1, Number(e.target.value) || 2026) })}
              className="w-full px-1.5 py-1 rounded bg-[#26394D] border border-slate-700 text-slate-200 font-mono"
            />
          </label>
        </div>
      </div>

      {/* Persistence & Export */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <span className="font-semibold text-slate-200 block">Save / Restore & Reports</span>
        <div className="grid grid-cols-2 gap-1.5 text-[10px]">
          <button
            type="button"
            onClick={() => downloadFile('factory-layout.json', exportLayoutJSON())}
            className="flex items-center justify-center gap-1 py-1.5 rounded bg-[#26394D] border border-slate-700 hover:border-[#71899B] text-slate-200 cursor-pointer"
          >
            <Download className="w-3 h-3 text-[#B2C1C5]" /> Save Layout JSON
          </button>
          <label className="flex items-center justify-center gap-1 py-1.5 rounded bg-[#26394D] border border-slate-700 hover:border-[#71899B] text-slate-200 cursor-pointer">
            <Upload className="w-3 h-3 text-amber-400" /> Load Layout
            <input
              type="file"
              accept="application/json"
              className="hidden"
              onChange={(e) => {
                const f = e.target.files?.[0];
                if (!f) return;
                f.text().then((txt) => {
                  const res = importLayoutJSON(txt);
                  setLayoutStatus(res.ok ? 'Layout imported cleanly.' : res.error ?? 'Invalid JSON');
                });
              }}
            />
          </label>
        </div>
        <button
          type="button"
          onClick={() => downloadFile('factory-production-report.json', exportProductionReportJSON())}
          className="w-full flex items-center justify-center gap-1.5 py-1.5 rounded bg-amber-500/15 border border-amber-500/45 hover:bg-amber-500/25 text-amber-200 text-[10px] font-medium cursor-pointer"
        >
          <Download className="w-3.5 h-3.5" /> Export Full Production Report (JSON)
        </button>
        {layoutStatus && <div className="text-[9.5px] text-[#E8E9E2]">{layoutStatus}</div>}
      </div>
    </div>
  );
}

export function FactoryDesignerPanel() {
  const layout = useFactoryStore((s) => s.layout);
  const selectedEntityId = useFactoryStore((s) => s.selectedEntityId);
  useFactoryStore((s) => s.simVersion);

  const selectEntity = useFactoryStore((s) => s.selectEntity);
  const addEntity = useFactoryStore((s) => s.addEntity);
  const updateEntityPose = useFactoryStore((s) => s.updateEntityPose);
  const toggleEntityVisible = useFactoryStore((s) => s.toggleEntityVisible);
  const duplicateEntity = useFactoryStore((s) => s.duplicateEntity);
  const deleteEntity = useFactoryStore((s) => s.deleteEntity);
  const setGridSnap = useFactoryStore((s) => s.setGridSnap);

  const selected = layout.entities.find((e) => e.id === selectedEntityId) ?? null;
  const validation = validateFactoryLayout(layout);

  const palette: Array<[FactoryEntityKind, string]> = [
    ['workstation', '+ Robot Station'],
    ['conveyor', '+ Conveyor'],
    ['inspection', '+ Vision Gate'],
    ['assembly', '+ Assembly Bed'],
    ['packaging', '+ Packaging'],
    ['bin', '+ Bin'],
    ['rack', '+ Rack'],
    ['workbench', '+ Bench'],
    ['mobile-robot', '+ Mobile AGV'],
    ['obstacle', '+ Obstacle'],
    ['safety-zone', '+ Safety Zone'],
  ];

  return (
    <div className="space-y-3 text-[11px]">
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="flex items-center justify-between">
          <span className="font-semibold text-slate-200 flex items-center gap-1">
            <Plus className="w-3.5 h-3.5 text-[#B2C1C5]" />
            Add Factory Entity
          </span>
          <label className="flex items-center gap-1 text-[10px] text-slate-300 cursor-pointer">
            <input
              type="checkbox"
              checked={layout.snapToGrid}
              onChange={(e) => setGridSnap(e.target.checked)}
              className="accent-[#71899B]"
            />
            Snap ({layout.gridStepM} m)
          </label>
        </div>
        <div className="flex flex-wrap gap-1">
          {palette.map(([kind, label]) => (
            <button
              key={kind}
              type="button"
              onClick={() => addEntity(kind)}
              className="px-1.5 py-1 rounded bg-[#26394D] border border-slate-700/80 hover:border-[#71899B] text-[9.5px] text-slate-200 cursor-pointer"
            >
              {label}
            </button>
          ))}
        </div>
      </div>

      {/* Selected Property Inspector */}
      {selected && (
        <div className="p-2.5 rounded-md bg-[#141E2B] border border-amber-500/35 space-y-2">
          <div className="flex items-center justify-between">
            <span className="font-semibold text-amber-200 truncate">{selected.name}</span>
            <div className="flex items-center gap-1">
              <button
                type="button"
                title="Toggle visibility"
                onClick={() => toggleEntityVisible(selected.id)}
                className="p-1 rounded bg-[#26394D] border border-slate-700 text-slate-300 cursor-pointer"
              >
                {selected.visible ? <Eye className="w-3 h-3" /> : <EyeOff className="w-3 h-3" />}
              </button>
              <button
                type="button"
                title="Duplicate"
                onClick={() => duplicateEntity(selected.id)}
                className="p-1 rounded bg-[#26394D] border border-slate-700 text-[#E8E9E2] cursor-pointer"
              >
                <Copy className="w-3 h-3" />
              </button>
              <button
                type="button"
                title="Delete"
                onClick={() => deleteEntity(selected.id)}
                className="p-1 rounded bg-[#26394D] border border-slate-700 text-rose-400 cursor-pointer"
              >
                <Trash2 className="w-3 h-3" />
              </button>
            </div>
          </div>

          <div className="grid grid-cols-3 gap-1.5 text-[10px]">
            <label className="space-y-0.5 text-slate-400">
              <span>X (m)</span>
              <input
                type="number"
                step={0.25}
                value={Number(selected.position[0].toFixed(2))}
                onChange={(e) =>
                  updateEntityPose(selected.id, [Number(e.target.value) || 0, selected.position[1], selected.position[2]])
                }
                className="w-full px-1.5 py-1 rounded bg-[#26394D] border border-slate-700 text-slate-100 font-mono"
              />
            </label>
            <label className="space-y-0.5 text-slate-400">
              <span>Y (m)</span>
              <input
                type="number"
                step={0.25}
                value={Number(selected.position[1].toFixed(2))}
                onChange={(e) =>
                  updateEntityPose(selected.id, [selected.position[0], Number(e.target.value) || 0, selected.position[2]])
                }
                className="w-full px-1.5 py-1 rounded bg-[#26394D] border border-slate-700 text-slate-100 font-mono"
              />
            </label>
            <label className="space-y-0.5 text-slate-400">
              <span>Yaw (°)</span>
              <input
                type="number"
                step={15}
                value={Math.round((selected.yawRad * 180) / Math.PI)}
                onChange={(e) =>
                  updateEntityPose(
                    selected.id,
                    selected.position,
                    ((Number(e.target.value) || 0) * Math.PI) / 180
                  )
                }
                className="w-full px-1.5 py-1 rounded bg-[#26394D] border border-slate-700 text-slate-100 font-mono"
              />
            </label>
          </div>
        </div>
      )}

      {/* Scene Object List */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1.5">
        <span className="font-semibold text-slate-200 flex items-center gap-1">
          <Box className="w-3.5 h-3.5 text-[#B2C1C5]" />
          Factory Entities ({layout.entities.length})
        </span>
        <div className="max-h-48 overflow-y-auto space-y-1">
          {layout.entities.map((ent) => (
            <button
              key={ent.id}
              type="button"
              onClick={() => selectEntity(ent.id)}
              className={`w-full flex items-center justify-between px-2 py-1 rounded text-left text-[10px] border cursor-pointer ${
                ent.id === selectedEntityId
                  ? 'bg-amber-500/15 border-amber-500/50 text-amber-200'
                  : 'bg-[#26394D] border-slate-800 text-slate-300 hover:border-slate-700'
              }`}
            >
              <span className="truncate">{ent.name}</span>
              <span className="font-mono text-[9px] text-slate-400">{ent.kind}</span>
            </button>
          ))}
        </div>
        {(validation.warnings.length > 0 || validation.errors.length > 0) && (
          <div className="p-1.5 rounded bg-amber-950/25 border border-amber-500/35 text-[9.5px] text-amber-200">
            {validation.errors[0] ?? validation.warnings[0]}
          </div>
        )}
      </div>
    </div>
  );
}

export function WorkstationsConveyorsPanel() {
  const sim = useFactoryStore((s) => s.sim);
  useFactoryStore((s) => s.simVersion);
  const setWorkstationRobotModel = useFactoryStore((s) => s.setWorkstationRobotModel);
  const setWorkstationState = useFactoryStore((s) => s.setWorkstationState);
  const setConveyorControl = useFactoryStore((s) => s.setConveyorControl);
  const setConveyorBranchMode = useFactoryStore((s) => s.setConveyorBranchMode);

  return (
    <div className="space-y-3 text-[11px]">
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <span className="font-semibold text-slate-200 block">
          Robot Workstations ({sim.workstations.length})
        </span>
        {sim.workstations.map((ws) => (
          <div key={ws.id} className="p-2 rounded bg-[#26394D] border border-slate-800 space-y-1.5 text-[10px]">
            <div className="flex items-center justify-between">
              <span className="font-semibold text-slate-200 truncate">{ws.name}</span>
              <span
                className={`px-1.5 py-0.5 rounded font-mono text-[8.5px] uppercase border ${
                  ws.state === 'executing'
                    ? 'bg-[#71899B]/30 text-[#E8E9E2] border-[#71899B]'
                    : ws.state === 'fault'
                    ? 'bg-rose-500/20 text-rose-200 border-rose-500/45'
                    : ws.state === 'ready'
                    ? 'bg-emerald-500/20 text-emerald-200 border-emerald-500/45'
                    : 'bg-amber-500/20 text-amber-200 border-amber-500/45'
                }`}
              >
                {ws.state}
              </span>
            </div>
            <div className="grid grid-cols-2 gap-1.5">
              <select
                aria-label={`Robot model for ${ws.name}`}
                value={ws.robotId}
                onChange={(e) => setWorkstationRobotModel(ws.id, e.target.value as RobotId)}
                className="px-1.5 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200"
              >
                {(Object.keys(ROBOT_PRESETS) as RobotId[]).map((rid) => (
                  <option key={rid} value={rid}>
                    {ROBOT_PRESETS[rid].name}
                  </option>
                ))}
              </select>
              <select
                aria-label={`State for ${ws.name}`}
                value={ws.state}
                onChange={(e) => setWorkstationState(ws.id, e.target.value as WorkstationState)}
                className="px-1.5 py-1 rounded bg-[#141E2B] border border-slate-700 text-slate-200"
              >
                <option value="ready">Ready</option>
                <option value="idle">Idle</option>
                <option value="maintenance">Maintenance</option>
                <option value="fault">Fault</option>
              </select>
            </div>
            <div className="text-[9px] text-slate-400 font-mono">
              Env {ws.maxReachM.toFixed(2)}m · Ops {ws.completedOps} · Busy {ws.busyTimeS.toFixed(1)}s
              {ws.activeOperationName ? ` · Active: ${ws.activeOperationName}` : ''}
            </div>
          </div>
        ))}
      </div>

      {/* Conveyors & Live Photo-Eye Sensors */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <span className="font-semibold text-slate-200 block">
          Conveyors & Sensors ({sim.conveyors.length})
        </span>
        {sim.conveyors.map((c) => (
          <div key={c.id} className="p-2 rounded bg-[#26394D] border border-slate-800 space-y-1.5 text-[10px]">
            <div className="flex items-center justify-between">
              <span className="font-semibold text-slate-200 truncate">{c.name}</span>
              <span className="font-mono text-[9px] text-[#E8E9E2]">
                {c.state.toUpperCase()} · {c.speedMps.toFixed(2)} m/s
              </span>
            </div>
            <div className="flex flex-wrap gap-1">
              <button
                type="button"
                onClick={() => setConveyorControl(c.id, { state: 'running', direction: 'forward' })}
                className="px-2 py-0.5 rounded bg-emerald-500/20 border border-emerald-500/45 text-emerald-200 cursor-pointer"
              >
                Start Fwd
              </button>
              <button
                type="button"
                onClick={() => setConveyorControl(c.id, { state: 'running', direction: 'reverse' })}
                className="px-2 py-0.5 rounded bg-amber-500/20 border border-amber-500/45 text-amber-200 cursor-pointer"
              >
                Reverse
              </button>
              <button
                type="button"
                onClick={() => setConveyorControl(c.id, { state: 'stopped', direction: 'stopped' })}
                className="px-2 py-0.5 rounded bg-slate-800 border border-slate-700 text-slate-200 cursor-pointer"
              >
                Stop
              </button>
              <select
                value={c.branchGateMode}
                onChange={(e) => setConveyorBranchMode(c.id, e.target.value as 'default' | 'reject-branch' | 'alternating')}
                className="px-1.5 py-0.5 rounded bg-[#141E2B] border border-slate-700 text-slate-200"
              >
                <option value="default">Gate: Main</option>
                <option value="reject-branch">Gate: Branch 2</option>
              </select>
            </div>
            <div className="flex flex-wrap gap-1 pt-0.5">
              {c.sensors.map((s) => (
                <span
                  key={s.id}
                  className={`px-1.5 py-0.5 rounded font-mono text-[8.5px] border ${
                    s.triggered
                      ? 'bg-amber-500/25 border-amber-400 text-amber-200'
                      : 'bg-[#141E2B] border-slate-800 text-slate-500'
                  }`}
                >
                  {s.kind}:{s.triggered ? 'ON' : 'off'}
                </span>
              ))}
            </div>
          </div>
        ))}
      </div>
    </div>
  );
}

export function JobsSchedulingPanel() {
  const sim = useFactoryStore((s) => s.sim);
  const comparisonRows = useFactoryStore((s) => s.comparisonRows);
  useFactoryStore((s) => s.simVersion);

  const addCustomProductionJob = useFactoryStore((s) => s.addCustomProductionJob);
  const runPolicyComparison = useFactoryStore((s) => s.runPolicyComparison);

  const [newProdId, setNewProdId] = useState(DEFAULT_PRODUCT_CATALOG[0].id);
  const [newPrio, setNewPrio] = useState(8);

  return (
    <div className="space-y-3 text-[11px]">
      {/* Add Job */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <span className="font-semibold text-slate-200 block">Add Production Job</span>
        <div className="flex gap-1.5 text-[10px]">
          <select
            value={newProdId}
            onChange={(e) => setNewProdId(e.target.value)}
            className="flex-1 px-2 py-1 rounded bg-[#26394D] border border-slate-700 text-slate-200"
          >
            {DEFAULT_PRODUCT_CATALOG.map((p) => (
              <option key={p.id} value={p.id}>
                {p.name}
              </option>
            ))}
          </select>
          <input
            type="number"
            min={1}
            max={10}
            value={newPrio}
            onChange={(e) => setNewPrio(Number(e.target.value) || 5)}
            className="w-12 px-1.5 py-1 rounded bg-[#26394D] border border-slate-700 text-slate-200 font-mono"
            title="Job priority"
          />
          <button
            type="button"
            onClick={() => addCustomProductionJob(newProdId, newPrio, 24)}
            className="px-2.5 py-1 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-slate-950 font-semibold cursor-pointer"
          >
            Queue
          </button>
        </div>
      </div>

      {/* Bottleneck Indicator */}
      <div className="p-2 rounded-md bg-amber-950/25 border border-amber-500/40 text-[10px] text-amber-200">
        <strong>Bottleneck Analysis:</strong> {sim.bottleneck.explanation}
      </div>

      {/* Live Job Queue */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1.5">
        <span className="font-semibold text-slate-200 block">
          Production Job Queue ({sim.jobs.length})
        </span>
        <div className="max-h-44 overflow-y-auto space-y-1 text-[10px]">
          {sim.jobs.map((job) => {
            const pct = Math.round(getJobProgressFraction(job) * 100);
            const activeOp = job.operations.find((o) => o.status === 'executing');
            return (
              <div key={job.id} className="p-1.5 rounded bg-[#26394D] border border-slate-800 space-y-1">
                <div className="flex items-center justify-between">
                  <span className="font-mono font-semibold text-slate-200">
                    {job.id} <span className="text-slate-400 font-normal">P{job.priority}</span>
                  </span>
                  <span className="font-mono text-[9px] text-[#E8E9E2] uppercase">
                    {job.status} · {pct}%
                  </span>
                </div>
                <div className="w-full h-1 bg-slate-800 rounded overflow-hidden">
                  <div className="h-full bg-[#71899B]" style={{ width: `${pct}%` }} />
                </div>
                <div className="text-[9px] text-slate-400 flex justify-between">
                  <span>{activeOp ? `${activeOp.label} (${activeOp.assignedWorkstationId ?? 'cell'})` : job.productName}</span>
                  <span>wait {job.waitingTimeS.toFixed(1)}s</span>
                </div>
              </div>
            );
          })}
        </div>
      </div>

      {/* Compare Scheduling Policies */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="flex items-center justify-between">
          <span className="font-semibold text-slate-200">Compare Scheduling Policies</span>
          <button
            type="button"
            onClick={runPolicyComparison}
            className="px-2 py-1 rounded bg-amber-500 hover:bg-amber-400 text-slate-950 font-semibold text-[10px] cursor-pointer"
          >
            Run 4-Policy Study
          </button>
        </div>

        {comparisonRows.length > 0 && (
          <div className="overflow-x-auto">
            <table className="w-full text-left font-mono text-[9.5px] border-collapse">
              <thead>
                <tr className="text-slate-400 border-b border-slate-800">
                  <th className="py-1">Policy</th>
                  <th className="py-1">Makespan</th>
                  <th className="py-1">Thru (/m)</th>
                  <th className="py-1">Wait</th>
                  <th className="py-1">OnTime%</th>
                </tr>
              </thead>
              <tbody>
                {comparisonRows.map((r) => (
                  <tr key={r.policy} className="border-b border-slate-800/50 text-slate-200">
                    <td className="py-1 text-[#E8E9E2]">{r.policy}</td>
                    <td className="py-1">{r.makespanS.toFixed(1)}s</td>
                    <td className="py-1">{r.throughputUnitsPerMin.toFixed(1)}</td>
                    <td className="py-1">{r.avgWaitingTimeS.toFixed(1)}s</td>
                    <td className="py-1">{r.onTimeRatePct.toFixed(0)}%</td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
        )}
      </div>
    </div>
  );
}
