import React, { useEffect } from 'react';
import {
  CheckCircle2,
  ChevronLeft,
  ChevronRight,
  Compass,
  Play,
  Sparkles,
  X,
} from 'lucide-react';
import {
  DEMO_JOINT_VELOCITIES,
  GUIDED_DEMO_STAGES,
} from '../demo/guidedDemo';
import { RAD2DEG, validateSE3 } from '../math/matrix';
import { useLabStore } from '../store/useLabStore';

export const GuidedDemoOverlay: React.FC = () => {
  const guidedDemoActive = useLabStore((s) => s.guidedDemoActive);
  const guidedDemoStage = useLabStore((s) => s.guidedDemoStage);
  const guidedDemoBundle = useLabStore((s) => s.guidedDemoBundle);
  const selectedIKIndex = useLabStore((s) => s.selectedIKIndex);
  const setGuidedDemoStage = useLabStore((s) => s.setGuidedDemoStage);
  const exitGuidedDemo = useLabStore((s) => s.exitGuidedDemo);
  const selectIKSolution = useLabStore((s) => s.selectIKSolution);
  const setTrajPlaying = useLabStore((s) => s.setTrajPlaying);
  const setCtrlPlaying = useLabStore((s) => s.setCtrlPlaying);

  useEffect(() => {
    if (!guidedDemoActive) return;

    const handleKeyDown = (e: KeyboardEvent) => {
      const target = e.target as HTMLElement | null;
      const tag = target?.tagName?.toLowerCase();
      if (tag === 'input' || tag === 'textarea' || tag === 'select' || target?.isContentEditable) {
        return;
      }

      if (e.key === 'ArrowRight') {
        e.preventDefault();
        setGuidedDemoStage(Math.min(GUIDED_DEMO_STAGES.length - 1, guidedDemoStage + 1));
      } else if (e.key === 'ArrowLeft') {
        e.preventDefault();
        setGuidedDemoStage(Math.max(0, guidedDemoStage - 1));
      } else if (e.key === 'Escape') {
        e.preventDefault();
        exitGuidedDemo();
      }
    };

    window.addEventListener('keydown', handleKeyDown);
    return () => window.removeEventListener('keydown', handleKeyDown);
  }, [guidedDemoActive, guidedDemoStage, setGuidedDemoStage, exitGuidedDemo]);

  if (!guidedDemoActive || !guidedDemoBundle) return null;

  const stage = GUIDED_DEMO_STAGES[guidedDemoStage] ?? GUIDED_DEMO_STAGES[0];
  const bundle = guidedDemoBundle;
  const totalStages = GUIDED_DEMO_STAGES.length;
  const isFirst = guidedDemoStage === 0;
  const isLast = guidedDemoStage === totalStages - 1;

  const se3Diag = validateSE3(bundle.fkStage3.endEffector);
  const detR = se3Diag.determinant;
  const orthoErr = se3Diag.orthogonalityError;
  const validIKSolutions = bundle.ikReport.solutions.filter((sol) => sol.success);

  // Aggregate Stage 7 RMS error & peak torque directly from simulated JointControlMetrics
  const maxRmsDeg = Math.max(...bundle.controlSim.jointMetrics.map((m) => m.rmsError * RAD2DEG));
  const maxPeakEffort = Math.max(...bundle.controlSim.jointMetrics.map((m) => m.peakEffort));
  const maxSatPct = Math.max(...bundle.controlSim.jointMetrics.map((m) => m.saturationPct));

  return (
    <section
      role="region"
      aria-label="Guided Engineering Demonstration"
      className="no-print absolute bottom-3 left-3 right-3 sm:right-auto sm:w-[460px] max-h-[calc(100%-1.5rem)] flex flex-col bg-[#26394D]/96 backdrop-blur-md border border-[#71899B] rounded-lg shadow-xl z-30 overflow-hidden"
    >
      {/* Header strip */}
      <div className="px-3.5 py-2.5 bg-[#141E2B] border-b border-[#405B72] flex items-center justify-between gap-2">
        <div className="flex items-center gap-2 min-w-0">
          <span className="inline-flex items-center gap-1 px-2 py-0.5 rounded bg-[#405B72] border border-[#71899B] text-[#E8E9E2] text-[10px] font-semibold uppercase tracking-wider shrink-0">
            <Sparkles className="w-3 h-3" />
            Demo {stage.number}/{totalStages}
          </span>
          <h2 className="text-xs font-semibold text-[#E8E9E2] truncate">{stage.title}</h2>
        </div>

        <button
          type="button"
          onClick={exitGuidedDemo}
          aria-label="Exit Guided Demonstration"
          title="Exit Guided Demo (Esc)"
          className="inline-flex items-center gap-1 px-2 py-1 rounded text-[11px] font-medium text-[#B2C1C5] hover:text-[#E8E9E2] hover:bg-[#405B72] border border-[#71899B]/60 transition-colors shrink-0"
        >
          <X className="w-3.5 h-3.5" />
          <span>Exit</span>
        </button>
      </div>

      {/* Stage indicator pills */}
      <div
        className="px-3.5 py-2 bg-[#141E2B]/80 border-b border-[#405B72] flex items-center gap-1.5 overflow-x-auto"
        role="tablist"
        aria-label="Demonstration stages"
      >
        {GUIDED_DEMO_STAGES.map((item) => {
          const active = item.index === guidedDemoStage;
          return (
            <button
              key={item.number}
              type="button"
              role="tab"
              aria-selected={active}
              aria-current={active ? 'step' : undefined}
              aria-label={`Stage ${item.number}: ${item.title}`}
              title={`${item.number}. ${item.title}`}
              onClick={() => setGuidedDemoStage(item.index)}
              className={`h-6 min-w-7 px-2 rounded text-[11px] font-mono font-semibold transition-colors shrink-0 ${
                active
                  ? 'bg-[#71899B] text-[#141E2B]'
                  : item.index < guidedDemoStage
                  ? 'bg-[#405B72] text-[#E8E9E2] border border-[#71899B] hover:bg-[#71899B] hover:text-[#141E2B]'
                  : 'bg-[#26394D] text-[#B2C1C5] border border-[#405B72] hover:text-[#E8E9E2] hover:border-[#71899B]'
              }`}
            >
              {item.number}
            </button>
          );
        })}
      </div>

      {/* Body */}
      <div className="p-3.5 overflow-y-auto space-y-2.5 text-xs">
        <div>
          <div className="text-[11px] font-semibold text-[#E8E9E2]">{stage.subtitle}</div>
          <p className="mt-1 text-[11.5px] leading-relaxed text-[#B2C1C5]">{stage.explanation}</p>
        </div>

        {/* Stage-specific live computed telemetry */}
        {stage.number === 1 && (
          <div className="grid grid-cols-2 gap-1.5 bg-[#141E2B] border border-[#405B72] rounded p-2.5 font-mono text-[11px]">
            <div>
              <span className="text-slate-500 block text-[10px]">Kinematics</span>
              <span className="text-slate-200">6-DOF Serial 6R</span>
            </div>
            <div>
              <span className="text-slate-500 block text-[10px]">Pedestal Height</span>
              <span className="text-slate-200">0.6718 m</span>
            </div>
            <div>
              <span className="text-slate-500 block text-[10px]">Upper / Forearm</span>
              <span className="text-slate-200">a₂ = 0.4318 m, d₄ = 0.4318 m</span>
            </div>
            <div>
              <span className="text-slate-500 block text-[10px]">Wrist Offset</span>
              <span className="text-slate-200">d₃ = 0.15005 m, d₅ = 0</span>
            </div>
          </div>
        )}

        {stage.number === 2 && (
          <div className="bg-[#141E2B] border border-slate-800 rounded p-2.5 space-y-1.5">
            <div className="text-[10px] uppercase tracking-wider text-slate-400 font-semibold">
              Active PUMA 560 Joint Angles (deg)
            </div>
            <div className="grid grid-cols-3 gap-1.5 font-mono text-[11px]">
              {bundle.stage2Q.map((rad, i) => (
                <div
                  key={i}
                  className="bg-[#26394D]/90 border border-slate-800 rounded px-2 py-1 flex items-center justify-between"
                >
                  <span className="text-slate-400">q{i + 1}</span>
                  <span className="text-[#E8E9E2] font-semibold">
                    {(rad * RAD2DEG).toFixed(1)}°
                  </span>
                </div>
              ))}
            </div>
          </div>
        )}

        {stage.number === 3 && (
          <div className="bg-[#141E2B] border border-slate-800 rounded p-2.5 space-y-2 font-mono text-[11px]">
            <div className="grid grid-cols-2 gap-2">
              <div>
                <span className="text-slate-400 block text-[10px] font-sans">Position (World 0)</span>
                <span className="text-[#E8E9E2] font-semibold">
                  [{bundle.fkStage3.position.map((v) => v.toFixed(4)).join(', ')}] m
                </span>
              </div>
              <div>
                <span className="text-slate-400 block text-[10px] font-sans">RPY Orientation</span>
                <span className="text-slate-200">
                  {(bundle.fkStage3.rpy.roll * RAD2DEG).toFixed(1)}°,{' '}
                  {(bundle.fkStage3.rpy.pitch * RAD2DEG).toFixed(1)}°,{' '}
                  {(bundle.fkStage3.rpy.yaw * RAD2DEG).toFixed(1)}°
                </span>
              </div>
            </div>
            <div className="flex items-center justify-between pt-1.5 border-t border-slate-800/80 text-[10.5px]">
              <span className="text-slate-400">
                det(R) = <span className="text-emerald-300">{detR.toFixed(6)}</span>
              </span>
              <span className="text-slate-400">
                ‖RᵀR − I‖∞ = <span className="text-emerald-300">{orthoErr.toExponential(1)}</span>
              </span>
            </div>
          </div>
        )}

        {stage.number === 4 && (
          <div className="bg-[#141E2B] border border-slate-800 rounded p-2.5 space-y-2">
            <div className="flex items-center justify-between text-[10.5px]">
              <span className="text-slate-400 font-mono">
                Target: [{bundle.ikTargetPos.map((v) => v.toFixed(3)).join(', ')}] m
              </span>
              <span className="text-emerald-300 font-semibold">
                {validIKSolutions.length} feasible branch{validIKSolutions.length === 1 ? '' : 'es'}
              </span>
            </div>
            <div className="grid grid-cols-1 gap-1 max-h-28 overflow-y-auto pr-1">
              {validIKSolutions.slice(0, 4).map((sol, idx) => {
                const origIdx = bundle.ikReport.solutions.indexOf(sol);
                const selected = origIdx === selectedIKIndex;
                return (
                  <button
                    key={idx}
                    type="button"
                    onClick={() => selectIKSolution(origIdx)}
                    className={`w-full text-left px-2 py-1 rounded border text-[10.5px] font-mono flex items-center justify-between transition-colors ${
                      selected
                        ? 'bg-[#71899B]/30 border-[#71899B] text-[#E8E9E2]'
                        : 'bg-[#26394D]/80 border-slate-800 text-slate-300 hover:border-slate-700'
                    }`}
                  >
                    <span className="truncate font-sans font-medium">{sol.branchLabel}</span>
                    <span className="shrink-0 text-[10px] text-emerald-300 flex items-center gap-1">
                      <CheckCircle2 className="w-3 h-3" />
                      {(sol.positionError * 1000).toFixed(3)} mm
                    </span>
                  </button>
                );
              })}
            </div>
          </div>
        )}

        {stage.number === 5 && (
          <div className="bg-[#141E2B] border border-slate-800 rounded p-2.5 space-y-1.5 font-mono text-[11px]">
            <div className="grid grid-cols-3 gap-1.5">
              <div className="bg-[#26394D]/90 border border-slate-800 rounded px-2 py-1">
                <span className="text-slate-400 block text-[10px] font-sans">Rank</span>
                <span className="text-[#E8E9E2] font-semibold">
                  {bundle.jacobianAnalysis.rank}/{bundle.jacobianAnalysis.maxRank}
                </span>
              </div>
              <div className="bg-[#26394D]/90 border border-slate-800 rounded px-2 py-1">
                <span className="text-slate-400 block text-[10px] font-sans">Manip. w</span>
                <span className="text-slate-200">
                  {bundle.jacobianAnalysis.manipulability.toFixed(4)}
                </span>
              </div>
              <div className="bg-[#26394D]/90 border border-slate-800 rounded px-2 py-1">
                <span className="text-slate-400 block text-[10px] font-sans">Cond. κ(J)</span>
                <span className="text-amber-300">
                  {bundle.jacobianAnalysis.conditionNumber.toFixed(2)}
                </span>
              </div>
            </div>
            <div className="text-[10.5px] text-slate-400 pt-1 border-t border-slate-800/80">
              v = [{bundle.twist.linear.map((v) => v.toFixed(3)).join(', ')}] m/s (from q̇ = [
              {DEMO_JOINT_VELOCITIES.join(', ')}] rad/s)
            </div>
          </div>
        )}

        {stage.number === 6 && (
          <div className="bg-[#141E2B] border border-slate-800 rounded p-2.5 flex items-center justify-between gap-2">
            <div className="text-[11px] space-y-0.5 font-mono">
              <div className="text-slate-200">
                Quintic · {bundle.trajectory.duration.toFixed(2)} s · {bundle.trajectory.samples.length} pts
              </div>
              <div className="text-slate-400 text-[10px] font-sans">
                Boundary conditions: q̇(0)=q̇(T)=0, q̈(0)=q̈(T)=0
              </div>
            </div>
            <button
              type="button"
              onClick={() => setTrajPlaying(true)}
              className="inline-flex items-center gap-1 px-2.5 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] border border-[#71899B] text-[#141E2B] text-[11px] font-semibold shrink-0 transition-colors"
            >
              <Play className="w-3 h-3" />
              Replay
            </button>
          </div>
        )}

        {stage.number === 7 && (
          <div className="bg-[#141E2B] border border-slate-800 rounded p-2.5 space-y-2">
            <div className="grid grid-cols-3 gap-1.5 font-mono text-[11px]">
              <div className="bg-[#26394D]/90 border border-slate-800 rounded px-2 py-1">
                <span className="text-slate-400 block text-[10px] font-sans">Max RMS Err</span>
                <span className="text-[#E8E9E2] font-semibold">{maxRmsDeg.toFixed(2)}°</span>
              </div>
              <div className="bg-[#26394D]/90 border border-slate-800 rounded px-2 py-1">
                <span className="text-slate-400 block text-[10px] font-sans">Peak Torque</span>
                <span className="text-slate-200">{maxPeakEffort.toFixed(1)} N·m</span>
              </div>
              <div className="bg-[#26394D]/90 border border-slate-800 rounded px-2 py-1">
                <span className="text-slate-400 block text-[10px] font-sans">Saturation</span>
                <span className="text-emerald-300">{maxSatPct.toFixed(1)}%</span>
              </div>
            </div>
            <div className="flex items-center justify-between text-[10.5px]">
              <span className="text-slate-400 font-mono">
                Solver: {bundle.controlSim.status} ({bundle.controlSim.samples.length} pts @ dt={(bundle.controlSim.dt * 1000).toFixed(0)} ms)
              </span>
              <button
                type="button"
                onClick={() => setCtrlPlaying(true)}
                className="inline-flex items-center gap-1 px-2 py-1 rounded bg-[#71899B] hover:bg-[#B2C1C5] border border-[#71899B] text-[#141E2B] text-[11px] font-semibold shrink-0 transition-colors"
              >
                <Play className="w-3 h-3" />
                Replay
              </button>
            </div>
          </div>
        )}

        {stage.number === 8 && (
          <div className="bg-[#141E2B] border border-slate-800 rounded p-2.5 space-y-1.5 font-mono text-[10.5px]">
            <div className="flex justify-between text-slate-300">
              <span>FK End-Effector (Stage 3):</span>
              <span className="text-[#E8E9E2] font-semibold">
                [{bundle.fkStage3.position.map((v) => v.toFixed(3)).join(', ')}] m
              </span>
            </div>
            <div className="flex justify-between text-slate-300">
              <span>IK Feasible Branches:</span>
              <span className="text-emerald-300">{validIKSolutions.length} FK-verified</span>
            </div>
            <div className="flex justify-between text-slate-300">
              <span>Jacobian Condition κ(J):</span>
              <span className="text-amber-300">
                {bundle.jacobianAnalysis.conditionNumber.toFixed(2)} ({bundle.jacobianAnalysis.status})
              </span>
            </div>
            <div className="flex justify-between text-slate-300">
              <span>Closed-Loop Max RMS Error:</span>
              <span className="text-[#E8E9E2] font-semibold">{maxRmsDeg.toFixed(2)}° (dt = {(bundle.controlSim.dt * 1000).toFixed(0)} ms RK4)</span>
            </div>
          </div>
        )}

        {/* Key engineering takeaway */}
        <div className="bg-[#405B72]/55 border border-[#71899B]/60 rounded px-2.5 py-1.5 flex items-start gap-2">
          <Compass className="w-3.5 h-3.5 text-[#E8E9E2] shrink-0 mt-0.5" />
          <p className="text-[11px] text-[#E8E9E2] leading-snug">
            <span className="font-semibold text-[#E8E9E2]">Takeaway: </span>
            {stage.keyTakeaway}
          </p>
        </div>
      </div>

      {/* Footer navigation */}
      <div className="px-3.5 py-2.5 bg-[#141E2B] border-t border-[#405B72] flex items-center justify-between gap-2">
        <button
          type="button"
          disabled={isFirst}
          onClick={() => setGuidedDemoStage(Math.max(0, guidedDemoStage - 1))}
          className="inline-flex items-center gap-1 px-2.5 py-1.5 rounded border border-[#71899B]/60 bg-[#405B72] text-xs font-medium text-[#E8E9E2] hover:bg-[#71899B] hover:text-[#141E2B] disabled:opacity-40 disabled:cursor-not-allowed transition-colors"
        >
          <ChevronLeft className="w-3.5 h-3.5" />
          Previous
        </button>

        <span className="text-[10.5px] font-mono text-[#B2C1C5] hidden sm:inline">
          ← / → navigate · Esc exit
        </span>

        {isLast ? (
          <button
            type="button"
            onClick={exitGuidedDemo}
            className="inline-flex items-center gap-1 px-3 py-1.5 rounded bg-emerald-500 hover:bg-emerald-400 text-[#141E2B] text-xs font-semibold transition-colors"
          >
            Finish &amp; Restore
          </button>
        ) : (
          <button
            type="button"
            onClick={() => setGuidedDemoStage(Math.min(totalStages - 1, guidedDemoStage + 1))}
            className="inline-flex items-center gap-1 px-3 py-1.5 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-[#141E2B] text-xs font-semibold transition-colors"
          >
            Next
            <ChevronRight className="w-3.5 h-3.5" />
          </button>
        )}
      </div>
    </section>
  );
};
