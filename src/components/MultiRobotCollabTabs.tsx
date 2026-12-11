import { useMemo, useState } from 'react';
import {
  AlertTriangle,
  Box,
  CheckCircle2,
  Eye,
  EyeOff,
  Hand,
  Pause,
  Play,
  RotateCcw,
  SkipBack,
  SkipForward,
  Users,
} from 'lucide-react';
import {
  analyzeSimplifiedGrasp,
  computeRobotInstanceWorldFK,
  evaluateInterRobotClearance,
  evaluateRobotInstanceCollisions,
  GraspType,
} from '../math/multiRobot';
import { cleanZero, DEG2RAD, mat4ExtractP, mat4FromRAndP, RAD2DEG, rpyToMat3, Vec3 } from '../math/matrix';
import { ROBOT_LIST, RobotId } from '../math/robots';
import { useLabStore } from '../store/useLabStore';
import { EquationBlock } from './MathTex';

function fmt(n: number, d = 3): string {
  return Number.isFinite(n) ? cleanZero(n, 1e-8).toFixed(d) : 'NaN';
}

export function MultiRobotLabPanel() {
  const multiRobotEnabled = useLabStore((s) => s.multiRobotEnabled);
  const robotInstances = useLabStore((s) => s.robotInstances);
  const manipulatedObject = useLabStore((s) => s.manipulatedObject);
  const obstacles = useLabStore((s) => s.obstacles);
  const collabSequence = useLabStore((s) => s.collabSequence);
  const collabState = useLabStore((s) => s.collabState);
  const collabPlaying = useLabStore((s) => s.collabPlaying);
  const collabTime = useLabStore((s) => s.collabTime);

  const setMultiRobotEnabled = useLabStore((s) => s.setMultiRobotEnabled);
  const setRobotInstanceModel = useLabStore((s) => s.setRobotInstanceModel);
  const setRobotInstanceJoint = useLabStore((s) => s.setRobotInstanceJoint);
  const setRobotInstanceBase = useLabStore((s) => s.setRobotInstanceBase);
  const setRobotInstanceVisible = useLabStore((s) => s.setRobotInstanceVisible);
  const manualGraspObject = useLabStore((s) => s.manualGraspObject);
  const manualReleaseObject = useLabStore((s) => s.manualReleaseObject);
  const buildCollabSequenceAction = useLabStore((s) => s.buildCollabSequenceAction);
  const setCollabPlaying = useLabStore((s) => s.setCollabPlaying);
  const setCollabTime = useLabStore((s) => s.setCollabTime);
  const stepCollabStage = useLabStore((s) => s.stepCollabStage);

  const [selectedInstIdx, setSelectedInstIdx] = useState(0);
  const inst = robotInstances[selectedInstIdx] ?? robotInstances[0];
  const robA = robotInstances[0];
  const robB = robotInstances[1];

  const fkA = useMemo(() => (robA ? computeRobotInstanceWorldFK(robA) : null), [robA]);
  const fkB = useMemo(() => (robB ? computeRobotInstanceWorldFK(robB) : null), [robB]);

  const interClear = useMemo(
    () => (robA && robB ? evaluateInterRobotClearance(robA, robB) : null),
    [robA, robB]
  );

  const colA = useMemo(
    () => (robA ? evaluateRobotInstanceCollisions(robA, obstacles) : null),
    [robA, obstacles]
  );

  const objPos = mat4ExtractP(manipulatedObject.worldPose);

  return (
    <div className="space-y-3">
      {/* Header & World Activation Toggle */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="flex items-center justify-between gap-2">
          <div className="flex items-center gap-1.5">
            <Users className="w-3.5 h-3.5 text-[#B2C1C5]" />
            <span className="text-[11px] font-semibold text-slate-200">
              Dual-Robot Collaboration Cell
            </span>
          </div>
          <button
            type="button"
            onClick={() => setMultiRobotEnabled(!multiRobotEnabled)}
            className={`px-2 py-0.5 text-[10px] font-semibold rounded border cursor-pointer ${
              multiRobotEnabled
                ? 'bg-emerald-500/20 text-emerald-200 border-emerald-500/50'
                : 'bg-[#405B72] text-[#E8E9E2] border-[#71899B]'
            }`}
          >
            {multiRobotEnabled ? 'Multi-Robot ON' : 'Enable Cell'}
          </button>
        </div>
        <p className="text-[10px] text-slate-400 leading-snug">
          Shared floor frame &#123;W&#125; with Robot A (Cyan) &amp; Robot B (Emerald). Changing one robot&#39;s base or joints preserves the other robot&#39;s state independently.
        </p>
      </div>

      {/* Coordinated Handover Sequencer */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="flex items-center justify-between">
          <span className="text-[11px] font-semibold text-slate-200">
            Coordinated Pick-Handover-Place
          </span>
          <button
            type="button"
            onClick={() => buildCollabSequenceAction()}
            className="flex items-center gap-1 px-2.5 py-1 text-[10px] font-semibold text-slate-950 bg-[#71899B] hover:bg-[#B2C1C5] rounded cursor-pointer"
          >
            <Play className="w-3 h-3" />
            <span>Plan 9-Stage Task</span>
          </button>
        </div>

        {collabSequence && collabState && (
          <div className="space-y-2 pt-1">
            <div className="p-2 rounded bg-[#26394D] border border-slate-800 space-y-1 text-[10px]">
              <div className="flex items-center justify-between">
                <span className="font-semibold text-amber-300">
                  Stage {collabState.stageIndex + 1}/{collabSequence.stages.length}: {collabState.stageTitle}
                </span>
                <span
                  className={`px-1.5 py-0.5 rounded font-mono text-[9px] ${
                    collabState.objectOwner === 'robot-a'
                      ? 'bg-[#71899B]/30 text-[#E8E9E2]'
                      : collabState.objectOwner === 'robot-b'
                      ? 'bg-emerald-500/20 text-emerald-200'
                      : 'bg-amber-500/20 text-amber-200'
                  }`}
                >
                  Owner: {collabState.objectOwner}
                </span>
              </div>
              <p className="text-slate-300 leading-snug">{collabState.stageDescription}</p>
              <div className="flex justify-between font-mono text-[9.5px] text-slate-400 pt-1">
                <span>Obj: [{objPos.map((v) => fmt(v, 2)).join(', ')}] m</span>
                <span>{collabState.completed ? 'Task Complete' : `Active: ${collabState.activeRobotId}`}</span>
              </div>
            </div>

            <div className="flex items-center gap-1.5">
              <button
                type="button"
                aria-label="Restart collaborative sequence"
                onClick={() => setCollabTime(0)}
                className="p-1.5 rounded border border-slate-700 bg-[#26394D] text-slate-300 hover:text-white cursor-pointer"
              >
                <RotateCcw className="w-3 h-3" />
              </button>
              <button
                type="button"
                aria-label="Previous collaborative stage"
                onClick={() => stepCollabStage(-1)}
                className="p-1.5 rounded border border-slate-700 bg-[#26394D] text-slate-300 hover:text-white cursor-pointer"
              >
                <SkipBack className="w-3 h-3" />
              </button>
              <button
                type="button"
                onClick={() => setCollabPlaying(!collabPlaying)}
                className="flex-1 flex items-center justify-center gap-1 py-1 rounded bg-amber-400 hover:bg-amber-300 text-slate-950 text-[10.5px] font-semibold cursor-pointer"
              >
                {collabPlaying ? <Pause className="w-3 h-3" /> : <Play className="w-3 h-3" />}
                <span>{collabPlaying ? 'Pause' : 'Play Sequence'}</span>
              </button>
              <button
                type="button"
                aria-label="Next collaborative stage"
                onClick={() => stepCollabStage(1)}
                className="p-1.5 rounded border border-slate-700 bg-[#26394D] text-slate-300 hover:text-white cursor-pointer"
              >
                <SkipForward className="w-3 h-3" />
              </button>
            </div>

            <input
              type="range"
              aria-label="Collaborative task timeline"
              min={0}
              max={collabSequence.totalDuration}
              step={0.02}
              value={collabTime}
              onChange={(e) => setCollabTime(Number(e.target.value))}
              className="eng-slider"
            />
          </div>
        )}
      </div>

      {/* Live Multi-Robot & Object Status */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1.5 font-mono text-[9.5px]">
        {fkA && (
          <div className="flex justify-between text-[#E8E9E2]">
            <span>EE A (W):</span>
            <span>[{fkA.worldPosition.map((v) => fmt(v, 3)).join(', ')}] m</span>
          </div>
        )}
        {fkB && (
          <div className="flex justify-between text-emerald-300">
            <span>EE B (W):</span>
            <span>[{fkB.worldPosition.map((v) => fmt(v, 3)).join(', ')}] m</span>
          </div>
        )}
        {interClear && (
          <div
            className={`flex justify-between ${
              interClear.colliding ? 'text-rose-300' : 'text-slate-300'
            }`}
          >
            <span>Arm A↔B Clearance:</span>
            <span>{(interClear.minDistance * 1000).toFixed(1)} mm</span>
          </div>
        )}
        {colA && colA.colliding && (
          <div className="text-rose-300">Warning: Robot A link/obstacle contact active.</div>
        )}

        <div className="pt-1 flex gap-1.5 font-sans">
          <button
            type="button"
            onClick={() => manualGraspObject(inst.id)}
            className="flex-1 py-1 px-2 rounded bg-[#405B72] hover:bg-[#405B72] border border-[#71899B] text-[#E8E9E2] text-[10px] cursor-pointer"
          >
            Attach to {inst.id === 'robot-a' ? 'A' : 'B'}
          </button>
          <button
            type="button"
            onClick={() => manualReleaseObject()}
            className="flex-1 py-1 px-2 rounded bg-[#405B72] hover:bg-[#71899B]/50 border border-amber-500/40 text-amber-200 text-[10px] cursor-pointer"
          >
            Release Obj
          </button>
        </div>
      </div>

      {/* Independent Robot A / Robot B Configurator */}
      {inst && (
        <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
          <div className="grid grid-cols-2 gap-1">
            {robotInstances.map((r, idx) => (
              <button
                key={r.id}
                type="button"
                onClick={() => setSelectedInstIdx(idx)}
                className={`px-2 py-1 text-[10px] font-semibold rounded border cursor-pointer ${
                  selectedInstIdx === idx
                    ? idx === 0
                      ? 'bg-[#71899B]/30 text-[#E8E9E2] border-[#71899B]'
                      : 'bg-emerald-500/20 text-emerald-200 border-emerald-500/50'
                    : 'bg-[#26394D] text-slate-400 border-slate-800'
                }`}
              >
                {idx === 0 ? 'Robot A' : 'Robot B'}
              </button>
            ))}
          </div>

          <div className="flex items-center justify-between gap-2 text-[10px]">
            <select
              aria-label={`Model for ${inst.label}`}
              value={inst.modelId}
              onChange={(e) => setRobotInstanceModel(inst.id, e.target.value as RobotId)}
              className="flex-1 px-1.5 py-1 bg-[#26394D] border border-slate-700 rounded text-slate-200 text-[10px]"
            >
              {ROBOT_LIST.filter((r) => r.id !== 'prp-gantry').map((r) => (
                <option key={r.id} value={r.id}>
                  {r.shortName}
                </option>
              ))}
            </select>
            <button
              type="button"
              aria-label={`Toggle visibility for ${inst.label}`}
              onClick={() => setRobotInstanceVisible(inst.id, !inst.visible)}
              className="p-1.5 rounded border border-slate-700 bg-[#26394D] text-slate-300 cursor-pointer"
            >
              {inst.visible ? <Eye className="w-3.5 h-3.5" /> : <EyeOff className="w-3.5 h-3.5" />}
            </button>
          </div>

          <div className="grid grid-cols-4 gap-1 font-mono text-[9.5px]">
            {(['X', 'Y', 'Z'] as const).map((ax, aIdx) => (
              <label key={ax}>
                <span className="text-[8.5px] text-slate-500 block">Base {ax}</span>
                <input
                  type="number"
                  step={0.05}
                  value={Number(inst.basePose.position[aIdx].toFixed(3))}
                  onChange={(e) => {
                    const v = Number(e.target.value);
                    if (!Number.isFinite(v)) return;
                    const p: Vec3 = [...inst.basePose.position];
                    p[aIdx] = v;
                    setRobotInstanceBase(inst.id, p, inst.basePose.rpy.yaw);
                  }}
                  className="w-full px-1 py-0.5 bg-[#26394D] border border-slate-700 rounded text-slate-100"
                />
              </label>
            ))}
            <label>
              <span className="text-[8.5px] text-slate-500 block">Yaw°</span>
              <input
                type="number"
                step={15}
                value={Number((inst.basePose.rpy.yaw * RAD2DEG).toFixed(0))}
                onChange={(e) => {
                  const v = Number(e.target.value);
                  if (Number.isFinite(v)) {
                    setRobotInstanceBase(inst.id, inst.basePose.position, v * DEG2RAD);
                  }
                }}
                className="w-full px-1 py-0.5 bg-[#26394D] border border-slate-700 rounded text-slate-100"
              />
            </label>
          </div>

          <div className="space-y-1 max-h-40 overflow-y-auto pr-0.5">
            {inst.dhRows.map((row, jIdx) => {
              const isR = row.jointType === 'R';
              const val = inst.q[jIdx] ?? row.home;
              return (
                <div key={row.id} className="space-y-0.5">
                  <div className="flex justify-between text-[9.5px] font-mono text-slate-300">
                    <span>J{jIdx + 1}</span>
                    <span>{isR ? `${(val * RAD2DEG).toFixed(1)}°` : `${val.toFixed(3)} m`}</span>
                  </div>
                  <input
                    type="range"
                    aria-label={`${inst.label} Joint ${jIdx + 1}`}
                    min={row.min}
                    max={row.max}
                    step={(row.max - row.min) / 100}
                    value={val}
                    onChange={(e) => setRobotInstanceJoint(inst.id, jIdx, Number(e.target.value))}
                    className="eng-slider"
                  />
                </div>
              );
            })}
          </div>
        </div>
      )}
    </div>
  );
}

export function GraspLabPanel() {
  const robotInstances = useLabStore((s) => s.robotInstances);
  const manipulatedObject = useLabStore((s) => s.manipulatedObject);
  const graspType = useLabStore((s) => s.graspType);
  const graspApproachM = useLabStore((s) => s.graspApproachM);
  const graspPlanResult = useLabStore((s) => s.graspPlanResult);

  const setMultiRobotEnabled = useLabStore((s) => s.setMultiRobotEnabled);
  const updateManipulatedObject = useLabStore((s) => s.updateManipulatedObject);
  const setGraspType = useLabStore((s) => s.setGraspType);
  const setGraspApproachM = useLabStore((s) => s.setGraspApproachM);
  const evaluateGraspAction = useLabStore((s) => s.evaluateGraspAction);
  const manualGraspObject = useLabStore((s) => s.manualGraspObject);
  const manualReleaseObject = useLabStore((s) => s.manualReleaseObject);

  const [targetRobotId, setTargetRobotId] = useState<'robot-a' | 'robot-b'>('robot-a');
  const [mu, setMu] = useState(0.45);

  const objPos = mat4ExtractP(manipulatedObject.worldPose);
  const analysis = useMemo(
    () => analyzeSimplifiedGrasp(manipulatedObject, graspType, mu),
    [manipulatedObject, graspType, mu]
  );

  return (
    <div className="space-y-3">
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1.5">
        <div className="flex items-center justify-between">
          <div className="flex items-center gap-1.5">
            <Hand className="w-3.5 h-3.5 text-amber-400" />
            <span className="text-[11px] font-semibold text-slate-200">Grasping &amp; Manipulation Lab</span>
          </div>
          <button
            type="button"
            onClick={() => setMultiRobotEnabled(true)}
            className="px-1.5 py-0.5 text-[9.5px] bg-[#405B72] text-[#E8E9E2] border border-[#71899B] rounded cursor-pointer"
          >
            Show Scene
          </button>
        </div>
        <EquationBlock
          compact
          variant="equation"
          math={String.raw`T_W^{\text{grasp}} = T_W^{\text{obj}}\,T_{\text{obj}}^{\text{grasp}}, \qquad T_{\text{ee}}^{\text{obj}} = \big(T_W^{\text{ee}}\big)^{-1} T_W^{\text{obj}}`}
          notation={[
            { symbol: String.raw`W,\,\text{obj}`, meaning: 'World floor frame and target object frame', unit: 'SE(3)' },
            { symbol: String.raw`\text{ee}`, meaning: 'Selected manipulator end-effector frame', unit: 'SE(3)' },
          ]}
          explanation="Simplified rigid attachment + geometric antipodal grasp analysis. Does not simulate elastic contact mechanics or finger-pad micro-slip."
        />
      </div>

      {/* Object Pose & Shape Editor */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="flex items-center justify-between text-[10.5px]">
          <span className="font-semibold text-slate-200 flex items-center gap-1">
            <Box className="w-3.5 h-3.5 text-[#B2C1C5]" />
            Manipulated Object
          </span>
          <select
            aria-label="Manipulated object shape"
            value={manipulatedObject.shape}
            onChange={(e) => updateManipulatedObject({ shape: e.target.value as 'cube' | 'sphere' | 'cylinder' })}
            className="px-1.5 py-0.5 text-[10px] bg-[#26394D] border border-slate-700 rounded text-slate-200"
          >
            <option value="cube">Cube</option>
            <option value="sphere">Sphere</option>
            <option value="cylinder">Cylinder</option>
          </select>
        </div>

        <div className="grid grid-cols-3 gap-1 font-mono text-[10px]">
          {(['X', 'Y', 'Z'] as const).map((ax, i) => (
            <label key={ax}>
              <span className="text-[9px] text-slate-500 block">Obj {ax} (m)</span>
              <input
                type="number"
                step={0.04}
                value={Number(objPos[i].toFixed(3))}
                onChange={(e) => {
                  const v = Number(e.target.value);
                  if (!Number.isFinite(v)) return;
                  const nextP: Vec3 = [...objPos];
                  nextP[i] = v;
                  updateManipulatedObject({ worldPose: mat4FromRAndP(rpyToMat3(0, 0, 0), nextP) });
                }}
                className="w-full px-1 py-0.5 bg-[#26394D] border border-slate-700 rounded text-slate-100"
              />
            </label>
          ))}
        </div>
      </div>

      {/* Grasp Planner */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="grid grid-cols-3 gap-1">
          {(['top-down', 'parallel-jaw', 'side'] as GraspType[]).map((gt) => (
            <button
              key={gt}
              type="button"
              onClick={() => setGraspType(gt)}
              className={`px-1.5 py-1 text-[9.5px] rounded border capitalize cursor-pointer ${
                graspType === gt
                  ? 'bg-[#71899B]/30 text-[#E8E9E2] border-[#71899B]'
                  : 'bg-[#26394D] text-slate-400 border-slate-800'
              }`}
            >
              {gt}
            </button>
          ))}
        </div>

        <div className="grid grid-cols-2 gap-1.5 text-[10px]">
          <label>
            <span className="text-slate-400 block">Target Robot</span>
            <select
              value={targetRobotId}
              onChange={(e) => setTargetRobotId(e.target.value as 'robot-a' | 'robot-b')}
              className="w-full px-1.5 py-0.5 bg-[#26394D] border border-slate-700 rounded text-slate-200"
            >
              {robotInstances.map((r) => (
                <option key={r.id} value={r.id}>
                  {r.id === 'robot-a' ? 'Robot A' : 'Robot B'}
                </option>
              ))}
            </select>
          </label>
          <label>
            <span className="text-slate-400 block">Approach (m)</span>
            <input
              type="number"
              step={0.02}
              min={0.04}
              max={0.35}
              value={graspApproachM}
              onChange={(e) => setGraspApproachM(Number(e.target.value))}
              className="w-full px-1.5 py-0.5 font-mono bg-[#26394D] border border-slate-700 rounded text-slate-100"
            />
          </label>
        </div>

        <div className="grid grid-cols-3 gap-1">
          <button
            type="button"
            onClick={() => {
              setMultiRobotEnabled(true);
              evaluateGraspAction(targetRobotId);
            }}
            className="col-span-2 py-1.5 px-2 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-slate-950 text-[10.5px] font-semibold cursor-pointer"
          >
            Evaluate Grasp Feasibility
          </button>
          <button
            type="button"
            onClick={() =>
              manipulatedObject.graspState === 'grasped'
                ? manualReleaseObject()
                : manualGraspObject(targetRobotId)
            }
            className="py-1.5 px-2 rounded bg-[#405B72] border border-amber-500/45 text-amber-200 text-[10px] font-medium cursor-pointer"
          >
            {manipulatedObject.graspState === 'grasped' ? 'Release' : 'Close Grip'}
          </button>
        </div>

        {graspPlanResult && (
          <div
            className={`p-2 rounded border text-[10px] space-y-1 ${
              graspPlanResult.geometricallyFeasible
                ? 'bg-emerald-950/30 border-emerald-500/40 text-emerald-200'
                : 'bg-rose-950/35 border-rose-500/45 text-rose-200'
            }`}
          >
            <div className="flex items-center gap-1.5 font-semibold">
              {graspPlanResult.geometricallyFeasible ? (
                <CheckCircle2 className="w-3.5 h-3.5 text-emerald-400 shrink-0" />
              ) : (
                <AlertTriangle className="w-3.5 h-3.5 text-rose-400 shrink-0" />
              )}
              <span>
                {graspPlanResult.geometricallyFeasible
                  ? 'Geometrically Feasible Grasp'
                  : 'Geometric Feasibility Failed'}
              </span>
            </div>
            <div className="grid grid-cols-2 gap-1 font-mono text-[9.5px]">
              <span>Reachable: {graspPlanResult.reachableGrasp ? 'YES' : 'NO'}</span>
              <span>Limits: {graspPlanResult.withinJointLimits ? 'OK' : 'VIOL'}</span>
              <span>Approach: {graspPlanResult.collisionFreeApproach ? 'CLEAR' : 'HIT'}</span>
              <span>Retreat: {graspPlanResult.collisionFreeRetreat ? 'CLEAR' : 'HIT'}</span>
            </div>
            <div className="text-[9.5px] font-mono">
              Tool Alignment Error: {graspPlanResult.alignmentErrorDeg.toFixed(1)}°
            </div>
          </div>
        )}
      </div>

      {/* Simplified Grasp Contact Mechanics */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1.5 text-[10px]">
        <div className="flex items-center justify-between">
          <span className="font-semibold text-slate-200">Friction Cone &amp; Grasp Matrix</span>
          <span className="font-mono text-amber-300">μ = {mu.toFixed(2)}</span>
        </div>
        <input
          type="range"
          min={0.1}
          max={1.2}
          step={0.05}
          value={mu}
          onChange={(e) => setMu(Number(e.target.value))}
          className="eng-slider"
        />
        <p className="text-slate-300 leading-snug">{analysis.simplifiedStabilitySummary}</p>
        <p className="text-slate-500 text-[9.5px]">{analysis.disclaimer}</p>
      </div>
    </div>
  );
}
