import { useMemo } from 'react';
import {
  AlertTriangle,
  CheckCircle2,
  Eye,
  EyeOff,
  Pause,
  Play,
  Plus,
  RotateCcw,
  ShieldAlert,
  Trash2,
} from 'lucide-react';
import { CartesianInterpMethod } from '../math/cartesian';
import {
  CollisionObstacle,
  evaluateRobotCollisions,
} from '../math/collision';
import { computeForwardKinematics } from '../math/dh';
import { cleanZero, DEG2RAD, RAD2DEG, Vec3 } from '../math/matrix';
import { ROBOT_PRESETS } from '../math/robots';
import { useLabStore } from '../store/useLabStore';
import { MathTex } from './MathTex';

function fmt(n: number, digits = 3): string {
  if (!Number.isFinite(n)) return 'NaN';
  return cleanZero(n, 1e-8).toFixed(digits);
}

export function CartesianLabPanel() {
  const robotId = useLabStore((s) => s.robotId);
  const dhRows = useLabStore((s) => s.dhRows);
  const q = useLabStore((s) => s.q);
  const cartWaypoints = useLabStore((s) => s.cartWaypoints);
  const cartMethod = useLabStore((s) => s.cartMethod);
  const cartDuration = useLabStore((s) => s.cartDuration);
  const cartSamplesPerSeg = useLabStore((s) => s.cartSamplesPerSeg);
  const cartEnforceOrientation = useLabStore((s) => s.cartEnforceOrientation);
  const cartResult = useLabStore((s) => s.cartResult);
  const cartPlaying = useLabStore((s) => s.cartPlaying);
  const cartPlayTime = useLabStore((s) => s.cartPlayTime);
  const showDesiredVsActualPath = useLabStore((s) => s.showDesiredVsActualPath);
  const pathCollisionReport = useLabStore((s) => s.pathCollisionReport);

  const setCartMethod = useLabStore((s) => s.setCartMethod);
  const setCartDuration = useLabStore((s) => s.setCartDuration);
  const setCartSamplesPerSeg = useLabStore((s) => s.setCartSamplesPerSeg);
  const setCartEnforceOrientation = useLabStore((s) => s.setCartEnforceOrientation);
  const setShowDesiredVsActualPath = useLabStore((s) => s.setShowDesiredVsActualPath);
  const addCartWaypoint = useLabStore((s) => s.addCartWaypoint);
  const updateCartWaypoint = useLabStore((s) => s.updateCartWaypoint);
  const removeCartWaypoint = useLabStore((s) => s.removeCartWaypoint);
  const resetCartWaypointsFromRobot = useLabStore((s) => s.resetCartWaypointsFromRobot);
  const planCartesianMotion = useLabStore((s) => s.planCartesianMotion);
  const setCartPlaying = useLabStore((s) => s.setCartPlaying);
  const setCartPlayTime = useLabStore((s) => s.setCartPlayTime);
  const validateActivePathCollisions = useLabStore((s) => s.validateActivePathCollisions);

  const preset = ROBOT_PRESETS[robotId];

  const activeSample = useMemo(() => {
    if (!cartResult || cartResult.samples.length === 0) return null;
    let best = cartResult.samples[0];
    let bestDiff = Infinity;
    for (const s of cartResult.samples) {
      const d = Math.abs(s.t - cartPlayTime);
      if (d < bestDiff) {
        bestDiff = d;
        best = s;
      }
    }
    return best;
  }, [cartResult, cartPlayTime]);

  const captureFKToWaypoint = (id: string) => {
    const fk = computeForwardKinematics(dhRows, q);
    updateCartWaypoint(id, {
      position: [...fk.position] as Vec3,
      rpy: { ...fk.rpy },
    });
  };

  return (
    <div className="space-y-3">
      {/* Header & Interpolation Convention */}
      <div className="p-2.5 rounded-md bg-[#080B11] border border-slate-800/85 space-y-1.5">
        <div className="flex items-center justify-between gap-2">
          <span className="text-[11px] font-semibold text-slate-200">
            Cartesian Task-Space Planner · {preset.shortName}
          </span>
          <button
            type="button"
            onClick={resetCartWaypointsFromRobot}
            className="flex items-center gap-1 px-1.5 py-0.5 text-[10px] text-slate-300 bg-[#141C2B] hover:bg-[#1C273C] border border-slate-700/80 rounded cursor-pointer"
          >
            <RotateCcw className="w-2.5 h-2.5" />
            <span>Reset</span>
          </button>
        </div>
        <div className="overflow-x-auto text-slate-200">
          <MathTex
            display
            math={String.raw`R(u) = \operatorname{SLERP}\!\big(R_0, R_1; s(u)\big) \in SO(3), \quad p(u) = p_0 + s(u)(p_1 - p_0)`}
          />
        </div>
        <p className="text-[10px] text-slate-400 leading-snug">
          Uses shortest-arc unit-quaternion SLERP (avoiding Euler angle gimbal/wrap artifacts) with intrinsic ZYX RPY boundaries and previous-q IK seeding.
        </p>
      </div>

      {/* Planner Parameters */}
      <div className="p-2.5 rounded-md bg-[#080B11] border border-slate-800/85 space-y-2">
        <div className="grid grid-cols-3 gap-1">
          {(['linear', 'cubic', 'quintic'] as CartesianInterpMethod[]).map((m) => (
            <button
              key={m}
              type="button"
              onClick={() => setCartMethod(m)}
              className={`px-2 py-1 text-[10px] font-medium rounded border capitalize cursor-pointer ${
                cartMethod === m
                  ? 'bg-cyan-500/20 text-cyan-200 border-cyan-500/50'
                  : 'bg-[#0D111A] text-slate-400 border-slate-800 hover:text-slate-200'
              }`}
            >
              {m}
            </button>
          ))}
        </div>

        <div className="grid grid-cols-2 gap-2 text-[10px]">
          <label className="block">
            <span className="text-slate-400 block">Duration (s)</span>
            <input
              type="number"
              step={0.5}
              min={0.5}
              max={20}
              aria-label="Cartesian path duration"
              value={cartDuration}
              onChange={(e) => setCartDuration(Number(e.target.value))}
              className="w-full px-1.5 py-0.5 font-mono text-slate-100 bg-[#0D111A] border border-slate-700 rounded"
            />
          </label>
          <label className="block">
            <span className="text-slate-400 block">Samples / Seg</span>
            <input
              type="number"
              step={4}
              min={6}
              max={60}
              aria-label="Cartesian samples per segment"
              value={cartSamplesPerSeg}
              onChange={(e) => setCartSamplesPerSeg(Number(e.target.value))}
              className="w-full px-1.5 py-0.5 font-mono text-slate-100 bg-[#0D111A] border border-slate-700 rounded"
            />
          </label>
        </div>

        <label className="flex items-center justify-between text-[10.5px] text-slate-300 cursor-pointer">
          <span>Enforce Orientation Constraints</span>
          <input
            type="checkbox"
            checked={cartEnforceOrientation}
            onChange={(e) => setCartEnforceOrientation(e.target.checked)}
            className="accent-cyan-400"
          />
        </label>
        <label className="flex items-center justify-between text-[10.5px] text-slate-300 cursor-pointer">
          <span>Show Desired vs FK Path in 3D</span>
          <input
            type="checkbox"
            checked={showDesiredVsActualPath}
            onChange={(e) => setShowDesiredVsActualPath(e.target.checked)}
            className="accent-amber-400"
          />
        </label>
      </div>

      {/* Waypoint Editor */}
      <div className="p-2.5 rounded-md bg-[#080B11] border border-slate-800/85 space-y-2">
        <div className="flex items-center justify-between">
          <span className="text-[11px] font-semibold text-slate-200">
            Waypoints ({cartWaypoints.length})
          </span>
          <button
            type="button"
            onClick={addCartWaypoint}
            className="flex items-center gap-1 px-2 py-0.5 text-[10px] font-medium text-cyan-200 bg-[#132232] hover:bg-[#192D42] border border-cyan-500/45 rounded cursor-pointer"
          >
            <Plus className="w-3 h-3" />
            <span>Add Waypoint</span>
          </button>
        </div>

        <div className="space-y-2 max-h-64 overflow-y-auto pr-0.5">
          {cartWaypoints.map((wp, idx) => (
            <div key={wp.id} className="p-2 rounded bg-[#0D111A] border border-slate-800 space-y-1.5">
              <div className="flex items-center justify-between gap-1 text-[10px]">
                <span className="font-semibold text-cyan-200">
                  {idx === 0 ? 'Start' : idx === cartWaypoints.length - 1 ? 'End' : `Via ${idx}`} · {wp.label}
                </span>
                <div className="flex items-center gap-1">
                  <button
                    type="button"
                    onClick={() => captureFKToWaypoint(wp.id)}
                    className="px-1.5 py-0.5 text-[9px] text-slate-300 bg-slate-800 hover:bg-slate-700 rounded cursor-pointer"
                  >
                    Use FK
                  </button>
                  {cartWaypoints.length > 2 && (
                    <button
                      type="button"
                      aria-label={`Remove ${wp.label}`}
                      onClick={() => removeCartWaypoint(wp.id)}
                      className="p-0.5 text-slate-400 hover:text-rose-400 cursor-pointer"
                    >
                      <Trash2 className="w-3 h-3" />
                    </button>
                  )}
                </div>
              </div>

              <div className="grid grid-cols-3 gap-1 font-mono text-[10px]">
                {(['X', 'Y', 'Z'] as const).map((axis, aIdx) => (
                  <label key={axis}>
                    <span className="text-[9px] text-slate-500 block">{axis} (m)</span>
                    <input
                      type="number"
                      step={0.05}
                      aria-label={`${wp.label} ${axis}`}
                      value={Number(wp.position[aIdx].toFixed(3))}
                      onChange={(e) => {
                        const v = Number(e.target.value);
                        if (!Number.isFinite(v)) return;
                        const pos: Vec3 = [...wp.position];
                        pos[aIdx] = v;
                        updateCartWaypoint(wp.id, { position: pos });
                      }}
                      className="w-full px-1 py-0.5 text-slate-100 bg-[#080B11] border border-slate-700 rounded"
                    />
                  </label>
                ))}
              </div>

              <div className="grid grid-cols-3 gap-1 font-mono text-[10px]">
                {(
                  [
                    ['roll', 'R°'],
                    ['pitch', 'P°'],
                    ['yaw', 'Y°'],
                  ] as const
                ).map(([field, lbl]) => (
                  <label key={field}>
                    <span className="text-[9px] text-slate-500 block">{lbl}</span>
                    <input
                      type="number"
                      step={5}
                      aria-label={`${wp.label} ${field}`}
                      value={Number((wp.rpy[field] * RAD2DEG).toFixed(1))}
                      onChange={(e) => {
                        const v = Number(e.target.value);
                        if (!Number.isFinite(v)) return;
                        updateCartWaypoint(wp.id, {
                          rpy: { ...wp.rpy, [field]: v * DEG2RAD },
                        });
                      }}
                      className="w-full px-1 py-0.5 text-slate-300 bg-[#080B11] border border-slate-700 rounded"
                    />
                  </label>
                ))}
              </div>
            </div>
          ))}
        </div>

        <button
          type="button"
          onClick={() => planCartesianMotion()}
          className="w-full flex items-center justify-center gap-1.5 px-3 py-1.5 text-xs font-semibold text-slate-950 bg-cyan-400 hover:bg-cyan-300 rounded-md cursor-pointer"
        >
          <Play className="w-3.5 h-3.5" />
          <span>Plan &amp; Verify Cartesian Path</span>
        </button>
      </div>

      {/* Execution & Path Quality Indicators */}
      {cartResult && (
        <div className="space-y-2.5">
          {cartResult.failures.length > 0 && (
            <div className="p-2 rounded bg-[#1D1014] border border-rose-500/45 text-[10px] text-rose-200 space-y-1">
              <div className="flex items-center gap-1.5 font-semibold text-rose-300">
                <AlertTriangle className="w-3.5 h-3.5 shrink-0" />
                <span>Validation Failures</span>
              </div>
              {cartResult.failures.map((f, i) => (
                <div key={i}>• {f}</div>
              ))}
            </div>
          )}

          {cartResult.warnings.length > 0 && (
            <div className="p-2 rounded bg-[#231B0E] border border-amber-500/40 text-[10px] text-amber-200 space-y-1">
              <div className="font-semibold text-amber-300">Engineering Warnings</div>
              {cartResult.warnings.map((w, i) => (
                <div key={i}>• {w}</div>
              ))}
            </div>
          )}

          {cartResult.failures.length === 0 && (
            <div className="p-2 rounded bg-[#0B1E1A] border border-emerald-500/40 text-[10px] text-emerald-200 flex items-center gap-1.5">
              <CheckCircle2 className="w-3.5 h-3.5 text-emerald-400 shrink-0" />
              <span>100% FK-verified Cartesian trajectory ({cartResult.totalSamples} samples).</span>
            </div>
          )}

          {/* Playback controls */}
          {cartResult.samples.length > 0 && (
            <div className="p-2 rounded-md bg-[#080B11] border border-slate-800/85 space-y-1.5">
              <div className="flex items-center justify-between text-[10px]">
                <span className="text-slate-200 font-mono">
                  t = {cartPlayTime.toFixed(2)} / {cartResult.duration.toFixed(2)} s
                </span>
                <button
                  type="button"
                  onClick={() => setCartPlaying(!cartPlaying)}
                  className="flex items-center gap-1 px-2 py-0.5 text-[10px] font-semibold text-slate-950 bg-amber-400 hover:bg-amber-300 rounded cursor-pointer"
                >
                  {cartPlaying ? <Pause className="w-2.5 h-2.5" /> : <Play className="w-2.5 h-2.5" />}
                  <span>{cartPlaying ? 'Pause' : 'Play'}</span>
                </button>
              </div>
              <input
                type="range"
                aria-label="Cartesian path replay timeline"
                min={0}
                max={cartResult.duration}
                step={0.01}
                value={cartPlayTime}
                onChange={(e) => setCartPlayTime(Number(e.target.value))}
                className="eng-slider"
              />
              {activeSample && (
                <div className="grid grid-cols-2 gap-1 text-[9.5px] font-mono text-slate-400 pt-1">
                  <span>Pos err: {(activeSample.posError * 1000).toFixed(3)} mm</span>
                  <span>Ori err: {(activeSample.oriError * RAD2DEG).toFixed(2)}°</span>
                  <span>Branch: {activeSample.branchLabel}</span>
                  <span>Jac: {activeSample.jacobianStatus}</span>
                </div>
              )}
            </div>
          )}

          {/* Path Quality Metrics */}
          <div className="p-2.5 rounded-md bg-[#080B11] border border-slate-800/85 space-y-1.5">
            <div className="text-[11px] font-semibold text-slate-200">Path Quality Metrics</div>
            <div className="grid grid-cols-2 gap-1.5 font-mono text-[10px]">
              <div className="p-1.5 rounded bg-[#0D111A] border border-slate-800">
                <span className="text-slate-500 block font-sans">Completion</span>
                <span className={cartResult.completionPct === 100 ? 'text-emerald-300' : 'text-rose-300'}>
                  {cartResult.completionPct.toFixed(1)}% ({cartResult.reachableCount}/{cartResult.totalSamples})
                </span>
              </div>
              <div className="p-1.5 rounded bg-[#0D111A] border border-slate-800">
                <span className="text-slate-500 block font-sans">Max Pos Error</span>
                <span className="text-cyan-300">{(cartResult.maxPosError * 1000).toFixed(3)} mm</span>
              </div>
              <div className="p-1.5 rounded bg-[#0D111A] border border-slate-800">
                <span className="text-slate-500 block font-sans">Max Ori Error</span>
                <span className="text-slate-200">{(cartResult.maxOriError * RAD2DEG).toFixed(2)}°</span>
              </div>
              <div className="p-1.5 rounded bg-[#0D111A] border border-slate-800">
                <span className="text-slate-500 block font-sans">Max Joint Step</span>
                <span className="text-amber-300">{cartResult.maxJointStep.toFixed(3)} rad-eq</span>
              </div>
            </div>
            <div className="flex justify-between text-[9.5px] font-mono text-slate-400">
              <span>Unreachable: {cartResult.unreachableSamples.length}</span>
              <span>Limits: {cartResult.limitViolations.length}</span>
              <span>Singular: {cartResult.singularSamples.length}</span>
              <span>Branches: {cartResult.branchChanges.length}</span>
            </div>

            <button
              type="button"
              onClick={() => validateActivePathCollisions('cartesian')}
              className="w-full flex items-center justify-center gap-1.5 px-2.5 py-1 text-[10.5px] font-medium text-amber-200 bg-[#261D0D] hover:bg-[#332712] border border-amber-500/45 rounded cursor-pointer"
            >
              <ShieldAlert className="w-3.5 h-3.5" />
              <span>Check Path Against Obstacles &amp; Self-Collision</span>
            </button>

            {pathCollisionReport && (
              <div
                className={`p-2 rounded border text-[10px] ${
                  pathCollisionReport.hasCollision
                    ? 'bg-[#1D1014] border-rose-500/45 text-rose-200'
                    : 'bg-[#0B1E1A] border-emerald-500/40 text-emerald-200'
                }`}
              >
                {pathCollisionReport.hasCollision
                  ? `Collision at sample #${pathCollisionReport.firstCollisionSample}: ${pathCollisionReport.collidingLinks.join(', ')} (${pathCollisionReport.collisionFreePct.toFixed(0)}% clear)`
                  : `Collision-free (${pathCollisionReport.collisionFreePct.toFixed(0)}%, min clearance ${(pathCollisionReport.minClearance * 1000).toFixed(1)} mm)`}
              </div>
            )}
          </div>
        </div>
      )}
    </div>
  );
}

export function CollisionLabPanel() {
  const robotId = useLabStore((s) => s.robotId);
  const dhRows = useLabStore((s) => s.dhRows);
  const q = useLabStore((s) => s.q);
  const baseHeight = useLabStore((s) => s.baseHeight);
  const obstacles = useLabStore((s) => s.obstacles);
  const showCollisionProxies = useLabStore((s) => s.showCollisionProxies);
  const showObstacles = useLabStore((s) => s.showObstacles);
  const cartResult = useLabStore((s) => s.cartResult);
  const trajResult = useLabStore((s) => s.trajResult);
  const pathCollisionReport = useLabStore((s) => s.pathCollisionReport);

  const setShowCollisionProxies = useLabStore((s) => s.setShowCollisionProxies);
  const setShowObstacles = useLabStore((s) => s.setShowObstacles);
  const addObstacle = useLabStore((s) => s.addObstacle);
  const updateObstacle = useLabStore((s) => s.updateObstacle);
  const removeObstacle = useLabStore((s) => s.removeObstacle);
  const validateActivePathCollisions = useLabStore((s) => s.validateActivePathCollisions);

  const liveReport = useMemo(
    () => evaluateRobotCollisions(dhRows, q, obstacles, robotId, baseHeight),
    [dhRows, q, obstacles, robotId, baseHeight]
  );

  return (
    <div className="space-y-3">
      {/* Header & Honest Educational Approximation Disclaimer */}
      <div className="p-2.5 rounded-md bg-[#080B11] border border-slate-800/85 space-y-1.5">
        <div className="flex items-center gap-1.5 text-[11px] font-semibold text-slate-200">
          <ShieldAlert className="w-3.5 h-3.5 text-amber-400" />
          <span>Geometric Collision &amp; Clearance Lab</span>
        </div>
        <p className="text-[10px] text-amber-200/85 leading-snug">
          Uses conservative capsule proxies aligned to DH links and excludes adjacent joint bearings. Educational geometry check only — not an industrial safety-rated interlock.
        </p>

        <div className="pt-1 space-y-1 text-[10.5px]">
          <label className="flex items-center justify-between text-slate-300 cursor-pointer">
            <span>Show Link Collision Proxies in 3D</span>
            <input
              type="checkbox"
              checked={showCollisionProxies}
              onChange={(e) => setShowCollisionProxies(e.target.checked)}
              className="accent-cyan-400"
            />
          </label>
          <label className="flex items-center justify-between text-slate-300 cursor-pointer">
            <span>Show Environment Obstacles in 3D</span>
            <input
              type="checkbox"
              checked={showObstacles}
              onChange={(e) => setShowObstacles(e.target.checked)}
              className="accent-amber-400"
            />
          </label>
        </div>
      </div>

      {/* Live Pose Status */}
      <div
        className={`p-2.5 rounded-md border space-y-1.5 text-[10.5px] ${
          liveReport.colliding
            ? 'bg-[#1D1014] border-rose-500/50 text-rose-200'
            : 'bg-[#0B1E1A] border-emerald-500/40 text-emerald-200'
        }`}
      >
        <div className="flex items-center justify-between font-semibold">
          <span>{liveReport.colliding ? 'Collision Active at Current q' : 'Current Pose Clear'}</span>
          <span className="font-mono">{(liveReport.minClearance * 1000).toFixed(1)} mm min</span>
        </div>

        {liveReport.selfCollisions.map((sc, idx) => (
          <div key={idx} className="text-[10px] font-mono">
            • Self-collision: {sc.labelA} ↔ {sc.labelB} (depth {(sc.penetrationDepth * 1000).toFixed(1)} mm)
          </div>
        ))}
        {liveReport.obstacleCollisions.map((oc, idx) => (
          <div key={idx} className="text-[10px] font-mono">
            • Obstacle hit: {oc.linkLabel} ↔ {oc.obstacleLabel} (depth {(oc.penetrationDepth * 1000).toFixed(1)} mm)
          </div>
        ))}
      </div>

      {/* Obstacles CRUD */}
      <div className="p-2.5 rounded-md bg-[#080B11] border border-slate-800/85 space-y-2">
        <div className="flex items-center justify-between">
          <span className="text-[11px] font-semibold text-slate-200">
            Obstacles ({obstacles.length})
          </span>
          <div className="flex gap-1">
            {(['sphere', 'box', 'capsule'] as CollisionObstacle['shape'][]).map((sh) => (
              <button
                key={sh}
                type="button"
                onClick={() => addObstacle(sh)}
                className="px-1.5 py-0.5 text-[9.5px] font-medium capitalize text-cyan-200 bg-[#132232] hover:bg-[#192D42] border border-cyan-500/40 rounded cursor-pointer"
              >
                +{sh}
              </button>
            ))}
          </div>
        </div>

        <div className="space-y-2 max-h-60 overflow-y-auto pr-0.5">
          {obstacles.map((obs) => (
            <div key={obs.id} className="p-2 rounded bg-[#0D111A] border border-slate-800 space-y-1.5">
              <div className="flex items-center justify-between gap-1 text-[10px]">
                <span className="font-medium text-slate-200 truncate">{obs.label}</span>
                <div className="flex items-center gap-1.5">
                  <label className="flex items-center gap-1 text-[9px] text-slate-400 cursor-pointer">
                    <input
                      type="checkbox"
                      checked={obs.enabled}
                      onChange={(e) => updateObstacle(obs.id, { enabled: e.target.checked })}
                      className="accent-cyan-400"
                    />
                    Check
                  </label>
                  <button
                    type="button"
                    aria-label={`Toggle visibility of ${obs.label}`}
                    onClick={() => updateObstacle(obs.id, { visible: !obs.visible })}
                    className="p-0.5 text-slate-400 hover:text-cyan-300 cursor-pointer"
                  >
                    {obs.visible ? <Eye className="w-3 h-3" /> : <EyeOff className="w-3 h-3" />}
                  </button>
                  <button
                    type="button"
                    aria-label={`Delete ${obs.label}`}
                    onClick={() => removeObstacle(obs.id)}
                    className="p-0.5 text-slate-400 hover:text-rose-400 cursor-pointer"
                  >
                    <Trash2 className="w-3 h-3" />
                  </button>
                </div>
              </div>

              <div className="grid grid-cols-3 gap-1 font-mono text-[10px]">
                {(['X', 'Y', 'Z'] as const).map((ax, aIdx) => (
                  <label key={ax}>
                    <span className="text-[9px] text-slate-500 block">{ax} (m)</span>
                    <input
                      type="number"
                      step={0.04}
                      aria-label={`${obs.label} ${ax}`}
                      value={Number(obs.center[aIdx].toFixed(3))}
                      onChange={(e) => {
                        const v = Number(e.target.value);
                        if (!Number.isFinite(v)) return;
                        const c: Vec3 = [...obs.center];
                        c[aIdx] = v;
                        updateObstacle(obs.id, { center: c });
                      }}
                      className="w-full px-1 py-0.5 text-slate-100 bg-[#080B11] border border-slate-700 rounded"
                    />
                  </label>
                ))}
              </div>

              {obs.shape === 'sphere' && (
                <label className="block font-mono text-[10px]">
                  <span className="text-[9px] text-slate-500">Radius (m)</span>
                  <input
                    type="number"
                    step={0.02}
                    min={0.02}
                    aria-label={`${obs.label} radius`}
                    value={obs.radius}
                    onChange={(e) => updateObstacle(obs.id, { radius: Math.max(0.02, Number(e.target.value)) })}
                    className="w-full px-1 py-0.5 text-slate-100 bg-[#080B11] border border-slate-700 rounded"
                  />
                </label>
              )}

              {obs.shape === 'box' && (
                <div className="grid grid-cols-3 gap-1 font-mono text-[10px]">
                  {(['hx', 'hy', 'hz'] as const).map((lbl, hIdx) => (
                    <label key={lbl}>
                      <span className="text-[9px] text-slate-500 block">{lbl} (m)</span>
                      <input
                        type="number"
                        step={0.02}
                        min={0.02}
                        value={obs.halfExtents[hIdx]}
                        onChange={(e) => {
                          const v = Math.max(0.02, Number(e.target.value));
                          const next: Vec3 = [...obs.halfExtents];
                          next[hIdx] = v;
                          updateObstacle(obs.id, { halfExtents: next });
                        }}
                        className="w-full px-1 py-0.5 text-slate-100 bg-[#080B11] border border-slate-700 rounded"
                      />
                    </label>
                  ))}
                </div>
              )}

              {obs.shape === 'capsule' && (
                <div className="grid grid-cols-3 gap-1 font-mono text-[10px]">
                  <label>
                    <span className="text-[9px] text-slate-500 block">Radius</span>
                    <input
                      type="number"
                      step={0.02}
                      min={0.02}
                      value={obs.radius}
                      onChange={(e) => updateObstacle(obs.id, { radius: Math.max(0.02, Number(e.target.value)) })}
                      className="w-full px-1 py-0.5 text-slate-100 bg-[#080B11] border border-slate-700 rounded"
                    />
                  </label>
                  <label>
                    <span className="text-[9px] text-slate-500 block">Len</span>
                    <input
                      type="number"
                      step={0.04}
                      min={0.04}
                      value={obs.capsuleLength}
                      onChange={(e) => updateObstacle(obs.id, { capsuleLength: Math.max(0.04, Number(e.target.value)) })}
                      className="w-full px-1 py-0.5 text-slate-100 bg-[#080B11] border border-slate-700 rounded"
                    />
                  </label>
                  <label>
                    <span className="text-[9px] text-slate-500 block">Axis</span>
                    <select
                      value={obs.capsuleAxis}
                      onChange={(e) => updateObstacle(obs.id, { capsuleAxis: e.target.value as 'x' | 'y' | 'z' })}
                      className="w-full px-1 py-0.5 text-slate-100 bg-[#080B11] border border-slate-700 rounded"
                    >
                      <option value="x">X</option>
                      <option value="y">Y</option>
                      <option value="z">Z</option>
                    </select>
                  </label>
                </div>
              )}
            </div>
          ))}
        </div>
      </div>

      {/* Path Validation */}
      <div className="p-2.5 rounded-md bg-[#080B11] border border-slate-800/85 space-y-2">
        <div className="text-[11px] font-semibold text-slate-200">Path Collision Validation</div>
        <div className="grid grid-cols-2 gap-1.5">
          <button
            type="button"
            disabled={!cartResult}
            onClick={() => validateActivePathCollisions('cartesian')}
            className="px-2 py-1 text-[10px] font-medium rounded border border-cyan-500/45 bg-[#132232] text-cyan-200 disabled:opacity-40 cursor-pointer"
          >
            Validate Cartesian Path
          </button>
          <button
            type="button"
            disabled={!trajResult}
            onClick={() => validateActivePathCollisions('trajectory')}
            className="px-2 py-1 text-[10px] font-medium rounded border border-amber-500/45 bg-[#261D0D] text-amber-200 disabled:opacity-40 cursor-pointer"
          >
            Validate Joint Path
          </button>
        </div>

        {pathCollisionReport && (
          <div className="p-2 rounded bg-[#0D111A] border border-slate-800 text-[10px] font-mono space-y-1">
            <div className="flex justify-between">
              <span className="text-slate-400">Collision-Free:</span>
              <span className={pathCollisionReport.hasCollision ? 'text-rose-300' : 'text-emerald-300'}>
                {pathCollisionReport.collisionFreePct.toFixed(1)}% ({pathCollisionReport.collisionFreeSamples}/{pathCollisionReport.totalSamples})
              </span>
            </div>
            <div className="flex justify-between">
              <span className="text-slate-400">Min Clearance:</span>
              <span className="text-cyan-300">{fmt(pathCollisionReport.minClearance * 1000, 1)} mm</span>
            </div>
            {pathCollisionReport.firstCollisionSample !== null && (
              <div className="text-rose-300">
                First hit: sample #{pathCollisionReport.firstCollisionSample} (t={pathCollisionReport.firstCollisionTime?.toFixed(2)}s) · Links: {pathCollisionReport.collidingLinks.join(', ')}
                {pathCollisionReport.collidingObstacles.length > 0 && ` · Obstacles: ${pathCollisionReport.collidingObstacles.join(', ')}`}
              </div>
            )}
          </div>
        )}
      </div>
    </div>
  );
}
