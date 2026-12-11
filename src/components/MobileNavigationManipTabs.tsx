import { useMemo } from 'react';
import {
  AlertTriangle,
  CheckCircle2,
  Compass,
  Navigation,
  Pause,
  Play,
  SkipBack,
  SkipForward,
  Wrench,
} from 'lucide-react';
import { cleanZero, RAD2DEG } from '../math/matrix';
import { validateMobileManipCollisions } from '../math/mobileManipulation';
import { useLabStore } from '../store/useLabStore';
import { EquationBlock } from './MathTex';

function fmt(n: number, d = 3): string {
  return Number.isFinite(n) ? cleanZero(n, 1e-8).toFixed(d) : 'NaN';
}

export function MobileNavPlanningPanel() {
  const mobileGoalXY = useLabStore((s) => s.mobileGoalXY);
  const mobileAStarAllowDiag = useLabStore((s) => s.mobileAStarAllowDiag);
  const mobileAStarInflationM = useLabStore((s) => s.mobileAStarInflationM);
  const mobileUnknownPolicy = useLabStore((s) => s.mobileUnknownPolicy);
  const mobilePlanResult = useLabStore((s) => s.mobilePlanResult);
  const purePursuitConfig = useLabStore((s) => s.purePursuitConfig);
  const mobileNavPlaying = useLabStore((s) => s.mobileNavPlaying);
  const mobileLastPPCommand = useLabStore((s) => s.mobileLastPPCommand);

  const setMobileNavConfig = useLabStore((s) => s.setMobileNavConfig);
  const planMobileAStarAction = useLabStore((s) => s.planMobileAStarAction);
  const setMobileNavPlaying = useLabStore((s) => s.setMobileNavPlaying);
  const runMultiScanMappingDemo = useLabStore((s) => s.runMultiScanMappingDemo);

  return (
    <div className="space-y-3">
      <EquationBlock
        compact
        variant="governing"
        title="A* Grid Cost & Pure Pursuit Curvature"
        math={String.raw`f(n) = g(n) + h(n), \qquad \kappa = \frac{2\,y_{\text{local}}}{L_d^2}, \qquad \omega = \kappa\,v`}
        notation={[
          { symbol: String.raw`L_d`, meaning: 'Lookahead arc distance along smoothed route', unit: 'm' },
          { symbol: String.raw`y_{\text{local}}`, meaning: 'Lateral offset of lookahead point in body frame {B}', unit: 'm' },
        ]}
      />

      {/* A* Configuration */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2 text-[10px]">
        <div className="flex items-center justify-between">
          <span className="font-semibold text-slate-200 flex items-center gap-1">
            <Navigation className="w-3.5 h-3.5 text-emerald-400" />
            A* Autonomous Navigation
          </span>
          <button
            type="button"
            onClick={() => runMultiScanMappingDemo()}
            className="px-1.5 py-0.5 text-[9.5px] bg-[#405B72] text-[#E8E9E2] border border-[#71899B] rounded cursor-pointer"
          >
            Scan Arena First
          </button>
        </div>

        <div className="grid grid-cols-2 gap-1.5">
          <label>
            <span className="text-slate-400 block">Goal X (m)</span>
            <input
              type="number"
              step={0.2}
              min={-3.2}
              max={3.2}
              value={mobileGoalXY[0]}
              onChange={(e) => setMobileNavConfig({ goalXY: [Number(e.target.value), mobileGoalXY[1]] })}
              className="w-full px-1.5 py-0.5 bg-[#26394D] border border-slate-700 rounded font-mono text-slate-100"
            />
          </label>
          <label>
            <span className="text-slate-400 block">Goal Y (m)</span>
            <input
              type="number"
              step={0.2}
              min={-3.2}
              max={3.2}
              value={mobileGoalXY[1]}
              onChange={(e) => setMobileNavConfig({ goalXY: [mobileGoalXY[0], Number(e.target.value)] })}
              className="w-full px-1.5 py-0.5 bg-[#26394D] border border-slate-700 rounded font-mono text-slate-100"
            />
          </label>
        </div>

        <div className="grid grid-cols-2 gap-1.5">
          <label>
            <span className="text-slate-400 block">Inflation Radius (m)</span>
            <input
              type="number"
              step={0.04}
              min={0}
              max={0.6}
              value={mobileAStarInflationM}
              onChange={(e) => setMobileNavConfig({ inflationM: Math.max(0, Number(e.target.value)) })}
              className="w-full px-1.5 py-0.5 bg-[#26394D] border border-slate-700 rounded font-mono text-slate-100"
            />
          </label>
          <label>
            <span className="text-slate-400 block">Unknown Cells</span>
            <select
              value={mobileUnknownPolicy}
              onChange={(e) =>
                setMobileNavConfig({
                  unknownPolicy: e.target.value as 'treat-unknown-as-obstacle' | 'allow-unknown',
                })
              }
              className="w-full px-1 py-0.5 bg-[#26394D] border border-slate-700 rounded text-slate-200"
            >
              <option value="allow-unknown">Allow Unknown</option>
              <option value="treat-unknown-as-obstacle">Block Unknown</option>
            </select>
          </label>
        </div>

        <label className="flex items-center gap-1.5 text-slate-300 cursor-pointer">
          <input
            type="checkbox"
            checked={mobileAStarAllowDiag}
            onChange={(e) => setMobileNavConfig({ allowDiag: e.target.checked })}
            className="accent-emerald-400"
          />
          <span>8-Connected Grid (with Corner-Cutting Guard)</span>
        </label>

        <div className="grid grid-cols-2 gap-1.5">
          <label>
            <span className="text-slate-400 block">Lookahead L_d (m)</span>
            <input
              type="number"
              step={0.05}
              min={0.2}
              max={1.2}
              value={purePursuitConfig.lookaheadDistanceM}
              onChange={(e) => setMobileNavConfig({ lookaheadDistanceM: Number(e.target.value) })}
              className="w-full px-1.5 py-0.5 bg-[#26394D] border border-slate-700 rounded font-mono text-slate-100"
            />
          </label>
          <label>
            <span className="text-slate-400 block">Cruise v (m/s)</span>
            <input
              type="number"
              step={0.05}
              min={0.15}
              max={0.85}
              value={purePursuitConfig.targetSpeedMps}
              onChange={(e) => setMobileNavConfig({ targetSpeedMps: Number(e.target.value) })}
              className="w-full px-1.5 py-0.5 bg-[#26394D] border border-slate-700 rounded font-mono text-slate-100"
            />
          </label>
        </div>

        <div className="flex gap-1.5 pt-1">
          <button
            type="button"
            onClick={() => planMobileAStarAction()}
            className="flex-1 py-1 text-[10.5px] font-semibold bg-emerald-400 hover:bg-emerald-300 text-slate-950 rounded cursor-pointer"
          >
            Plan A* Path
          </button>
          <button
            type="button"
            onClick={() => setMobileNavPlaying(!mobileNavPlaying)}
            className="flex-1 flex items-center justify-center gap-1 py-1 text-[10.5px] font-semibold bg-[#71899B] hover:bg-[#B2C1C5] text-slate-950 rounded cursor-pointer"
          >
            {mobileNavPlaying ? <Pause className="w-3 h-3" /> : <Play className="w-3 h-3" />}
            <span>{mobileNavPlaying ? 'Pause Nav' : 'Follow Path'}</span>
          </button>
        </div>
      </div>

      {/* Plan Metrics */}
      {mobilePlanResult && (
        <div
          className={`p-2.5 rounded-md border text-[10px] space-y-1.5 ${
            mobilePlanResult.success
              ? 'bg-emerald-950/20 border-emerald-500/40'
              : 'bg-rose-950/20 border-rose-500/40'
          }`}
        >
          <div className="flex items-center gap-1.5 font-semibold">
            {mobilePlanResult.success ? (
              <CheckCircle2 className="w-3.5 h-3.5 text-emerald-400" />
            ) : (
              <AlertTriangle className="w-3.5 h-3.5 text-rose-400" />
            )}
            <span className={mobilePlanResult.success ? 'text-emerald-200' : 'text-rose-200'}>
              {mobilePlanResult.success
                ? `A* Path Ready (${mobilePlanResult.path.length} smoothed pts)`
                : mobilePlanResult.failureReason}
            </span>
          </div>
          {mobilePlanResult.success && (
            <div className="grid grid-cols-3 gap-1 font-mono text-[9.5px]">
              <div>
                <span className="text-slate-500 block">Smoothed</span>
                <span className="text-[#E8E9E2]">{fmt(mobilePlanResult.pathLengthM, 2)} m</span>
              </div>
              <div>
                <span className="text-slate-500 block">Expanded</span>
                <span className="text-slate-200">{mobilePlanResult.expandedNodes} cells</span>
              </div>
              <div>
                <span className="text-slate-500 block">Plan Time</span>
                <span className="text-amber-300">{fmt(mobilePlanResult.durationMs, 1)} ms</span>
              </div>
            </div>
          )}
        </div>
      )}

      {/* Pure Pursuit Telemetry */}
      {mobileLastPPCommand && (
        <div className="p-2 rounded bg-[#141E2B] border border-slate-800/85 grid grid-cols-2 gap-1.5 text-[9.5px] font-mono">
          <div>
            <span className="text-slate-500 block">Cross-Track Error</span>
            <span className="text-amber-300">{(mobileLastPPCommand.crossTrackErrorM * 100).toFixed(1)} cm</span>
          </div>
          <div>
            <span className="text-slate-500 block">Heading Error</span>
            <span className="text-[#E8E9E2]">{(mobileLastPPCommand.headingErrorRad * RAD2DEG).toFixed(1)}°</span>
          </div>
          <div>
            <span className="text-slate-500 block">Curvature κ</span>
            <span className="text-slate-200">{fmt(mobileLastPPCommand.curvature, 3)} m⁻¹</span>
          </div>
          <div>
            <span className="text-slate-500 block">Goal Remaining</span>
            <span className="text-emerald-300">{fmt(mobileLastPPCommand.distanceToGoalM, 2)} m</span>
          </div>
        </div>
      )}
    </div>
  );
}

export function MobileLocalizationPanel() {
  const localizationConfig = useLabStore((s) => s.localizationConfig);
  const localizationReport = useLabStore((s) => s.localizationReport);
  const mobilePose = useLabStore((s) => s.mobilePose);
  const mobileOdomPose = useLabStore((s) => s.mobileOdomPose);
  const mobileEkfState = useLabStore((s) => s.mobileEkfState);

  const setLocalizationConfig = useLabStore((s) => s.setLocalizationConfig);
  const runLocalizationComparisonAction = useLabStore((s) => s.runLocalizationComparisonAction);

  const liveOdomErr = Math.hypot(mobileOdomPose.x - mobilePose.x, mobileOdomPose.y - mobilePose.y);
  const liveEkfErr = Math.hypot(mobileEkfState.pose.x - mobilePose.x, mobileEkfState.pose.y - mobilePose.y);

  // Build SVG trajectory preview for Truth vs Odometry vs EKF
  const trajSvg = useMemo(() => {
    const rep = localizationReport;
    if (!rep || rep.samples.length === 0) return null;
    const samples = rep.samples;
    const toX = (wx: number) => ((wx + 3.5) / 7.0) * 180;
    const toY = (wy: number) => 180 - ((wy + 3.5) / 7.0) * 180;
    const mk = (pick: (s: (typeof samples)[0]) => { x: number; y: number }) =>
      samples
        .map((s) => {
          const p = pick(s);
          return `${toX(p.x).toFixed(1)},${toY(p.y).toFixed(1)}`;
        })
        .join(' ');
    return {
      truth: mk((s) => s.truePose),
      odom: mk((s) => s.odomPose),
      ekf: mk((s) => s.ekfPose),
    };
  }, [localizationReport]);

  return (
    <div className="space-y-3">
      <EquationBlock
        compact
        variant="derivation"
        title="2D Differential-Drive EKF Localization"
        math={String.raw`\hat{x}_{k|k-1} = f(\hat{x}_{k-1}, u_k), \qquad K_k = P_{k|k-1} H_k^T (H_k P_{k|k-1} H_k^T + R)^{-1}`}
        explanation="Educational SLAM Foundation: fuses biased wheel odometry with 4 known corner landmark range-bearing observations (not full unknown-map SLAM)."
      />

      {/* Live Pose Comparison */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 grid grid-cols-2 gap-1.5 text-[10px] font-mono">
        <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
          <span className="text-[9px] text-slate-500 block">Live Odom Error</span>
          <span className="text-amber-300">{(liveOdomErr * 100).toFixed(1)} cm</span>
        </div>
        <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
          <span className="text-[9px] text-slate-500 block">Live EKF Error</span>
          <span className="text-purple-300">{(liveEkfErr * 100).toFixed(1)} cm</span>
        </div>
      </div>

      {/* Noise / Bias Controls */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2 text-[10px]">
        <div className="flex items-center gap-1.5 font-semibold text-slate-200">
          <Compass className="w-3.5 h-3.5 text-[#B2C1C5]" />
          <span>Encoder Bias &amp; Beacon Noise</span>
        </div>
        <div className="grid grid-cols-2 gap-1.5">
          <label>
            <span className="text-slate-400 block">Left Wheel Bias (%)</span>
            <input
              type="number"
              step={1}
              min={-20}
              max={20}
              value={Number((localizationConfig.wheelBiasLeftPct * 100).toFixed(1))}
              onChange={(e) => setLocalizationConfig({ wheelBiasLeftPct: Number(e.target.value) / 100 })}
              className="w-full px-1.5 py-0.5 bg-[#26394D] border border-slate-700 rounded font-mono text-slate-100"
            />
          </label>
          <label>
            <span className="text-slate-400 block">Range Noise σ (m)</span>
            <input
              type="number"
              step={0.01}
              min={0.01}
              max={0.35}
              value={localizationConfig.landmarkRangeNoiseStd}
              onChange={(e) =>
                setLocalizationConfig({ landmarkRangeNoiseStd: Math.max(0.01, Number(e.target.value)) })
              }
              className="w-full px-1.5 py-0.5 bg-[#26394D] border border-slate-700 rounded font-mono text-slate-100"
            />
          </label>
        </div>
        <button
          type="button"
          onClick={() => runLocalizationComparisonAction()}
          className="w-full py-1.5 text-[10.5px] font-semibold bg-[#71899B] hover:bg-[#B2C1C5] text-slate-950 rounded cursor-pointer"
        >
          Run 12 s Odometry vs EKF Benchmark
        </button>
      </div>

      {localizationReport && trajSvg && (
        <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2 text-[10px]">
          <div className="grid grid-cols-2 gap-1.5 font-mono">
            <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
              <span className="text-[9px] text-slate-500 block">Odometry RMS</span>
              <span className="text-amber-300">{fmt(localizationReport.rmsOdomPosErrorM, 3)} m</span>
            </div>
            <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
              <span className="text-[9px] text-slate-500 block">EKF RMS Error</span>
              <span className="text-purple-300">{fmt(localizationReport.rmsEkfPosErrorM, 3)} m</span>
            </div>
          </div>
          <div className="flex items-center justify-center">
            <svg viewBox="0 0 180 180" className="w-44 h-44 rounded bg-[#141E2B] border border-slate-800">
              <polyline fill="none" stroke="#22D3EE" strokeWidth={1.6} points={trajSvg.truth} />
              <polyline fill="none" stroke="#F59E0B" strokeWidth={1.4} strokeDasharray="3,2" points={trajSvg.odom} />
              <polyline fill="none" stroke="#C084FC" strokeWidth={1.6} points={trajSvg.ekf} />
            </svg>
          </div>
          <div className="flex justify-center gap-3 text-[9px] font-mono">
            <span className="text-cyan-300">— Ground Truth</span>
            <span className="text-amber-300">-- Raw Odom</span>
            <span className="text-purple-300">— EKF Estimate</span>
          </div>
        </div>
      )}
    </div>
  );
}

export function MobileManipulationPanel() {
  const mobileManipScenario = useLabStore((s) => s.mobileManipScenario);
  const mobileManipState = useLabStore((s) => s.mobileManipState);
  const mobileManipPlaying = useLabStore((s) => s.mobileManipPlaying);
  const mobileManipTime = useLabStore((s) => s.mobileManipTime);
  const mobileObstacles = useLabStore((s) => s.mobileObstacles);
  const obstacles3D = useLabStore((s) => s.obstacles);

  const buildMobileManipAction = useLabStore((s) => s.buildMobileManipAction);
  const setMobileManipPlaying = useLabStore((s) => s.setMobileManipPlaying);
  const setMobileManipTime = useLabStore((s) => s.setMobileManipTime);
  const stepMobileManipStage = useLabStore((s) => s.stepMobileManipStage);

  const colCheck = useMemo(() => {
    if (!mobileManipState) return null;
    return validateMobileManipCollisions(
      mobileManipState.mobilePose,
      mobileManipState.armInstance,
      mobileObstacles,
      obstacles3D
    );
  }, [mobileManipState, mobileObstacles, obstacles3D]);

  return (
    <div className="space-y-3">
      <EquationBlock
        compact
        variant="governing"
        title="Mobile Manipulator World Composition"
        math={String.raw`T_W^{\text{tool}}(\mathbf{x}_b, q) = T_W^{\text{base}}(x_b, y_b, \theta_b)\;T_{\text{base}}^0\;T_0^6(q_{\text{arm}})`}
        notation={[
          { symbol: String.raw`T_W^{\text{base}}`, meaning: 'Differential-drive planar pose on World floor {W}', unit: 'SE(3)' },
          { symbol: String.raw`T_{\text{base}}^0`, meaning: 'Fixed chassis pedestal offset to PUMA 560 shoulder {0}', unit: 'm' },
        ]}
        explanation="Combines planar navigation with 6-DOF arm IK, rigid object transfer $T_{\text{ee}}^{\text{obj}}$, and circular base + DH capsule obstacle checks (educational proxy only)."
      />

      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <button
          type="button"
          onClick={() => buildMobileManipAction()}
          className="w-full flex items-center justify-center gap-1.5 py-1.5 text-[10.5px] font-semibold bg-[#71899B] hover:bg-[#B2C1C5] text-slate-950 rounded cursor-pointer"
        >
          <Wrench className="w-3.5 h-3.5" />
          <span>Plan 7-Stage Mobile Pick &amp; Place</span>
        </button>

        {mobileManipScenario && mobileManipState && (
          <div className="space-y-2 pt-1 text-[10px]">
            <div className="p-2 rounded bg-[#26394D] border border-slate-800 space-y-1">
              <div className="flex items-center justify-between">
                <span className="font-semibold text-[#E8E9E2]">{mobileManipState.stage.name}</span>
                <span className="font-mono text-amber-300">
                  {mobileManipState.object.graspState === 'grasped' ? 'CARRYING' : 'FREE'}
                </span>
              </div>
              <p className="text-slate-400">{mobileManipState.stage.description}</p>
              <div className="grid grid-cols-2 gap-1 font-mono text-[9.5px] pt-1">
                <div>
                  <span className="text-slate-500">Base: </span>
                  <span className="text-slate-200">
                    ({fmt(mobileManipState.mobilePose.x, 2)}, {fmt(mobileManipState.mobilePose.y, 2)})
                  </span>
                </div>
                <div>
                  <span className="text-slate-500">EE W: </span>
                  <span className="text-[#E8E9E2]">
                    ({fmt(mobileManipState.eeWorldPos[0], 2)}, {fmt(mobileManipState.eeWorldPos[1], 2)}, {fmt(mobileManipState.eeWorldPos[2], 2)})
                  </span>
                </div>
              </div>
            </div>

            {colCheck && (
              <div
                className={`p-1.5 rounded border text-[9.5px] flex items-center justify-between ${
                  colCheck.anyColliding
                    ? 'bg-rose-950/25 border-rose-500/40 text-rose-200'
                    : 'bg-emerald-950/20 border-emerald-500/40 text-emerald-200'
                }`}
              >
                <span>Base Clearance: {(colCheck.baseClearanceM * 100).toFixed(0)} cm</span>
                <span>{colCheck.anyColliding ? 'COLLISION' : 'CLEAR'}</span>
              </div>
            )}

            <div className="flex items-center gap-1">
              <button
                type="button"
                onClick={() => stepMobileManipStage(-1)}
                className="p-1.5 bg-[#26394D] border border-slate-700 rounded text-slate-200 cursor-pointer"
                title="Previous Stage"
              >
                <SkipBack className="w-3 h-3" />
              </button>
              <button
                type="button"
                onClick={() => setMobileManipPlaying(!mobileManipPlaying)}
                className="flex-1 flex items-center justify-center gap-1 py-1 font-semibold bg-amber-400 hover:bg-amber-300 text-slate-950 rounded cursor-pointer"
              >
                {mobileManipPlaying ? <Pause className="w-3 h-3" /> : <Play className="w-3 h-3" />}
                <span>{mobileManipPlaying ? 'Pause' : 'Play Mission'}</span>
              </button>
              <button
                type="button"
                onClick={() => stepMobileManipStage(1)}
                className="p-1.5 bg-[#26394D] border border-slate-700 rounded text-slate-200 cursor-pointer"
                title="Next Stage"
              >
                <SkipForward className="w-3 h-3" />
              </button>
            </div>

            <input
              type="range"
              min={0}
              max={mobileManipScenario.totalDuration}
              step={0.04}
              value={mobileManipTime}
              onChange={(e) => setMobileManipTime(Number(e.target.value))}
              className="eng-slider"
            />
          </div>
        )}
      </div>
    </div>
  );
}
