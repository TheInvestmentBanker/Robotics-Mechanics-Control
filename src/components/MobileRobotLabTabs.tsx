import { useMemo } from 'react';
import {
  ArrowDown,
  ArrowLeft,
  ArrowRight,
  ArrowUp,
  Download,
  Map as MapIcon,
  Pause,
  Play,
  Radar,
  RotateCcw,
  Square,
  Trash2,
} from 'lucide-react';
import { serializeLidarScanCSV } from '../math/lidar';
import { cleanZero, RAD2DEG } from '../math/matrix';
import { wheelSpeedsToTwist } from '../math/mobileRobot';
import { classifyCell, computeGridStats } from '../math/occupancyGrid';
import { useLabStore } from '../store/useLabStore';
import { EquationBlock } from './MathTex';

function fmt(n: number, d = 3): string {
  return Number.isFinite(n) ? cleanZero(n, 1e-8).toFixed(d) : 'NaN';
}

function downloadCSV(filename: string, content: string) {
  const blob = new Blob([content], { type: 'text/csv;charset=utf-8;' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  URL.revokeObjectURL(url);
}

export function MobileRobotLabPanel() {
  const mobileRobotParams = useLabStore((s) => s.mobileRobotParams);
  const mobilePose = useLabStore((s) => s.mobilePose);
  const mobileCommand = useLabStore((s) => s.mobileCommand);
  const mobileSimPlaying = useLabStore((s) => s.mobileSimPlaying);
  const mobileSimTime = useLabStore((s) => s.mobileSimTime);
  const mobileSimSpeed = useLabStore((s) => s.mobileSimSpeed);
  const mobileWheelAngleL = useLabStore((s) => s.mobileWheelAngleL);
  const mobileWheelAngleR = useLabStore((s) => s.mobileWheelAngleR);

  const setMobileRobotParams = useLabStore((s) => s.setMobileRobotParams);
  const setMobileCommand = useLabStore((s) => s.setMobileCommand);
  const setMobileSimPlaying = useLabStore((s) => s.setMobileSimPlaying);
  const setMobileSimSpeed = useLabStore((s) => s.setMobileSimSpeed);
  const tickMobileSimulation = useLabStore((s) => s.tickMobileSimulation);
  const resetMobileRobot = useLabStore((s) => s.resetMobileRobot);

  const resolvedTwist = useMemo(
    () =>
      wheelSpeedsToTwist(
        mobileCommand.omegaL,
        mobileCommand.omegaR,
        mobileRobotParams.wheelRadius,
        mobileRobotParams.wheelSeparation
      ),
    [mobileCommand.omegaL, mobileCommand.omegaR, mobileRobotParams.wheelRadius, mobileRobotParams.wheelSeparation]
  );

  const pulseTeleop = (v: number, omega: number) => {
    setMobileCommand({ mode: 'twist', v, omega });
    setMobileSimPlaying(true);
    tickMobileSimulation(0.05);
  };

  return (
    <div className="space-y-3">
      <EquationBlock
        compact
        variant="governing"
        title="Differential-Drive Kinematics"
        label="RK4 Fixed Step"
        math={String.raw`v = \frac{r}{2}\left(\omega_R + \omega_L\right), \quad \omega = \frac{r}{L}\left(\omega_R - \omega_L\right), \qquad \begin{bmatrix}\dot{x} \\ \dot{y} \\ \dot{\theta}\end{bmatrix} = \begin{bmatrix}v\cos\theta \\ v\sin\theta \\ \omega\end{bmatrix}`}
        notation={[
          { symbol: String.raw`r,\,L`, meaning: 'Wheel radius and track separation', unit: 'm' },
          { symbol: String.raw`\omega_L,\,\omega_R`, meaning: 'Left & right wheel angular velocities', unit: 'rad/s' },
          { symbol: String.raw`(x,y,\theta)`, meaning: 'Robot pose in World floor frame {W}', unit: 'm, rad' },
        ]}
      />

      {/* Live Pose & Telemetry */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="flex items-center justify-between text-[10.5px]">
          <span className="font-semibold text-slate-200">Mobile Base State</span>
          <span className="font-mono text-[#E8E9E2]">t = {fmt(mobileSimTime, 2)} s</span>
        </div>
        <div className="grid grid-cols-3 gap-1.5 text-[10px] font-mono">
          <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
            <span className="text-[9px] text-slate-500 block">x_W (m)</span>
            <span className="text-[#E8E9E2]">{fmt(mobilePose.x, 3)}</span>
          </div>
          <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
            <span className="text-[9px] text-slate-500 block">y_W (m)</span>
            <span className="text-[#E8E9E2]">{fmt(mobilePose.y, 3)}</span>
          </div>
          <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
            <span className="text-[9px] text-slate-500 block">Heading θ</span>
            <span className="text-amber-300">{fmt(mobilePose.theta * RAD2DEG, 1)}°</span>
          </div>
          <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
            <span className="text-[9px] text-slate-500 block">Linear v</span>
            <span className="text-emerald-300">{fmt(resolvedTwist.v, 3)} m/s</span>
          </div>
          <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
            <span className="text-[9px] text-slate-500 block">Angular ω</span>
            <span className="text-emerald-300">{fmt(resolvedTwist.omega, 3)} r/s</span>
          </div>
          <div className="p-1.5 rounded bg-[#26394D] border border-slate-800">
            <span className="text-[9px] text-slate-500 block">Wheel φ L/R</span>
            <span className="text-slate-300">
              {fmt(mobileWheelAngleL, 1)}/{fmt(mobileWheelAngleR, 1)}
            </span>
          </div>
        </div>
      </div>

      {/* Geometry Parameters */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2 text-[10px]">
        <span className="font-semibold text-slate-200 block">Platform Parameters (SI)</span>
        <div className="grid grid-cols-2 gap-2">
          <label>
            <span className="text-slate-400 block">Wheel Radius r (m)</span>
            <input
              type="number"
              step={0.01}
              min={0.03}
              max={0.25}
              value={Number(mobileRobotParams.wheelRadius.toFixed(3))}
              onChange={(e) => {
                const v = Number(e.target.value);
                if (Number.isFinite(v) && v >= 0.03) setMobileRobotParams({ wheelRadius: v });
              }}
              className="w-full px-1.5 py-0.5 bg-[#26394D] border border-slate-700 rounded font-mono text-slate-100"
            />
          </label>
          <label>
            <span className="text-slate-400 block">Track Width L (m)</span>
            <input
              type="number"
              step={0.02}
              min={0.16}
              max={0.8}
              value={Number(mobileRobotParams.wheelSeparation.toFixed(3))}
              onChange={(e) => {
                const v = Number(e.target.value);
                if (Number.isFinite(v) && v >= 0.16) setMobileRobotParams({ wheelSeparation: v });
              }}
              className="w-full px-1.5 py-0.5 bg-[#26394D] border border-slate-700 rounded font-mono text-slate-100"
            />
          </label>
        </div>
      </div>

      {/* Velocity Control Mode */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="flex items-center justify-between">
          <span className="text-[10.5px] font-semibold text-slate-200">Command Mode</span>
          <div className="flex gap-1">
            {(['wheel-speeds', 'twist'] as const).map((m) => (
              <button
                key={m}
                type="button"
                onClick={() => setMobileCommand({ mode: m })}
                className={`px-2 py-0.5 text-[9.5px] rounded border cursor-pointer ${
                  mobileCommand.mode === m
                    ? 'bg-[#71899B]/30 text-[#E8E9E2] border-[#71899B]'
                    : 'bg-[#26394D] text-slate-400 border-slate-800'
                }`}
              >
                {m === 'wheel-speeds' ? 'Wheel ωL / ωR' : 'Body (v, ω)'}
              </button>
            ))}
          </div>
        </div>

        {mobileCommand.mode === 'wheel-speeds' ? (
          <div className="space-y-1.5 text-[10px]">
            <label className="block">
              <div className="flex justify-between">
                <span className="text-slate-300">Left Wheel ωL</span>
                <span className="font-mono text-[#E8E9E2]">{fmt(mobileCommand.omegaL, 2)} rad/s</span>
              </div>
              <input
                type="range"
                min={-10}
                max={10}
                step={0.25}
                value={mobileCommand.omegaL}
                onChange={(e) => setMobileCommand({ mode: 'wheel-speeds', omegaL: Number(e.target.value) })}
                className="eng-slider"
              />
            </label>
            <label className="block">
              <div className="flex justify-between">
                <span className="text-slate-300">Right Wheel ωR</span>
                <span className="font-mono text-amber-300">{fmt(mobileCommand.omegaR, 2)} rad/s</span>
              </div>
              <input
                type="range"
                min={-10}
                max={10}
                step={0.25}
                value={mobileCommand.omegaR}
                onChange={(e) => setMobileCommand({ mode: 'wheel-speeds', omegaR: Number(e.target.value) })}
                className="eng-slider eng-slider-amber"
              />
            </label>
          </div>
        ) : (
          <div className="space-y-1.5 text-[10px]">
            <label className="block">
              <div className="flex justify-between">
                <span className="text-slate-300">Linear Speed v</span>
                <span className="font-mono text-[#E8E9E2]">{fmt(mobileCommand.v, 2)} m/s</span>
              </div>
              <input
                type="range"
                min={-0.8}
                max={0.8}
                step={0.05}
                value={mobileCommand.v}
                onChange={(e) => setMobileCommand({ mode: 'twist', v: Number(e.target.value) })}
                className="eng-slider"
              />
            </label>
            <label className="block">
              <div className="flex justify-between">
                <span className="text-slate-300">Angular Yaw Rate ω</span>
                <span className="font-mono text-amber-300">{fmt(mobileCommand.omega, 2)} rad/s</span>
              </div>
              <input
                type="range"
                min={-2.2}
                max={2.2}
                step={0.05}
                value={mobileCommand.omega}
                onChange={(e) => setMobileCommand({ mode: 'twist', omega: Number(e.target.value) })}
                className="eng-slider eng-slider-amber"
              />
            </label>
          </div>
        )}

        {/* Simulation Playback + Speed */}
        <div className="flex items-center gap-1.5 pt-1">
          <button
            type="button"
            onClick={() => setMobileSimPlaying(!mobileSimPlaying)}
            className="flex-1 flex items-center justify-center gap-1 py-1 text-[10.5px] font-semibold bg-[#71899B] hover:bg-[#B2C1C5] text-slate-950 rounded cursor-pointer"
          >
            {mobileSimPlaying ? <Pause className="w-3 h-3" /> : <Play className="w-3 h-3" />}
            <span>{mobileSimPlaying ? 'Pause' : 'Drive'}</span>
          </button>
          <button
            type="button"
            onClick={() => resetMobileRobot()}
            className="flex items-center gap-1 px-2.5 py-1 text-[10.5px] bg-[#26394D] border border-slate-700 hover:border-slate-500 text-slate-200 rounded cursor-pointer"
          >
            <RotateCcw className="w-3 h-3" />
            <span>Reset</span>
          </button>
          <select
            aria-label="Mobile simulation speed"
            value={mobileSimSpeed}
            onChange={(e) => setMobileSimSpeed(Number(e.target.value))}
            className="px-1.5 py-1 text-[10px] bg-[#26394D] border border-slate-700 rounded font-mono text-slate-200"
          >
            <option value={0.5}>0.5×</option>
            <option value={1.0}>1.0×</option>
            <option value={2.0}>2.0×</option>
          </select>
        </div>
      </div>

      {/* Teleoperation Pad (mirrors WASD keyboard controls) */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2">
        <div className="flex items-center justify-between text-[10px]">
          <span className="font-semibold text-slate-200">Teleoperation (Keys: W / A / S / D / Space)</span>
        </div>
        <div className="grid grid-cols-3 gap-1 w-40 mx-auto">
          <div />
          <button
            type="button"
            onClick={() => pulseTeleop(0.55, 0)}
            title="Forward (W)"
            className="p-1.5 bg-[#26394D] hover:bg-[#71899B]/30 border border-slate-700 rounded flex justify-center text-[#E8E9E2] cursor-pointer"
          >
            <ArrowUp className="w-3.5 h-3.5" />
          </button>
          <div />
          <button
            type="button"
            onClick={() => pulseTeleop(0.0, 1.4)}
            title="Spin Left (A)"
            className="p-1.5 bg-[#26394D] hover:bg-[#71899B]/30 border border-slate-700 rounded flex justify-center text-[#E8E9E2] cursor-pointer"
          >
            <ArrowLeft className="w-3.5 h-3.5" />
          </button>
          <button
            type="button"
            onClick={() => {
              setMobileCommand({ mode: 'twist', v: 0, omega: 0 });
              setMobileSimPlaying(false);
            }}
            title="Stop (Space)"
            className="p-1.5 bg-rose-950/35 hover:bg-rose-500/30 border border-rose-500/40 rounded flex justify-center text-rose-300 cursor-pointer"
          >
            <Square className="w-3.5 h-3.5" />
          </button>
          <button
            type="button"
            onClick={() => pulseTeleop(0.0, -1.4)}
            title="Spin Right (D)"
            className="p-1.5 bg-[#26394D] hover:bg-[#71899B]/30 border border-slate-700 rounded flex justify-center text-[#E8E9E2] cursor-pointer"
          >
            <ArrowRight className="w-3.5 h-3.5" />
          </button>
          <div />
          <button
            type="button"
            onClick={() => pulseTeleop(-0.45, 0)}
            title="Reverse (S)"
            className="p-1.5 bg-[#26394D] hover:bg-[#71899B]/30 border border-slate-700 rounded flex justify-center text-amber-300 cursor-pointer"
          >
            <ArrowDown className="w-3.5 h-3.5" />
          </button>
          <div />
        </div>
      </div>
    </div>
  );
}

export function LidarMappingLabPanel() {
  const lidarConfig = useLabStore((s) => s.lidarConfig);
  const lidarScan = useLabStore((s) => s.lidarScan);
  const occupancyGrid = useLabStore((s) => s.occupancyGrid);
  const mobileShowGridOverlay = useLabStore((s) => s.mobileShowGridOverlay);
  const mobileShowLidarRays = useLabStore((s) => s.mobileShowLidarRays);

  const setLidarConfig = useLabStore((s) => s.setLidarConfig);
  const runLidarScanAction = useLabStore((s) => s.runLidarScanAction);
  const clearOccupancyGridAction = useLabStore((s) => s.clearOccupancyGridAction);
  const runMultiScanMappingDemo = useLabStore((s) => s.runMultiScanMappingDemo);
  const setMobileNavConfig = useLabStore((s) => s.setMobileNavConfig);

  const stats = useMemo(() => computeGridStats(occupancyGrid), [occupancyGrid]);

  // Lightweight 2D occupancy grid SVG preview (downsampled 38x38 for snappy DOM rendering)
  const previewCells = useMemo(() => {
    const step = 2;
    const rects: Array<{ x: number; y: number; fill: string }> = [];
    for (let gy = 0; gy < occupancyGrid.height; gy += step) {
      for (let gx = 0; gx < occupancyGrid.width; gx += step) {
        const st = classifyCell(occupancyGrid, gx, gy);
        if (st === 'unknown') continue;
        rects.push({
          x: gx / step,
          y: (occupancyGrid.height - 1 - gy) / step,
          fill: st === 'occupied' ? '#F43F5E' : '#405B72',
        });
      }
    }
    return { rects, size: Math.ceil(occupancyGrid.width / step) };
  }, [occupancyGrid]);

  return (
    <div className="space-y-3">
      <EquationBlock
        compact
        variant="equation"
        title="2D LiDAR & Log-Odds Inverse Sensor Model"
        math={String.raw`l_t(m_i) = \operatorname{clamp}\!\Big(l_{t-1}(m_i) + \ell_{\text{inv}}(m_i, z_t),\; l_{\min},\; l_{\max}\Big), \qquad p(m_i) = \frac{1}{1 + e^{-l_t(m_i)}}`}
        explanation="Educational 2D occupancy grid updated with known poses (not full SLAM). Dropped beams are ignored; traversed cells receive $\ell_{\text{free}} < 0$ and hit endpoints receive $\ell_{\text{occ}} > 0$."
      />

      {/* LiDAR Sensor Config */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2 text-[10px]">
        <div className="flex items-center justify-between">
          <span className="font-semibold text-slate-200 flex items-center gap-1">
            <Radar className="w-3.5 h-3.5 text-[#B2C1C5]" />
            LiDAR Parameters
          </span>
          <label className="flex items-center gap-1 text-[9.5px] text-slate-300 cursor-pointer">
            <input
              type="checkbox"
              checked={mobileShowLidarRays}
              onChange={(e) => setMobileNavConfig({ showLidarRays: e.target.checked })}
              className="accent-[#71899B]"
            />
            <span>3D Rays</span>
          </label>
        </div>

        <div className="grid grid-cols-3 gap-1.5">
          <label>
            <span className="text-slate-400 block">FOV (°)</span>
            <input
              type="number"
              min={45}
              max={360}
              step={15}
              value={Math.round(lidarConfig.fovRad * RAD2DEG)}
              onChange={(e) => {
                const d = Number(e.target.value);
                if (Number.isFinite(d)) setLidarConfig({ fovRad: (Math.max(45, Math.min(360, d)) * Math.PI) / 180 });
              }}
              className="w-full px-1.5 py-0.5 bg-[#26394D] border border-slate-700 rounded font-mono text-slate-100"
            />
          </label>
          <label>
            <span className="text-slate-400 block">Rays</span>
            <input
              type="number"
              min={16}
              max={240}
              step={8}
              value={lidarConfig.numRays}
              onChange={(e) => {
                const n = Number(e.target.value);
                if (Number.isFinite(n)) setLidarConfig({ numRays: Math.max(16, Math.min(240, n)) });
              }}
              className="w-full px-1.5 py-0.5 bg-[#26394D] border border-slate-700 rounded font-mono text-slate-100"
            />
          </label>
          <label>
            <span className="text-slate-400 block">Noise σ (mm)</span>
            <input
              type="number"
              min={0}
              max={150}
              step={5}
              value={Math.round(lidarConfig.noiseStdM * 1000)}
              onChange={(e) => {
                const mm = Number(e.target.value);
                if (Number.isFinite(mm) && mm >= 0) setLidarConfig({ noiseStdM: mm / 1000 });
              }}
              className="w-full px-1.5 py-0.5 bg-[#26394D] border border-slate-700 rounded font-mono text-slate-100"
            />
          </label>
        </div>

        <div className="flex gap-1.5">
          <button
            type="button"
            onClick={() => runLidarScanAction(true)}
            className="flex-1 flex items-center justify-center gap-1 py-1 text-[10px] font-semibold bg-[#71899B] hover:bg-[#B2C1C5] text-slate-950 rounded cursor-pointer"
          >
            <Radar className="w-3 h-3" />
            <span>Capture Scan &amp; Update Map</span>
          </button>
          <button
            type="button"
            disabled={!lidarScan}
            onClick={() => {
              if (lidarScan) downloadCSV('lidar-scan.csv', serializeLidarScanCSV(lidarScan));
            }}
            className="flex items-center gap-1 px-2 py-1 text-[10px] bg-[#26394D] border border-slate-700 hover:border-[#71899B] text-slate-200 rounded disabled:opacity-45 cursor-pointer"
          >
            <Download className="w-3 h-3" />
            <span>CSV</span>
          </button>
        </div>
      </div>

      {/* Occupancy Grid Stats + Actions + 2D Map Preview */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2 text-[10px]">
        <div className="flex items-center justify-between">
          <span className="font-semibold text-slate-200 flex items-center gap-1">
            <MapIcon className="w-3.5 h-3.5 text-amber-400" />
            Occupancy Grid ({stats.scanCount} scans)
          </span>
          <label className="flex items-center gap-1 text-[9.5px] text-slate-300 cursor-pointer">
            <input
              type="checkbox"
              checked={mobileShowGridOverlay}
              onChange={(e) => setMobileNavConfig({ showGridOverlay: e.target.checked })}
              className="accent-[#71899B]"
            />
            <span>Floor Map</span>
          </label>
        </div>

        <div className="grid grid-cols-3 gap-1 font-mono text-[9.5px]">
          <div className="p-1 rounded bg-[#26394D] border border-slate-800">
            <span className="text-slate-500 block">Explored</span>
            <span className="text-[#E8E9E2]">{fmt(stats.exploredPct, 1)}%</span>
          </div>
          <div className="p-1 rounded bg-[#26394D] border border-slate-800">
            <span className="text-slate-500 block">Free Cells</span>
            <span className="text-emerald-300">{stats.freeCells}</span>
          </div>
          <div className="p-1 rounded bg-[#26394D] border border-slate-800">
            <span className="text-slate-500 block">Occupied</span>
            <span className="text-rose-300">{stats.occupiedCells}</span>
          </div>
        </div>

        {/* 2D Map Preview */}
        <div className="flex items-center gap-2">
          <svg
            viewBox={`0 0 ${previewCells.size} ${previewCells.size}`}
            className="w-28 h-28 rounded border border-slate-800 bg-[#141E2B] shrink-0"
          >
            {previewCells.rects.map((c, i) => (
              <rect key={i} x={c.x} y={c.y} width={1} height={1} fill={c.fill} />
            ))}
          </svg>
          <div className="space-y-1.5 flex-1">
            <button
              type="button"
              onClick={() => runMultiScanMappingDemo()}
              className="w-full py-1 px-2 text-[10px] font-semibold bg-amber-400 hover:bg-amber-300 text-slate-950 rounded cursor-pointer"
            >
              Build Multi-Scan Map
            </button>
            <button
              type="button"
              onClick={() => clearOccupancyGridAction()}
              className="w-full flex items-center justify-center gap-1 py-1 px-2 text-[10px] bg-[#26394D] border border-slate-700 hover:border-rose-500/50 text-slate-300 rounded cursor-pointer"
            >
              <Trash2 className="w-3 h-3" />
              <span>Clear Map</span>
            </button>
          </div>
        </div>
      </div>

      {/* Live Ray Table Sample */}
      {lidarScan && (
        <div className="p-2 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1 text-[9.5px]">
          <div className="flex justify-between text-slate-300 font-medium">
            <span>Scan Table ({lidarScan.validHitsCount} hits / {lidarScan.invalidCount} dropped)</span>
            <span className="font-mono text-slate-500">Top 12 beams</span>
          </div>
          <div className="max-h-32 overflow-y-auto">
            <table className="w-full font-mono text-left">
              <thead>
                <tr className="text-slate-500 border-b border-slate-800">
                  <th className="py-0.5">Beam</th>
                  <th className="py-0.5">Angle</th>
                  <th className="py-0.5">Range</th>
                  <th className="py-0.5">Status</th>
                </tr>
              </thead>
              <tbody className="divide-y divide-slate-800/50">
                {lidarScan.rays.slice(0, 12).map((r) => (
                  <tr key={r.index}>
                    <td className="py-0.5 text-slate-400">#{r.index}</td>
                    <td className="py-0.5 text-slate-200">{(r.localAngle * RAD2DEG).toFixed(1)}°</td>
                    <td className="py-0.5 text-[#E8E9E2]">{Number.isFinite(r.range) ? `${r.range.toFixed(2)} m` : '—'}</td>
                    <td className="py-0.5">
                      {!r.valid ? (
                        <span className="text-rose-400">INVALID</span>
                      ) : r.hit ? (
                        <span className="text-emerald-400">HIT</span>
                      ) : (
                        <span className="text-slate-500">MAX</span>
                      )}
                    </td>
                  </tr>
                ))}
              </tbody>
            </table>
          </div>
        </div>
      )}
    </div>
  );
}
