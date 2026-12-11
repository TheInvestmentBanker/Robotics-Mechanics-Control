import { useEffect, useMemo, useRef } from 'react';
import {
  Camera,
  CheckCircle2,
  Crosshair,
  Eye,
  Pause,
  Play,
  RefreshCw,
  Sliders,
} from 'lucide-react';
import {
  adaptiveThresholdGray,
  binaryThresholdGray,
  cannyStyleEdges,
  gaussianBlurGray,
  grayToRgba,
  medianFilterGray,
  segmentHsvColor,
  sobelEdgesGray,
  toGrayscale,
} from '../math/imageProcessing';
import { cleanZero } from '../math/matrix';
import { useLabStore } from '../store/useLabStore';
import { drawImageBufferToCanvas, drawMaskToCanvas } from './CameraBridge3D';
import { EquationBlock } from './MathTex';

function fmt(n: number, d = 2): string {
  return Number.isFinite(n) ? cleanZero(n, 1e-8).toFixed(d) : 'NaN';
}

export function CameraLabPanel() {
  const cameraMountMode = useLabStore((s) => s.cameraMountMode);
  const cameraIntrinsics = useLabStore((s) => s.cameraIntrinsics);
  const showCameraFrustum = useLabStore((s) => s.showCameraFrustum);
  const showAssemblyWorkstation = useLabStore((s) => s.showAssemblyWorkstation);
  const visionCapturedRgba = useLabStore((s) => s.visionCapturedRgba);
  const cameraCalibrationSummary = useLabStore((s) => s.cameraCalibrationSummary);

  const setCameraConfig = useLabStore((s) => s.setCameraConfig);
  const requestLiveCameraCapture = useLabStore((s) => s.requestLiveCameraCapture);
  const runCameraCalibrationCheckAction = useLabStore((s) => s.runCameraCalibrationCheckAction);

  const canvasRef = useRef<HTMLCanvasElement | null>(null);

  useEffect(() => {
    drawImageBufferToCanvas(canvasRef.current, visionCapturedRgba);
  }, [visionCapturedRgba]);

  const approxFovDeg = useMemo(
    () => (2 * Math.atan((0.5 * cameraIntrinsics.height) / cameraIntrinsics.fy) * 180) / Math.PI,
    [cameraIntrinsics.height, cameraIntrinsics.fy]
  );

  return (
    <div className="space-y-3">
      <EquationBlock
        compact
        variant="governing"
        title="Pinhole Projection & Camera Model"
        math={String.raw`u = f_x \frac{X_c}{Z_c} + c_x, \quad v = f_y \frac{Y_c}{Z_c} + c_y, \qquad \tilde{\mathbf{p}}_C = (T_W^C)^{-1}\tilde{\mathbf{p}}_W`}
        notation={[
          { symbol: String.raw`+Z_c`, meaning: 'Optical viewing axis forward (+X_c right, +Y_c down)', unit: 'm' },
          { symbol: String.raw`f_x, f_y, c_x, c_y`, meaning: 'Intrinsic focal lengths and principal point', unit: 'px' },
        ]}
      />

      {/* Camera Mount Presets & Viewport Frustum Toggle */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2 text-[10px]">
        <div className="flex items-center justify-between">
          <span className="font-semibold text-slate-200 flex items-center gap-1">
            <Camera className="w-3.5 h-3.5 text-[#B2C1C5]" />
            Camera Mount
          </span>
          <div className="flex gap-2">
            <label className="flex items-center gap-1 text-[9.5px] text-slate-300 cursor-pointer">
              <input
                type="checkbox"
                checked={showCameraFrustum}
                onChange={(e) => setCameraConfig({ showCameraFrustum: e.target.checked })}
                className="accent-[#71899B]"
              />
              Frustum
            </label>
            <label className="flex items-center gap-1 text-[9.5px] text-slate-300 cursor-pointer">
              <input
                type="checkbox"
                checked={showAssemblyWorkstation}
                onChange={(e) => setCameraConfig({ showAssemblyWorkstation: e.target.checked })}
                className="accent-amber-400"
              />
              Parts
            </label>
          </div>
        </div>

        <div className="grid grid-cols-4 gap-1">
          {(
            [
              ['overhead', 'Overhead'],
              ['front', 'Front'],
              ['wrist-ee', 'Wrist EE'],
              ['mobile-mast', 'Mast'],
            ] as const
          ).map(([mode, lbl]) => (
            <button
              key={mode}
              type="button"
              onClick={() => setCameraConfig({ mountMode: mode })}
              className={`py-1 px-1 rounded border text-[9.5px] cursor-pointer ${
                cameraMountMode === mode
                  ? 'bg-[#71899B]/30 text-[#E8E9E2] border-[#71899B]'
                  : 'bg-[#26394D] text-slate-400 border-slate-800'
              }`}
            >
              {lbl}
            </button>
          ))}
        </div>

        {/* Live Synthetic Camera Feed */}
        <div className="flex items-center gap-2 pt-1">
          <canvas
            ref={canvasRef}
            width={cameraIntrinsics.width}
            height={cameraIntrinsics.height}
            className="w-40 h-[120px] rounded border border-slate-700 bg-[#141E2B] shrink-0"
          />
          <div className="flex-1 space-y-1.5">
            <button
              type="button"
              onClick={() => requestLiveCameraCapture()}
              className="w-full flex items-center justify-center gap-1 py-1 px-2 text-[10px] font-semibold bg-[#71899B] hover:bg-[#B2C1C5] text-slate-950 rounded cursor-pointer"
            >
              <RefreshCw className="w-3 h-3" />
              <span>Capture Scene Frame</span>
            </button>
            <div className="font-mono text-[9px] text-slate-400 space-y-0.5">
              <div>Res: {cameraIntrinsics.width}×{cameraIntrinsics.height} px</div>
              <div>fx={fmt(cameraIntrinsics.fx, 1)}, fy={fmt(cameraIntrinsics.fy, 1)}</div>
              <div>FOV: {fmt(approxFovDeg, 1)}°</div>
            </div>
          </div>
        </div>
      </div>

      {/* Intrinsics & Calibration Reprojection Sandbox */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2 text-[10px]">
        <span className="font-semibold text-slate-200 block">Intrinsics &amp; Calibration Fit</span>
        <label className="block">
          <div className="flex justify-between">
            <span className="text-slate-400">Vertical FOV (°)</span>
            <span className="font-mono text-[#E8E9E2]">{fmt(approxFovDeg, 0)}°</span>
          </div>
          <input
            type="range"
            min={25}
            max={105}
            step={1}
            value={Math.round(approxFovDeg)}
            onChange={(e) => setCameraConfig({ fovDeg: Number(e.target.value) })}
            className="eng-slider"
          />
        </label>
        <div className="grid grid-cols-2 gap-1.5 font-mono">
          <label>
            <span className="text-slate-400 block">fx (px)</span>
            <input
              type="number"
              step={5}
              value={Number(cameraIntrinsics.fx.toFixed(1))}
              onChange={(e) => setCameraConfig({ fx: Number(e.target.value) })}
              className="w-full px-1.5 py-0.5 bg-[#26394D] border border-slate-700 rounded text-slate-100"
            />
          </label>
          <label>
            <span className="text-slate-400 block">cx (px)</span>
            <input
              type="number"
              step={2}
              value={Number(cameraIntrinsics.cx.toFixed(1))}
              onChange={(e) => setCameraConfig({ cx: Number(e.target.value) })}
              className="w-full px-1.5 py-0.5 bg-[#26394D] border border-slate-700 rounded text-slate-100"
            />
          </label>
        </div>
        <button
          type="button"
          onClick={() => runCameraCalibrationCheckAction()}
          className="w-full py-1 px-2 text-[10px] font-semibold bg-amber-400 hover:bg-amber-300 text-slate-950 rounded cursor-pointer"
        >
          Evaluate Calibration Reprojection Error
        </button>
        {cameraCalibrationSummary && (
          <div className="p-1.5 rounded bg-[#26394D] border border-slate-800 font-mono text-[9.5px] flex justify-between">
            <span className="text-slate-400">RMS Error ({cameraCalibrationSummary.validSamples}/{cameraCalibrationSummary.totalSamples} pts):</span>
            <span className="text-emerald-300">{fmt(cameraCalibrationSummary.rmsReprojectionErrorPx, 2)} px</span>
          </div>
        )}
      </div>
    </div>
  );
}

export function VisionPosePanel() {
  const visionCapturedRgba = useLabStore((s) => s.visionCapturedRgba);
  const visionFilterOp = useLabStore((s) => s.visionFilterOp);
  const visionThresholdVal = useLabStore((s) => s.visionThresholdVal);
  const visionHsvParams = useLabStore((s) => s.visionHsvParams);
  const visionDetectedComponents = useLabStore((s) => s.visionDetectedComponents);
  const visionLocalization = useLabStore((s) => s.visionLocalization);
  const visionDepthNoiseStdM = useLabStore((s) => s.visionDepthNoiseStdM);
  const visionTrackEntry = useLabStore((s) => s.visionTrackEntry);

  const requestLiveCameraCapture = useLabStore((s) => s.requestLiveCameraCapture);
  const setVisionParams = useLabStore((s) => s.setVisionParams);
  const processVisionFrame = useLabStore((s) => s.processVisionFrame);

  const origCanvasRef = useRef<HTMLCanvasElement | null>(null);
  const procCanvasRef = useRef<HTMLCanvasElement | null>(null);
  const maskCanvasRef = useRef<HTMLCanvasElement | null>(null);

  useEffect(() => {
    if (!visionCapturedRgba) return;
    drawImageBufferToCanvas(origCanvasRef.current, visionCapturedRgba);
    const gray = toGrayscale(visionCapturedRgba);
    let proc = visionCapturedRgba;
    if (visionFilterOp === 'grayscale') proc = grayToRgba(gray);
    else if (visionFilterOp === 'blur') proc = grayToRgba(gaussianBlurGray(gray));
    else if (visionFilterOp === 'median') proc = grayToRgba(medianFilterGray(gray));
    else if (visionFilterOp === 'threshold') proc = grayToRgba(binaryThresholdGray(gray, visionThresholdVal));
    else if (visionFilterOp === 'adaptive') proc = grayToRgba(adaptiveThresholdGray(gray, 4, 8));
    else if (visionFilterOp === 'sobel') proc = grayToRgba(sobelEdgesGray(gray).magnitude);
    else if (visionFilterOp === 'canny') proc = grayToRgba(cannyStyleEdges(gray, 22, 58));
    drawImageBufferToCanvas(procCanvasRef.current, proc);

    const hsvMask = segmentHsvColor(visionCapturedRgba, visionHsvParams);
    drawMaskToCanvas(maskCanvasRef.current, hsvMask, [244, 63, 94]);
  }, [visionCapturedRgba, visionFilterOp, visionThresholdVal, visionHsvParams]);

  return (
    <div className="space-y-3">
      <EquationBlock
        compact
        variant="equation"
        title="3D Back-Projection from Depth & HSV Mask"
        math={String.raw`\mathbf{p}_C = Z_c \begin{bmatrix}(u - c_x)/f_x \\ (v - c_y)/f_y \\ 1\end{bmatrix}, \qquad \mathbf{p}_W = T_W^C\,\mathbf{p}_C`}
        explanation="Uses classical RGB→HSV thresholding & 8-connected geometry (circularity, extent) — not neural-network detection."
      />

      {/* Side-by-Side Image Canvases */}
      <div className="p-2 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2 text-[9.5px]">
        <div className="flex items-center justify-between">
          <span className="font-semibold text-slate-200 flex items-center gap-1">
            <Eye className="w-3.5 h-3.5 text-[#B2C1C5]" />
            Original / Filtered / HSV Mask
          </span>
          <button
            type="button"
            onClick={() => requestLiveCameraCapture()}
            className="px-2 py-0.5 bg-[#71899B] hover:bg-[#B2C1C5] text-slate-950 font-semibold rounded cursor-pointer"
          >
            Process Frame
          </button>
        </div>

        <div className="grid grid-cols-3 gap-1">
          <div>
            <span className="text-[8.5px] text-slate-400 block mb-0.5">Original</span>
            <canvas ref={origCanvasRef} className="w-full h-[68px] rounded border border-slate-800 bg-[#141E2B]" />
          </div>
          <div>
            <span className="text-[8.5px] text-slate-400 block mb-0.5 capitalize">{visionFilterOp}</span>
            <canvas ref={procCanvasRef} className="w-full h-[68px] rounded border border-slate-800 bg-[#141E2B]" />
          </div>
          <div>
            <span className="text-[8.5px] text-slate-400 block mb-0.5">HSV Mask</span>
            <canvas ref={maskCanvasRef} className="w-full h-[68px] rounded border border-slate-800 bg-[#141E2B]" />
          </div>
        </div>

        {/* Filter Controls */}
        <div className="grid grid-cols-2 gap-1.5">
          <label>
            <span className="text-slate-400 block">Image Filter</span>
            <select
              value={visionFilterOp}
              onChange={(e) => setVisionParams({ filterOp: e.target.value as typeof visionFilterOp })}
              className="w-full px-1 py-0.5 bg-[#26394D] border border-slate-700 rounded text-slate-200"
            >
              <option value="sobel">Sobel Magnitude</option>
              <option value="canny">Canny-Style Edges</option>
              <option value="grayscale">Grayscale</option>
              <option value="blur">Gaussian 3×3</option>
              <option value="median">Median 3×3</option>
              <option value="threshold">Binary Threshold</option>
              <option value="adaptive">Adaptive Mean</option>
            </select>
          </label>
          <label>
            <span className="text-slate-400 block">Target Color Preset</span>
            <select
              onChange={(e) => {
                const v = e.target.value;
                if (v === 'red') setVisionParams({ hsvParams: { hueMinDeg: 340, hueMaxDeg: 20, satMin: 0.45, valMin: 0.35 } });
                else if (v === 'cyan') setVisionParams({ hsvParams: { hueMinDeg: 170, hueMaxDeg: 210, satMin: 0.45, valMin: 0.35 } });
                else if (v === 'amber') setVisionParams({ hsvParams: { hueMinDeg: 25, hueMaxDeg: 55, satMin: 0.5, valMin: 0.4 } });
              }}
              className="w-full px-1 py-0.5 bg-[#26394D] border border-slate-700 rounded text-slate-200"
            >
              <option value="red">Red Block (340°–20°)</option>
              <option value="cyan">Cyan Module (170°–210°)</option>
              <option value="amber">Amber Block (25°–55°)</option>
            </select>
          </label>
        </div>

        <div className="grid grid-cols-2 gap-1.5">
          <label>
            <span className="text-slate-400 block">Hue Min/Max (°)</span>
            <div className="flex gap-1 font-mono">
              <input
                type="number"
                min={0}
                max={360}
                value={visionHsvParams.hueMinDeg}
                onChange={(e) => setVisionParams({ hsvParams: { ...visionHsvParams, hueMinDeg: Number(e.target.value) } })}
                className="w-1/2 px-1 py-0.5 bg-[#26394D] border border-slate-700 rounded text-slate-100"
              />
              <input
                type="number"
                min={0}
                max={360}
                value={visionHsvParams.hueMaxDeg}
                onChange={(e) => setVisionParams({ hsvParams: { ...visionHsvParams, hueMaxDeg: Number(e.target.value) } })}
                className="w-1/2 px-1 py-0.5 bg-[#26394D] border border-slate-700 rounded text-slate-100"
              />
            </div>
          </label>
          <label>
            <span className="text-slate-400 block">Depth Noise σ (mm)</span>
            <input
              type="number"
              min={0}
              max={100}
              step={5}
              value={Math.round(visionDepthNoiseStdM * 1000)}
              onChange={(e) => {
                setVisionParams({ depthNoiseStdM: Math.max(0, Number(e.target.value)) / 1000 });
                processVisionFrame();
              }}
              className="w-full px-1 py-0.5 bg-[#26394D] border border-slate-700 rounded font-mono text-slate-100"
            />
          </label>
        </div>
      </div>

      {/* Detected Components & 3D Localization */}
      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-1.5 text-[10px]">
        <div className="flex items-center justify-between font-semibold text-slate-200">
          <span className="flex items-center gap-1">
            <Crosshair className="w-3.5 h-3.5 text-amber-400" />
            Detections &amp; 3D Pose ({visionDetectedComponents.length})
          </span>
          {visionTrackEntry && (
            <span className="font-mono text-[9px] px-1.5 py-0.5 rounded bg-[#26394D] border border-slate-700 text-[#E8E9E2]">
              {visionTrackEntry.trackId} ({visionTrackEntry.status})
            </span>
          )}
        </div>

        {visionLocalization && visionLocalization.valid ? (
          <div className="space-y-1 font-mono text-[9.5px] p-2 rounded bg-[#26394D] border border-slate-800">
            <div className="flex justify-between">
              <span className="text-slate-400">Shape / Area:</span>
              <span className="text-emerald-300">{visionLocalization.shapeClass} ({visionLocalization.areaPx} px)</span>
            </div>
            <div className="flex justify-between">
              <span className="text-slate-400">Centroid (u, v):</span>
              <span className="text-[#E8E9E2]">
                ({fmt(visionLocalization.noisyPixelCentroid[0], 1)}, {fmt(visionLocalization.noisyPixelCentroid[1], 1)}) px
              </span>
            </div>
            <div className="flex justify-between">
              <span className="text-slate-400">World Est p_W:</span>
              <span className="text-slate-100">
                [{visionLocalization.worldPosition.map((v) => fmt(v, 3)).join(', ')}] m
              </span>
            </div>
            {visionLocalization.positionErrorM !== undefined && (
              <div className="flex justify-between">
                <span className="text-slate-400">3D Localization Err:</span>
                <span className="text-amber-300">{fmt(visionLocalization.positionErrorM * 1000, 1)} mm</span>
              </div>
            )}
          </div>
        ) : (
          <p className="text-amber-300/90 text-[9.5px]">
            {visionLocalization?.reason ?? 'Click Capture / Process Frame to detect segmented components.'}
          </p>
        )}
      </div>
    </div>
  );
}

export function VisualServoPanel() {
  const servoMode = useLabStore((s) => s.servoMode);
  const servoLambda = useLabStore((s) => s.servoLambda);
  const servoResult = useLabStore((s) => s.servoResult);
  const servoPlaying = useLabStore((s) => s.servoPlaying);
  const servoPlayIdx = useLabStore((s) => s.servoPlayIdx);

  const setServoConfig = useLabStore((s) => s.setServoConfig);
  const runVisualServoAction = useLabStore((s) => s.runVisualServoAction);
  const setServoPlaying = useLabStore((s) => s.setServoPlaying);
  const stepServoIndex = useLabStore((s) => s.stepServoIndex);

  const activeSample = servoResult?.samples[servoPlayIdx] ?? null;

  return (
    <div className="space-y-3">
      <EquationBlock
        compact
        variant="governing"
        title="Closed-Loop Visual Servoing"
        math={
          servoMode === 'IBVS'
            ? String.raw`\mathbf{v}_c = -\lambda\,L_s^{+}(\mathbf{s}, Z)\big(\mathbf{s} - \mathbf{s}^*\big), \qquad \dot{q} = J^{+}\,R_0^C\,\mathbf{v}_c`
            : String.raw`\mathbf{v}_c = -\lambda\,(\mathbf{p}_c - \mathbf{p}_c^*), \qquad \dot{q} = J^{+}\,R_0^C\,\mathbf{v}_c`
        }
        notation={[
          { symbol: String.raw`L_s`, meaning: '2k×6 point image interaction matrix at depth Z', unit: 'm⁻¹' },
          { symbol: String.raw`\lambda`, meaning: 'Proportional exponential decay gain', unit: 's⁻¹' },
        ]}
      />

      <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2 text-[10px]">
        <div className="flex items-center justify-between">
          <span className="font-semibold text-slate-200 flex items-center gap-1">
            <Sliders className="w-3.5 h-3.5 text-[#B2C1C5]" />
            PUMA 560 Visual Servo Controller
          </span>
          <div className="flex gap-1">
            {(['IBVS', 'PBVS'] as const).map((m) => (
              <button
                key={m}
                type="button"
                onClick={() => setServoConfig({ mode: m })}
                className={`px-2 py-0.5 rounded border text-[9.5px] cursor-pointer ${
                  servoMode === m
                    ? 'bg-[#71899B]/30 text-[#E8E9E2] border-[#71899B]'
                    : 'bg-[#26394D] text-slate-400 border-slate-800'
                }`}
              >
                {m}
              </button>
            ))}
          </div>
        </div>

        <label className="block">
          <div className="flex justify-between">
            <span className="text-slate-400">Control Gain λ</span>
            <span className="font-mono text-amber-300">{fmt(servoLambda, 2)} s⁻¹</span>
          </div>
          <input
            type="range"
            min={0.2}
            max={2.6}
            step={0.1}
            value={servoLambda}
            onChange={(e) => setServoConfig({ lambda: Number(e.target.value) })}
            className="eng-slider eng-slider-amber"
          />
        </label>

        <button
          type="button"
          onClick={() => runVisualServoAction()}
          className="w-full py-1.5 px-3 rounded bg-[#71899B] hover:bg-[#B2C1C5] text-slate-950 font-semibold text-xs cursor-pointer"
        >
          Run {servoMode} Convergence Loop
        </button>
      </div>

      {servoResult && (
        <div className="p-2.5 rounded-md bg-[#141E2B] border border-slate-800/85 space-y-2 text-[10px]">
          <div className="flex items-center justify-between">
            <span className="flex items-center gap-1 font-semibold text-emerald-300">
              <CheckCircle2 className="w-3.5 h-3.5" />
              {servoResult.status.toUpperCase()} ({servoResult.samples.length} steps)
            </span>
            <span className="font-mono text-[#E8E9E2]">{fmt(servoResult.finalFeatureErrorPx, 2)} px</span>
          </div>

          {/* Image Feature Plane Preview + Error Curve */}
          <div className="grid grid-cols-2 gap-2">
            {activeSample && (
              <svg viewBox="0 0 160 120" className="w-full h-24 rounded bg-[#141E2B] border border-slate-800">
                {activeSample.desiredPixels.map((pt, i) => (
                  <circle key={`d-${i}`} cx={pt[0]} cy={pt[1]} r={3} fill="none" stroke="#10B981" strokeWidth={1.2} />
                ))}
                {activeSample.currentPixels.map((pt, i) => (
                  <circle key={`c-${i}`} cx={pt[0]} cy={pt[1]} r={2.5} fill="#F59E0B" />
                ))}
              </svg>
            )}
            <svg viewBox="0 0 140 90" className="w-full h-24 rounded bg-[#141E2B] border border-slate-800">
              <polyline
                fill="none"
                stroke="#22D3EE"
                strokeWidth={1.6}
                points={servoResult.samples
                  .map((s, idx) => {
                    const maxE = Math.max(1, servoResult.samples[0]?.featureErrorPx ?? 1);
                    const x = (idx / Math.max(1, servoResult.samples.length - 1)) * 136 + 2;
                    const y = 84 - Math.min(1, s.featureErrorPx / maxE) * 76;
                    return `${x.toFixed(1)},${y.toFixed(1)}`;
                  })
                  .join(' ')}
              />
            </svg>
          </div>

          <div className="flex items-center gap-2">
            <button
              type="button"
              onClick={() => setServoPlaying(!servoPlaying)}
              className="flex items-center gap-1 px-2.5 py-1 bg-amber-400 hover:bg-amber-300 text-slate-950 font-semibold rounded cursor-pointer"
            >
              {servoPlaying ? <Pause className="w-3 h-3" /> : <Play className="w-3 h-3" />}
              <span>{servoPlaying ? 'Pause' : 'Replay Arm'}</span>
            </button>
            <input
              type="range"
              min={0}
              max={Math.max(0, servoResult.samples.length - 1)}
              step={1}
              value={servoPlayIdx}
              onChange={(e) => stepServoIndex(Number(e.target.value))}
              className="eng-slider flex-1"
            />
          </div>
        </div>
      )}
    </div>
  );
}
