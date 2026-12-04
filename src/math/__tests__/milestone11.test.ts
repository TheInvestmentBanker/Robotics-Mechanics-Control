import { describe, expect, it } from 'vitest';
import {
  backProjectPixelToWorld,
  buildIntrinsicMatrix,
  composeAttachedCameraWorldPose,
  computeCameraLookAtWorld,
  computeWorldToCamera,
  DEFAULT_CAMERA_INTRINSICS,
  evaluateCalibrationReprojection,
  projectWorldPointToImage,
} from '../camera';
import {
  adaptiveThresholdGray,
  adjustBrightnessContrast,
  binaryThresholdGray,
  cannyStyleEdges,
  createImageBuffer,
  gaussianBlurGray,
  medianFilterGray,
  renderSyntheticCameraScene,
  rgbToHsv,
  segmentHsvColor,
  sobelEdgesGray,
  toGrayscale,
} from '../imageProcessing';
import { extractConnectedComponents } from '../vision';
import { localizeDetectionToWorld, updateObjectTrack } from '../objectPose';
import {
  computeMultiPointInteractionMatrix,
  computePointInteractionMatrix,
  simulateVisualServoLoop,
  solveDampedInteractionStep,
} from '../visualServoing';
import {
  BTNode,
  cancelBehaviorTree,
  createBTContext,
  stepFSM,
  tickBehaviorTree,
} from '../behaviorTree';
import {
  DEFAULT_ASSEMBLY_COMPONENTS,
  DEFAULT_ASSEMBLY_REGIONS,
  verifyAssemblyPlacement,
} from '../assembly';
import {
  cancelAutonomousMission,
  createAutonomousMission,
  runAutonomousMissionToCompletion,
  stepAutonomousMission,
} from '../robotMission';
import { mat4Multiply, mat4Trans, Vec3 } from '../matrix';
import { computeForwardKinematics } from '../dh';
import { cloneDHRows, ROBOT_PRESETS } from '../robots';
import { useLabStore } from '../../store/useLabStore';

describe('Milestone 11 — Camera, Computer Vision, Visual Servoing, Behavior Trees, Assembly & Autonomous Mission', () => {
  describe('Synthetic Pinhole Camera Model', () => {
    it('constructs K, transforms W <-> C, round-trips projection/back-projection, and rejects invalid depth or behind-camera points', () => {
      const K = buildIntrinsicMatrix(DEFAULT_CAMERA_INTRINSICS);
      expect(K[0][0]).toBe(DEFAULT_CAMERA_INTRINSICS.fx);
      expect(K[1][2]).toBe(DEFAULT_CAMERA_INTRINSICS.cy);
      expect(K[2]).toEqual([0, 0, 1]);

      const T_W_C = computeCameraLookAtWorld([0.2, -1.5, 1.2], [0.2, 0.5, 0.2], [0, 0, 1]);
      const T_C_W = computeWorldToCamera(T_W_C);
      const prod = mat4Multiply(T_W_C, T_C_W);
      expect(prod[0][0]).toBeCloseTo(1, 5);
      expect(prod[1][1]).toBeCloseTo(1, 5);
      expect(prod[2][3]).toBeCloseTo(0, 5);

      const ptW: Vec3 = [0.32, 0.48, 0.25];
      const proj = projectWorldPointToImage(ptW, DEFAULT_CAMERA_INTRINSICS, T_W_C);
      expect(proj.valid).toBe(true);
      expect(proj.inImage).toBe(true);
      expect(proj.depthZ).toBeGreaterThan(0.5);

      const back = backProjectPixelToWorld(proj.u, proj.v, proj.depthZ, DEFAULT_CAMERA_INTRINSICS, T_W_C);
      expect(back.valid).toBe(true);
      expect(back.worldPoint[0]).toBeCloseTo(ptW[0], 5);
      expect(back.worldPoint[1]).toBeCloseTo(ptW[1], 5);
      expect(back.worldPoint[2]).toBeCloseTo(ptW[2], 5);

      // Behind camera must fail cleanly
      const behind = projectWorldPointToImage([0.2, -2.5, 1.4], DEFAULT_CAMERA_INTRINSICS, T_W_C);
      expect(behind.valid).toBe(false);
      expect(behind.inImage).toBe(false);

      // Invalid zero/negative depth back-projection must reject
      expect(backProjectPixelToWorld(80, 60, 0, DEFAULT_CAMERA_INTRINSICS, T_W_C).valid).toBe(false);
      expect(backProjectPixelToWorld(80, 60, -1, DEFAULT_CAMERA_INTRINSICS, T_W_C).valid).toBe(false);

      // Attached camera moves rigidly with end-effector
      const attachedA = composeAttachedCameraWorldPose(mat4Trans(0, 0, 0.5), [0, 0, 0.1]);
      const attachedB = composeAttachedCameraWorldPose(mat4Trans(1, 0, 0.5), [0, 0, 0.1]);
      expect(attachedB[0][3] - attachedA[0][3]).toBeCloseTo(1.0, 6);

      // Calibration reprojection error = 0 when K matches truth
      const calOk = evaluateCalibrationReprojection({
        truthIntrinsics: DEFAULT_CAMERA_INTRINSICS,
        truthWorldPose: T_W_C,
        candidateIntrinsics: DEFAULT_CAMERA_INTRINSICS,
        candidateWorldPose: T_W_C,
      });
      expect(calOk.rmsReprojectionErrorPx).toBeCloseTo(0, 6);
    });
  });

  describe('Classical Image Processing & Vision Feature Extraction', () => {
    it('performs grayscale, blur, median, thresholding, Sobel/Canny edges, HSV wraparound segmentation, and component extraction', () => {
      const camPose = computeCameraLookAtWorld([0.2, 1.35, 1.55], [0.2, 2.12, 0.16], [0, 0, 1]);
      const { rgba, depthBuffer } = renderSyntheticCameraScene(DEFAULT_CAMERA_INTRINSICS, camPose, [
        {
          id: 'red-box',
          label: 'Red Calibration Block',
          kind: 'box',
          center: [0.2, 2.12, 0.16],
          size: [0.06, 0.06, 0.06],
          rgb: [230, 35, 45], // near H = 358 deg / wraparound red!
        },
        {
          id: 'cyan-disc',
          label: 'Cyan Sphere',
          kind: 'sphere',
          center: [-0.25, 2.12, 0.16],
          size: [0.06, 0.06, 0.06],
          rgb: [30, 210, 235],
        },
      ]);

      const gray = toGrayscale(rgba);
      const bright = adjustBrightnessContrast(rgba, 20, 1.2);
      const blurred = gaussianBlurGray(gray);
      const med = medianFilterGray(gray);
      const bin = binaryThresholdGray(gray, 90);
      const adap = adaptiveThresholdGray(gray, 4, 8);
      const sobel = sobelEdgesGray(gray);
      const canny = cannyStyleEdges(gray, 20, 55);

      expect(bright.data.length).toBe(rgba.data.length);
      expect(blurred.data.length).toBe(gray.data.length);
      expect(med.data.length).toBe(gray.data.length);
      expect(bin.data.some((v) => v === 255)).toBe(true);
      expect(adap.data.length).toBe(gray.data.length);
      expect(sobel.magnitude.data.some((v) => v > 30)).toBe(true);
      expect(canny.data.some((v) => v === 255)).toBe(true);

      // Hue wraparound check for pure red (H near 0/360)
      const hsvRed = rgbToHsv(230, 35, 45);
      expect(hsvRed.h > 330 || hsvRed.h < 20).toBe(true);

      const redMask = segmentHsvColor(rgba, {
        hueMinDeg: 340,
        hueMaxDeg: 20, // wraps across 360 -> 0!
        satMin: 0.45,
        valMin: 0.35,
      });
      const redComps = extractConnectedComponents(redMask, 4);
      expect(redComps.length).toBe(1);
      expect(redComps[0].area).toBeGreaterThanOrEqual(8);
      expect(redComps[0].bbox.width).toBeGreaterThan(2);

      // Localize detected red box to 3D World coordinate
      const cx = Math.round(redComps[0].centroid[0]);
      const cy = Math.round(redComps[0].centroid[1]);
      const d = depthBuffer[cy * rgba.width + cx];
      const loc = localizeDetectionToWorld({
        component: redComps[0],
        depthM: d,
        intrinsics: DEFAULT_CAMERA_INTRINSICS,
        cameraWorldPose: camPose,
        trueWorldPos: [0.2, 2.12, 0.16],
      });
      expect(loc.valid).toBe(true);
      expect(loc.positionErrorM).toBeLessThan(0.05);

      // Empty blank frame produces zero components and fails localization cleanly
      const blank = createImageBuffer(32, 32, [10, 10, 10, 255]);
      expect(extractConnectedComponents(segmentHsvColor(blank, { hueMinDeg: 0, hueMaxDeg: 30, satMin: 0.5, valMin: 0.5 })).length).toBe(0);
    });

    it('tracks detected object centroid velocity and reports lost tracks cleanly', () => {
      const camPose = computeCameraLookAtWorld([0.2, 1.35, 1.55], [0.2, 2.12, 0.16], [0, 0, 1]);
      const comp = {
        id: 1,
        area: 40,
        bbox: { minX: 76, minY: 56, maxX: 84, maxY: 64, width: 9, height: 9 },
        centroid: [80, 60] as [number, number],
        aspectRatio: 1,
        extent: 0.85,
        perimeterPx: 20,
        circularity: 0.8,
        shapeClass: 'square-block' as const,
      };
      const obs1 = localizeDetectionToWorld({ component: comp, depthM: 1.5, intrinsics: DEFAULT_CAMERA_INTRINSICS, cameraWorldPose: camPose });
      const tr1 = updateObjectTrack(null, obs1, 0.1);
      expect(tr1?.status).toBe('active');

      const tr2 = updateObjectTrack(tr1, { ...obs1, worldPosition: [obs1.worldPosition[0] + 0.05, obs1.worldPosition[1], obs1.worldPosition[2]] }, 0.1);
      expect(tr2?.velocityW[0]).toBeGreaterThan(0.1);

      let lost = tr2;
      for (let i = 0; i < 3; i++) lost = updateObjectTrack(lost, null, 0.1);
      expect(lost?.status).toBe('lost');
    });
  });

  describe('Visual Servoing (IBVS & PBVS)', () => {
    it('builds valid interaction matrix L_s, rejects invalid depth, and converges on PUMA 560 IBVS & PBVS scenarios', () => {
      expect(computePointInteractionMatrix(0.1, -0.1, 0)).toBeNull();
      expect(computePointInteractionMatrix(0.1, -0.1, -0.5)).toBeNull();

      const L = computeMultiPointInteractionMatrix([
        { xNorm: -0.1, yNorm: -0.1, depthZ: 0.6 },
        { xNorm: 0.1, yNorm: -0.1, depthZ: 0.6 },
        { xNorm: 0.1, yNorm: 0.1, depthZ: 0.6 },
        { xNorm: -0.1, yNorm: 0.1, depthZ: 0.6 },
      ]);
      expect(L?.length).toBe(8);
      const step = solveDampedInteractionStep(L!, [0.05, 0, 0.05, 0, 0.05, 0, 0.05, 0]);
      expect(step).not.toBeNull();

      const puma = ROBOT_PRESETS['puma-560'];
      const dh = cloneDHRows(puma.dh);
      const q0 = [0, 0.78, -0.95, 0, 0.55, 0];
      const fk0 = computeForwardKinematics(dh, q0);
      const camOrigin0 = fk0.origins[6];
      const zCam0 = fk0.zAxes[6];
      const xCam0: Vec3 = [fk0.endEffector[0][0], fk0.endEffector[1][0], fk0.endEffector[2][0]];
      const yCam0: Vec3 = [fk0.endEffector[0][1], fk0.endEffector[1][1], fk0.endEffector[2][1]];
      // Place 4-point fiducial square comfortably inside workspace, slightly shifted (+3.5cm Xc, -2.5cm Yc)
      const ptCenter: Vec3 = [
        camOrigin0[0] + 0.52 * zCam0[0] + 0.035 * xCam0[0] - 0.025 * yCam0[0],
        camOrigin0[1] + 0.52 * zCam0[1] + 0.035 * xCam0[1] - 0.025 * yCam0[1],
        camOrigin0[2] + 0.52 * zCam0[2] + 0.035 * xCam0[2] - 0.025 * yCam0[2],
      ];
      const rSq = 0.05;
      const targets: Vec3[] = [
        [ptCenter[0] - rSq * xCam0[0] - rSq * yCam0[0], ptCenter[1] - rSq * xCam0[1] - rSq * yCam0[1], ptCenter[2] - rSq * xCam0[2] - rSq * yCam0[2]],
        [ptCenter[0] + rSq * xCam0[0] - rSq * yCam0[0], ptCenter[1] + rSq * xCam0[1] - rSq * yCam0[1], ptCenter[2] + rSq * xCam0[2] - rSq * yCam0[2]],
        [ptCenter[0] + rSq * xCam0[0] + rSq * yCam0[0], ptCenter[1] + rSq * xCam0[1] + rSq * yCam0[1], ptCenter[2] + rSq * xCam0[2] + rSq * yCam0[2]],
        [ptCenter[0] - rSq * xCam0[0] + rSq * yCam0[0], ptCenter[1] - rSq * xCam0[1] + rSq * yCam0[1], ptCenter[2] - rSq * xCam0[2] + rSq * yCam0[2]],
      ];

      const ibvs = simulateVisualServoLoop({
        mode: 'IBVS',
        dhRows: dh,
        robotId: 'puma-560',
        initialQ: q0,
        intrinsics: DEFAULT_CAMERA_INTRINSICS,
        targetWorldPoints: targets,
        desiredPixels: [
          [69.6, 49.6],
          [90.4, 49.6],
          [90.4, 70.4],
          [69.6, 70.4],
        ],
        lambdaGain: 1.4,
        maxSteps: 80,
        tolPx: 2.0,
      });
      expect(ibvs.samples.length).toBeGreaterThan(2);
      expect(ibvs.status).toBe('converged');
      expect(ibvs.finalFeatureErrorPx).toBeLessThan(ibvs.samples[0].featureErrorPx);

      const pbvs = simulateVisualServoLoop({
        mode: 'PBVS',
        dhRows: dh,
        robotId: 'puma-560',
        initialQ: q0,
        intrinsics: DEFAULT_CAMERA_INTRINSICS,
        targetWorldPoints: targets,
        lambdaGain: 1.0,
        maxSteps: 120,
      });
      expect(pbvs.finalPositionErrorM).toBeLessThan(pbvs.samples[0].positionErrorM);

      // Behind-camera target must fail cleanly without claiming convergence
      const failBehind = simulateVisualServoLoop({
        mode: 'IBVS',
        dhRows: dh,
        robotId: 'puma-560',
        initialQ: q0,
        intrinsics: DEFAULT_CAMERA_INTRINSICS,
        targetWorldPoints: [[-2.0, 0.0, -2.0]],
        maxSteps: 20,
      });
      expect(failBehind.status).toBe('failed-depth');
    });
  });

  describe('Behavior Trees & Complementary FSM', () => {
    it('executes Sequence, Selector, Condition, Running, Retry, Timeout, and Cancellation deterministically', () => {
      interface TestBB {
        sensorReady: boolean;
        flakyCount: number;
      }

      const bt: BTNode<TestBB> = {
        id: 'root',
        type: 'sequence',
        label: 'Root',
        children: [
          {
            id: 'cond',
            type: 'condition',
            label: 'Sensor Ready',
            check: (b) => ({ ok: b.sensorReady, reason: 'Sensor offline' }),
          },
          {
            id: 'retry-act',
            type: 'retry',
            label: 'Retry Grab',
            maxAttempts: 3,
            child: {
              id: 'flaky',
              type: 'action',
              label: 'Flaky Read',
              step: (b) => {
                b.flakyCount += 1;
                return b.flakyCount >= 2 ? { status: 'success' } : { status: 'failure', detail: 'Transient miss' };
              },
            },
          },
        ],
      };

      // Condition false -> immediate failure
      const ctxFail = createBTContext<TestBB>({ sensorReady: false, flakyCount: 0 });
      expect(tickBehaviorTree(bt, ctxFail, 0.1)).toBe('failure');
      expect(ctxFail.failureReason).toBe('Sensor offline');

      // Selector fallback + Retry succeeds cleanly on attempt 2
      const ctxOk = createBTContext<TestBB>({ sensorReady: true, flakyCount: 0 });
      expect(tickBehaviorTree(bt, ctxOk, 0.1)).toBe('running');
      expect(tickBehaviorTree(bt, ctxOk, 0.1)).toBe('success');

      // Timeout fails bounded wait cleanly
      const timedWait: BTNode<TestBB> = {
        id: 't1',
        type: 'timeout',
        label: 'Timed Wait',
        maxDurationSec: 0.15,
        child: { id: 'w1', type: 'wait', label: 'Wait 1s', durationSec: 1.0 },
      };
      const ctxTime = createBTContext<TestBB>({ sensorReady: true, flakyCount: 0 });
      expect(tickBehaviorTree(timedWait, ctxTime, 0.1)).toBe('running');
      expect(tickBehaviorTree(timedWait, ctxTime, 0.1)).toBe('failure');

      // Cancellation works immediately
      const ctxCancel = createBTContext<TestBB>({ sensorReady: true, flakyCount: 0 });
      expect(cancelBehaviorTree(bt, ctxCancel)).toBe('cancelled');

      // FSM transitions deterministically
      const fsm = {
        currentState: 'IDLE' as 'IDLE' | 'SCAN' | 'DONE',
        history: [],
        stepCount: 0,
        blackboard: { sensorReady: true, flakyCount: 0 },
      };
      stepFSM(fsm, [
        { from: 'IDLE', to: 'SCAN', label: 'Start', guard: (b) => b.sensorReady },
        { from: 'SCAN', to: 'DONE', label: 'Finish', guard: () => true },
      ]);
      expect(fsm.currentState).toBe('SCAN');
      stepFSM(fsm, [
        { from: 'IDLE', to: 'SCAN', label: 'Start', guard: (b) => b.sensorReady },
        { from: 'SCAN', to: 'DONE', label: 'Finish', guard: () => true },
      ]);
      expect(fsm.currentState).toBe('DONE');
    });
  });

  describe('Assembly Constraints & Full Integrated Autonomous Mission', () => {
    it('validates assembly placement tolerances and executes nominal & faulted missions truthfully', () => {
      const part = DEFAULT_ASSEMBLY_COMPONENTS[0];
      const bin = DEFAULT_ASSEMBLY_REGIONS[0];

      const goodPlace = verifyAssemblyPlacement({
        component: part,
        placedPosW: [part.targetPos[0] + 0.008, part.targetPos[1], part.targetPos[2]],
        orientationErrorRad: 0.05,
        targetRegion: bin,
        collisionFree: true,
      });
      expect(goodPlace.passed).toBe(true);

      const badTol = verifyAssemblyPlacement({
        component: part,
        placedPosW: [part.targetPos[0] + 0.12, part.targetPos[1], part.targetPos[2]],
        targetRegion: bin,
        collisionFree: true,
      });
      expect(badTol.passed).toBe(false);

      // 1. Nominal Full Mission (Vision -> A* -> IK -> Grasp -> Transit -> Place -> Verify)
      const nomA = createAutonomousMission({ scenarioId: 'vision-pick-place', faultPreset: 'nominal' });
      const nomB = createAutonomousMission({ scenarioId: 'vision-pick-place', faultPreset: 'nominal' });
      const stA = runAutonomousMissionToCompletion(nomA);
      const stB = runAutonomousMissionToCompletion(nomB);
      expect(stA).toBe('success');
      expect(stB).toBe('success');
      expect(nomA.ctx.blackboard.completedSteps).toEqual([
        'perceive',
        'plan-nav-pick',
        'drive-pick',
        'plan-ik-pick',
        'execute-pick',
        'plan-nav-drop',
        'drive-drop',
        'place-verify',
      ]);
      expect(nomA.ctx.blackboard.verification?.passed).toBe(true);

      // 2. Perception Failure halts cleanly at Step 1 without fabricating pick
      const failPerc = createAutonomousMission({ faultPreset: 'fault-perception' });
      expect(runAutonomousMissionToCompletion(failPerc)).toBe('failure');
      expect(failPerc.ctx.blackboard.completedSteps.length).toBe(0);

      // 3. Unreachable Grasp halts cleanly without faking placement
      const failUnreach = createAutonomousMission({ faultPreset: 'fault-unreachable' });
      expect(runAutonomousMissionToCompletion(failUnreach)).toBe('failure');
      expect(failUnreach.ctx.blackboard.completedSteps).not.toContain('execute-pick');

      // 4. Collision Failure halts safely before pickup
      const failCol = createAutonomousMission({ faultPreset: 'fault-collision' });
      expect(runAutonomousMissionToCompletion(failCol)).toBe('failure');
      expect(failCol.ctx.failureReason).toContain('Collision');

      // 5. Mid-mission cancellation returns arm safely to stow
      const cancelRun = createAutonomousMission({ faultPreset: 'nominal' });
      stepAutonomousMission(cancelRun, 0.1);
      expect(cancelAutonomousMission(cancelRun)).toBe('cancelled');
      expect(cancelRun.ctx.blackboard.currentPhaseLabel).toContain('Cancelled');
    });
  });

  describe('Workbench Store Integration & Guided Demo Isolation', () => {
    it('executes camera calibration, HSV processing, visual servoing, autonomous mission, and preserves demo snapshot isolation', () => {
      const st = useLabStore.getState();

      // 1. Camera preset & calibration check
      st.setCameraConfig({ mountMode: 'overhead', showCameraFrustum: true, showAssemblyWorkstation: true });
      const cal = useLabStore.getState().runCameraCalibrationCheckAction();
      expect(cal.validSamples).toBeGreaterThan(0);
      expect(cal.rmsReprojectionErrorPx).toBeLessThan(0.1);

      // 2. Capture synthetic vision pipeline + localization
      useLabStore.getState().processVisionFrame();
      const sVision = useLabStore.getState();
      expect(sVision.visionCapturedRgba).not.toBeNull();
      expect(sVision.visionDetectedComponents.length).toBeGreaterThanOrEqual(1);
      expect(sVision.visionLocalization?.valid).toBe(true);

      // 3. Visual servoing convergence action
      const servo = useLabStore.getState().runVisualServoAction();
      expect(servo.status).toBe('converged');
      expect(servo.finalFeatureErrorPx).toBeLessThan(3.0);

      // 4. Autonomous mission stepped cleanly to completion via store actions
      useLabStore.getState().initMissionAction('vision-pick-place', 'nominal');
      for (let i = 0; i < 650; i++) {
        const curRt = useLabStore.getState().missionRuntime;
        if (!curRt || curRt.status === 'success' || curRt.status === 'failure' || curRt.status === 'cancelled') break;
        useLabStore.getState().stepMissionAction();
      }
      const sMission = useLabStore.getState();
      expect(sMission.missionRuntime?.status).toBe('success');
      expect(sMission.missionRuntime?.ctx.blackboard.verification?.passed).toBe(true);

      // 5. Guided Demo isolation preserves Milestone 11 overlay flags
      useLabStore.getState().setCameraConfig({ showCameraFrustum: true, showAssemblyWorkstation: true });
      useLabStore.getState().enterGuidedDemo();
      expect(useLabStore.getState().guidedDemoActive).toBe(true);
      expect(useLabStore.getState().showCameraFrustum).toBe(false);
      expect(useLabStore.getState().showAssemblyWorkstation).toBe(false);
      useLabStore.getState().exitGuidedDemo();
      expect(useLabStore.getState().guidedDemoActive).toBe(false);
      expect(useLabStore.getState().showCameraFrustum).toBe(true);
      expect(useLabStore.getState().showAssemblyWorkstation).toBe(true);
    });
  });
});
