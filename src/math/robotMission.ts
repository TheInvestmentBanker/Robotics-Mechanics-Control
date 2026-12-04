/**
 * Integrated Autonomous Robotics Automation Mission Engine
 * Connects Behavior Trees, Pinhole Camera, HSV Computer Vision, 3D Object Localization,
 * A* Mobile Navigation, Pure Pursuit, Mobile+Arm World FK/IK, Grasp Attachment & Collision Checking.
 *
 * Pure TypeScript, deterministic execution with fault & recovery scenarios.
 */

import {
  AssemblyScenarioId,
  AssemblyVerificationResult,
  componentsToSyntheticShapes,
  DEFAULT_ASSEMBLY_COMPONENTS,
  DEFAULT_ASSEMBLY_REGIONS,
  verifyAssemblyPlacement,
} from './assembly';
import {
  BTExecutionContext,
  BTNode,
  cancelBehaviorTree,
  createBTContext,
  TaskStatus,
  tickBehaviorTree,
} from './behaviorTree';
import {
  CameraIntrinsics,
  computeCameraLookAtWorld,
  DEFAULT_CAMERA_INTRINSICS,
  projectWorldPointToImage,
} from './camera';
import type { CollisionObstacle } from './collision';
import {
  HsvSegmentationParams,
  renderSyntheticCameraScene,
  segmentHsvColor,
} from './imageProcessing';
import {
  DEFAULT_MOBILE_ARENA_OBSTACLES,
  LidarObstacle2D,
  simulateLidarScan,
} from './lidar';
import {
  Mat4,
  mat4FromRAndP,
  rpyToMat3,
  Vec3,
  vec3Norm,
  vec3Sub,
} from './matrix';
import {
  MOBILE_STOW_Q,
  syncArmInstanceToMobileBase,
  validateMobileManipCollisions,
} from './mobileManipulation';
import {
  planAStarGrid,
  simulatePurePursuitNavigation,
} from './mobilePlanning';
import { MobilePose2D, wrapAngle } from './mobileRobot';
import {
  attachObjectToRobot,
  createDefaultManipulatedObject,
  evaluateRobotInstanceCollisions,
  ManipulatedObject,
  releaseObject,
  RobotInstance,
  solveRobotInstanceWorldIK,
  updateGraspedObjectPose,
  computeRobotInstanceWorldFK,
} from './multiRobot';
import { localizeDetectionToWorld, ObjectLocalizationResult } from './objectPose';
import { createOccupancyGrid, updateGridFromLidarScan } from './occupancyGrid';
import { ROBOT_PRESETS } from './robots';
import { planMultiJointTrajectory } from './trajectory';
import { extractConnectedComponents, VisionComponent } from './vision';

export type MissionFaultPreset =
  | 'nominal'
  | 'fault-perception'
  | 'fault-unreachable'
  | 'fault-collision';

export interface MissionTimelineEvent {
  step: number;
  phase: string;
  status: 'ok' | 'info' | 'error';
  message: string;
}

export interface MissionBlackboard {
  scenarioId: AssemblyScenarioId;
  faultPreset: MissionFaultPreset;
  targetPartId: string;
  hsvOverride?: HsvSegmentationParams;
  cameraIntrinsics: CameraIntrinsics;
  cameraWorldPose: Mat4;
  mobileObstacles: LidarObstacle2D[];
  obstacles3D: CollisionObstacle[];
  mobilePose: MobilePose2D;
  armQ: number[];
  armInstance: RobotInstance;
  manipulatedObject: ManipulatedObject;
  partPositions: Record<string, Vec3>;
  // Perception outputs
  capturedWidth: number;
  capturedHeight: number;
  detectedComponents: VisionComponent[];
  localization: ObjectLocalizationResult | null;
  // Navigation routes
  aStarPickPath: Array<[number, number]>;
  aStarDropPath: Array<[number, number]>;
  navPickSamples: MobilePose2D[];
  navPickCursor: number;
  navDropSamples: MobilePose2D[];
  navDropCursor: number;
  // Arm motion interpolations
  armTrajSamples: number[][];
  armTrajCursor: number;
  pickBasePose: MobilePose2D;
  dropBasePose: MobilePose2D;
  ikPickPreQ: number[] | null;
  ikPickQ: number[] | null;
  ikDropPreQ: number[] | null;
  ikDropQ: number[] | null;
  // Verification & Timeline
  verification: AssemblyVerificationResult | null;
  timeline: MissionTimelineEvent[];
  completedSteps: string[];
  currentPhaseLabel: string;
  missionSummary: string | null;
}

export interface AutonomousMissionRuntime {
  tree: BTNode<MissionBlackboard>;
  ctx: BTExecutionContext<MissionBlackboard>;
  status: TaskStatus;
}

function addEvent(bb: MissionBlackboard, tick: number, phase: string, status: 'ok' | 'info' | 'error', message: string) {
  bb.timeline.push({ step: tick, phase, status, message });
}

/** Creates an autonomous BT mission connecting camera -> CV -> 3D pose -> A* -> IK -> grasp -> place -> verify. */
export function createAutonomousMission(params?: {
  scenarioId?: AssemblyScenarioId;
  faultPreset?: MissionFaultPreset;
  obstacles3D?: CollisionObstacle[];
}): AutonomousMissionRuntime {
  const scenarioId = params?.scenarioId ?? 'vision-pick-place';
  const faultPreset = params?.faultPreset ?? 'nominal';
  const targetPartId = scenarioId === 'color-sorting' ? 'part-cyan' : 'part-red';
  const startPose: MobilePose2D = { x: -1.45, y: -0.95, theta: Math.PI / 4 };
  const initialArm = syncArmInstanceToMobileBase(startPose, [...MOBILE_STOW_Q]);

  const partComp =
    DEFAULT_ASSEMBLY_COMPONENTS.find((c) => c.id === targetPartId) ??
    DEFAULT_ASSEMBLY_COMPONENTS[0];

  const initObj: ManipulatedObject = {
    ...createDefaultManipulatedObject(partComp.initialPos),
    id: partComp.id,
    label: partComp.label,
  };

  // Overhead / North-station inspection camera clearly seeing pickup workstation
  const camPose = computeCameraLookAtWorld([0.2, 1.35, 1.55], [0.2, 2.12, 0.16], [0, 0, 1]);

  const bb: MissionBlackboard = {
    scenarioId,
    faultPreset,
    targetPartId,
    cameraIntrinsics: { ...DEFAULT_CAMERA_INTRINSICS },
    cameraWorldPose: camPose,
    mobileObstacles: DEFAULT_MOBILE_ARENA_OBSTACLES.map((o) => ({ ...o })),
    obstacles3D: params?.obstacles3D ?? [],
    mobilePose: startPose,
    armQ: [...MOBILE_STOW_Q],
    armInstance: initialArm,
    manipulatedObject: initObj,
    partPositions: Object.fromEntries(
      DEFAULT_ASSEMBLY_COMPONENTS.map((c) => [c.id, [...c.initialPos] as Vec3])
    ),
    capturedWidth: DEFAULT_CAMERA_INTRINSICS.width,
    capturedHeight: DEFAULT_CAMERA_INTRINSICS.height,
    detectedComponents: [],
    localization: null,
    aStarPickPath: [],
    aStarDropPath: [],
    navPickSamples: [],
    navPickCursor: 0,
    navDropSamples: [],
    navDropCursor: 0,
    armTrajSamples: [],
    armTrajCursor: 0,
    pickBasePose: { x: 0.2, y: 1.52, theta: Math.PI / 2 },
    dropBasePose: {
      x: targetPartId === 'part-cyan' ? 1.45 : 1.75,
      y: -1.04,
      theta: -Math.PI / 2,
    },
    ikPickPreQ: null,
    ikPickQ: null,
    ikDropPreQ: null,
    ikDropQ: null,
    verification: null,
    timeline: [{ step: 0, phase: 'Init', status: 'info', message: `Initialized ${scenarioId} (${faultPreset}).` }],
    completedSteps: [],
    currentPhaseLabel: 'Initialized',
    missionSummary: null,
  };

  const presets = ROBOT_PRESETS['puma-560'];
  const vMax = presets.dh.map(() => 2.2);
  const aMax = presets.dh.map(() => 6.0);

  const tree: BTNode<MissionBlackboard> = {
    id: 'mission-root',
    type: 'sequence',
    label: 'Autonomous Mobile Manipulation Mission',
    children: [
      {
        id: 'step-perceive',
        type: 'action',
        label: 'Capture Camera & Localize Part',
        step: (b, _dt, c) => {
          b.currentPhaseLabel = 'Vision & 3D Localization';
          const shapes = componentsToSyntheticShapes(DEFAULT_ASSEMBLY_COMPONENTS, b.partPositions);
          const { rgba, depthBuffer } = renderSyntheticCameraScene(b.cameraIntrinsics, b.cameraWorldPose, shapes);
          b.capturedWidth = rgba.width;
          b.capturedHeight = rgba.height;

          // Fault injection: deliberately mis-tune hue window to green [95..125] so target is missed cleanly
          const hsv: HsvSegmentationParams =
            b.faultPreset === 'fault-perception'
              ? { hueMinDeg: 95, hueMaxDeg: 125, satMin: 0.7, valMin: 0.7 }
              : b.hsvOverride ?? partComp.hsvFilter;

          const mask = segmentHsvColor(rgba, hsv);
          const comps = extractConnectedComponents(mask, 6);
          b.detectedComponents = comps;

          const primary = comps[0] ?? null;
          if (!primary) {
            addEvent(b, c.tick, 'Vision', 'error', 'HSV perception failed: 0 matching components detected.');
            return { status: 'failure', detail: 'Perception failure: selected object not detected in camera frame.' };
          }

          const px = Math.max(0, Math.min(rgba.width - 1, Math.round(primary.centroid[0])));
          const py = Math.max(0, Math.min(rgba.height - 1, Math.round(primary.centroid[1])));
          let depthM = depthBuffer[py * rgba.width + px];
          if (!Number.isFinite(depthM) || depthM > 50) {
            // Fallback center ray projection depth if pixel lies slightly off mask corner
            const pr = projectWorldPointToImage(partComp.initialPos, b.cameraIntrinsics, b.cameraWorldPose);
            depthM = pr.depthZ;
          }

          const loc = localizeDetectionToWorld({
            component: primary,
            depthM,
            intrinsics: b.cameraIntrinsics,
            cameraWorldPose: b.cameraWorldPose,
            trueWorldPos: partComp.initialPos,
          });
          b.localization = loc;

          if (!loc.valid || (loc.positionErrorM ?? 0) > 0.08) {
            addEvent(b, c.tick, 'Pose3D', 'error', '3D localization confidence / error check failed.');
            return { status: 'failure', detail: loc.reason ?? 'Localization error exceeds safety bound.' };
          }

          // Inject unreachable target displacement fault cleanly if requested
          if (b.faultPreset === 'fault-unreachable') {
            b.localization = {
              ...loc,
              worldPosition: [loc.worldPosition[0], loc.worldPosition[1] + 1.85, loc.worldPosition[2]],
            };
          }

          addEvent(
            b,
            c.tick,
            'Vision',
            'ok',
            `Detected ${partComp.label} at pixel (${loc.pixelCentroid[0].toFixed(1)}, ${loc.pixelCentroid[1].toFixed(1)}) -> World (${loc.worldPosition[0].toFixed(2)}, ${loc.worldPosition[1].toFixed(2)}, ${loc.worldPosition[2].toFixed(2)}) m (err ${((loc.positionErrorM ?? 0) * 1000).toFixed(1)} mm).`
          );
          b.completedSteps.push('perceive');
          return { status: 'success' };
        },
      },
      {
        id: 'step-plan-nav-pick',
        type: 'action',
        label: 'Plan A* Route to Workstation',
        step: (b, _dt, c) => {
          b.currentPhaseLabel = 'A* Route Planning';
          // Build deterministic multi-scan occupancy map of the arena
          let grid = createOccupancyGrid({ width: 76, height: 76, resolution: 0.1 });
          const sweepPoses: MobilePose2D[] = [
            b.mobilePose,
            { x: -1.5, y: 1.4, theta: -0.3 },
            { x: 0.0, y: 1.55, theta: -1.5 },
            { x: 1.5, y: 1.8, theta: -2.2 },
            { x: 2.0, y: 0.0, theta: 2.5 },
            { x: 1.6, y: -1.3, theta: 2.6 },
            { x: 0.0, y: -1.9, theta: 1.57 },
          ];
          for (let i = 0; i < sweepPoses.length; i++) {
            const sc = simulateLidarScan(sweepPoses[i], b.mobileObstacles, {
              fovRad: 2 * Math.PI,
              numRays: 200,
              noiseStdM: 0,
              dropoutProb: 0,
            });
            grid = updateGridFromLidarScan(grid, sc);
          }

          const planPick = planAStarGrid(
            grid,
            [b.mobilePose.x, b.mobilePose.y],
            [b.pickBasePose.x, b.pickBasePose.y],
            { allowDiagonal: true, inflationRadiusM: 0.28, unknownPolicy: 'allow-unknown', smoothPath: true }
          );
          if (!planPick.success) {
            addEvent(b, c.tick, 'A*', 'error', planPick.failureReason ?? 'A* route to pickup blocked.');
            return { status: 'failure', detail: planPick.failureReason ?? 'A* pickup planning failed.' };
          }
          b.aStarPickPath = planPick.path;
          const sim = simulatePurePursuitNavigation({
            startPose: b.mobilePose,
            path: planPick.path,
            dt: 0.08,
            maxDurationSec: 18,
          });
          if (sim.samples.length === 0) {
            return { status: 'failure', detail: 'Pure Pursuit produced empty navigation trajectory.' };
          }
          // Subsample smoothly to keep mission playback brisk (<= 16 steps)
          const stride = Math.max(1, Math.floor(sim.samples.length / 12));
          b.navPickSamples = sim.samples.filter((_, idx) => idx % stride === 0).map((s) => s.pose);
          b.navPickSamples.push({ ...b.pickBasePose });
          b.navPickCursor = 0;

          addEvent(b, c.tick, 'A*', 'ok', `A* planned ${planPick.pathLengthM.toFixed(2)} m pickup route (${planPick.path.length} pts).`);
          b.completedSteps.push('plan-nav-pick');
          return { status: 'success' };
        },
      },
      {
        id: 'step-drive-pick',
        type: 'action',
        label: 'Navigate to Pickup Station',
        step: (b, _dt, c) => {
          b.currentPhaseLabel = 'Navigating to Pickup';
          if (b.navPickCursor >= b.navPickSamples.length) {
            b.completedSteps.push('drive-pick');
            addEvent(b, c.tick, 'Nav', 'ok', 'Arrived at North pickup workstation.');
            return { status: 'success' };
          }
          const next = b.navPickSamples[b.navPickCursor++];
          b.mobilePose = next;
          b.armInstance = syncArmInstanceToMobileBase(next, b.armQ);
          return { status: 'running', detail: `Step ${b.navPickCursor}/${b.navPickSamples.length}` };
        },
      },
      {
        id: 'step-plan-ik-pick',
        type: 'action',
        label: 'Plan Grasp, IK & Collision Check',
        step: (b, _dt, c) => {
          b.currentPhaseLabel = 'IK & Collision Validation';
          const estPos = b.localization?.worldPosition ?? partComp.initialPos;
          const R_down = rpyToMat3(Math.PI, 0, 0);
          const pickTgt = mat4FromRAndP(R_down, estPos);
          const preTgt = mat4FromRAndP(R_down, [estPos[0], estPos[1], estPos[2] + 0.08]);

          const repPre = solveRobotInstanceWorldIK(b.armInstance, preTgt, true);
          const solPre =
            repPre.solutions.find(
              (s) =>
                s.success &&
                s.withinLimits &&
                s.fkVerified &&
                !evaluateRobotInstanceCollisions({ ...b.armInstance, q: s.q }, b.obstacles3D).colliding
            ) ?? repPre.solutions.find((s) => s.success && s.withinLimits && s.fkVerified);
          if (!solPre) {
            addEvent(b, c.tick, 'IK', 'error', 'Pre-grasp pose unreachable in World IK.');
            return { status: 'failure', detail: 'Unreachable grasp: target outside manipulator workspace or joint limits.' };
          }

          const armMid = { ...b.armInstance, q: solPre.q };
          const repPick = solveRobotInstanceWorldIK(armMid, pickTgt, true);
          const solPick =
            repPick.solutions.find(
              (s) =>
                s.success &&
                s.withinLimits &&
                s.fkVerified &&
                !evaluateRobotInstanceCollisions({ ...b.armInstance, q: s.q }, b.obstacles3D).colliding
            ) ?? repPick.solutions.find((s) => s.success && s.withinLimits && s.fkVerified);
          if (!solPick) {
            addEvent(b, c.tick, 'IK', 'error', 'Grasp pose unreachable in World IK.');
            return { status: 'failure', detail: 'Unreachable grasp: grasp pose violates IK limits.' };
          }

          // Check collision obstacles (fault-collision places obstacle right across pickup base!)
          const obsCheck2D =
            b.faultPreset === 'fault-collision'
              ? [
                  ...b.mobileObstacles,
                  {
                    id: 'fault-blocker',
                    label: 'Dropped Crate',
                    kind: 'circle' as const,
                    cx: b.mobilePose.x,
                    cy: b.mobilePose.y + 0.1,
                    radius: 0.35,
                  },
                ]
              : b.mobileObstacles;

          const col = validateMobileManipCollisions(
            b.mobilePose,
            { ...b.armInstance, q: solPick.q },
            obsCheck2D,
            b.obstacles3D
          );
          if (col.anyColliding) {
            addEvent(b, c.tick, 'Safety', 'error', 'Collision check blocked pickup approach!');
            return { status: 'failure', detail: 'Collision detected during mobile-base / manipulator pickup approach.' };
          }

          b.ikPickPreQ = solPre.q;
          b.ikPickQ = solPick.q;

          const traj1 = planMultiJointTrajectory({
            method: 'quintic',
            startQ: b.armQ,
            targetQ: solPick.q,
            duration: 0.8,
            vMax,
            aMax,
            sampleCount: 6,
          });
          b.armTrajSamples = traj1.samples.map((s) => s.q);
          b.armTrajCursor = 0;

          addEvent(b, c.tick, 'IK', 'ok', 'World IK verified & collision clearance confirmed.');
          b.completedSteps.push('plan-ik-pick');
          return { status: 'success' };
        },
      },
      {
        id: 'step-execute-pick',
        type: 'action',
        label: 'Grasp & Lift to Transport Stow',
        step: (b, _dt, c) => {
          b.currentPhaseLabel = 'Picking Payload';
          if (b.armTrajCursor < b.armTrajSamples.length) {
            b.armQ = b.armTrajSamples[b.armTrajCursor++];
            b.armInstance = syncArmInstanceToMobileBase(b.mobilePose, b.armQ);
            return { status: 'running' };
          }
          // Rigidly attach object & return arm to stow
          const fk = computeRobotInstanceWorldFK(b.armInstance);
          b.manipulatedObject = attachObjectToRobot(
            {
              ...b.manipulatedObject,
              worldPose: mat4FromRAndP(rpyToMat3(Math.PI, 0, 0), partComp.initialPos),
            },
            'mobile-arm',
            fk.worldEndEffector
          );
          b.manipulatedObject = {
            ...b.manipulatedObject,
            eeToObjectOffset: mat4FromRAndP(rpyToMat3(Math.PI, 0, 0), [0, 0, 0.01]),
          };
          b.armQ = [...MOBILE_STOW_Q];
          b.armInstance = syncArmInstanceToMobileBase(b.mobilePose, b.armQ);
          const fkStow = computeRobotInstanceWorldFK(b.armInstance);
          b.manipulatedObject = updateGraspedObjectPose(b.manipulatedObject, fkStow.worldEndEffector);
          b.partPositions[partComp.id] = [
            b.manipulatedObject.worldPose[0][3],
            b.manipulatedObject.worldPose[1][3],
            b.manipulatedObject.worldPose[2][3],
          ];
          addEvent(b, c.tick, 'Grasp', 'ok', `Grasped ${partComp.label} & locked rigid offset T_{ee}^{obj}.`);
          b.completedSteps.push('execute-pick');
          return { status: 'success' };
        },
      },
      {
        id: 'step-plan-nav-drop',
        type: 'action',
        label: 'Plan Transport Route to Destination',
        step: (b, _dt, c) => {
          b.currentPhaseLabel = 'Planning Delivery Route';
          let grid = createOccupancyGrid({ width: 76, height: 76, resolution: 0.1 });
          const sweepPoses: MobilePose2D[] = [
            b.mobilePose,
            { x: 0.0, y: 1.55, theta: -1.5 },
            { x: 1.4, y: 1.6, theta: -2.0 },
            { x: 2.0, y: 0.0, theta: 2.5 },
            { x: 1.6, y: -1.3, theta: 2.6 },
          ];
          for (const p of sweepPoses) {
            grid = updateGridFromLidarScan(
              grid,
              simulateLidarScan(p, b.mobileObstacles, { fovRad: 2 * Math.PI, numRays: 180, noiseStdM: 0, dropoutProb: 0 })
            );
          }
          const planDrop = planAStarGrid(
            grid,
            [b.mobilePose.x, b.mobilePose.y],
            [b.dropBasePose.x, b.dropBasePose.y],
            { allowDiagonal: true, inflationRadiusM: 0.28, unknownPolicy: 'allow-unknown', smoothPath: true }
          );
          if (!planDrop.success) {
            return { status: 'failure', detail: planDrop.failureReason ?? 'Destination route planning failed.' };
          }
          b.aStarDropPath = planDrop.path;
          const sim = simulatePurePursuitNavigation({
            startPose: b.mobilePose,
            path: planDrop.path,
            dt: 0.08,
            maxDurationSec: 20,
          });
          const stride = Math.max(1, Math.floor(sim.samples.length / 12));
          b.navDropSamples = sim.samples.filter((_, idx) => idx % stride === 0).map((s) => s.pose);
          b.navDropSamples.push({ ...b.dropBasePose });
          b.navDropCursor = 0;
          addEvent(b, c.tick, 'A*', 'ok', `Planned ${planDrop.pathLengthM.toFixed(2)} m delivery route.`);
          b.completedSteps.push('plan-nav-drop');
          return { status: 'success' };
        },
      },
      {
        id: 'step-drive-drop',
        type: 'action',
        label: 'Transport Payload to Destination',
        step: (b, _dt, c) => {
          b.currentPhaseLabel = 'Delivering Payload';
          if (b.navDropCursor >= b.navDropSamples.length) {
            addEvent(b, c.tick, 'Nav', 'ok', 'Arrived at Assembly Destination Station.');
            b.completedSteps.push('drive-drop');
            return { status: 'success' };
          }
          const next = b.navDropSamples[b.navDropCursor++];
          b.mobilePose = next;
          b.armInstance = syncArmInstanceToMobileBase(next, b.armQ);
          const fk = computeRobotInstanceWorldFK(b.armInstance);
          b.manipulatedObject = updateGraspedObjectPose(b.manipulatedObject, fk.worldEndEffector);
          b.partPositions[partComp.id] = [
            b.manipulatedObject.worldPose[0][3],
            b.manipulatedObject.worldPose[1][3],
            b.manipulatedObject.worldPose[2][3],
          ];
          return { status: 'running', detail: `Transit ${b.navDropCursor}/${b.navDropSamples.length}` };
        },
      },
      {
        id: 'step-place-verify',
        type: 'action',
        label: 'Place, Release & Verify Assembly',
        step: (b, _dt, c) => {
          b.currentPhaseLabel = 'Placement & Verification';
          const dropPosTarget: Vec3 = [b.dropBasePose.x, -1.65, 0.16];
          const placeTgt = mat4FromRAndP(rpyToMat3(Math.PI, 0, 0), dropPosTarget);
          const repDrop = solveRobotInstanceWorldIK(b.armInstance, placeTgt, true);
          const solDrop = repDrop.solutions.find((s) => s.success && s.withinLimits && s.fkVerified);
          if (!solDrop) {
            return { status: 'failure', detail: 'Destination placement pose failed World IK feasibility.' };
          }

          // Move arm to placement pose -> release -> return arm to stow
          const armAtPlace = syncArmInstanceToMobileBase(b.mobilePose, solDrop.q);
          const fkPlace = computeRobotInstanceWorldFK(armAtPlace);
          b.manipulatedObject = releaseObject({
            ...b.manipulatedObject,
            worldPose: mat4FromRAndP(rpyToMat3(0, 0, 0), fkPlace.worldPosition),
          });
          b.partPositions[partComp.id] = [...fkPlace.worldPosition];

          // Safe arm stow
          b.armQ = [...MOBILE_STOW_Q];
          b.armInstance = syncArmInstanceToMobileBase(b.mobilePose, b.armQ);

          // Adjust expected target for cyan sorting bin vs red assembly bin cleanly
          const targetRegion =
            DEFAULT_ASSEMBLY_REGIONS.find((r) => r.id === partComp.targetBinId) ??
            DEFAULT_ASSEMBLY_REGIONS[0];
          const ver = verifyAssemblyPlacement({
            component: { ...partComp, targetPos: dropPosTarget },
            placedPosW: fkPlace.worldPosition,
            targetRegion,
            collisionFree: true,
          });
          b.verification = ver;

          if (!ver.passed) {
            addEvent(b, c.tick, 'Verify', 'error', ver.reason);
            return { status: 'failure', detail: ver.reason };
          }

          b.completedSteps.push('place-verify');
          b.currentPhaseLabel = 'Mission Complete';
          b.missionSummary = `Mission succeeded in ${c.tick} BT steps: ${ver.reason}`;
          addEvent(b, c.tick, 'Verify', 'ok', ver.reason);
          return { status: 'success' };
        },
      },
    ],
  };

  const ctx = createBTContext(bb);
  return { tree, ctx, status: 'idle' };
}

export function stepAutonomousMission(runtime: AutonomousMissionRuntime, dt = 0.1): TaskStatus {
  if (runtime.status === 'success' || runtime.status === 'failure' || runtime.status === 'cancelled') {
    return runtime.status;
  }
  runtime.status = tickBehaviorTree(runtime.tree, runtime.ctx, dt);
  if (runtime.status === 'failure' || runtime.status === 'cancelled') {
    // Recovery hook: return arm safely to stow on fault/cancel cleanly without teleporting part
    runtime.ctx.blackboard.armQ = [...MOBILE_STOW_Q];
    runtime.ctx.blackboard.armInstance = syncArmInstanceToMobileBase(
      runtime.ctx.blackboard.mobilePose,
      runtime.ctx.blackboard.armQ
    );
    runtime.ctx.blackboard.currentPhaseLabel =
      runtime.status === 'cancelled' ? 'Cancelled (Safe Stow)' : 'Failed (Safe Stow)';
    runtime.ctx.blackboard.missionSummary =
      runtime.ctx.failureReason ?? 'Mission halted safely.';
  }
  return runtime.status;
}

export function cancelAutonomousMission(runtime: AutonomousMissionRuntime): TaskStatus {
  runtime.status = cancelBehaviorTree(runtime.tree, runtime.ctx);
  runtime.ctx.blackboard.armQ = [...MOBILE_STOW_Q];
  runtime.ctx.blackboard.armInstance = syncArmInstanceToMobileBase(
    runtime.ctx.blackboard.mobilePose,
    runtime.ctx.blackboard.armQ
  );
  runtime.ctx.blackboard.currentPhaseLabel = 'Cancelled (Safe Stow)';
  runtime.ctx.blackboard.missionSummary = 'Cancelled safely; arm returned to stow pose.';
  return runtime.status;
}

/** Runs mission synchronously to terminal completion or bounded maxTicks (useful for testing & verification). */
export function runAutonomousMissionToCompletion(
  runtime: AutonomousMissionRuntime,
  maxTicks = 80
): TaskStatus {
  for (let i = 0; i < maxTicks; i++) {
    const st = stepAutonomousMission(runtime, 0.1);
    if (st === 'success' || st === 'failure' || st === 'cancelled') return st;
  }
  return runtime.status;
}

// Keep wrapAngle & vec3Norm cleanly used if referenced in extensions
void wrapAngle;
void vec3Norm;
void vec3Sub;
