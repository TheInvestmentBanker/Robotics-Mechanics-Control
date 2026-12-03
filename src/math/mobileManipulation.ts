/**
 * Mobile Manipulation Integration: Differential-Drive Base + PUMA 560 6R Manipulator
 * Pure TypeScript, zero React/Zustand/Three.js/DOM dependencies.
 *
 * Kinematic Chain:
 *   T_W^{tool}(x_b, y_b, theta_b, q_arm) = T_W^{base}(x_b, y_b, theta_b) * T_{base}^{0} * T_0^n(q_arm)
 * Reuses existing ForwardKinematicsResult, solveRobotInstanceWorldIK, object rigid attachment,
 * joint trajectory planning, and simplified geometric collision primitives.
 *
 * Educational Limitations Note:
 * - Mobile-base collisions are approximated by a 2D circular footprint; arm links use conservative
 *   DH capsule proxies. Does not model wheel slip under inertial arm reaction wrenches.
 */

import { CollisionObstacle, RobotCollisionReport } from './collision';
import type { LidarObstacle2D } from './lidar';
import {
  Mat4,
  mat4ExtractP,
  mat4FromRAndP,
  mat4Multiply,
  rpyToMat3,
  Vec3,
} from './matrix';
import {
  DEFAULT_DIFF_DRIVE_PARAMS,
  MobilePose2D,
  mobilePoseToMat4,
  wrapAngle,
} from './mobileRobot';
import {
  attachObjectToRobot,
  computeRobotInstanceWorldFK,
  createRobotInstance,
  evaluateRobotInstanceCollisions,
  ManipulatedObject,
  releaseObject,
  RobotInstance,
  solveRobotInstanceWorldIK,
  updateGraspedObjectPose,
} from './multiRobot';
import { ROBOT_PRESETS } from './robots';
import { planMultiJointTrajectory } from './trajectory';

/** Default vertical/planar mount offset from mobile base center {B} to PUMA 560 shoulder {0}. */
export const MOBILE_ARM_MOUNT_OFFSET: Vec3 = [0.04, 0.0, 0.6718];

export const MOBILE_STOW_Q = [0, 0.55, -0.85, 0, 0.55, 0];

/** Builds a RobotInstance positioned on top of the mobile base pose {B}. */
export function syncArmInstanceToMobileBase(
  mobilePose: MobilePose2D,
  armQ: number[],
  mountOffset: Vec3 = MOBILE_ARM_MOUNT_OFFSET
): RobotInstance {
  const c = Math.cos(mobilePose.theta);
  const s = Math.sin(mobilePose.theta);
  const worldArmOrigin: Vec3 = [
    mobilePose.x + c * mountOffset[0] - s * mountOffset[1],
    mobilePose.y + s * mountOffset[0] + c * mountOffset[1],
    mountOffset[2],
  ];
  const basePose = {
    position: worldArmOrigin,
    rpy: { roll: 0, pitch: 0, yaw: mobilePose.theta },
  };
  const worldBaseTransform = mat4Multiply(
    mobilePoseToMat4(mobilePose, 0),
    mat4FromRAndP(rpyToMat3(0, 0, 0), mountOffset)
  );
  return {
    ...createRobotInstance({
      id: 'mobile-arm',
      label: 'Onboard PUMA 560',
      modelId: 'puma-560',
      basePosition: worldArmOrigin,
      baseYawRad: mobilePose.theta,
      accentColor: '#22D3EE',
      qOverride: armQ,
    }),
    basePose,
    worldBaseTransform,
    q: [...armQ],
    baseHeight: mountOffset[2] - DEFAULT_DIFF_DRIVE_PARAMS.chassisHeight,
    baseRadius: 0.14,
  };
}

export interface MobileManipStage {
  index: number;
  name: string;
  phase: 'drive' | 'arm-reach' | 'grasp' | 'arm-stow' | 'place' | 'release';
  startTime: number;
  endTime: number;
  description: string;
}

export interface MobileManipScenario {
  stages: MobileManipStage[];
  totalDuration: number;
  baseSamples: MobilePose2D[];
  armSamples: number[][];
  sampleDt: number;
  objectOwnerPerSample: Array<'free' | 'mobile-arm'>;
  pickPoseWorld: Mat4;
  placePoseWorld: Mat4;
  allIKOk: boolean;
  failureReason: string | null;
  pickWaypoints: [number, number][];
  dropWaypoints: [number, number][];
  initialArmInstance: RobotInstance;
  initialObject: ManipulatedObject;
}

export interface MobileManipEvalState {
  t: number;
  stage: MobileManipStage;
  mobilePose: MobilePose2D;
  armInstance: RobotInstance;
  object: ManipulatedObject;
  eeWorldPos: Vec3;
  armQ: number[];
}

function interpPath2D(waypoints: [number, number][], u: number): MobilePose2D {
  if (waypoints.length === 0) return { x: 0, y: 0, theta: 0 };
  if (waypoints.length === 1) return { x: waypoints[0][0], y: waypoints[0][1], theta: 0 };
  const clamped = Math.max(0, Math.min(1, u));
  const segCount = waypoints.length - 1;
  const scaled = clamped * segCount;
  const idx = Math.min(segCount - 1, Math.floor(scaled));
  const localT = scaled - idx;
  // Smooth ease-in-out timing along navigation segment
  const s = localT * localT * (3 - 2 * localT);
  const a = waypoints[idx];
  const b = waypoints[idx + 1];
  const th = Math.atan2(b[1] - a[1], b[0] - a[0]);
  return {
    x: a[0] + (b[0] - a[0]) * s,
    y: a[1] + (b[1] - a[1]) * s,
    theta: wrapAngle(th),
  };
}

function interpolatePose2DHeading(from: MobilePose2D, toTheta: number, u: number): MobilePose2D {
  const s = u * u * (3 - 2 * u);
  return {
    x: from.x,
    y: from.y,
    theta: wrapAngle(from.theta + wrapAngle(toTheta - from.theta) * s),
  };
}

/**
 * Builds the deterministic 7-stage Mobile Manipulation mission:
 * 1. Start stowed -> Navigate to Pickup Workstation
 * 2. Align & Approach payload
 * 3. Arm reaches & grasps payload on table
 * 4. Arm lifts payload to safe transport stow
 * 5. Mobile base drives payload across arena to Drop-off Station
 * 6. Arm extends to place payload on destination station
 * 7. Release payload & retract arm safely
 */
export function buildMobileManipScenario(): MobileManipScenario {
  const startBase: MobilePose2D = { x: -1.45, y: -0.95, theta: Math.PI / 4 };
  const pickBase: MobilePose2D = { x: 0.2, y: 1.66, theta: Math.PI / 2 };
  const dropBase: MobilePose2D = { x: 1.75, y: -1.15, theta: -Math.PI / 2 };

  const pickWaypoints: [number, number][] = [
    [startBase.x, startBase.y],
    [-0.75, 0.35],
    [pickBase.x, pickBase.y],
  ];
  const dropWaypoints: [number, number][] = [
    [pickBase.x, pickBase.y],
    [0.95, 0.25],
    [dropBase.x, dropBase.y],
  ];

  // Workstation object sits ahead of mobile base (local forward ~ 0.42-0.46 m, tabletop Z = 0.16 m)
  const pickPosWorld: Vec3 = [0.2, 2.12, 0.16];
  const placePosWorld: Vec3 = [1.75, -1.65, 0.16];
  const R_down = rpyToMat3(Math.PI, 0, 0);
  const pickPoseWorld = mat4FromRAndP(R_down, pickPosWorld);
  const pickPreWorld = mat4FromRAndP(R_down, [pickPosWorld[0], pickPosWorld[1], pickPosWorld[2] + 0.08]);
  const placePoseWorld = mat4FromRAndP(R_down, placePosWorld);
  const placePreWorld = mat4FromRAndP(R_down, [placePosWorld[0], placePosWorld[1], placePosWorld[2] + 0.08]);

  const armAtPick = syncArmInstanceToMobileBase(pickBase, [...MOBILE_STOW_Q]);
  const armAtDrop = syncArmInstanceToMobileBase(dropBase, [...MOBILE_STOW_Q]);

  const repPickPre = solveRobotInstanceWorldIK(armAtPick, pickPreWorld, true);
  const solPickPre = repPickPre.solutions.find((s) => s.success && s.withinLimits && s.fkVerified);
  const qPickPre = solPickPre?.q ?? MOBILE_STOW_Q;

  const repPick = solveRobotInstanceWorldIK({ ...armAtPick, q: qPickPre }, pickPoseWorld, true);
  const solPick = repPick.solutions.find((s) => s.success && s.withinLimits && s.fkVerified);
  const qPick = solPick?.q ?? qPickPre;

  const repDropPre = solveRobotInstanceWorldIK(armAtDrop, placePreWorld, true);
  const solDropPre = repDropPre.solutions.find((s) => s.success && s.withinLimits && s.fkVerified);
  const qDropPre = solDropPre?.q ?? MOBILE_STOW_Q;

  const repDrop = solveRobotInstanceWorldIK({ ...armAtDrop, q: qDropPre }, placePoseWorld, true);
  const solDrop = repDrop.solutions.find((s) => s.success && s.withinLimits && s.fkVerified);
  const qDrop = solDrop?.q ?? qDropPre;

  const allIKOk = Boolean(solPickPre && solPick && solDropPre && solDrop);
  const failureReason = allIKOk
    ? null
    : 'One or more workstation grasp/place poses failed World IK feasibility.';

  const stages: MobileManipStage[] = [
    { index: 0, name: '1. Navigate to Pickup', phase: 'drive', startTime: 0, endTime: 2.2, description: 'Mobile base drives from dock toward North workstation.' },
    { index: 1, name: '2. Arm Approach', phase: 'arm-reach', startTime: 2.2, endTime: 3.3, description: 'PUMA 560 reaches pre-grasp pose above payload.' },
    { index: 2, name: '3. Grasp Payload', phase: 'grasp', startTime: 3.3, endTime: 4.1, description: 'Descend, close gripper, and bind T_{ee}^{obj}.' },
    { index: 3, name: '4. Stow for Transit', phase: 'arm-stow', startTime: 4.1, endTime: 5.2, description: 'Retract arm with attached payload into transport posture.' },
    { index: 4, name: '5. Navigate to Drop-Off', phase: 'drive', startTime: 5.2, endTime: 7.4, description: 'Base carries payload to SE workstation.' },
    { index: 5, name: '6. Place Payload', phase: 'place', startTime: 7.4, endTime: 8.8, description: 'Arm extends and lowers payload onto destination table.' },
    { index: 6, name: '7. Release & Safe Stow', phase: 'release', startTime: 8.8, endTime: 9.8, description: 'Release object and return arm to transport stow.' },
  ];

  const totalDuration = 9.8;
  const sampleDt = 0.04;
  const totalSamples = Math.round(totalDuration / sampleDt) + 1;

  const presets = ROBOT_PRESETS['puma-560'];
  const vMax = presets.dh.map(() => 2.2);
  const aMax = presets.dh.map(() => 6.0);

  const traj1 = planMultiJointTrajectory({ method: 'quintic', startQ: MOBILE_STOW_Q, targetQ: qPickPre, duration: 1.1, vMax, aMax, sampleCount: 28 });
  const traj2 = planMultiJointTrajectory({ method: 'quintic', startQ: qPickPre, targetQ: qPick, duration: 0.8, vMax, aMax, sampleCount: 21 });
  const traj3 = planMultiJointTrajectory({ method: 'quintic', startQ: qPick, targetQ: MOBILE_STOW_Q, duration: 1.1, vMax, aMax, sampleCount: 28 });
  const traj5 = planMultiJointTrajectory({ method: 'quintic', startQ: MOBILE_STOW_Q, targetQ: qDropPre, duration: 0.7, vMax, aMax, sampleCount: 19 });
  const traj6 = planMultiJointTrajectory({ method: 'quintic', startQ: qDropPre, targetQ: qDrop, duration: 0.7, vMax, aMax, sampleCount: 19 });
  const traj7 = planMultiJointTrajectory({ method: 'quintic', startQ: qDrop, targetQ: MOBILE_STOW_Q, duration: 1.0, vMax, aMax, sampleCount: 26 });

  const sampleTraj = (samplesArr: Array<{ t: number; q: number[] }>, localT: number) => {
    const idx = Math.max(0, Math.min(samplesArr.length - 1, Math.round(localT / sampleDt)));
    return [...(samplesArr[idx]?.q ?? MOBILE_STOW_Q)];
  };

  const baseSamples: MobilePose2D[] = [];
  const armSamples: number[][] = [];
  const objectOwnerPerSample: Array<'free' | 'mobile-arm'> = [];

  for (let k = 0; k < totalSamples; k++) {
    const t = k * sampleDt;
    let base: MobilePose2D = startBase;
    let armQ = [...MOBILE_STOW_Q];
    let owner: 'free' | 'mobile-arm' = 'free';

    if (t < 2.2) {
      const u = t / 2.2;
      if (u < 0.85) {
        base = interpPath2D(pickWaypoints, u / 0.85);
      } else {
        const prev = interpPath2D(pickWaypoints, 1.0);
        base = interpolatePose2DHeading(prev, pickBase.theta, (u - 0.85) / 0.15);
      }
      armQ = [...MOBILE_STOW_Q];
      owner = 'free';
    } else if (t < 3.3) {
      base = pickBase;
      armQ = sampleTraj(traj1.samples, t - 2.2);
      owner = 'free';
    } else if (t < 4.1) {
      base = pickBase;
      armQ = sampleTraj(traj2.samples, t - 3.3);
      owner = t >= 4.0 ? 'mobile-arm' : 'free';
    } else if (t < 5.2) {
      base = pickBase;
      armQ = sampleTraj(traj3.samples, t - 4.1);
      owner = 'mobile-arm';
    } else if (t < 7.4) {
      const u = (t - 5.2) / 2.2;
      if (u < 0.85) {
        base = interpPath2D(dropWaypoints, u / 0.85);
      } else {
        const prev = interpPath2D(dropWaypoints, 1.0);
        base = interpolatePose2DHeading(prev, dropBase.theta, (u - 0.85) / 0.15);
      }
      armQ = [...MOBILE_STOW_Q];
      owner = 'mobile-arm';
    } else if (t < 8.8) {
      base = dropBase;
      if (t < 8.1) {
        armQ = sampleTraj(traj5.samples, t - 7.4);
      } else {
        armQ = sampleTraj(traj6.samples, t - 8.1);
      }
      owner = 'mobile-arm';
    } else {
      base = dropBase;
      armQ = sampleTraj(traj7.samples, t - 8.8);
      owner = 'free';
    }

    baseSamples.push(base);
    armSamples.push(armQ);
    objectOwnerPerSample.push(owner);
  }

  const initialArmInstance = syncArmInstanceToMobileBase(startBase, [...MOBILE_STOW_Q]);
  const initialObject: ManipulatedObject = {
    id: 'mobile-payload',
    label: 'Workstation Cube',
    shape: 'cube',
    dimensions: [0.08, 0.08, 0.08],
    mass: 0.7,
    worldPose: mat4FromRAndP(rpyToMat3(0, 0, 0), pickPosWorld),
    graspState: 'free',
    attachedRobotId: null,
    eeToObjectOffset: null,
    gripperOpening: 0.06,
  };

  return {
    stages,
    totalDuration,
    baseSamples,
    armSamples,
    sampleDt,
    objectOwnerPerSample,
    pickPoseWorld,
    placePoseWorld,
    allIKOk,
    failureReason,
    pickWaypoints,
    dropWaypoints,
    initialArmInstance,
    initialObject,
  };
}

/** Evaluates combined pose, attached object transform, and stage info at time t in [0, totalDuration]. */
export function evaluateMobileManipAtTime(
  scenario: MobileManipScenario,
  tInput: number
): MobileManipEvalState {
  const t = Math.max(0, Math.min(scenario.totalDuration, tInput));
  const idx = Math.max(
    0,
    Math.min(scenario.baseSamples.length - 1, Math.round(t / scenario.sampleDt))
  );
  const mobilePose = scenario.baseSamples[idx];
  const armQ = scenario.armSamples[idx];
  const armInstance = syncArmInstanceToMobileBase(mobilePose, armQ);
  const fk = computeRobotInstanceWorldFK(armInstance);
  const owner = scenario.objectOwnerPerSample[idx];

  let obj: ManipulatedObject = { ...scenario.initialObject };
  if (owner === 'mobile-arm') {
    const attached = attachObjectToRobot(
      { ...obj, worldPose: scenario.pickPoseWorld },
      'mobile-arm',
      scenario.pickPoseWorld
    );
    const rigid = updateGraspedObjectPose(
      {
        ...attached,
        eeToObjectOffset: mat4FromRAndP(rpyToMat3(Math.PI, 0, 0), [0, 0, 0.01]),
      },
      fk.worldEndEffector
    );
    obj = { ...rigid, gripperOpening: 0.036 };
  } else if (t >= 8.8) {
    obj = releaseObject({ ...obj, worldPose: scenario.placePoseWorld });
    obj = {
      ...obj,
      worldPose: mat4FromRAndP(rpyToMat3(0, 0, 0), mat4ExtractP(scenario.placePoseWorld)),
      gripperOpening: 0.06,
    };
  } else {
    obj = releaseObject({ ...obj, worldPose: scenario.initialObject.worldPose });
  }

  const stage =
    scenario.stages.find((s) => t >= s.startTime && t <= s.endTime) ??
    scenario.stages[scenario.stages.length - 1];

  return {
    t,
    stage,
    mobilePose,
    armInstance,
    object: obj,
    eeWorldPos: fk.worldPosition,
    armQ,
  };
}

/**
 * Validates combined safety of Mobile Base (2D footprint vs 2D obstacles)
 * and onboard PUMA 560 Arm (DH capsule proxies vs 3D obstacles).
 */
export function validateMobileManipCollisions(
  mobilePose: MobilePose2D,
  armInstance: RobotInstance,
  obstacles2D: LidarObstacle2D[],
  obstacles3D: CollisionObstacle[],
  footprintRadius = DEFAULT_DIFF_DRIVE_PARAMS.robotFootprintRadius
): {
  baseColliding: boolean;
  baseClearanceM: number;
  armReport: RobotCollisionReport;
  anyColliding: boolean;
} {
  let minClearance = Infinity;
  let baseColliding = false;

  for (const obs of obstacles2D) {
    let dist = Infinity;
    if (obs.kind === 'circle') {
      dist = Math.hypot(mobilePose.x - obs.cx, mobilePose.y - obs.cy) - obs.radius - footprintRadius;
    } else if (obs.kind === 'rect') {
      const cx = Math.max(obs.minX, Math.min(obs.maxX, mobilePose.x));
      const cy = Math.max(obs.minY, Math.min(obs.maxY, mobilePose.y));
      dist = Math.hypot(mobilePose.x - cx, mobilePose.y - cy) - footprintRadius;
    } else if (obs.kind === 'segment') {
      const vx = obs.x2 - obs.x1;
      const vy = obs.y2 - obs.y1;
      const lSq = vx * vx + vy * vy;
      const t = lSq > 1e-12 ? Math.max(0, Math.min(1, ((mobilePose.x - obs.x1) * vx + (mobilePose.y - obs.y1) * vy) / lSq)) : 0;
      const px = obs.x1 + t * vx;
      const py = obs.y1 + t * vy;
      dist = Math.hypot(mobilePose.x - px, mobilePose.y - py) - footprintRadius;
    }
    if (dist < minClearance) minClearance = dist;
    if (dist <= 0) baseColliding = true;
  }

  const armReport = evaluateRobotInstanceCollisions(armInstance, obstacles3D);
  return {
    baseColliding,
    baseClearanceM: Number.isFinite(minClearance) ? minClearance : 10,
    armReport,
    anyColliding: baseColliding || armReport.colliding,
  };
}
