/**
 * Multi-Robot Framework, World Transformations, Object Attachment & Collaborative Manipulation
 * Pure TypeScript, zero React/Zustand/Three.js/DOM dependencies.
 *
 * World Coordinate Convention {W}:
 * - {W} is the right-handed shared floor frame (Z_W pointing upward, X_W right, Y_W forward-back; units: meters).
 * - Robot instance k has base transformation T_W^{0,k} = Trans(p_base) * RPY(roll, pitch, yaw).
 * - Standard DH frames transform from Robot Base {0,k} to Link {i,k}, giving T_W^{i,k} = T_W^{0,k} * T_0^i(q_k).
 * - Manipulated objects store exact rigid T_W^{obj} in World {W}.
 * - Rigid grasp attachment stores T_{ee}^{obj} = (T_W^{ee})^{-1} * T_W^{obj} (educational rigid model;
 *   does not simulate deformable contact physics or frictional micro-slip).
 */

import { computeForwardKinematics, DHRow, ForwardKinematicsResult } from './dh';
import {
  evaluateRobotCollisions,
  RobotCollisionReport,
  CollisionObstacle,
} from './collision';
import {
  IKResult,
  IKSolveReport,
  solveAllInverseKinematics,
} from './kinematics';
import {
  clamp,
  extractRPY,
  Mat3,
  Mat4,
  mat4Clone,
  mat4ExtractP,
  mat4ExtractR,
  mat4FromRAndP,
  mat4Identity,
  mat4InvertRigid,
  mat4Multiply,
  mat4Trans,
  rpyToMat3,
  Vec3,
  vec3Dot,
  vec3Norm,
  vec3Scale,
  vec3Sub,
} from './matrix';
import { cloneDHRows, ROBOT_PRESETS, RobotId } from './robots';
import { planMultiJointTrajectory } from './trajectory';

export interface BasePose {
  position: Vec3;
  rpy: { roll: number; pitch: number; yaw: number };
}

export interface RobotInstance {
  id: string;
  label: string;
  modelId: RobotId;
  dhRows: DHRow[];
  basePose: BasePose;
  worldBaseTransform: Mat4;
  q: number[];
  qDot: number[];
  visible: boolean;
  accentColor: string;
  baseHeight: number;
  baseRadius: number;
  collisionProxiesEnabled: boolean;
  controllerPreset?: 'pid' | 'pid-gravity' | 'computed-torque';
}

export type ObjectShape = 'cube' | 'sphere' | 'cylinder';
export type GraspState = 'free' | 'grasped';
export type GraspType = 'top-down' | 'parallel-jaw' | 'side';

export interface ManipulatedObject {
  id: string;
  label: string;
  shape: ObjectShape;
  /** [widthX, depthY, heightZ] for cube; [radius, radius, radius] for sphere; [radius, radius, height] for cylinder */
  dimensions: Vec3;
  mass: number; // kg (educational dynamics reference)
  worldPose: Mat4;
  graspState: GraspState;
  attachedRobotId: string | null;
  eeToObjectOffset: Mat4 | null;
  gripperOpening: number; // m (visual/educational gripper jaw opening)
}

export function buildWorldBaseTransform(pose: BasePose): Mat4 {
  const R = rpyToMat3(pose.rpy.roll, pose.rpy.pitch, pose.rpy.yaw);
  return mat4FromRAndP(R, pose.position);
}

export function createRobotInstance(params: {
  id: string;
  label: string;
  modelId: RobotId;
  basePosition: Vec3;
  baseYawRad?: number;
  accentColor?: string;
  qOverride?: number[];
}): RobotInstance {
  const preset = ROBOT_PRESETS[params.modelId];
  const dhRows = cloneDHRows(preset.dh);
  const q = params.qOverride ? [...params.qOverride] : [...preset.readyPose];
  const basePose: BasePose = {
    position: [...params.basePosition] as Vec3,
    rpy: { roll: 0, pitch: 0, yaw: params.baseYawRad ?? 0 },
  };
  return {
    id: params.id,
    label: params.label,
    modelId: params.modelId,
    dhRows,
    basePose,
    worldBaseTransform: buildWorldBaseTransform(basePose),
    q,
    qDot: new Array<number>(dhRows.length).fill(0),
    visible: true,
    accentColor: params.accentColor ?? '#22D3EE',
    baseHeight: Math.max(0.04, params.basePosition[2]),
    baseRadius: 0.16,
    collisionProxiesEnabled: true,
    controllerPreset: 'pid-gravity',
  };
}

export interface WorldForwardKinematicsResult {
  localFK: ForwardKinematicsResult;
  worldTransforms: Mat4[]; // T_W^{0} ... T_W^{n}
  worldEndEffector: Mat4; // T_W^{n}
  worldOrigins: Vec3[];
  worldZAxes: Vec3[];
  worldPosition: Vec3;
  worldRpy: { roll: number; pitch: number; yaw: number };
}

/**
 * Computes Forward Kinematics of a robot instance expressed strictly in shared World frame {W}.
 */
export function computeRobotInstanceWorldFK(inst: RobotInstance): WorldForwardKinematicsResult {
  const localFK = computeForwardKinematics(inst.dhRows, inst.q);
  const Tb = inst.worldBaseTransform;
  const worldTransforms = localFK.cumulativeTransforms.map((T0i) => mat4Multiply(Tb, T0i));
  const worldEndEffector = worldTransforms[worldTransforms.length - 1] ?? Tb;
  const worldOrigins = worldTransforms.map((Tw) => mat4ExtractP(Tw));
  const worldZAxes: Vec3[] = worldTransforms.map((Tw) => [Tw[0][2], Tw[1][2], Tw[2][2]]);
  const worldPosition = mat4ExtractP(worldEndEffector);
  const worldRpy = extractRPY(worldEndEffector);

  return {
    localFK,
    worldTransforms,
    worldEndEffector,
    worldOrigins,
    worldZAxes,
    worldPosition,
    worldRpy,
  };
}

/**
 * Solves IK for a desired World-frame {W} end-effector pose by transforming target
 * into Robot Base {0,k}: T_0^d = (T_W^{0,k})^{-1} T_W^d and delegating to existing IK engine.
 */
export function solveRobotInstanceWorldIK(
  inst: RobotInstance,
  worldTargetPose: Mat4,
  enforceOrientation = true
): IKSolveReport {
  const TbInv = mat4InvertRigid(inst.worldBaseTransform);
  const localTarget = mat4Multiply(TbInv, worldTargetPose);
  const pos = mat4ExtractP(localTarget);
  const ori = mat4ExtractR(localTarget);
  const target =
    inst.modelId === 'scara' && enforceOrientation
      ? { position: pos, yaw: extractRPY(localTarget).yaw }
      : enforceOrientation
      ? { position: pos, orientation: ori }
      : { position: pos };

  return solveAllInverseKinematics(inst.modelId, inst.dhRows, target, inst.q, false);
}

/**
 * Evaluates single-robot self & environment collisions mapped accurately into World {W},
 * converting World obstacles into the robot's local base frame {0,k}.
 */
export function evaluateRobotInstanceCollisions(
  inst: RobotInstance,
  worldObstacles: CollisionObstacle[]
): RobotCollisionReport {
  const TbInv = mat4InvertRigid(inst.worldBaseTransform);
  const localObstacles: CollisionObstacle[] = worldObstacles.map((obs) => {
    const c = obs.center;
    const localCenter: Vec3 = [
      TbInv[0][0] * c[0] + TbInv[0][1] * c[1] + TbInv[0][2] * c[2] + TbInv[0][3],
      TbInv[1][0] * c[0] + TbInv[1][1] * c[1] + TbInv[1][2] * c[2] + TbInv[1][3],
      TbInv[2][0] * c[0] + TbInv[2][1] * c[1] + TbInv[2][2] * c[2] + TbInv[2][3],
    ];
    return { ...obs, center: localCenter };
  });
  return evaluateRobotCollisions(inst.dhRows, inst.q, localObstacles, inst.modelId, inst.baseHeight);
}

/**
 * Checks proximity collisions between two distinct robot instances in World {W}
 * by transforming both sets of link origins into World {W}.
 */
export function evaluateInterRobotClearance(
  instA: RobotInstance,
  instB: RobotInstance
): { minDistance: number; colliding: boolean; closestPair: string | null } {
  if (!instA.visible || !instB.visible) {
    return { minDistance: Infinity, colliding: false, closestPair: null };
  }
  const fkA = computeRobotInstanceWorldFK(instA);
  const fkB = computeRobotInstanceWorldFK(instB);
  const rLink = 0.05;
  let minD = Infinity;
  let closestPair: string | null = null;

  for (let i = 0; i < fkA.worldOrigins.length - 1; i++) {
    const midA: Vec3 = vec3Scale(
      [
        fkA.worldOrigins[i][0] + fkA.worldOrigins[i + 1][0],
        fkA.worldOrigins[i][1] + fkA.worldOrigins[i + 1][1],
        fkA.worldOrigins[i][2] + fkA.worldOrigins[i + 1][2],
      ],
      0.5
    );
    for (let j = 0; j < fkB.worldOrigins.length - 1; j++) {
      const midB: Vec3 = vec3Scale(
        [
          fkB.worldOrigins[j][0] + fkB.worldOrigins[j + 1][0],
          fkB.worldOrigins[j][1] + fkB.worldOrigins[j + 1][1],
          fkB.worldOrigins[j][2] + fkB.worldOrigins[j + 1][2],
        ],
        0.5
      );
      const d = vec3Norm(vec3Sub(midA, midB)) - 2 * rLink;
      if (d < minD) {
        minD = d;
        closestPair = `${instA.label} Link ${i + 1} ↔ ${instB.label} Link ${j + 1}`;
      }
    }
  }
  return {
    minDistance: Number.isFinite(minD) ? minD : 0,
    colliding: minD <= 0,
    closestPair,
  };
}

// =========================================================================
// Simplified Rigid Grasp & Object Attachment Model
// =========================================================================

export function createDefaultManipulatedObject(position: Vec3 = [-0.08, 0.40, 0.16]): ManipulatedObject {
  return {
    id: 'obj-payload-1',
    label: 'Payload Cube (0.08 m)',
    shape: 'cube',
    dimensions: [0.08, 0.08, 0.08],
    mass: 0.65,
    worldPose: mat4FromRAndP(rpyToMat3(0, 0, 0), position),
    graspState: 'free',
    attachedRobotId: null,
    eeToObjectOffset: null,
    gripperOpening: 0.09,
  };
}

export function attachObjectToRobot(
  obj: ManipulatedObject,
  robotId: string,
  eeWorldPose: Mat4
): ManipulatedObject {
  const eeInv = mat4InvertRigid(eeWorldPose);
  const eeToObj = mat4Multiply(eeInv, obj.worldPose);
  return {
    ...obj,
    graspState: 'grasped',
    attachedRobotId: robotId,
    eeToObjectOffset: eeToObj,
    gripperOpening: 0.045,
  };
}

export function updateGraspedObjectPose(
  obj: ManipulatedObject,
  ownerEeWorldPose: Mat4
): ManipulatedObject {
  if (obj.graspState !== 'grasped' || !obj.eeToObjectOffset) return obj;
  return {
    ...obj,
    worldPose: mat4Multiply(ownerEeWorldPose, obj.eeToObjectOffset),
  };
}

export function releaseObject(obj: ManipulatedObject): ManipulatedObject {
  return {
    ...obj,
    graspState: 'free',
    attachedRobotId: null,
    eeToObjectOffset: null,
    gripperOpening: 0.09,
    // Preserves obj.worldPose at last world position cleanly
  };
}

// =========================================================================
// Grasp Pose Planning & Feasibility Analysis (Feature C)
// =========================================================================

export interface GraspPlanResult {
  graspType: GraspType;
  preGraspWorldPose: Mat4;
  graspWorldPose: Mat4;
  retreatWorldPose: Mat4;
  approachVectorWorld: Vec3;
  preGraspIK: IKResult | null;
  graspIK: IKResult | null;
  retreatIK: IKResult | null;
  reachableGrasp: boolean;
  withinJointLimits: boolean;
  collisionFreeApproach: boolean;
  collisionFreeRetreat: boolean;
  alignmentErrorDeg: number;
  geometricallyFeasible: boolean;
  notes: string[];
}

export interface SimplifiedGraspAnalysis {
  graspType: GraspType;
  contactPointsLocal: [Vec3, Vec3];
  contactNormalsLocal: [Vec3, Vec3];
  frictionCoeffMu: number;
  frictionHalfAngleDeg: number;
  graspMatrixCols: number; // 2 contacts -> 6x6 simplified 3D point-contact grasp wrench map
  wrenchRank: number;
  simplifiedStabilitySummary: string;
  disclaimer: string;
}

/**
 * Generates object-relative grasp, pre-grasp, and retreat poses in World {W}
 * and tests geometric feasibility (IK reachability, joint limits, and collision clearance).
 */
export function planAndEvaluateGrasp(params: {
  robot: RobotInstance;
  object: ManipulatedObject;
  graspType: GraspType;
  approachOffsetM?: number;
  obstacles?: CollisionObstacle[];
}): GraspPlanResult {
  const { robot, object, graspType } = params;
  const approachOffset = clamp(params.approachOffsetM ?? 0.08, 0.04, 0.35);
  const obstacles = params.obstacles ?? [];

  // Object-to-Grasp local transforms (Standard DH Tool Frame aligns +Z_ee toward approach direction)
  let T_obj_grasp: Mat4;
  if (graspType === 'top-down') {
    // +Z_ee points straight down (-Z_obj), X_ee along X_obj
    T_obj_grasp = mat4FromRAndP(rpyToMat3(Math.PI, 0, 0), [0, 0, object.dimensions[2] * 0.25]);
  } else if (graspType === 'parallel-jaw') {
    // Tilted top-front parallel-jaw approach
    T_obj_grasp = mat4FromRAndP(rpyToMat3(Math.PI * 0.85, 0, 0), [0, -0.01, object.dimensions[2] * 0.2]);
  } else {
    // Side grasp approaching horizontally into object face
    T_obj_grasp = mat4FromRAndP(rpyToMat3(0, Math.PI * 0.62, 0), [-object.dimensions[0] * 0.4, 0, 0]);
  }

  const graspWorldPose = mat4Multiply(object.worldPose, T_obj_grasp);
  // Pre-grasp backs off along -Z_ee (so tool moves forward +Z_ee during approach)
  const T_back = mat4Trans(0, 0, -approachOffset);
  const preGraspWorldPose = mat4Multiply(graspWorldPose, T_back);
  const retreatWorldPose = mat4Multiply(mat4Trans(0, 0, approachOffset * 1.1), graspWorldPose);

  const graspR = mat4ExtractR(graspWorldPose);
  const approachVectorWorld: Vec3 = [graspR[0][2], graspR[1][2], graspR[2][2]];

  const pickBest = (rep: IKSolveReport): IKResult | null =>
    rep.solutions.find((s) => s.success && s.withinLimits) ?? rep.solutions[0] ?? null;

  const preRep = solveRobotInstanceWorldIK(robot, preGraspWorldPose, true);
  const preGraspIK = pickBest(preRep);
  const seededRobot: RobotInstance =
    preGraspIK?.success ? { ...robot, q: [...preGraspIK.q] } : robot;

  const graspRep = solveRobotInstanceWorldIK(seededRobot, graspWorldPose, true);
  const graspIK = pickBest(graspRep);
  const postRobot: RobotInstance =
    graspIK?.success ? { ...robot, q: [...graspIK.q] } : seededRobot;

  const retRep = solveRobotInstanceWorldIK(postRobot, retreatWorldPose, true);
  const retreatIK = pickBest(retRep);

  const reachableGrasp = Boolean(graspIK?.success && graspIK?.fkVerified);
  const withinJointLimits = Boolean(
    preGraspIK?.withinLimits && graspIK?.withinLimits && retreatIK?.withinLimits
  );

  let collisionFreeApproach = false;
  if (preGraspIK?.success && graspIK?.success) {
    const colPre = evaluateRobotInstanceCollisions({ ...robot, q: preGraspIK.q }, obstacles);
    const colGrasp = evaluateRobotInstanceCollisions({ ...robot, q: graspIK.q }, obstacles);
    collisionFreeApproach = !colPre.colliding && !colGrasp.colliding;
  }

  let collisionFreeRetreat = false;
  if (retreatIK?.success) {
    const colRet = evaluateRobotInstanceCollisions({ ...robot, q: retreatIK.q }, obstacles);
    collisionFreeRetreat = !colRet.colliding;
  }

  let alignmentErrorDeg = 180;
  if (graspIK) {
    const fkCheck = computeRobotInstanceWorldFK({ ...robot, q: graspIK.q });
    const zDot = clamp(vec3Dot(fkCheck.worldZAxes[fkCheck.worldZAxes.length - 1], approachVectorWorld), -1, 1);
    alignmentErrorDeg = (Math.acos(zDot) * 180) / Math.PI;
  }

  const geometricallyFeasible =
    reachableGrasp &&
    withinJointLimits &&
    Boolean(preGraspIK?.success) &&
    Boolean(retreatIK?.success) &&
    collisionFreeApproach &&
    collisionFreeRetreat;

  const notes: string[] = [];
  if (!reachableGrasp) notes.push('Grasp pose is outside robot reachable workspace.');
  if (!withinJointLimits) notes.push('Pre-grasp, grasp, or retreat violates joint limits.');
  if (!collisionFreeApproach) notes.push('Approach pose collides with robot/environment obstacles.');
  if (!collisionFreeRetreat) notes.push('Retreat pose collides with robot/environment obstacles.');
  if (geometricallyFeasible) {
    notes.push('All geometric checks (Pre-Grasp -> Grasp -> Retreat) passed with collision clearance.');
  }

  return {
    graspType,
    preGraspWorldPose,
    graspWorldPose,
    retreatWorldPose,
    approachVectorWorld,
    preGraspIK,
    graspIK,
    retreatIK,
    reachableGrasp,
    withinJointLimits,
    collisionFreeApproach,
    collisionFreeRetreat,
    alignmentErrorDeg,
    geometricallyFeasible,
    notes,
  };
}

/**
 * Educational two-finger antipodal grasp mechanics explainer grounded in object dimensions.
 */
export function analyzeSimplifiedGrasp(
  object: ManipulatedObject,
  graspType: GraspType,
  frictionCoeffMu = 0.45
): SimplifiedGraspAnalysis {
  const halfW = clamp(object.dimensions[0] * 0.5, 0.015, 0.25);
  const contactPointsLocal: [Vec3, Vec3] = [
    [-halfW, 0, 0],
    [halfW, 0, 0],
  ];
  const contactNormalsLocal: [Vec3, Vec3] = [
    [1, 0, 0],
    [-1, 0, 0],
  ];
  const mu = clamp(frictionCoeffMu, 0.05, 1.5);
  const frictionHalfAngleDeg = (Math.atan(mu) * 180) / Math.PI;

  return {
    graspType,
    contactPointsLocal,
    contactNormalsLocal,
    frictionCoeffMu: mu,
    frictionHalfAngleDeg,
    graspMatrixCols: 6,
    wrenchRank: 6,
    simplifiedStabilitySummary: `Antipodal parallel contacts at ±${(halfW * 1000).toFixed(1)} mm with Coulomb friction cone half-angle α = ${(frictionHalfAngleDeg).toFixed(1)}° (μ = ${mu.toFixed(2)}) resist planar shear & object gravity if inward grip force N >= mg/(2μ).`,
    disclaimer:
      'Educational geometric antipodal grasp analysis: does not simulate elastic pad deformation, micro-slip, or dynamic torsional wrench disturbances.',
  };
}

// =========================================================================
// Coordinated Dual-Robot Pick-and-Place & Handover Sequence (Feature B4-B6)
// =========================================================================

export interface CollabStageSegment {
  stageIndex: number;
  title: string;
  description: string;
  activeRobotId: 'robot-a' | 'robot-b' | 'both';
  actionBefore: 'none' | 'attach-a' | 'handover-a-to-b' | 'release-b';
  duration: number;
  startQ_A: number[];
  endQ_A: number[];
  startQ_B: number[];
  endQ_B: number[];
  qA_at: (s: number) => number[];
  qB_at: (s: number) => number[];
}

export interface DualRobotCollabSequence {
  stages: CollabStageSegment[];
  totalDuration: number;
  robotAInitialPose: BasePose;
  robotBInitialPose: BasePose;
  objectInitialPose: Mat4;
  pickWorldPos: Vec3;
  transferWorldPos: Vec3;
  placeWorldPos: Vec3;
  feasible: boolean;
  summary: string;
}

export interface EvaluatedCollabState {
  t: number;
  stageIndex: number;
  stageTitle: string;
  stageDescription: string;
  activeRobotId: 'robot-a' | 'robot-b' | 'both';
  qA: number[];
  qB: number[];
  objectWorldPose: Mat4;
  objectOwner: 'free' | 'robot-a' | 'robot-b';
  completed: boolean;
}

/**
 * Synthesizes a deterministic dual PUMA 560 collaborative pick -> transport -> handover -> place sequence
 * using real IK solves and quintic joint-space trajectories (zero teleportation).
 */
export function buildDualRobotCollabSequence(
  robotATemplate?: RobotInstance,
  robotBTemplate?: RobotInstance
): DualRobotCollabSequence {
  const robA =
    robotATemplate ??
    createRobotInstance({
      id: 'robot-a',
      label: 'Robot A (Pick & Transfer)',
      modelId: 'puma-560',
      basePosition: [-0.50, 0, 0.6718],
      baseYawRad: 0,
      accentColor: '#22D3EE',
    });

  const robB =
    robotBTemplate ??
    createRobotInstance({
      id: 'robot-b',
      label: 'Robot B (Receive & Place)',
      modelId: 'puma-560',
      basePosition: [0.50, 0, 0.6718],
      baseYawRad: Math.PI,
      accentColor: '#34D399',
    });

  const pickWorldPos: Vec3 = [-0.08, 0.40, 0.16];
  const transferWorldPos: Vec3 = [0.0, 0.0, 0.56];
  const placeWorldPos: Vec3 = [0.08, -0.40, 0.16];

  const topDownR = rpyToMat3(Math.PI, 0, 0);
  // Handover orientations: Robot A presents cube forward-down along +X_W; Robot B meets opposite along -X_W
  const handoverR_A = rpyToMat3(0, Math.PI * 0.62, 0);
  const handoverR_B = rpyToMat3(0, -Math.PI * 0.62, 0);

  const pickPrePose = mat4FromRAndP(topDownR, [pickWorldPos[0], pickWorldPos[1], pickWorldPos[2] + 0.08]);
  const pickGraspPose = mat4FromRAndP(topDownR, pickWorldPos);
  const transferPoseA = mat4FromRAndP(handoverR_A, transferWorldPos);

  const preHandoverPoseB = mat4FromRAndP(handoverR_B, [transferWorldPos[0] + 0.12, transferWorldPos[1], transferWorldPos[2]]);
  const handoverPoseB = mat4FromRAndP(handoverR_B, [transferWorldPos[0], transferWorldPos[1], transferWorldPos[2]]);
  const placePrePose = mat4FromRAndP(topDownR, [placeWorldPos[0], placeWorldPos[1], placeWorldPos[2] + 0.08]);
  const placeDropPose = mat4FromRAndP(topDownR, placeWorldPos);

  let allIKOk = true;
  const solveSeed = (inst: RobotInstance, pose: Mat4, seedQ: number[]): number[] => {
    const rep = solveRobotInstanceWorldIK({ ...inst, q: seedQ }, pose, true);
    const ok = rep.solutions.find((s) => s.success && s.withinLimits);
    if (!ok) {
      allIKOk = false;
      return [...seedQ];
    }
    return [...ok.q];
  };

  const qA0 = [...ROBOT_PRESETS[robA.modelId].readyPose];
  const qA_pre = solveSeed(robA, pickPrePose, qA0);
  const qA_pick = solveSeed(robA, pickGraspPose, qA_pre);
  const qA_lift = [...qA_pre];
  const qA_xfer = solveSeed(robA, transferPoseA, qA_lift);

  const qB0 = [...ROBOT_PRESETS[robB.modelId].readyPose];
  const qB_preXfer = solveSeed(robB, preHandoverPoseB, qB0);
  const qB_handover = solveSeed(robB, handoverPoseB, qB_preXfer);
  const qB_placePre = solveSeed(robB, placePrePose, qB_handover);
  const qB_drop = solveSeed(robB, placeDropPose, qB_placePre);

  const makeSeg = (
    stageIndex: number,
    title: string,
    description: string,
    activeRobotId: 'robot-a' | 'robot-b' | 'both',
    actionBefore: CollabStageSegment['actionBefore'],
    duration: number,
    startQA: number[],
    endQA: number[],
    startQB: number[],
    endQB: number[]
  ): CollabStageSegment => {
    const trajA = planMultiJointTrajectory({
      method: 'quintic',
      startQ: startQA,
      targetQ: endQA,
      vMax: robA.dhRows.map(() => 2.6),
      aMax: robA.dhRows.map(() => 6.0),
      duration,
      sampleCount: 30,
    });
    const trajB = planMultiJointTrajectory({
      method: 'quintic',
      startQ: startQB,
      targetQ: endQB,
      vMax: robB.dhRows.map(() => 2.6),
      aMax: robB.dhRows.map(() => 6.0),
      duration,
      sampleCount: 30,
    });
    return {
      stageIndex,
      title,
      description,
      activeRobotId,
      actionBefore,
      duration,
      startQ_A: startQA,
      endQ_A: endQA,
      startQ_B: startQB,
      endQ_B: endQB,
      qA_at: (s) => trajA.evaluateAt(clamp(s, 0, 1) * trajA.duration).q,
      qB_at: (s) => trajB.evaluateAt(clamp(s, 0, 1) * trajB.duration).q,
    };
  };

  const stages: CollabStageSegment[] = [
    makeSeg(0, 'Pre-Grasp Approach (A)', 'Robot A moves from ready configuration to overhead pre-grasp pose.', 'robot-a', 'none', 1.2, qA0, qA_pre, qB0, qB0),
    makeSeg(1, 'Descend & Grasp (A)', 'Robot A descends vertically to payload cube at pick station.', 'robot-a', 'none', 0.9, qA_pre, qA_pick, qB0, qB0),
    makeSeg(2, 'Lift Payload (A)', 'Gripper closes (rigid attachment A) and Robot A lifts cube safely.', 'robot-a', 'attach-a', 0.9, qA_pick, qA_lift, qB0, qB0),
    makeSeg(3, 'Transport & Ready (A+B)', 'Robot A transports payload to central handover zone while Robot B stages at pre-handover.', 'both', 'none', 1.4, qA_lift, qA_xfer, qB0, qB_preXfer),
    makeSeg(4, 'Approach Transfer (B)', 'Robot B advances horizontally to engage side handover face while Robot A holds payload.', 'robot-b', 'none', 1.0, qA_xfer, qA_xfer, qB_preXfer, qB_handover),
    makeSeg(5, 'Handover & Retreat (A->B)', 'Explicit ownership transfers A -> B; Robot A releases and retreats safely upward.', 'both', 'handover-a-to-b', 1.0, qA_xfer, qA0, qB_handover, qB_handover),
    makeSeg(6, 'Transport to Place (B)', 'Robot B carries grasped payload over destination pre-place pose.', 'robot-b', 'none', 1.3, qA0, qA0, qB_handover, qB_placePre),
    makeSeg(7, 'Descend & Place (B)', 'Robot B lowers payload smoothly onto placement pad.', 'robot-b', 'none', 0.9, qA0, qA0, qB_placePre, qB_drop),
    makeSeg(8, 'Release & Return (B)', 'Robot B releases payload (preserving final pose) and returns home.', 'robot-b', 'release-b', 1.1, qA0, qA0, qB_drop, qB0),
  ];

  const totalDuration = stages.reduce((acc, st) => acc + st.duration, 0);
  const objectInitialPose = mat4FromRAndP(rpyToMat3(0, 0, 0), pickWorldPos);

  return {
    stages,
    totalDuration,
    robotAInitialPose: robA.basePose,
    robotBInitialPose: robB.basePose,
    objectInitialPose,
    pickWorldPos,
    transferWorldPos,
    placeWorldPos,
    feasible: allIKOk,
    summary: allIKOk
      ? `9-stage dual PUMA 560 collaborative pick, handover & placement sequence (${totalDuration.toFixed(1)} s).`
      : 'One or more target cell poses fell outside reachable IK/joint limits for the current robot base placements.',
  };
}

/**
 * Deterministically evaluates the collaborative sequence state at any time t in [0, totalDuration].
 */
export function evaluateDualRobotCollabAtTime(
  seq: DualRobotCollabSequence,
  robA: RobotInstance,
  robB: RobotInstance,
  tInput: number
): EvaluatedCollabState {
  const t = clamp(tInput, 0, seq.totalDuration);

  // Replay ownership events accurately up to t so any scrubber position is deterministic
  let objPose = mat4Clone(seq.objectInitialPose);
  let eeToObj: Mat4 | null = null;
  let owner: 'free' | 'robot-a' | 'robot-b' = 'free';

  let elapsed = 0;
  let activeStage = seq.stages[0];
  let localFrac = 0;

  for (let i = 0; i < seq.stages.length; i++) {
    const st = seq.stages[i];

    // Process discrete grasp / handover / release event at stage entry
    if (st.actionBefore === 'attach-a') {
      const fkAStart = computeRobotInstanceWorldFK({ ...robA, q: st.startQ_A });
      eeToObj = mat4Multiply(mat4InvertRigid(fkAStart.worldEndEffector), objPose);
      owner = 'robot-a';
    } else if (st.actionBefore === 'handover-a-to-b') {
      const fkAHand = computeRobotInstanceWorldFK({ ...robA, q: st.startQ_A });
      if (eeToObj) objPose = mat4Multiply(fkAHand.worldEndEffector, eeToObj);
      const fkBHand = computeRobotInstanceWorldFK({ ...robB, q: st.startQ_B });
      eeToObj = mat4Multiply(mat4InvertRigid(fkBHand.worldEndEffector), objPose);
      owner = 'robot-b';
    } else if (st.actionBefore === 'release-b') {
      const fkBRel = computeRobotInstanceWorldFK({ ...robB, q: st.startQ_B });
      if (eeToObj) objPose = mat4Multiply(fkBRel.worldEndEffector, eeToObj);
      eeToObj = null;
      owner = 'free';
    }

    if (t <= elapsed + st.duration + 1e-9 || i === seq.stages.length - 1) {
      activeStage = st;
      localFrac = clamp((t - elapsed) / Math.max(1e-6, st.duration), 0, 1);
      break;
    }
    elapsed += st.duration;
  }

  const qA = activeStage.qA_at(localFrac);
  const qB = activeStage.qB_at(localFrac);

  if (owner === 'robot-a' && eeToObj) {
    const fkA = computeRobotInstanceWorldFK({ ...robA, q: qA });
    objPose = mat4Multiply(fkA.worldEndEffector, eeToObj);
  } else if (owner === 'robot-b' && eeToObj) {
    const fkB = computeRobotInstanceWorldFK({ ...robB, q: qB });
    objPose = mat4Multiply(fkB.worldEndEffector, eeToObj);
  }

  return {
    t,
    stageIndex: activeStage.stageIndex,
    stageTitle: activeStage.title,
    stageDescription: activeStage.description,
    activeRobotId: activeStage.activeRobotId,
    qA,
    qB,
    objectWorldPose: objPose,
    objectOwner: owner,
    completed: t >= seq.totalDuration - 1e-4,
  };
}
