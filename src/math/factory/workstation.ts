/**
 * Industrial Robot Workstation Model, State Machine & Trajectory-Backed Execution
 * Pure TypeScript — reuses existing DH kinematics, IK, trajectory planning & collisions.
 */

import { CollisionObstacle, evaluateRobotCollisions } from '../collision';
import { computeForwardKinematics, DHRow } from '../dh';
import { solveInverseKinematics } from '../kinematics';
import { clamp, Mat4, mat4ExtractP, mat4FromRAndP, rpyToMat3, Vec3 } from '../matrix';
import { cloneDHRows, ROBOT_PRESETS, RobotId } from '../robots';
import { MultiJointTrajectoryResult, planMultiJointTrajectory } from '../trajectory';
import type { FactoryEntitySpec } from './layout';

export type WorkstationState =
  | 'idle'
  | 'ready'
  | 'executing'
  | 'waiting'
  | 'blocked'
  | 'fault'
  | 'maintenance';

export type FactoryTaskKind = 'vision-inspect' | 'pick-place' | 'assemble' | 'qc-inspect' | 'package' | 'sort';

export interface RobotWorkstation {
  id: string;
  name: string;
  robotId: RobotId;
  dhRows: DHRow[];
  worldPos: Vec3;
  yawRad: number;
  maxReachM: number;
  capabilities: FactoryTaskKind[];
  state: WorkstationState;
  q: number[];
  qHome: number[];
  activeJobId: string | null;
  activeMaterialId: string | null;
  activeOperationName: string | null;
  gripperClosed: boolean;
  holdingMaterialId: string | null;
  busyTimeS: number;
  idleTimeS: number;
  downTimeS: number;
  completedOps: number;
  faultCode: string | null;
  /** Pre-planned multi-joint trajectory backing live robot animation (no teleportation). */
  activeTrajectory: MultiJointTrajectoryResult | null;
  trajElapsedS: number;
}

const VALID_WS_TRANSITIONS: Record<WorkstationState, WorkstationState[]> = {
  idle: ['ready', 'executing', 'maintenance', 'fault'],
  ready: ['executing', 'waiting', 'blocked', 'maintenance', 'fault', 'idle'],
  executing: ['ready', 'idle', 'waiting', 'blocked', 'fault'],
  waiting: ['ready', 'executing', 'blocked', 'fault', 'maintenance'],
  blocked: ['ready', 'idle', 'fault', 'maintenance'],
  fault: ['ready', 'maintenance', 'idle'],
  maintenance: ['ready', 'idle'],
};

export function transitionWorkstationState(
  ws: RobotWorkstation,
  next: WorkstationState,
  faultCode: string | null = null
): boolean {
  if (ws.state === next) return true;
  if (!VALID_WS_TRANSITIONS[ws.state].includes(next)) {
    return false;
  }
  ws.state = next;
  ws.faultCode = next === 'fault' ? (faultCode ?? 'WORKSTATION_FAULT') : null;
  return true;
}

/** Approximates radial reach envelope from link offsets a_i, d_i and preset home geometry. */
export function estimateWorkstationMaxReach(robotId: RobotId): number {
  const preset = ROBOT_PRESETS[robotId];
  let sum = 0;
  for (const row of preset.dh) {
    sum += Math.hypot(row.a, row.jointType === 'P' ? row.max : row.dOffset);
  }
  return Math.max(0.55, sum);
}

/** Transforms a local-robot target into World coordinates or checks World distance within envelope. */
export function checkWorkstationReachAndCollision(
  ws: RobotWorkstation,
  targetWorldPos: Vec3,
  obstacles: CollisionObstacle[] = []
): { reachable: boolean; distanceM: number; collisionFree: boolean; candidateQ: number[] } {
  const dx = targetWorldPos[0] - ws.worldPos[0];
  const dy = targetWorldPos[1] - ws.worldPos[1];
  // Rotate world offset into station local base frame {0}
  const c = Math.cos(-ws.yawRad);
  const s = Math.sin(-ws.yawRad);
  const localTarget: Vec3 = [
    c * dx - s * dy,
    s * dx + c * dy,
    clamp(targetWorldPos[2] - (ws.worldPos[2] + ROBOT_PRESETS[ws.robotId].visualMountHeight), -0.3, 0.8),
  ];

  const radial = Math.hypot(localTarget[0], localTarget[1]);
  const reachableByEnvelope = radial <= ws.maxReachM * 1.15;

  const ik = solveInverseKinematics(
    ws.robotId,
    ws.dhRows,
    { position: localTarget },
    ws.qHome
  );

  const qBest = ik.success ? ik.q : buildStationApproachQ(ws, Math.atan2(localTarget[1], localTarget[0]));
  const col = obstacles.length > 0 ? evaluateRobotCollisions(ws.dhRows, qBest, obstacles, ws.robotId) : null;
  const collisionFree = col ? !col.colliding : true;

  return {
    reachable: reachableByEnvelope || ik.success,
    distanceM: Math.hypot(dx, dy, targetWorldPos[2] - ws.worldPos[2]),
    collisionFree,
    candidateQ: qBest,
  };
}

function buildStationApproachQ(ws: RobotWorkstation, baseYaw: number): number[] {
  const out = [...ws.qHome];
  if (out.length >= 1) {
    const row0 = ws.dhRows[0];
    out[0] = row0.jointType === 'R' ? clamp(baseYaw, row0.min, row0.max) : out[0];
  }
  if (out.length >= 2 && ws.dhRows[1].jointType === 'R') {
    out[1] = clamp(ws.qHome[1] + 0.35, ws.dhRows[1].min, ws.dhRows[1].max);
  }
  if (out.length >= 3 && ws.dhRows[2].jointType === 'R') {
    out[2] = clamp(ws.qHome[2] - 0.35, ws.dhRows[2].min, ws.dhRows[2].max);
  } else if (out.length >= 3 && ws.dhRows[2].jointType === 'P') {
    out[2] = clamp(0.08, ws.dhRows[2].min, ws.dhRows[2].max);
  }
  return out;
}

/** Plans an actual smooth cubic trajectory for the robot executing a task (no teleportation). */
export function planWorkstationTaskMotion(
  ws: RobotWorkstation,
  targetWorldPos: Vec3,
  durationS: number
): void {
  const reach = checkWorkstationReachAndCollision(ws, targetWorldPos);
  const vMax = ws.dhRows.map((r) => (r.jointType === 'R' ? 2.6 : 0.7));
  const aMax = ws.dhRows.map((r) => (r.jointType === 'R' ? 5.5 : 1.8));
  const dur = Math.max(0.4, durationS);

  // Move from current q -> approach/work pose cleanly using real trajectory engine
  const plan = planMultiJointTrajectory({
    method: 'cubic',
    startQ: [...ws.q],
    targetQ: reach.candidateQ,
    duration: dur * 0.55,
    vMax,
    aMax,
    sampleCount: 30,
  });
  ws.activeTrajectory = plan;
  ws.trajElapsedS = 0;
}

/** Advances robot joint vector smoothly along planned trajectory or eases safely home. */
export function stepWorkstationKinematics(ws: RobotWorkstation, dt: number): Vec3 {
  if (ws.activeTrajectory && ws.state === 'executing') {
    ws.trajElapsedS += dt;
    const samples = ws.activeTrajectory.samples;
    if (samples.length > 0) {
      const idx = Math.min(samples.length - 1, Math.floor((ws.trajElapsedS / ws.activeTrajectory.duration) * (samples.length - 1)));
      ws.q = [...samples[idx].q];
    }
  } else if (ws.state === 'ready' || ws.state === 'idle') {
    // Smooth exponential return toward home posture
    const alpha = Math.min(1, dt * 3.5);
    ws.q = ws.q.map((val, idx) => val + ((ws.qHome[idx] ?? 0) - val) * alpha);
  }
  const fk = computeForwardKinematics(ws.dhRows, ws.q);
  const localEe = mat4ExtractP(fk.endEffector);
  const T_F_ws: Mat4 = mat4FromRAndP(rpyToMat3(0, 0, ws.yawRad), [
    ws.worldPos[0],
    ws.worldPos[1],
    ws.worldPos[2] + ROBOT_PRESETS[ws.robotId].visualMountHeight,
  ]);
  return [
    T_F_ws[0][0] * localEe[0] + T_F_ws[0][1] * localEe[1] + T_F_ws[0][2] * localEe[2] + T_F_ws[0][3],
    T_F_ws[1][0] * localEe[0] + T_F_ws[1][1] * localEe[1] + T_F_ws[1][2] * localEe[2] + T_F_ws[1][3],
    T_F_ws[2][0] * localEe[0] + T_F_ws[2][1] * localEe[1] + T_F_ws[2][2] * localEe[2] + T_F_ws[2][3],
  ];
}

export function createWorkstationsFromLayout(entities: FactoryEntitySpec[]): RobotWorkstation[] {
  return entities
    .filter((e) => e.kind === 'workstation' || e.kind === 'inspection' || e.kind === 'assembly' || e.kind === 'packaging')
    .filter((e) => e.kind === 'workstation')
    .map((e) => {
      const robotId: RobotId = e.robotModel ?? 'puma-560';
      const preset = ROBOT_PRESETS[robotId];
      const dh = cloneDHRows(preset.dh);
      const qHome = [...preset.readyPose];
      const caps: FactoryTaskKind[] =
        e.id.includes('sort') || robotId === 'scara'
          ? ['pick-place', 'sort', 'vision-inspect']
          : ['pick-place', 'assemble', 'qc-inspect', 'package'];
      return {
        id: e.id,
        name: e.name,
        robotId,
        dhRows: dh,
        worldPos: [...e.position] as Vec3,
        yawRad: e.yawRad,
        maxReachM: estimateWorkstationMaxReach(robotId),
        capabilities: caps,
        state: 'ready' as WorkstationState,
        q: [...qHome],
        qHome,
        activeJobId: null,
        activeMaterialId: null,
        activeOperationName: null,
        gripperClosed: false,
        holdingMaterialId: null,
        busyTimeS: 0,
        idleTimeS: 0,
        downTimeS: 0,
        completedOps: 0,
        faultCode: null,
        activeTrajectory: null,
        trajElapsedS: 0,
      };
    });
}
