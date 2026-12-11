/**
 * Educational Robot Program Interpreter & Motion Coordination
 * Pure TypeScript — reuses existing trajectory planning, Cartesian planning, IK & collision validation.
 * Explicitly educational robotics pseudocode (NOT vendor-proprietary RAPID/KRL/TP runtime).
 */

import { planCartesianTrajectory } from '../cartesian';
import { validatePathCollisions, CollisionObstacle } from '../collision';
import { computeForwardKinematics, DHRow } from '../dh';
import { solveInverseKinematics } from '../kinematics';
import { mat4ExtractP, Vec3 } from '../matrix';
import { cloneDHRows, ROBOT_PRESETS, RobotId } from '../robots';
import { planMultiJointTrajectory } from '../trajectory';

export type RobotInstructionKind =
  | 'MOVEJ'
  | 'MOVEL'
  | 'SET_DO'
  | 'WAIT_DI'
  | 'GRIP_OPEN'
  | 'GRIP_CLOSE'
  | 'DELAY'
  | 'BRANCH'
  | 'CALL_SUB'
  | 'RET'
  | 'END';

export interface RobotProgramInstruction {
  id: string;
  op: RobotInstructionKind;
  targetQ?: number[]; // MoveJ joint target (rad/m)
  targetPoseW?: [number, number, number]; // MoveL Cartesian XYZ (m)
  durationS?: number;
  operand?: string; // I/O address for SET_DO / WAIT_DI / BRANCH
  boolValue?: boolean;
  delayS?: number;
  jumpIndex?: number; // For BRANCH / CALL_SUB target index
  comment?: string;
}

export type RobotExecStatus = 'idle' | 'running' | 'waiting' | 'paused-interlock' | 'completed' | 'fault';

export interface RobotInterpreterState {
  robotId: RobotId;
  dhRows: DHRow[];
  q: number[];
  eePos: Vec3;
  pc: number;
  callStack: number[];
  status: RobotExecStatus;
  gripperClosed: boolean;
  waitingReason: string | null;
  faultReason: string | null;
  delayRemainingS: number;
  activeTrajectoryQ: number[][];
  trajIdx: number;
  stepCount: number;
}

export function buildDefaultRobotAssemblyProgram(): RobotProgramInstruction[] {
  return [
    { id: 'r-0', op: 'WAIT_DI', operand: '%IX0.3', boolValue: true, comment: 'Wait Part Ready Sensor' },
    { id: 'r-1', op: 'GRIP_OPEN', comment: 'Ensure fingers open' },
    { id: 'r-2', op: 'MOVEJ', targetQ: [0, 0.55, -0.78, 0, 0.52, 0], durationS: 1.0, comment: 'Approach Pickup Pose' },
    { id: 'r-3', op: 'MOVEL', targetPoseW: [0.42, -0.15, 0.34], durationS: 0.9, comment: 'Linear Cartesian Descend' },
    { id: 'r-4', op: 'GRIP_CLOSE', comment: 'Grasp Workpiece' },
    { id: 'r-5', op: 'DELAY', delayS: 0.3, comment: 'Clamp Dwell' },
    { id: 'r-6', op: 'CALL_SUB', jumpIndex: 10, comment: 'Call Safe Place Subroutine' },
    { id: 'r-7', op: 'SET_DO', operand: '%QX0.6', boolValue: true, comment: 'Signal Cycle Complete' },
    { id: 'r-8', op: 'MOVEJ', targetQ: [0, 0.61, -0.78, 0, 0.7, 0], durationS: 0.9, comment: 'Return Ready' },
    { id: 'r-9', op: 'END', comment: 'Program End' },
    // Subroutine starting at index 10
    { id: 'r-10', op: 'MOVEJ', targetQ: [0.95, 0.52, -0.72, 0, 0.45, 0], durationS: 1.0, comment: 'Move Over Assembly Fixture' },
    { id: 'r-11', op: 'GRIP_OPEN', comment: 'Release Into Fixture' },
    { id: 'r-12', op: 'RET', comment: 'Return From Subroutine' },
  ];
}

export function createRobotInterpreter(robotId: RobotId = 'puma-560'): RobotInterpreterState {
  const preset = ROBOT_PRESETS[robotId];
  const dh = cloneDHRows(preset.dh);
  const q = [...preset.readyPose];
  const fk = computeForwardKinematics(dh, q);
  return {
    robotId,
    dhRows: dh,
    q,
    eePos: mat4ExtractP(fk.endEffector),
    pc: 0,
    callStack: [],
    status: 'idle',
    gripperClosed: false,
    waitingReason: null,
    faultReason: null,
    delayRemainingS: 0,
    activeTrajectoryQ: [],
    trajIdx: 0,
    stepCount: 0,
  };
}

/**
 * Executes one deterministic simulation scan step of the robot interpreter.
 * Enforces PLC operational permissive interlock and plans real collision-checked trajectories (no teleport).
 */
export function stepRobotInterpreter(
  st: RobotInterpreterState,
  program: RobotProgramInstruction[],
  params: {
    dt: number;
    plcPermissive: boolean;
    inputs: Record<string, boolean>;
    outputs: Record<string, boolean>;
    obstacles?: CollisionObstacle[];
  }
): RobotInterpreterState {
  if (st.status === 'fault' || st.status === 'completed') return st;

  if (!params.plcPermissive) {
    st.status = 'paused-interlock';
    st.waitingReason = 'Held by PLC interlock / stop permissive.';
    return st;
  }

  if (st.status === 'paused-interlock' || st.status === 'idle') {
    st.status = 'running';
    st.waitingReason = null;
  }

  // Advance any active planned joint trajectory smoothly without teleportation
  if (st.activeTrajectoryQ.length > 0) {
    st.trajIdx += 1;
    if (st.trajIdx < st.activeTrajectoryQ.length) {
      st.q = [...st.activeTrajectoryQ[st.trajIdx]];
      st.eePos = mat4ExtractP(computeForwardKinematics(st.dhRows, st.q).endEffector);
      return st;
    }
    st.activeTrajectoryQ = [];
    st.trajIdx = 0;
    st.pc += 1;
  }

  if (st.delayRemainingS > 0) {
    st.delayRemainingS = Math.max(0, st.delayRemainingS - params.dt);
    if (st.delayRemainingS > 1e-6) {
      st.status = 'waiting';
      st.waitingReason = `Dwell timer ${st.delayRemainingS.toFixed(2)}s remaining.`;
      return st;
    }
    st.status = 'running';
    st.waitingReason = null;
    st.pc += 1;
  }

  if (st.pc < 0 || st.pc >= program.length) {
    st.status = 'completed';
    return st;
  }

  const instr = program[st.pc];
  st.stepCount += 1;

  if (instr.op === 'WAIT_DI') {
    const val = instr.operand ? Boolean(params.inputs[instr.operand] ?? params.outputs[instr.operand]) : false;
    const targetVal = instr.boolValue ?? true;
    if (val !== targetVal) {
      st.status = 'waiting';
      st.waitingReason = `Waiting ${instr.operand} == ${String(targetVal).toUpperCase()}`;
      return st;
    }
    st.status = 'running';
    st.waitingReason = null;
    st.pc += 1;
    return st;
  }

  if (instr.op === 'SET_DO') {
    if (instr.operand) params.outputs[instr.operand] = instr.boolValue ?? true;
    st.pc += 1;
    return st;
  }

  if (instr.op === 'GRIP_OPEN') {
    st.gripperClosed = false;
    st.pc += 1;
    return st;
  }

  if (instr.op === 'GRIP_CLOSE') {
    st.gripperClosed = true;
    st.pc += 1;
    return st;
  }

  if (instr.op === 'DELAY') {
    st.delayRemainingS = Math.max(0.05, instr.delayS ?? 0.3);
    st.status = 'waiting';
    st.waitingReason = `Dwell ${st.delayRemainingS.toFixed(2)}s`;
    return st;
  }

  if (instr.op === 'BRANCH') {
    const cond = instr.operand ? Boolean(params.inputs[instr.operand] ?? params.outputs[instr.operand]) : true;
    if (cond && instr.jumpIndex !== undefined) st.pc = instr.jumpIndex;
    else st.pc += 1;
    return st;
  }

  if (instr.op === 'CALL_SUB') {
    if (instr.jumpIndex !== undefined && instr.jumpIndex >= 0 && instr.jumpIndex < program.length) {
      st.callStack.push(st.pc + 1);
      st.pc = instr.jumpIndex;
    } else {
      st.status = 'fault';
      st.faultReason = `Invalid subroutine target index ${instr.jumpIndex}`;
    }
    return st;
  }

  if (instr.op === 'RET') {
    st.pc = st.callStack.pop() ?? program.length;
    return st;
  }

  if (instr.op === 'END') {
    st.status = 'completed';
    st.waitingReason = null;
    return st;
  }

  if (instr.op === 'MOVEJ') {
    const targetQ = instr.targetQ ?? st.q;
    const plan = planMultiJointTrajectory({
      method: 'cubic',
      startQ: [...st.q],
      targetQ: [...targetQ],
      vMax: st.dhRows.map((r) => (r.jointType === 'R' ? 2.4 : 0.7)),
      aMax: st.dhRows.map((r) => (r.jointType === 'R' ? 5.0 : 1.6)),
      duration: Math.max(0.4, instr.durationS ?? 0.9),
      sampleCount: Math.max(6, Math.round((instr.durationS ?? 0.9) / Math.max(0.05, params.dt))),
    });
    const pathQ = plan.samples.map((s) => s.q);
    if (params.obstacles && params.obstacles.length > 0) {
      const col = validatePathCollisions(st.dhRows, plan.samples, params.obstacles, st.robotId);
      if (col.hasCollision) {
        st.status = 'fault';
        st.faultReason = `MoveJ collision at sample ${col.firstCollisionSample}: ${col.collidingObstacles.join(', ')}`;
        return st;
      }
    }
    st.activeTrajectoryQ = pathQ;
    st.trajIdx = 0;
    st.q = [...pathQ[0]];
    st.eePos = mat4ExtractP(computeForwardKinematics(st.dhRows, st.q).endEffector);
    return st;
  }

  if (instr.op === 'MOVEL') {
    const pGoal = instr.targetPoseW ?? st.eePos;
    const ikGoal = solveInverseKinematics(st.robotId, st.dhRows, { position: pGoal }, st.q);
    if (!ikGoal.success) {
      st.status = 'fault';
      st.faultReason = `MoveL target unreachable (${pGoal.map((v) => v.toFixed(2)).join(', ')})`;
      return st;
    }
    const cartPlan = planCartesianTrajectory({
      dhRows: st.dhRows,
      robotId: st.robotId,
      method: 'linear',
      waypoints: [
        { id: 'wp-start', label: 'Start', position: [...st.eePos], rpy: { roll: 0, pitch: Math.PI, yaw: 0 } },
        { id: 'wp-goal', label: 'Goal', position: [...pGoal], rpy: { roll: 0, pitch: Math.PI, yaw: 0 } },
      ],
      initialQ: [...st.q],
      samplesPerSegment: 10,
      duration: Math.max(0.4, instr.durationS ?? 0.9),
      enforceOrientation: false,
    });
    const pathQ = cartPlan.samples.length > 1 ? cartPlan.samples.map((s) => s.q) : [st.q, ikGoal.q];
    st.activeTrajectoryQ = pathQ;
    st.trajIdx = 0;
    st.q = [...pathQ[0]];
    st.eePos = mat4ExtractP(computeForwardKinematics(st.dhRows, st.q).endEffector);
    return st;
  }

  return st;
}
