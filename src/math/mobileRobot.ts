/**
 * Differential-Drive Mobile Robot Kinematics & Fixed-Timestep Simulation
 * Pure TypeScript, zero React/Zustand/Three.js/DOM dependencies.
 *
 * Coordinate Convention (World Floor Frame {W}):
 * - X_W right, Y_W forward-back on the floor plane, Z_W pointing upward.
 * - Robot pose q_base = (x, y, theta) [m, m, rad], with heading theta = 0 along +X_W.
 * - Wheel angular velocities: omegaL (left wheel), omegaR (right wheel) [rad/s].
 * - Forward kinematics:
 *     v     = (r / 2) * (omegaR + omegaL)    [m/s]
 *     omega = (r / L) * (omegaR - omegaL)    [rad/s]
 *   World-frame integration:
 *     xDot = v cos(theta),  yDot = v sin(theta),  thetaDot = omega
 */

import { Mat4, mat4FromRAndP, rpyToMat3, Vec3 } from './matrix';

export interface MobilePose2D {
  x: number; // m
  y: number; // m
  theta: number; // rad, wrapped to (-pi, pi]
}

export interface DiffDriveParams {
  wheelRadius: number; // r (m) > 0
  wheelSeparation: number; // L (m) > 0
  maxWheelSpeed: number; // rad/s > 0
  maxLinearSpeed: number; // m/s > 0
  maxAngularSpeed: number; // rad/s > 0
  chassisLength: number; // m > 0
  chassisWidth: number; // m > 0
  chassisHeight: number; // m > 0
  robotFootprintRadius: number; // m > 0 (conservative circumcircle for 2D C-space inflation)
  lidarMountOffset: Vec3; // [x, y, z] in Robot Body Frame {B} (m)
}

export type MobileControlMode = 'wheel-speeds' | 'twist';

export interface MobileCommand {
  mode: MobileControlMode;
  omegaL: number; // rad/s (used when mode === 'wheel-speeds')
  omegaR: number; // rad/s
  v: number; // m/s (used when mode === 'twist')
  omega: number; // rad/s
}

export interface MobileStateSnapshot {
  t: number;
  pose: MobilePose2D;
  v: number;
  omega: number;
  omegaL: number;
  omegaR: number;
  wheelAngleL: number;
  wheelAngleR: number;
}

export const DEFAULT_DIFF_DRIVE_PARAMS: DiffDriveParams = {
  wheelRadius: 0.08, // 8 cm wheel radius
  wheelSeparation: 0.36, // 36 cm track width
  maxWheelSpeed: 12.0, // rad/s (~0.96 m/s theoretical wheel rim)
  maxLinearSpeed: 0.85, // m/s
  maxAngularSpeed: 2.5, // rad/s
  chassisLength: 0.44,
  chassisWidth: 0.32,
  chassisHeight: 0.16,
  robotFootprintRadius: 0.28,
  lidarMountOffset: [0.14, 0.0, 0.21],
};

/** Wrap angle strictly into (-pi, pi]. */
export function wrapAngle(rad: number): number {
  if (!Number.isFinite(rad)) return 0;
  let a = (rad + Math.PI) % (2 * Math.PI);
  if (a <= 0) a += 2 * Math.PI;
  return a - Math.PI;
}

export function validateDiffDriveParams(params: DiffDriveParams): string | null {
  if (!Number.isFinite(params.wheelRadius) || params.wheelRadius <= 0) {
    return 'Wheel radius r must be strictly positive and finite.';
  }
  if (!Number.isFinite(params.wheelSeparation) || params.wheelSeparation <= 0) {
    return 'Wheel separation L must be strictly positive and finite.';
  }
  if (!Number.isFinite(params.maxWheelSpeed) || params.maxWheelSpeed <= 0) {
    return 'Max wheel speed must be strictly positive.';
  }
  if (!Number.isFinite(params.maxLinearSpeed) || params.maxLinearSpeed <= 0) {
    return 'Max linear speed must be strictly positive.';
  }
  if (!Number.isFinite(params.maxAngularSpeed) || params.maxAngularSpeed <= 0) {
    return 'Max angular speed must be strictly positive.';
  }
  if (!Number.isFinite(params.robotFootprintRadius) || params.robotFootprintRadius <= 0) {
    return 'Robot footprint radius must be strictly positive.';
  }
  return null;
}

/**
 * Forward differential-drive velocity kinematics:
 *   v     = (r / 2) * (omegaR + omegaL)
 *   omega = (r / L) * (omegaR - omegaL)
 */
export function wheelSpeedsToTwist(
  omegaL: number,
  omegaR: number,
  r: number,
  L: number
): { v: number; omega: number } {
  if (!Number.isFinite(r) || r <= 0 || !Number.isFinite(L) || L <= 0) {
    throw new Error('Invalid wheel radius or wheel separation.');
  }
  if (!Number.isFinite(omegaL) || !Number.isFinite(omegaR)) {
    throw new Error('Wheel velocities must be finite numbers.');
  }
  return {
    v: 0.5 * r * (omegaR + omegaL),
    omega: (r / L) * (omegaR - omegaL),
  };
}

/**
 * Inverse differential-drive velocity kinematics:
 *   omegaR = (2 v + omega L) / (2 r)
 *   omegaL = (2 v - omega L) / (2 r)
 */
export function twistToWheelSpeeds(
  v: number,
  omega: number,
  r: number,
  L: number
): { omegaL: number; omegaR: number } {
  if (!Number.isFinite(r) || r <= 0 || !Number.isFinite(L) || L <= 0) {
    throw new Error('Invalid wheel radius or wheel separation.');
  }
  if (!Number.isFinite(v) || !Number.isFinite(omega)) {
    throw new Error('Twist velocities must be finite numbers.');
  }
  return {
    omegaL: (v - 0.5 * L * omega) / r,
    omegaR: (v + 0.5 * L * omega) / r,
  };
}

/** Resolves a mobile command while uniformly respecting wheel, linear, and angular actuator limits. */
export function resolveClampedMobileCommand(
  cmd: MobileCommand,
  params: DiffDriveParams
): { v: number; omega: number; omegaL: number; omegaR: number; saturated: boolean } {
  const err = validateDiffDriveParams(params);
  if (err) throw new Error(err);

  let omegaL = 0;
  let omegaR = 0;
  if (cmd.mode === 'wheel-speeds') {
    if (!Number.isFinite(cmd.omegaL) || !Number.isFinite(cmd.omegaR)) {
      throw new Error('Commanded wheel speeds must be finite.');
    }
    omegaL = cmd.omegaL;
    omegaR = cmd.omegaR;
  } else {
    if (!Number.isFinite(cmd.v) || !Number.isFinite(cmd.omega)) {
      throw new Error('Commanded linear and angular velocities must be finite.');
    }
    const w = twistToWheelSpeeds(cmd.v, cmd.omega, params.wheelRadius, params.wheelSeparation);
    omegaL = w.omegaL;
    omegaR = w.omegaR;
  }

  let saturated = false;
  // 1. Clamp individual wheel limits proportionally to preserve curvature when over maxWheelSpeed
  const peakW = Math.max(Math.abs(omegaL), Math.abs(omegaR));
  if (peakW > params.maxWheelSpeed) {
    const scale = params.maxWheelSpeed / peakW;
    omegaL *= scale;
    omegaR *= scale;
    saturated = true;
  }

  let { v, omega } = wheelSpeedsToTwist(omegaL, omegaR, params.wheelRadius, params.wheelSeparation);
  // 2. Enforce linear & angular body limits
  if (Math.abs(v) > params.maxLinearSpeed) {
    v = Math.sign(v) * params.maxLinearSpeed;
    saturated = true;
  }
  if (Math.abs(omega) > params.maxAngularSpeed) {
    omega = Math.sign(omega) * params.maxAngularSpeed;
    saturated = true;
  }
  const adjusted = twistToWheelSpeeds(v, omega, params.wheelRadius, params.wheelSeparation);
  omegaL = adjusted.omegaL;
  omegaR = adjusted.omegaR;

  return { v, omega, omegaL, omegaR, saturated };
}

/**
 * Integrates one fixed timestep dt using 4th-order Runge-Kutta (RK4) for unicycle kinematics:
 *   xDot = v cos(theta), yDot = v sin(theta), thetaDot = omega
 * Under constant zero-order-hold (v, omega) across [0, dt].
 */
export function stepDiffDriveRK4(
  pose: MobilePose2D,
  v: number,
  omega: number,
  dt: number
): MobilePose2D {
  if (!Number.isFinite(dt) || dt <= 0 || dt > 0.25) {
    throw new Error('Integration timestep dt must satisfy 0 < dt <= 0.25 s.');
  }
  if (
    !Number.isFinite(pose.x) ||
    !Number.isFinite(pose.y) ||
    !Number.isFinite(pose.theta) ||
    !Number.isFinite(v) ||
    !Number.isFinite(omega)
  ) {
    throw new Error('Pose and velocities must be finite numbers.');
  }

  const th0 = pose.theta;
  const k1x = v * Math.cos(th0);
  const k1y = v * Math.sin(th0);

  const thMid1 = th0 + 0.5 * dt * omega;
  const k2x = v * Math.cos(thMid1);
  const k2y = v * Math.sin(thMid1);

  const k3x = k2x;
  const k3y = k2y;

  const thEnd = th0 + dt * omega;
  const k4x = v * Math.cos(thEnd);
  const k4y = v * Math.sin(thEnd);

  return {
    x: pose.x + (dt / 6) * (k1x + 2 * k2x + 2 * k3x + k4x),
    y: pose.y + (dt / 6) * (k1y + 2 * k2y + 2 * k3y + k4y),
    theta: wrapAngle(thEnd),
  };
}

/** Converts a 2D mobile pose {x, y, theta} to an SE(3) matrix in World {W} at height zOffset. */
export function mobilePoseToMat4(pose: MobilePose2D, zOffset = 0): Mat4 {
  return mat4FromRAndP(rpyToMat3(0, 0, pose.theta), [pose.x, pose.y, zOffset]);
}

/** Transforms a 2D point from Robot Body Frame {B} into World Frame {W}. */
export function bodyPointToWorld2D(
  pose: MobilePose2D,
  localX: number,
  localY: number
): [number, number] {
  const c = Math.cos(pose.theta);
  const s = Math.sin(pose.theta);
  return [pose.x + c * localX - s * localY, pose.y + s * localX + c * localY];
}

/** Runs a full deterministic fixed-step simulation for constant wheel/twist command. */
export function simulateDiffDriveConstant(params: {
  initialPose: MobilePose2D;
  command: MobileCommand;
  robotParams?: DiffDriveParams;
  durationSec: number;
  dt?: number;
}): {
  status: 'ok' | 'invalid';
  reason?: string;
  history: MobileStateSnapshot[];
  finalPose: MobilePose2D;
} {
  const robotParams = params.robotParams ?? DEFAULT_DIFF_DRIVE_PARAMS;
  const err = validateDiffDriveParams(robotParams);
  if (err) {
    return { status: 'invalid', reason: err, history: [], finalPose: params.initialPose };
  }
  const dt = params.dt ?? 0.02;
  if (!Number.isFinite(dt) || dt <= 0 || dt > 0.2) {
    return {
      status: 'invalid',
      reason: 'Simulation timestep must be in (0, 0.2] s.',
      history: [],
      finalPose: params.initialPose,
    };
  }
  if (!Number.isFinite(params.durationSec) || params.durationSec <= 0 || params.durationSec > 120) {
    return {
      status: 'invalid',
      reason: 'Simulation duration must be in (0, 120] s.',
      history: [],
      finalPose: params.initialPose,
    };
  }

  let resolved;
  try {
    resolved = resolveClampedMobileCommand(params.command, robotParams);
  } catch (e) {
    return {
      status: 'invalid',
      reason: e instanceof Error ? e.message : 'Invalid velocity command.',
      history: [],
      finalPose: params.initialPose,
    };
  }

  const steps = Math.max(1, Math.round(params.durationSec / dt));
  const history: MobileStateSnapshot[] = [];
  let pose: MobilePose2D = {
    x: params.initialPose.x,
    y: params.initialPose.y,
    theta: wrapAngle(params.initialPose.theta),
  };
  let wheelAngleL = 0;
  let wheelAngleR = 0;

  history.push({
    t: 0,
    pose,
    v: resolved.v,
    omega: resolved.omega,
    omegaL: resolved.omegaL,
    omegaR: resolved.omegaR,
    wheelAngleL,
    wheelAngleR,
  });

  for (let i = 1; i <= steps; i++) {
    pose = stepDiffDriveRK4(pose, resolved.v, resolved.omega, dt);
    wheelAngleL += resolved.omegaL * dt;
    wheelAngleR += resolved.omegaR * dt;
    history.push({
      t: Number((i * dt).toFixed(4)),
      pose,
      v: resolved.v,
      omega: resolved.omega,
      omegaL: resolved.omegaL,
      omegaR: resolved.omegaR,
      wheelAngleL,
      wheelAngleR,
    });
  }

  return {
    status: 'ok',
    history,
    finalPose: pose,
  };
}
