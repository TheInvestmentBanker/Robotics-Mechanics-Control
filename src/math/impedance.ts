/**
 * Cartesian Impedance & Virtual Surface Interaction Engine
 * Pure TypeScript, zero React/Zustand/Three.js/DOM dependencies.
 *
 * Implements the educational Cartesian impedance model:
 *   M_d * ẍ + B_d * ẋ + K_d * (x - x_d) = F_ext
 * coupled with a one-sided spring-damper contact wall:
 *   When axis position > wallPos (or < depending on normal):
 *     F_contact = K_env * penetration - B_env * v_into_wall
 *   mapped to joint torques via Jacobian transpose: τ_imp = J_v(q)^T * F_cmd
 *
 * Scope & Honesty Note:
 * - Simulates linearized/idealized task-space impedance dynamics coupled with J^T wrench mapping
 *   rather than full impact impulse / Coulomb rigid-body contact restitution.
 */

import { computeForwardKinematics, DHRow } from './dh';
import { computeGeometricJacobian } from './kinematics';
import { clamp, Vec3 } from './matrix';

export interface ImpedanceParams {
  dhRows: DHRow[];
  qRefPose: number[]; // reference robot pose used to evaluate J(q) for tau = J^T F
  desiredPosition: Vec3; // x_d in Base/World frame (m)
  initialPosition: Vec3; // x(0) (m)
  Md: Vec3; // Virtual inertia along X, Y, Z (kg)
  Bd: Vec3; // Virtual damping (N*s/m)
  Kd: Vec3; // Virtual stiffness (N/m)
  wallEnabled: boolean;
  wallAxis: 'x' | 'y' | 'z';
  /** Wall boundary coordinate along wallAxis; contact occurs for x[axis] <= wallCoordinate (floor/table style) when wallNormalPositive is true */
  wallCoordinate: number;
  wallNormalPositive?: boolean;
  envStiffness: number; // K_env (N/m)
  envDamping: number; // B_env (N*s/m)
  externalImpulseForce?: Vec3; // Optional step external disturbance (N)
  duration: number; // s
  dt?: number; // fixed RK4 timestep (s)
}

export interface ImpedanceSample {
  t: number;
  position: Vec3;
  velocity: Vec3;
  desiredPosition: Vec3;
  contactForce: Vec3; // F_ext applied ON virtual mass by wall (N)
  impedanceForce: Vec3; // K_d(x_d - x) - B_d xDot (N)
  mappedJointTorque: number[]; // J_v(q)^T * impedanceForce (N*m or N)
  penetrationM: number;
}

export interface ImpedanceSimResult {
  status: 'completed' | 'invalid-params' | 'unstable-timestep';
  statusMessage: string;
  dt: number;
  duration: number;
  samples: ImpedanceSample[];
  maxPenetrationM: number;
  peakContactForceN: number;
  steadyStatePosition: Vec3;
  steadyStateErrorM: number;
  naturalFreqHz: Vec3;
  dampingRatio: Vec3;
  warnings: string[];
}

/**
 * Integrates 3-DOF Cartesian impedance mass-spring-damper dynamics against an optional
 * one-sided compliant environment wall via fixed-timestep RK4 and maps forces via τ = J_v(q)^T F.
 */
export function simulateCartesianImpedance(params: ImpedanceParams): ImpedanceSimResult {
  const dt = clamp(params.dt ?? 0.002, 0.0002, 0.02);
  const duration = clamp(params.duration, 0.2, 10.0);
  const steps = Math.max(10, Math.round(duration / dt));
  const stride = Math.max(1, Math.floor(steps / 200));

  for (let i = 0; i < 3; i++) {
    if (
      !Number.isFinite(params.Md[i]) ||
      params.Md[i] <= 0 ||
      !Number.isFinite(params.Bd[i]) ||
      params.Bd[i] < 0 ||
      !Number.isFinite(params.Kd[i]) ||
      params.Kd[i] < 0
    ) {
      return {
        status: 'invalid-params',
        statusMessage: 'Invalid impedance gains: Md must be > 0, and Bd, Kd must be finite and >= 0.',
        dt,
        duration,
        samples: [],
        maxPenetrationM: 0,
        peakContactForceN: 0,
        steadyStatePosition: [...params.initialPosition] as Vec3,
        steadyStateErrorM: NaN,
        naturalFreqHz: [0, 0, 0],
        dampingRatio: [0, 0, 0],
        warnings: ['Invalid virtual mass, damping, or stiffness parameters rejected.'],
      };
    }
  }

  if (
    params.wallEnabled &&
    (!Number.isFinite(params.envStiffness) ||
      params.envStiffness < 0 ||
      !Number.isFinite(params.envDamping) ||
      params.envDamping < 0)
  ) {
    return {
      status: 'invalid-params',
      statusMessage: 'Environment contact stiffness and damping must be >= 0.',
      dt,
      duration,
      samples: [],
      maxPenetrationM: 0,
      peakContactForceN: 0,
      steadyStatePosition: [...params.initialPosition] as Vec3,
      steadyStateErrorM: NaN,
      naturalFreqHz: [0, 0, 0],
      dampingRatio: [0, 0, 0],
      warnings: ['Invalid environment wall parameters.'],
    };
  }

  const naturalFreqHz: Vec3 = [0, 1, 2].map(
    (i) => Math.sqrt(params.Kd[i] / params.Md[i]) / (2 * Math.PI)
  ) as Vec3;
  const dampingRatio: Vec3 = [0, 1, 2].map((i) => {
    const denom = 2 * Math.sqrt(params.Kd[i] * params.Md[i]);
    return denom > 1e-8 ? params.Bd[i] / denom : 0;
  }) as Vec3;

  // Check explicit RK4 linear stability bound: max_wn_combined * dt <= 2.4
  const axisIdx = params.wallAxis === 'x' ? 0 : params.wallAxis === 'y' ? 1 : 2;
  const maxStiffTotal = params.Kd[axisIdx] + (params.wallEnabled ? params.envStiffness : 0);
  const maxWn = Math.sqrt(maxStiffTotal / Math.min(...params.Md));
  const warnings: string[] = [];
  if (maxWn * dt > 2.2) {
    return {
      status: 'unstable-timestep',
      statusMessage: `Stiffness-to-inertia ratio exceeds explicit RK4 stability (ωn·dt = ${(maxWn * dt).toFixed(2)} > 2.2). Lower stiffness or decrease dt.`,
      dt,
      duration,
      samples: [],
      maxPenetrationM: 0,
      peakContactForceN: 0,
      steadyStatePosition: [...params.initialPosition] as Vec3,
      steadyStateErrorM: NaN,
      naturalFreqHz,
      dampingRatio,
      warnings: ['Explicit RK4 stability limit exceeded; increase Md or decrease K_env / dt.'],
    };
  }

  const J = computeGeometricJacobian(params.dhRows, params.qRefPose);
  const n = params.dhRows.length;
  const mapForceToTorque = (force: Vec3): number[] => {
    // J_v is top 3 rows of geometric Jacobian (3 x n); tau = J_v^T * F
    const tau = new Array<number>(n).fill(0);
    for (let col = 0; col < n; col++) {
      tau[col] = J[0][col] * force[0] + J[1][col] * force[1] + J[2][col] * force[2];
    }
    return tau;
  };

  const normalSign = params.wallNormalPositive === false ? -1 : 1;

  const evalWallContact = (pos: Vec3, vel: Vec3): { force: Vec3; penetration: number } => {
    if (!params.wallEnabled) return { force: [0, 0, 0], penetration: 0 };
    // Penetration occurs when normalSign*(pos[axis] - wallCoord) < 0 (e.g. z < z_wall)
    const signedGap = normalSign * (pos[axisIdx] - params.wallCoordinate);
    if (signedGap >= 0) return { force: [0, 0, 0], penetration: 0 };

    const penetration = -signedGap;
    const vNormal = normalSign * vel[axisIdx];
    // Unilateral contact force (no tension pull >= 0)
    const fn = Math.max(0, params.envStiffness * penetration - params.envDamping * vNormal);
    const f: Vec3 = [0, 0, 0];
    f[axisIdx] = normalSign * fn;
    return { force: f, penetration };
  };

  const evalAccel = (pos: Vec3, vel: Vec3): Vec3 => {
    const wall = evalWallContact(pos, vel);
    const ext = params.externalImpulseForce ?? [0, 0, 0];
    return [0, 1, 2].map((i) => {
      const fImp = params.Kd[i] * (params.desiredPosition[i] - pos[i]) - params.Bd[i] * vel[i];
      return (fImp + wall.force[i] + ext[i]) / params.Md[i];
    }) as Vec3;
  };

  let pos: Vec3 = [...params.initialPosition] as Vec3;
  let vel: Vec3 = [0, 0, 0];
  let maxPenetrationM = 0;
  let peakContactForceN = 0;
  const samples: ImpedanceSample[] = [];

  for (let k = 0; k <= steps; k++) {
    const t = k * dt;
    const wall = evalWallContact(pos, vel);
    const fMag = Math.hypot(wall.force[0], wall.force[1], wall.force[2]);
    maxPenetrationM = Math.max(maxPenetrationM, wall.penetration);
    peakContactForceN = Math.max(peakContactForceN, fMag);

    if (k % stride === 0 || k === steps) {
      const impedanceForce: Vec3 = [
        params.Kd[0] * (params.desiredPosition[0] - pos[0]) - params.Bd[0] * vel[0],
        params.Kd[1] * (params.desiredPosition[1] - pos[1]) - params.Bd[1] * vel[1],
        params.Kd[2] * (params.desiredPosition[2] - pos[2]) - params.Bd[2] * vel[2],
      ];
      samples.push({
        t,
        position: [...pos] as Vec3,
        velocity: [...vel] as Vec3,
        desiredPosition: [...params.desiredPosition] as Vec3,
        contactForce: wall.force,
        impedanceForce,
        mappedJointTorque: mapForceToTorque(impedanceForce),
        penetrationM: wall.penetration,
      });
    }

    if (k === steps) break;

    const k1v = [...vel] as Vec3;
    const k1a = evalAccel(pos, vel);

    const p2: Vec3 = [pos[0] + 0.5 * dt * k1v[0], pos[1] + 0.5 * dt * k1v[1], pos[2] + 0.5 * dt * k1v[2]];
    const v2: Vec3 = [vel[0] + 0.5 * dt * k1a[0], vel[1] + 0.5 * dt * k1a[1], vel[2] + 0.5 * dt * k1a[2]];
    const k2a = evalAccel(p2, v2);

    const p3: Vec3 = [pos[0] + 0.5 * dt * v2[0], pos[1] + 0.5 * dt * v2[1], pos[2] + 0.5 * dt * v2[2]];
    const v3: Vec3 = [vel[0] + 0.5 * dt * k2a[0], vel[1] + 0.5 * dt * k2a[1], vel[2] + 0.5 * dt * k2a[2]];
    const k3a = evalAccel(p3, v3);

    const p4: Vec3 = [pos[0] + dt * v3[0], pos[1] + dt * v3[1], pos[2] + dt * v3[2]];
    const v4: Vec3 = [vel[0] + dt * k3a[0], vel[1] + dt * k3a[1], vel[2] + dt * k3a[2]];
    const k4a = evalAccel(p4, v4);

    pos = [
      pos[0] + (dt / 6) * (k1v[0] + 2 * v2[0] + 2 * v3[0] + v4[0]),
      pos[1] + (dt / 6) * (k1v[1] + 2 * v2[1] + 2 * v3[1] + v4[1]),
      pos[2] + (dt / 6) * (k1v[2] + 2 * v2[2] + 2 * v3[2] + v4[2]),
    ];
    vel = [
      vel[0] + (dt / 6) * (k1a[0] + 2 * k2a[0] + 2 * k3a[0] + k4a[0]),
      vel[1] + (dt / 6) * (k1a[1] + 2 * k2a[1] + 2 * k3a[1] + k4a[1]),
      vel[2] + (dt / 6) * (k1a[2] + 2 * k2a[2] + 2 * k3a[2] + k4a[2]),
    ];
  }

  const ssErr = Math.hypot(
    pos[0] - params.desiredPosition[0],
    pos[1] - params.desiredPosition[1],
    pos[2] - params.desiredPosition[2]
  );

  if (dampingRatio.some((z) => z < 0.35)) {
    warnings.push('Underdamped impedance parameters (ζ < 0.35) produce noticeable contact bounce/oscillation.');
  }

  return {
    status: 'completed',
    statusMessage: `Impedance RK4 (${steps} steps, dt=${(dt * 1000).toFixed(1)} ms): steady offset ${(ssErr * 1000).toFixed(1)} mm, peak wall force ${peakContactForceN.toFixed(1)} N.`,
    dt,
    duration,
    samples,
    maxPenetrationM,
    peakContactForceN,
    steadyStatePosition: pos,
    steadyStateErrorM: ssErr,
    naturalFreqHz,
    dampingRatio,
    warnings,
  };
}

export function computeEndEffectorForceFromImpedance(
  dhRows: DHRow[],
  q: number[],
  xDesired: Vec3,
  xDot: Vec3,
  Kd: Vec3,
  Bd: Vec3
): { eePos: Vec3; forceCmd: Vec3; jointTorques: number[] } {
  const fk = computeForwardKinematics(dhRows, q);
  const eePos = fk.position;
  const forceCmd: Vec3 = [
    Kd[0] * (xDesired[0] - eePos[0]) - Bd[0] * xDot[0],
    Kd[1] * (xDesired[1] - eePos[1]) - Bd[1] * xDot[1],
    Kd[2] * (xDesired[2] - eePos[2]) - Bd[2] * xDot[2],
  ];
  const J = computeGeometricJacobian(dhRows, q);
  const tau = dhRows.map((_, c) => J[0][c] * forceCmd[0] + J[1][c] * forceCmd[1] + J[2][c] * forceCmd[2]);
  return { eePos, forceCmd, jointTorques: tau };
}
