/**
 * Standard Denavit-Hartenberg (SDH) Convention Kinematics
 * Convention: A_i = Rot_z(theta_i) * Trans_z(d_i) * Trans_x(a_i) * Rot_x(alpha_i)
 * References: Spong, Hutchinson & Vidyasagar (Robot Modeling and Control);
 *             Paul (1981); Corke (Robotics, Vision & Control).
 */

import {
  extractRPY,
  Mat4,
  mat4ExtractP,
  mat4Identity,
  mat4Multiply,
  mat4RotX,
  mat4RotZ,
  mat4Trans,
  Vec3,
} from './matrix';

export type JointType = 'R' | 'P';

export interface DHRow {
  id: string;
  name: string;
  jointType: JointType;
  /** Fixed angular offset added to joint variable q for revolute joints, or fixed theta for prismatic joints (rad). */
  thetaOffset: number;
  /** Fixed link offset d for revolute joints, or base offset added to q for prismatic joints (m). */
  dOffset: number;
  /** Link length a_i along x_i (m). */
  a: number;
  /** Link twist alpha_i about x_i (rad). */
  alpha: number;
  /** Joint lower limit (rad for R, m for P). */
  min: number;
  /** Joint upper limit (rad for R, m for P). */
  max: number;
  /** Default home joint value (rad for R, m for P). */
  home: number;
}

export interface EffectiveDHParams {
  theta: number;
  d: number;
  a: number;
  alpha: number;
}

export interface DHFactors {
  index: number;
  effective: EffectiveDHParams;
  rotZ: Mat4;
  transZ: Mat4;
  transX: Mat4;
  rotX: Mat4;
  A: Mat4;
}

export interface ForwardKinematicsResult {
  linkTransforms: Mat4[]; // A_1 ... A_n
  cumulativeTransforms: Mat4[]; // T_0^0 = I, T_0^1 ... T_0^n
  endEffector: Mat4; // T_0^n
  origins: Vec3[]; // o_0 ... o_n in base frame {0}
  zAxes: Vec3[]; // z_0 ... z_n unit vectors in base frame {0}
  position: Vec3;
  rpy: { roll: number; pitch: number; yaw: number };
  factors: DHFactors[];
}

export function effectiveDHValues(row: DHRow, qVal: number): EffectiveDHParams {
  if (row.jointType === 'R') {
    return {
      theta: qVal + row.thetaOffset,
      d: row.dOffset,
      a: row.a,
      alpha: row.alpha,
    };
  }
  return {
    theta: row.thetaOffset,
    d: qVal + row.dOffset,
    a: row.a,
    alpha: row.alpha,
  };
}

/**
 * Exact Standard DH homogeneous transformation matrix A_i:
 * A_i = Rot_z(theta) * Trans_z(d) * Trans_x(a) * Rot_x(alpha)
 */
export function dhMatrix(theta: number, d: number, a: number, alpha: number): Mat4 {
  const ct = Math.cos(theta);
  const st = Math.sin(theta);
  const ca = Math.cos(alpha);
  const sa = Math.sin(alpha);
  return [
    [ct, -st * ca, st * sa, a * ct],
    [st, ct * ca, -ct * sa, a * st],
    [0, sa, ca, d],
    [0, 0, 0, 1],
  ];
}

export function dhFactors(index: number, effective: EffectiveDHParams): DHFactors {
  const rotZ = mat4RotZ(effective.theta);
  const transZ = mat4Trans(0, 0, effective.d);
  const transX = mat4Trans(effective.a, 0, 0);
  const rotX = mat4RotX(effective.alpha);
  const A = dhMatrix(effective.theta, effective.d, effective.a, effective.alpha);
  return { index, effective, rotZ, transZ, transX, rotX, A };
}

export function computeForwardKinematics(dhRows: DHRow[], q: number[]): ForwardKinematicsResult {
  const linkTransforms: Mat4[] = [];
  const cumulativeTransforms: Mat4[] = [mat4Identity()];
  const origins: Vec3[] = [[0, 0, 0]];
  const zAxes: Vec3[] = [[0, 0, 1]];
  const factors: DHFactors[] = [];

  let T = mat4Identity();

  for (let i = 0; i < dhRows.length; i++) {
    const qVal = q[i] ?? dhRows[i].home;
    const eff = effectiveDHValues(dhRows[i], qVal);
    const f = dhFactors(i + 1, eff);
    factors.push(f);
    linkTransforms.push(f.A);
    T = mat4Multiply(T, f.A);
    cumulativeTransforms.push(T);
    origins.push(mat4ExtractP(T));
    zAxes.push([T[0][2], T[1][2], T[2][2]]);
  }

  const endEffector = cumulativeTransforms[cumulativeTransforms.length - 1];
  const position = mat4ExtractP(endEffector);
  const rpy = extractRPY(endEffector);

  return {
    linkTransforms,
    cumulativeTransforms,
    endEffector,
    origins,
    zAxes,
    position,
    rpy,
    factors,
  };
}
