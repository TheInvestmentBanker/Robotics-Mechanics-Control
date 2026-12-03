/**
 * Core Linear Algebra, SE(3) Rigid-Body Transform Validation & Eigenvalue Solvers
 * Pure TypeScript, row-major 4x4 homogeneous matrices matching textbook notation T[row][col].
 */

export type Vec3 = [number, number, number];
export type Mat3 = [
  [number, number, number],
  [number, number, number],
  [number, number, number],
];
export type Mat4 = [
  [number, number, number, number],
  [number, number, number, number],
  [number, number, number, number],
  [number, number, number, number],
];

export const DEG2RAD = Math.PI / 180;
export const RAD2DEG = 180 / Math.PI;

export function clamp(val: number, min: number, max: number): number {
  return Math.max(min, Math.min(max, val));
}

export function wrapAngle(rad: number): number {
  let a = (rad + Math.PI) % (2 * Math.PI);
  if (a < 0) a += 2 * Math.PI;
  return a - Math.PI;
}

export function cleanZero(x: number, eps = 1e-10): number {
  return Math.abs(x) < eps ? 0 : x;
}

export function mat4Identity(): Mat4 {
  return [
    [1, 0, 0, 0],
    [0, 1, 0, 0],
    [0, 0, 1, 0],
    [0, 0, 0, 1],
  ];
}

export function mat4Clone(m: Mat4): Mat4 {
  return [
    [m[0][0], m[0][1], m[0][2], m[0][3]],
    [m[1][0], m[1][1], m[1][2], m[1][3]],
    [m[2][0], m[2][1], m[2][2], m[2][3]],
    [m[3][0], m[3][1], m[3][2], m[3][3]],
  ];
}

export function mat4Multiply(a: Mat4, b: Mat4): Mat4 {
  const out = mat4Identity();
  for (let i = 0; i < 4; i++) {
    for (let j = 0; j < 4; j++) {
      let sum = 0;
      for (let k = 0; k < 4; k++) {
        sum += a[i][k] * b[k][j];
      }
      out[i][j] = sum;
    }
  }
  return out;
}

export function mat4RotZ(theta: number): Mat4 {
  const c = Math.cos(theta);
  const s = Math.sin(theta);
  return [
    [c, -s, 0, 0],
    [s, c, 0, 0],
    [0, 0, 1, 0],
    [0, 0, 0, 1],
  ];
}

export function mat4RotX(alpha: number): Mat4 {
  const c = Math.cos(alpha);
  const s = Math.sin(alpha);
  return [
    [1, 0, 0, 0],
    [0, c, -s, 0],
    [0, s, c, 0],
    [0, 0, 0, 1],
  ];
}

export function mat4RotY(beta: number): Mat4 {
  const c = Math.cos(beta);
  const s = Math.sin(beta);
  return [
    [c, 0, s, 0],
    [0, 1, 0, 0],
    [-s, 0, c, 0],
    [0, 0, 0, 1],
  ];
}

export function mat4Trans(x: number, y: number, z: number): Mat4 {
  return [
    [1, 0, 0, x],
    [0, 1, 0, y],
    [0, 0, 1, z],
    [0, 0, 0, 1],
  ];
}

export function mat4FromRAndP(R: Mat3, p: Vec3): Mat4 {
  return [
    [R[0][0], R[0][1], R[0][2], p[0]],
    [R[1][0], R[1][1], R[1][2], p[1]],
    [R[2][0], R[2][1], R[2][2], p[2]],
    [0, 0, 0, 1],
  ];
}

export function mat4ExtractR(T: Mat4): Mat3 {
  return [
    [T[0][0], T[0][1], T[0][2]],
    [T[1][0], T[1][1], T[1][2]],
    [T[2][0], T[2][1], T[2][2]],
  ];
}

export function mat4ExtractP(T: Mat4): Vec3 {
  return [T[0][3], T[1][3], T[2][3]];
}

export function mat3Transpose(R: Mat3): Mat3 {
  return [
    [R[0][0], R[1][0], R[2][0]],
    [R[0][1], R[1][1], R[2][1]],
    [R[0][2], R[1][2], R[2][2]],
  ];
}

export function mat3Multiply(A: Mat3, B: Mat3): Mat3 {
  const out: Mat3 = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
  ];
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      out[i][j] = A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j];
    }
  }
  return out;
}

export function mat3Determinant(R: Mat3): number {
  return (
    R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1]) -
    R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0]) +
    R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0])
  );
}

export function mat3Invert(R: Mat3): Mat3 | null {
  const det = mat3Determinant(R);
  if (Math.abs(det) < 1e-12) return null;
  const invDet = 1 / det;
  return [
    [
      (R[1][1] * R[2][2] - R[1][2] * R[2][1]) * invDet,
      (R[0][2] * R[2][1] - R[0][1] * R[2][2]) * invDet,
      (R[0][1] * R[1][2] - R[0][2] * R[1][1]) * invDet,
    ],
    [
      (R[1][2] * R[2][0] - R[1][0] * R[2][2]) * invDet,
      (R[0][0] * R[2][2] - R[0][2] * R[2][0]) * invDet,
      (R[0][2] * R[1][0] - R[0][0] * R[1][2]) * invDet,
    ],
    [
      (R[1][0] * R[2][1] - R[1][1] * R[2][0]) * invDet,
      (R[0][1] * R[2][0] - R[0][0] * R[2][1]) * invDet,
      (R[0][0] * R[1][1] - R[0][1] * R[1][0]) * invDet,
    ],
  ];
}

export function mat4InvertRigid(T: Mat4): Mat4 {
  const R = mat4ExtractR(T);
  const p = mat4ExtractP(T);
  const RT = mat3Transpose(R);
  const negRTp: Vec3 = [
    -(RT[0][0] * p[0] + RT[0][1] * p[1] + RT[0][2] * p[2]),
    -(RT[1][0] * p[0] + RT[1][1] * p[1] + RT[1][2] * p[2]),
    -(RT[2][0] * p[0] + RT[2][1] * p[1] + RT[2][2] * p[2]),
  ];
  return mat4FromRAndP(RT, negRTp);
}

/**
 * General 4x4 Gauss-Jordan matrix inverse (handles non-rigid/affine matrices in Direct Matrix Mode).
 * Returns null if matrix is singular (|det| < 1e-12) or contains non-finite values.
 */
export function mat4InvertGeneral(M: Mat4): Mat4 | null {
  for (let i = 0; i < 4; i++) {
    for (let j = 0; j < 4; j++) {
      if (!Number.isFinite(M[i][j])) return null;
    }
  }
  const aug: number[][] = Array.from({ length: 4 }, (_, i) => [
    M[i][0],
    M[i][1],
    M[i][2],
    M[i][3],
    i === 0 ? 1 : 0,
    i === 1 ? 1 : 0,
    i === 2 ? 1 : 0,
    i === 3 ? 1 : 0,
  ]);

  for (let col = 0; col < 4; col++) {
    let pivotRow = col;
    let maxAbs = Math.abs(aug[col][col]);
    for (let r = col + 1; r < 4; r++) {
      if (Math.abs(aug[r][col]) > maxAbs) {
        maxAbs = Math.abs(aug[r][col]);
        pivotRow = r;
      }
    }
    if (maxAbs < 1e-12) return null;
    if (pivotRow !== col) {
      const tmp = aug[col];
      aug[col] = aug[pivotRow];
      aug[pivotRow] = tmp;
    }
    const pivot = aug[col][col];
    for (let c = 0; c < 8; c++) {
      aug[col][c] /= pivot;
    }
    for (let r = 0; r < 4; r++) {
      if (r === col) continue;
      const factor = aug[r][col];
      for (let c = 0; c < 8; c++) {
        aug[r][c] -= factor * aug[col][c];
      }
    }
  }

  return [
    [aug[0][4], aug[0][5], aug[0][6], aug[0][7]],
    [aug[1][4], aug[1][5], aug[1][6], aug[1][7]],
    [aug[2][4], aug[2][5], aug[2][6], aug[2][7]],
    [aug[3][4], aug[3][5], aug[3][6], aug[3][7]],
  ];
}

export function rotationToAxisAngle(T: Mat4): { axis: Vec3; angle: number } {
  const trace = T[0][0] + T[1][1] + T[2][2];
  const cosAngle = clamp((trace - 1) * 0.5, -1, 1);
  const angle = Math.acos(cosAngle);
  if (angle < 1e-6) {
    return { axis: [0, 0, 1], angle: 0 };
  }
  const denom = 2 * Math.sin(angle);
  if (Math.abs(denom) < 1e-6) {
    // Near 180 deg: extract signed unit axis from largest diagonal and off-diagonal symmetric terms
    const xx = Math.max(0, (T[0][0] + 1) * 0.5);
    const yy = Math.max(0, (T[1][1] + 1) * 0.5);
    const zz = Math.max(0, (T[2][2] + 1) * 0.5);
    if (xx >= yy && xx >= zz && xx > 1e-12) {
      const kx = Math.sqrt(xx);
      const ky = (T[0][1] + T[1][0]) / (4 * kx);
      const kz = (T[0][2] + T[2][0]) / (4 * kx);
      return { axis: vec3Normalize([kx, ky, kz]), angle };
    }
    if (yy >= zz && yy > 1e-12) {
      const ky = Math.sqrt(yy);
      const kx = (T[0][1] + T[1][0]) / (4 * ky);
      const kz = (T[1][2] + T[2][1]) / (4 * ky);
      return { axis: vec3Normalize([kx, ky, kz]), angle };
    }
    if (zz > 1e-12) {
      const kz = Math.sqrt(zz);
      const kx = (T[0][2] + T[2][0]) / (4 * kz);
      const ky = (T[1][2] + T[2][1]) / (4 * kz);
      return { axis: vec3Normalize([kx, ky, kz]), angle };
    }
    return { axis: [1, 0, 0], angle };
  }
  return {
    axis: vec3Normalize([
      (T[2][1] - T[1][2]) / denom,
      (T[0][2] - T[2][0]) / denom,
      (T[1][0] - T[0][1]) / denom,
    ]),
    angle,
  };
}

export function vec3Dot(a: Vec3, b: Vec3): number {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

export function vec3Cross(a: Vec3, b: Vec3): Vec3 {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}

export function vec3Norm(a: Vec3): number {
  return Math.hypot(a[0], a[1], a[2]);
}

export function vec3Sub(a: Vec3, b: Vec3): Vec3 {
  return [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
}

export function vec3Add(a: Vec3, b: Vec3): Vec3 {
  return [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
}

export function vec3Scale(a: Vec3, s: number): Vec3 {
  return [a[0] * s, a[1] * s, a[2] * s];
}

export function vec3Normalize(a: Vec3): Vec3 {
  const n = vec3Norm(a);
  if (n < 1e-12) return [0, 0, 0];
  return [a[0] / n, a[1] / n, a[2] / n];
}

export interface SE3ValidationResult {
  isValidSE3: boolean;
  isProperRotation: boolean;
  isOrthogonal: boolean;
  hasValidBottomRow: boolean;
  isReflection: boolean;
  hasFiniteValues: boolean;
  determinant: number;
  orthogonalityError: number; // ||R^T R - I||_F
  bottomRowError: number; // ||[m30,m31,m32,m33] - [0,0,0,1]||_2
  columnNorms: [number, number, number];
  columnDotProducts: [number, number, number]; // n.o, o.a, a.n
  classification: 'Valid SE(3) Rigid Transform' | 'Improper Rotation (Reflection)' | 'Non-Rigid Affine / Shear / Scale' | 'Non-Homogeneous / Projective' | 'Invalid (NaN / Inf)';
  issues: string[];
}

export function validateSE3(T: Mat4, tol = 1e-3): SE3ValidationResult {
  let hasFiniteValues = true;
  for (let i = 0; i < 4; i++) {
    for (let j = 0; j < 4; j++) {
      if (!Number.isFinite(T[i][j])) hasFiniteValues = false;
    }
  }

  if (!hasFiniteValues) {
    return {
      isValidSE3: false,
      isProperRotation: false,
      isOrthogonal: false,
      hasValidBottomRow: false,
      isReflection: false,
      hasFiniteValues: false,
      determinant: NaN,
      orthogonalityError: NaN,
      bottomRowError: NaN,
      columnNorms: [NaN, NaN, NaN],
      columnDotProducts: [NaN, NaN, NaN],
      classification: 'Invalid (NaN / Inf)',
      issues: ['Matrix contains NaN or non-finite entries.'],
    };
  }

  const R = mat4ExtractR(T);
  const det = mat3Determinant(R);
  const RT = mat3Transpose(R);
  const RTR = mat3Multiply(RT, R);

  let orthoSq = 0;
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      const diff = RTR[i][j] - (i === j ? 1 : 0);
      orthoSq += diff * diff;
    }
  }
  const orthogonalityError = Math.sqrt(orthoSq);

  const n: Vec3 = [R[0][0], R[1][0], R[2][0]];
  const o: Vec3 = [R[0][1], R[1][1], R[2][1]];
  const a: Vec3 = [R[0][2], R[1][2], R[2][2]];
  const columnNorms: [number, number, number] = [vec3Norm(n), vec3Norm(o), vec3Norm(a)];
  const columnDotProducts: [number, number, number] = [vec3Dot(n, o), vec3Dot(o, a), vec3Dot(a, n)];

  const bottomRowError = Math.hypot(T[3][0], T[3][1], T[3][2], T[3][3] - 1);

  const isOrthogonal = orthogonalityError <= tol;
  const isReflection = isOrthogonal && Math.abs(det + 1) <= tol;
  const isProperRotation = isOrthogonal && Math.abs(det - 1) <= tol;
  const hasValidBottomRow = bottomRowError <= tol;
  const isValidSE3 = isProperRotation && hasValidBottomRow;

  const issues: string[] = [];
  if (!hasValidBottomRow) {
    issues.push(`Bottom row deviates from [0, 0, 0, 1] (L2 error = ${bottomRowError.toExponential(2)}).`);
  }
  if (!isOrthogonal) {
    issues.push(`Rotation block violates RᵀR = I (Frobenius error = ${orthogonalityError.toExponential(2)}).`);
  }
  if (Math.abs(det - 1) > tol) {
    if (det < 0) {
      issues.push(`det(R) = ${det.toFixed(4)} < 0 indicates a left-handed reflection, not a rigid physical rotation.`);
    } else {
      issues.push(`det(R) = ${det.toFixed(4)} ≠ +1 indicates scaling or singular collapse.`);
    }
  }

  let classification: SE3ValidationResult['classification'] = 'Valid SE(3) Rigid Transform';
  if (!hasValidBottomRow) {
    classification = 'Non-Homogeneous / Projective';
  } else if (isReflection) {
    classification = 'Improper Rotation (Reflection)';
  } else if (!isProperRotation) {
    classification = 'Non-Rigid Affine / Shear / Scale';
  }

  return {
    isValidSE3,
    isProperRotation,
    isOrthogonal,
    hasValidBottomRow,
    isReflection,
    hasFiniteValues,
    determinant: det,
    orthogonalityError,
    bottomRowError,
    columnNorms,
    columnDotProducts,
    classification,
    issues,
  };
}

/**
 * Projects any 4x4 matrix onto the nearest valid SE(3) rigid transform.
 * Uses polar decomposition via Newton-Schulz iteration (converging to closest SO(3) in Frobenius norm)
 * with Gram-Schmidt fallback for rank-deficient R, enforcing det(R) = +1 and bottom row [0, 0, 0, 1].
 */
export function projectToSE3(T: Mat4): Mat4 {
  const p: Vec3 = [
    Number.isFinite(T[0][3]) ? T[0][3] : 0,
    Number.isFinite(T[1][3]) ? T[1][3] : 0,
    Number.isFinite(T[2][3]) ? T[2][3] : 0,
  ];

  let R: Mat3 = [
    [Number.isFinite(T[0][0]) ? T[0][0] : 1, Number.isFinite(T[0][1]) ? T[0][1] : 0, Number.isFinite(T[0][2]) ? T[0][2] : 0],
    [Number.isFinite(T[1][0]) ? T[1][0] : 0, Number.isFinite(T[1][1]) ? T[1][1] : 1, Number.isFinite(T[1][2]) ? T[1][2] : 0],
    [Number.isFinite(T[2][0]) ? T[2][0] : 0, Number.isFinite(T[2][1]) ? T[2][1] : 0, Number.isFinite(T[2][2]) ? T[2][2] : 1],
  ];

  const det0 = mat3Determinant(R);
  let projected: Mat3 | null = null;

  if (Math.abs(det0) > 1e-6) {
    // Polar decomposition via Newton iteration: R_{k+1} = 0.5 * (R_k + (R_k^{-1})^T)
    let curr = R;
    let ok = true;
    for (let iter = 0; iter < 20; iter++) {
      const inv = mat3Invert(curr);
      if (!inv) {
        ok = false;
        break;
      }
      const invT = mat3Transpose(inv);
      const next: Mat3 = [
        [0.5 * (curr[0][0] + invT[0][0]), 0.5 * (curr[0][1] + invT[0][1]), 0.5 * (curr[0][2] + invT[0][2])],
        [0.5 * (curr[1][0] + invT[1][0]), 0.5 * (curr[1][1] + invT[1][1]), 0.5 * (curr[1][2] + invT[1][2])],
        [0.5 * (curr[2][0] + invT[2][0]), 0.5 * (curr[2][1] + invT[2][1]), 0.5 * (curr[2][2] + invT[2][2])],
      ];
      let diff = 0;
      for (let i = 0; i < 3; i++) {
        for (let j = 0; j < 3; j++) {
          diff += Math.abs(next[i][j] - curr[i][j]);
        }
      }
      curr = next;
      if (diff < 1e-12) break;
    }
    if (ok) {
      if (mat3Determinant(curr) < 0) {
        // Flip 3rd column to restore right-handedness
        curr = [
          [curr[0][0], curr[0][1], -curr[0][2]],
          [curr[1][0], curr[1][1], -curr[1][2]],
          [curr[2][0], curr[2][1], -curr[2][2]],
        ];
      }
      projected = curr;
    }
  }

  if (!projected) {
    // Gram-Schmidt right-handed orthonormalization fallback
    let c0: Vec3 = [R[0][0], R[1][0], R[2][0]];
    c0 = vec3Norm(c0) > 1e-8 ? vec3Normalize(c0) : [1, 0, 0];
    let c1: Vec3 = [R[0][1], R[1][1], R[2][1]];
    const proj01 = vec3Dot(c0, c1);
    c1 = vec3Sub(c1, vec3Scale(c0, proj01));
    if (vec3Norm(c1) < 1e-8) {
      const ref: Vec3 = Math.abs(c0[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
      c1 = vec3Normalize(vec3Cross(c0, ref));
    } else {
      c1 = vec3Normalize(c1);
    }
    const c2 = vec3Cross(c0, c1);
    projected = [
      [c0[0], c1[0], c2[0]],
      [c0[1], c1[1], c2[1]],
      [c0[2], c1[2], c2[2]],
    ];
  }

  return mat4FromRAndP(projected, p);
}

/**
 * Extract ZYX (Roll-Pitch-Yaw: R = Rz(yaw) * Ry(pitch) * Rx(roll)) in radians.
 */
export function extractRPY(T: Mat4): { roll: number; pitch: number; yaw: number } {
  const r20 = clamp(T[2][0], -1, 1);
  const pitch = Math.asin(-r20);
  const cosPitch = Math.cos(pitch);
  if (Math.abs(cosPitch) > 1e-6) {
    const roll = Math.atan2(T[2][1], T[2][2]);
    const yaw = Math.atan2(T[1][0], T[0][0]);
    return { roll, pitch, yaw };
  }
  // Gimbal lock: R = Rz(0) * Ry(+-pi/2) * Rx(roll) -> R[0][1] = +-sin(roll), R[1][1] = cos(roll)
  const yaw = 0;
  const roll = pitch >= 0 ? Math.atan2(T[0][1], T[1][1]) : Math.atan2(-T[0][1], T[1][1]);
  return { roll, pitch, yaw };
}

export function rpyToMat3(roll: number, pitch: number, yaw: number): Mat3 {
  const cr = Math.cos(roll), sr = Math.sin(roll);
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const cy = Math.cos(yaw), sy = Math.sin(yaw);
  return [
    [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
    [-sp, cp * sr, cp * cr],
  ];
}

/**
 * Orientation error vector between current R and target R_d (Luh-Walker-Paul / Siciliano):
 * e_o = 0.5 * (n x n_d + o x o_d + a x a_d)
 */
export function orientationError(Rcurr: Mat3, Rtarget: Mat3): Vec3 {
  const nc: Vec3 = [Rcurr[0][0], Rcurr[1][0], Rcurr[2][0]];
  const oc: Vec3 = [Rcurr[0][1], Rcurr[1][1], Rcurr[2][1]];
  const ac: Vec3 = [Rcurr[0][2], Rcurr[1][2], Rcurr[2][2]];
  const nt: Vec3 = [Rtarget[0][0], Rtarget[1][0], Rtarget[2][0]];
  const ot: Vec3 = [Rtarget[0][1], Rtarget[1][1], Rtarget[2][1]];
  const at: Vec3 = [Rtarget[0][2], Rtarget[1][2], Rtarget[2][2]];
  const c1 = vec3Cross(nc, nt);
  const c2 = vec3Cross(oc, ot);
  const c3 = vec3Cross(ac, at);
  return [
    0.5 * (c1[0] + c2[0] + c3[0]),
    0.5 * (c1[1] + c2[1] + c3[1]),
    0.5 * (c1[2] + c2[2] + c3[2]),
  ];
}

// General m x n dense matrix utilities for Jacobian & SVD/Eigenvalues
export function matMul(A: number[][], B: number[][]): number[][] {
  const m = A.length;
  const kDim = A[0].length;
  const n = B[0].length;
  const C: number[][] = Array.from({ length: m }, () => new Array<number>(n).fill(0));
  for (let i = 0; i < m; i++) {
    for (let j = 0; j < n; j++) {
      let s = 0;
      for (let k = 0; k < kDim; k++) {
        s += A[i][k] * B[k][j];
      }
      C[i][j] = s;
    }
  }
  return C;
}

export function matT(A: number[][]): number[][] {
  const m = A.length;
  const n = A[0].length;
  const AT: number[][] = Array.from({ length: n }, () => new Array<number>(m).fill(0));
  for (let i = 0; i < m; i++) {
    for (let j = 0; j < n; j++) {
      AT[j][i] = A[i][j];
    }
  }
  return AT;
}

export function matVecMul(A: number[][], x: number[]): number[] {
  return A.map((row) => row.reduce((acc, v, j) => acc + v * x[j], 0));
}

/**
 * Gaussian elimination with partial pivoting to solve A x = b.
 */
export function solveLinearSystem(A: number[][], b: number[]): number[] | null {
  const n = A.length;
  const M = A.map((row, i) => [...row, b[i]]);
  for (let col = 0; col < n; col++) {
    let pivotRow = col;
    let maxAbs = Math.abs(M[col][col]);
    for (let r = col + 1; r < n; r++) {
      if (Math.abs(M[r][col]) > maxAbs) {
        maxAbs = Math.abs(M[r][col]);
        pivotRow = r;
      }
    }
    if (maxAbs < 1e-12) return null;
    if (pivotRow !== col) {
      const tmp = M[col];
      M[col] = M[pivotRow];
      M[pivotRow] = tmp;
    }
    const pivot = M[col][col];
    for (let r = col + 1; r < n; r++) {
      const factor = M[r][col] / pivot;
      for (let c = col; c <= n; c++) {
        M[r][c] -= factor * M[col][c];
      }
    }
  }
  const x = new Array<number>(n).fill(0);
  for (let i = n - 1; i >= 0; i--) {
    let sum = M[i][n];
    for (let j = i + 1; j < n; j++) {
      sum -= M[i][j] * x[j];
    }
    x[i] = sum / M[i][i];
  }
  return x;
}

/**
 * Classic Jacobi cyclic eigenvalue algorithm for real symmetric n x n matrices.
 * Returns eigenvalues sorted descending. Used for exact singular values of J.
 */
export function symmetricEigenvaluesJacobi(AInput: number[][], maxIter = 100): number[] {
  const n = AInput.length;
  const A = AInput.map((row) => [...row]);

  for (let iter = 0; iter < maxIter; iter++) {
    let p = 0;
    let q = 1;
    let maxOff = 0;
    for (let i = 0; i < n; i++) {
      for (let j = i + 1; j < n; j++) {
        const val = Math.abs(A[i][j]);
        if (val > maxOff) {
          maxOff = val;
          p = i;
          q = j;
        }
      }
    }
    if (maxOff < 1e-12) break;

    const app = A[p][p];
    const aqq = A[q][q];
    const apq = A[p][q];
    const tau = (aqq - app) / (2 * apq);
    const t = tau >= 0 ? 1 / (tau + Math.sqrt(1 + tau * tau)) : -1 / (-tau + Math.sqrt(1 + tau * tau));
    const c = 1 / Math.sqrt(1 + t * t);
    const s = t * c;

    A[p][p] = app - t * apq;
    A[q][q] = aqq + t * apq;
    A[p][q] = 0;
    A[q][p] = 0;

    for (let r = 0; r < n; r++) {
      if (r !== p && r !== q) {
        const arp = A[r][p];
        const arq = A[r][q];
        A[r][p] = c * arp - s * arq;
        A[p][r] = A[r][p];
        A[r][q] = s * arp + c * arq;
        A[q][r] = A[r][q];
      }
    }
  }

  return A.map((row, i) => row[i]).sort((a, b) => b - a);
}
