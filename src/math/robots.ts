/**
 * Documented Robot Manipulator Presets (Standard Denavit-Hartenberg Convention)
 * Clearly separates Educational Models from Published Literature Benchmark geometry (PUMA 560).
 */

import { DHRow } from './dh';
import { DEG2RAD } from './matrix';

export type RobotId =
  | 'planar-2r'
  | 'rrp-spherical'
  | 'rpp-cylindrical'
  | 'prp-gantry'
  | 'scara'
  | 'puma-560';

export type ProvenanceKind = 'educational' | 'literature';

export interface RobotPreset {
  id: RobotId;
  name: string;
  shortName: string;
  configuration: string;
  dof: number;
  provenanceKind: ProvenanceKind;
  provenanceLabel: string;
  provenanceNote: string;
  dhConvention: string;
  ikSupport: 'analytical' | 'analytical-decoupled';
  ikBranches: string[];
  /** Visual pedestal height beneath Frame {0} for grounded 3D rendering only (does not alter DH Frame {0} coordinates). */
  visualMountHeight: number;
  defaultCamera: { position: [number, number, number]; target: [number, number, number] };
  readyPose: number[];
  singularPose: number[];
  singularDescription: string;
  dh: DHRow[];
}

const PI = Math.PI;
const HALF_PI = Math.PI / 2;

export const ROBOT_PRESETS: Record<RobotId, RobotPreset> = {
  'planar-2r': {
    id: 'planar-2r',
    name: 'Planar 2R Manipulator',
    shortName: 'Planar 2R',
    configuration: '2-DOF R-R (Planar)',
    dof: 2,
    provenanceKind: 'educational',
    provenanceLabel: 'Educational Model',
    provenanceNote: 'Canonical 2-link planar educational geometry (a₁ = 0.45 m, a₂ = 0.35 m) operating in the XY plane of Frame {0}.',
    dhConvention: 'Standard DH: Aᵢ = Rot_z(θᵢ) · Trans_z(dᵢ) · Trans_x(aᵢ) · Rot_x(αᵢ)',
    ikSupport: 'analytical',
    ikBranches: ['Elbow Down', 'Elbow Up'],
    visualMountHeight: 0.18,
    defaultCamera: { position: [0.92, 0.96, 1.04], target: [0.24, 0.18, -0.14] },
    readyPose: [32 * DEG2RAD, 48 * DEG2RAD],
    singularPose: [25 * DEG2RAD, 0],
    singularDescription: 'Fully stretched boundary singularity at θ₂ = 0° (det(Jᵥ) = a₁a₂ sin(θ₂) = 0; radial motion lost).',
    dh: [
      {
        id: 'j1',
        name: 'Shoulder (θ₁)',
        jointType: 'R',
        thetaOffset: 0,
        dOffset: 0,
        a: 0.48,
        alpha: 0,
        min: -170 * DEG2RAD,
        max: 170 * DEG2RAD,
        home: 32 * DEG2RAD,
      },
      {
        id: 'j2',
        name: 'Elbow (θ₂)',
        jointType: 'R',
        thetaOffset: 0,
        dOffset: 0,
        a: 0.36,
        alpha: 0,
        min: -150 * DEG2RAD,
        max: 150 * DEG2RAD,
        home: 48 * DEG2RAD,
      },
    ],
  },

  'rrp-spherical': {
    id: 'rrp-spherical',
    name: 'RRP Spherical (Polar) Arm',
    shortName: 'RRP Spherical',
    configuration: '3-DOF R-R-P (Spherical)',
    dof: 3,
    provenanceKind: 'educational',
    provenanceLabel: 'Educational Model',
    provenanceNote: 'Stanford-class educational spherical arm (d₁ = 0.36 m, shoulder offset d₂ = 0.12 m, prismatic boom d₃ ∈ [0.20, 0.70] m).',
    dhConvention: 'Standard DH: Aᵢ = Rot_z(θᵢ) · Trans_z(dᵢ) · Trans_x(aᵢ) · Rot_x(αᵢ)',
    ikSupport: 'analytical',
    ikBranches: ['Right Shoulder', 'Left Shoulder'],
    visualMountHeight: 0.04,
    defaultCamera: { position: [1.15, 0.95, 1.15], target: [0, 0.38, 0] },
    readyPose: [35 * DEG2RAD, 55 * DEG2RAD, 0.45],
    singularPose: [20 * DEG2RAD, 0, 0.42],
    singularDescription: 'Overhead pole singularity at θ₂ = 0° where wrist center lies above z₀ axis (det(Jᵥ) = -d₃² sin(θ₂) = 0).',
    dh: [
      {
        id: 'j1',
        name: 'Waist Yaw (θ₁)',
        jointType: 'R',
        thetaOffset: 0,
        dOffset: 0.36,
        a: 0,
        alpha: -HALF_PI,
        min: -170 * DEG2RAD,
        max: 170 * DEG2RAD,
        home: 35 * DEG2RAD,
      },
      {
        id: 'j2',
        name: 'Shoulder Pitch (θ₂)',
        jointType: 'R',
        thetaOffset: 0,
        dOffset: 0.12,
        a: 0,
        alpha: HALF_PI,
        min: -120 * DEG2RAD,
        max: 120 * DEG2RAD,
        home: 55 * DEG2RAD,
      },
      {
        id: 'j3',
        name: 'Boom Stroke (d₃)',
        jointType: 'P',
        thetaOffset: 0,
        dOffset: 0,
        a: 0,
        alpha: 0,
        min: 0.2,
        max: 0.7,
        home: 0.45,
      },
    ],
  },

  'rpp-cylindrical': {
    id: 'rpp-cylindrical',
    name: 'RPP Cylindrical Manipulator',
    shortName: 'RPP Cylindrical',
    configuration: '3-DOF R-P-P (Cylindrical)',
    dof: 3,
    provenanceKind: 'educational',
    provenanceLabel: 'Educational Model',
    provenanceNote: 'Educational cylindrical robot mapping directly to cylindrical coordinates (θ₁, z = d₁ + d₂, r = d₃).',
    dhConvention: 'Standard DH: Aᵢ = Rot_z(θᵢ) · Trans_z(dᵢ) · Trans_x(aᵢ) · Rot_x(αᵢ)',
    ikSupport: 'analytical',
    ikBranches: ['Direct Cylindrical'],
    visualMountHeight: 0.04,
    defaultCamera: { position: [1.15, 0.92, 1.15], target: [0, 0.36, 0] },
    readyPose: [30 * DEG2RAD, 0.28, 0.42],
    singularPose: [0, 0.25, 0.02],
    singularDescription: 'Axis singularity as radial extension d₃ → 0 (det(Jᵥ) = d₃ → 0; yaw rotation produces zero tip velocity).',
    dh: [
      {
        id: 'j1',
        name: 'Column Yaw (θ₁)',
        jointType: 'R',
        thetaOffset: 0,
        dOffset: 0.22,
        a: 0,
        alpha: 0,
        min: -170 * DEG2RAD,
        max: 170 * DEG2RAD,
        home: 30 * DEG2RAD,
      },
      {
        id: 'j2',
        name: 'Vertical Lift (d₂)',
        jointType: 'P',
        thetaOffset: -HALF_PI,
        dOffset: 0,
        a: 0,
        alpha: -HALF_PI,
        min: 0.05,
        max: 0.55,
        home: 0.28,
      },
      {
        id: 'j3',
        name: 'Radial Arm (d₃)',
        jointType: 'P',
        thetaOffset: 0,
        dOffset: 0,
        a: 0,
        alpha: 0,
        min: 0.02,
        max: 0.65,
        home: 0.42,
      },
    ],
  },

  'prp-gantry': {
    id: 'prp-gantry',
    name: 'PRP Elevating Turret Arm',
    shortName: 'PRP Turret',
    configuration: '3-DOF P-R-P (Prismatic-Revolute-Prismatic)',
    dof: 3,
    provenanceKind: 'educational',
    provenanceLabel: 'Educational Model',
    provenanceNote: 'Educational P-R-P mechanism demonstrating vertical prismatic elevation prior to revolute turret rotation and radial extension.',
    dhConvention: 'Standard DH: Aᵢ = Rot_z(θᵢ) · Trans_z(dᵢ) · Trans_x(aᵢ) · Rot_x(αᵢ)',
    ikSupport: 'analytical',
    ikBranches: ['Direct Turret'],
    visualMountHeight: 0.04,
    defaultCamera: { position: [1.15, 0.92, 1.15], target: [0, 0.36, 0] },
    readyPose: [0.35, 40 * DEG2RAD, 0.4],
    singularPose: [0.35, 0, 0.02],
    singularDescription: 'Radial collapse singularity as d₃ → 0 (turret rotation axis intersects end-effector origin).',
    dh: [
      {
        id: 'j1',
        name: 'Column Lift (d₁)',
        jointType: 'P',
        thetaOffset: 0,
        dOffset: 0.12,
        a: 0,
        alpha: 0,
        min: 0.1,
        max: 0.6,
        home: 0.35,
      },
      {
        id: 'j2',
        name: 'Turret Yaw (θ₂)',
        jointType: 'R',
        thetaOffset: -HALF_PI,
        dOffset: 0.08,
        a: 0,
        alpha: -HALF_PI,
        min: -170 * DEG2RAD,
        max: 170 * DEG2RAD,
        home: 40 * DEG2RAD,
      },
      {
        id: 'j3',
        name: 'Radial Stroke (d₃)',
        jointType: 'P',
        thetaOffset: 0,
        dOffset: 0,
        a: 0,
        alpha: 0,
        min: 0.02,
        max: 0.62,
        home: 0.4,
      },
    ],
  },

  scara: {
    id: 'scara',
    name: 'SCARA 4-DOF Assembly Robot',
    shortName: 'SCARA (4-DOF)',
    configuration: '4-DOF R-R-P-R (Selective Compliance)',
    dof: 4,
    provenanceKind: 'educational',
    provenanceLabel: 'Educational Model',
    provenanceNote: 'AdeptOne-class educational SCARA geometry (a₁ = 0.35 m, a₂ = 0.25 m, α₂ = 180° downward quill d₃, tool roll θ₄).',
    dhConvention: 'Standard DH: Aᵢ = Rot_z(θᵢ) · Trans_z(dᵢ) · Trans_x(aᵢ) · Rot_x(αᵢ)',
    ikSupport: 'analytical',
    ikBranches: ['Elbow Down', 'Elbow Up'],
    visualMountHeight: 0.04,
    defaultCamera: { position: [1.05, 0.88, 1.05], target: [0.16, 0.28, 0] },
    readyPose: [25 * DEG2RAD, 55 * DEG2RAD, 0.12, 15 * DEG2RAD],
    singularPose: [20 * DEG2RAD, 0, 0.12, 0],
    singularDescription: 'Planar arm full-extension singularity at θ₂ = 0° (horizontal XY Jacobian loses rank).',
    dh: [
      {
        id: 'j1',
        name: 'Shoulder (θ₁)',
        jointType: 'R',
        thetaOffset: 0,
        dOffset: 0.38,
        a: 0.35,
        alpha: 0,
        min: -145 * DEG2RAD,
        max: 145 * DEG2RAD,
        home: 25 * DEG2RAD,
      },
      {
        id: 'j2',
        name: 'Elbow (θ₂)',
        jointType: 'R',
        thetaOffset: 0,
        dOffset: 0,
        a: 0.25,
        alpha: PI,
        min: -145 * DEG2RAD,
        max: 145 * DEG2RAD,
        home: 55 * DEG2RAD,
      },
      {
        id: 'j3',
        name: 'Quill Stroke (d₃)',
        jointType: 'P',
        thetaOffset: 0,
        dOffset: 0,
        a: 0,
        alpha: 0,
        min: 0.02,
        max: 0.24,
        home: 0.12,
      },
      {
        id: 'j4',
        name: 'Tool Roll (θ₄)',
        jointType: 'R',
        thetaOffset: 0,
        dOffset: 0.06,
        a: 0,
        alpha: 0,
        min: -180 * DEG2RAD,
        max: 180 * DEG2RAD,
        home: 15 * DEG2RAD,
      },
    ],
  },

  'puma-560': {
    id: 'puma-560',
    name: 'Unimation PUMA 560 (6-DOF)',
    shortName: 'PUMA 560 (6R)',
    configuration: '6-DOF 6R Articulated + Spherical Wrist',
    dof: 6,
    provenanceKind: 'literature',
    provenanceLabel: 'Published Literature Standard DH',
    provenanceNote:
      'Traceable published Standard DH parameters from Armstrong, Khatib & Burdick (ICRA 1986) and Corke (Robotics Toolbox mdl_puma560): a₂ = 0.4318 m, a₃ = 0.0203 m, d₃ = 0.15005 m, d₄ = 0.4318 m. Frame {0} origin sits at shoulder intersection (0.6718 m visual floor pedestal rendered below Frame {0}).',
    dhConvention: 'Standard DH (Corke / Paul & Zhang 1986): Aᵢ = Rot_z(θᵢ) · Trans_z(dᵢ) · Trans_x(aᵢ) · Rot_x(αᵢ)',
    ikSupport: 'analytical-decoupled',
    ikBranches: ['Elbow Up · Non-Flip', 'Elbow Down · Non-Flip', 'Elbow Up · Wrist Flip', 'Elbow Down · Wrist Flip'],
    visualMountHeight: 0.6718,
    defaultCamera: { position: [1.35, 1.15, 1.35], target: [0.15, 0.72, 0] },
    readyPose: [0, 35 * DEG2RAD, -45 * DEG2RAD, 0, 40 * DEG2RAD, 0],
    singularPose: [0, 20 * DEG2RAD, -30 * DEG2RAD, 0, 0, 0],
    singularDescription: 'Spherical wrist singularity at θ₅ = 0°: joint axes z₃ and z₅ become collinear, losing 1 rotational DOF.',
    dh: [
      {
        id: 'j1',
        name: 'Waist (θ₁)',
        jointType: 'R',
        thetaOffset: 0,
        dOffset: 0,
        a: 0,
        alpha: HALF_PI,
        min: -160 * DEG2RAD,
        max: 160 * DEG2RAD,
        home: 0,
      },
      {
        id: 'j2',
        name: 'Shoulder (θ₂)',
        jointType: 'R',
        thetaOffset: 0,
        dOffset: 0,
        a: 0.4318,
        alpha: 0,
        min: -110 * DEG2RAD,
        max: 110 * DEG2RAD,
        home: 35 * DEG2RAD,
      },
      {
        id: 'j3',
        name: 'Elbow (θ₃)',
        jointType: 'R',
        thetaOffset: 0,
        dOffset: 0.15005,
        a: 0.0203,
        alpha: -HALF_PI,
        min: -135 * DEG2RAD,
        max: 135 * DEG2RAD,
        home: -45 * DEG2RAD,
      },
      {
        id: 'j4',
        name: 'Wrist Roll (θ₄)',
        jointType: 'R',
        thetaOffset: 0,
        dOffset: 0.4318,
        a: 0,
        alpha: HALF_PI,
        min: -170 * DEG2RAD,
        max: 170 * DEG2RAD,
        home: 0,
      },
      {
        id: 'j5',
        name: 'Wrist Pitch (θ₅)',
        jointType: 'R',
        thetaOffset: 0,
        dOffset: 0,
        a: 0,
        alpha: -HALF_PI,
        min: -100 * DEG2RAD,
        max: 100 * DEG2RAD,
        home: 40 * DEG2RAD,
      },
      {
        id: 'j6',
        name: 'Wrist Flange (θ₆)',
        jointType: 'R',
        thetaOffset: 0,
        dOffset: 0,
        a: 0,
        alpha: 0,
        min: -260 * DEG2RAD,
        max: 260 * DEG2RAD,
        home: 0,
      },
    ],
  },
};

export const ROBOT_LIST: RobotPreset[] = [
  ROBOT_PRESETS['planar-2r'],
  ROBOT_PRESETS['rrp-spherical'],
  ROBOT_PRESETS['rpp-cylindrical'],
  ROBOT_PRESETS['prp-gantry'],
  ROBOT_PRESETS['scara'],
  ROBOT_PRESETS['puma-560'],
];

export function cloneDHRows(rows: DHRow[]): DHRow[] {
  return rows.map((r) => ({ ...r }));
}
