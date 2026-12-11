import { useEffect, useRef, useState } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import {
  ChevronDown,
  ChevronLeft,
  ChevronRight,
  ChevronUp,
  Maximize2,
  Minimize2,
  Pause,
  Play,
  RotateCcw,
} from 'lucide-react';
import { computeForwardKinematics, DHRow, effectiveDHValues } from '../math/dh';
import { analyzeJacobian, JacobianAnalysis, sampleWorkspacePoints } from '../math/kinematics';
import { Mat4, mat4FromRAndP, rpyToMat3, validateSE3, Vec3 } from '../math/matrix';
import { ROBOT_PRESETS } from '../math/robots';
import { CameraPreset, useLabStore } from '../store/useLabStore';
import { getCameraPresetWorldPose } from '../math/camera';
import { mobilePoseToMat4 } from '../math/mobileRobot';
import { createAssemblyVisionController } from './CameraBridge3D';
import { createMobileRobotViewportController } from './ViewportMobileRobot3D';
import { createMultiRobotViewportController } from './ViewportMultiRobot3D';
import { createEngineeringOverlays } from './ViewportOverlays3D';

// Preallocated zero-GC scratch helpers
const _vA = new THREE.Vector3();
const _vB = new THREE.Vector3();
const _vDir = new THREE.Vector3();
const _vUp = new THREE.Vector3(0, 1, 0);
const _vProj = new THREE.Vector3();
const _quat = new THREE.Quaternion();
const _mat4 = new THREE.Matrix4();
const _camTargetPos = new THREE.Vector3();
const _camTargetLook = new THREE.Vector3();

interface ProjectedLabel {
  id: string;
  text: string;
  x: number;
  y: number;
  kind: 'frame' | 'link' | 'ee' | 'direct' | 'selected' | 'axisX' | 'axisY' | 'axisZ';
}

function detectSoftwareGl(): boolean {
  try {
    const canvas = document.createElement('canvas');
    const gl = canvas.getContext('webgl2');
    if (!gl) return true;
    const ext = gl.getExtension('WEBGL_debug_renderer_info');
    const param = ext ? ext.UNMASKED_RENDERER_WEBGL : gl.RENDERER;
    const gpu = String(gl.getParameter(param) ?? '');
    gl.getExtension('WEBGL_lose_context')?.loseContext();
    return /SwiftShader|llvmpipe|softpipe|Software|Basic Render/i.test(gpu);
  } catch {
    return true;
  }
}

function createBrushedMetalRoughnessTexture(): THREE.CanvasTexture {
  const w = 256;
  const h = 256;
  const canvas = document.createElement('canvas');
  canvas.width = w;
  canvas.height = h;
  const ctx = canvas.getContext('2d')!;
  ctx.fillStyle = '#525252';
  ctx.fillRect(0, 0, w, h);

  // Subtle horizontal brushed-aluminium machining grain
  for (let y = 0; y < h; y++) {
    const v = 64 + Math.round(Math.sin(y * 1.7) * 14 + Math.cos(y * 0.43) * 10);
    ctx.fillStyle = `rgb(${v},${v},${v})`;
    ctx.fillRect(0, y, w, 1);
  }
  const tex = new THREE.CanvasTexture(canvas);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(2, 4);
  return tex;
}

function createFloorGridTexture(maxAnisotropy: number): THREE.CanvasTexture {
  const size = 1024;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = '#141E2B';
  ctx.fillRect(0, 0, size, size);

  // Fine 0.1m engineering grid
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.08)';
  ctx.lineWidth = 1;
  const step = size / 10;
  for (let i = 0; i <= 10; i++) {
    const p = Math.round(i * step) + 0.5;
    ctx.beginPath();
    ctx.moveTo(p, 0);
    ctx.lineTo(p, size);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(0, p);
    ctx.lineTo(size, p);
    ctx.stroke();
  }

  // Major 0.5m datum lines
  ctx.strokeStyle = 'rgba(148, 163, 184, 0.22)';
  ctx.lineWidth = 2;
  ctx.strokeRect(1, 1, size - 2, size - 2);

  // Calibration crosshairs
  ctx.strokeStyle = 'rgba(178, 193, 197, 0.24)';
  ctx.lineWidth = 2;
  const half = size / 2;
  ctx.beginPath();
  ctx.moveTo(half - 12, half);
  ctx.lineTo(half + 12, half);
  ctx.moveTo(half, half - 12);
  ctx.lineTo(half, half + 12);
  ctx.stroke();

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(8, 8);
  tex.anisotropy = maxAnisotropy;
  return tex;
}

function createContactShadowTexture(): THREE.CanvasTexture {
  const size = 256;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d')!;
  const grad = ctx.createRadialGradient(
    size / 2,
    size / 2,
    size * 0.06,
    size / 2,
    size / 2,
    size * 0.48
  );
  grad.addColorStop(0, 'rgba(0, 0, 0, 0.7)');
  grad.addColorStop(0.55, 'rgba(0, 0, 0, 0.26)');
  grad.addColorStop(1, 'rgba(0, 0, 0, 0.0)');
  ctx.fillStyle = grad;
  ctx.fillRect(0, 0, size, size);
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  return tex;
}

function mat4ToThree(T: Mat4, out: THREE.Matrix4): THREE.Matrix4 {
  return out.set(
    T[0][0], T[0][1], T[0][2], T[0][3],
    T[1][0], T[1][1], T[1][2], T[1][3],
    T[2][0], T[2][1], T[2][2], T[2][3],
    T[3][0], T[3][1], T[3][2], T[3][3]
  );
}

interface SharedMaterials {
  matteGraphite: THREE.MeshStandardMaterial;
  darkSteelHousing: THREE.MeshStandardMaterial;
  brushedAlum: THREE.MeshPhysicalMaterial;
  chromeSteel: THREE.MeshPhysicalMaterial;
  cyanIndicator: THREE.MeshStandardMaterial;
  amberHighlight: THREE.MeshStandardMaterial;
  rubberGrip: THREE.MeshStandardMaterial;
  axisX: THREE.MeshStandardMaterial;
  axisY: THREE.MeshStandardMaterial;
  axisZ: THREE.MeshStandardMaterial;
  highlightRing: THREE.MeshBasicMaterial;
  directWireValid: THREE.LineBasicMaterial;
  directWireInvalid: THREE.LineBasicMaterial;
  brushedTex: THREE.CanvasTexture;
  dispose: () => void;
}

function createMaterials(): SharedMaterials {
  const brushedTex = createBrushedMetalRoughnessTexture();

  const matteGraphite = new THREE.MeshStandardMaterial({
    color: 0x1b222e,
    metalness: 0.42,
    roughness: 0.58,
  });
  const darkSteelHousing = new THREE.MeshStandardMaterial({
    color: 0x2a3342,
    metalness: 0.72,
    roughness: 0.36,
  });
  const brushedAlum = new THREE.MeshPhysicalMaterial({
    color: 0xb0bdce,
    metalness: 0.88,
    roughness: 0.28,
    roughnessMap: brushedTex,
    clearcoat: 0.15,
  });
  const chromeSteel = new THREE.MeshPhysicalMaterial({
    color: 0xe2e8f0,
    metalness: 0.95,
    roughness: 0.13,
  });
  const cyanIndicator = new THREE.MeshStandardMaterial({
    color: 0x06b6d4,
    emissive: 0x083344,
    emissiveIntensity: 0.55,
    metalness: 0.35,
    roughness: 0.35,
  });
  const amberHighlight = new THREE.MeshStandardMaterial({
    color: 0xf59e0b,
    emissive: 0x451a03,
    emissiveIntensity: 0.65,
    metalness: 0.4,
    roughness: 0.32,
  });
  const rubberGrip = new THREE.MeshStandardMaterial({
    color: 0x11151d,
    metalness: 0.04,
    roughness: 0.9,
  });
  const axisX = new THREE.MeshStandardMaterial({
    color: 0xef4444,
    emissive: 0x7f1d1d,
    emissiveIntensity: 0.35,
    roughness: 0.32,
    metalness: 0.18,
  });
  const axisY = new THREE.MeshStandardMaterial({
    color: 0x22c55e,
    emissive: 0x14532d,
    emissiveIntensity: 0.35,
    roughness: 0.32,
    metalness: 0.18,
  });
  const axisZ = new THREE.MeshStandardMaterial({
    color: 0x3b82f6,
    emissive: 0x1e3a8a,
    emissiveIntensity: 0.35,
    roughness: 0.32,
    metalness: 0.18,
  });
  const highlightRing = new THREE.MeshBasicMaterial({
    color: 0xf59e0b,
    transparent: true,
    opacity: 0.9,
    side: THREE.DoubleSide,
  });
  const directWireValid = new THREE.LineBasicMaterial({
    color: 0xf59e0b,
    transparent: true,
    opacity: 0.92,
  });
  const directWireInvalid = new THREE.LineBasicMaterial({
    color: 0xf43f5e,
    transparent: true,
    opacity: 0.96,
  });

  const all = [
    matteGraphite,
    darkSteelHousing,
    brushedAlum,
    chromeSteel,
    cyanIndicator,
    amberHighlight,
    rubberGrip,
    axisX,
    axisY,
    axisZ,
    highlightRing,
    directWireValid,
    directWireInvalid,
  ];

  return {
    matteGraphite,
    darkSteelHousing,
    brushedAlum,
    chromeSteel,
    cyanIndicator,
    amberHighlight,
    rubberGrip,
    axisX,
    axisY,
    axisZ,
    highlightRing,
    directWireValid,
    directWireInvalid,
    brushedTex,
    dispose: () => {
      all.forEach((m) => m.dispose());
      brushedTex.dispose();
    },
  };
}

/** Right-handed RGB coordinate triad (X=Red, Y=Green, Z=Blue) with warm amber selection ring. */
function buildFrameTriad(mats: SharedMaterials, length: number, isBase = false): THREE.Group {
  const group = new THREE.Group();
  const radius = isBase ? 0.0048 : 0.0038;
  const coneR = radius * 2.65;
  const coneH = length * 0.24;
  const shaftH = length - coneH;

  const makeAxis = (mat: THREE.Material, dir: THREE.Vector3) => {
    const axisGroup = new THREE.Group();
    const shaft = new THREE.Mesh(
      new THREE.CylinderGeometry(radius, radius, shaftH, 12),
      mat
    );
    shaft.position.y = shaftH / 2;
    axisGroup.add(shaft);

    const cone = new THREE.Mesh(
      new THREE.ConeGeometry(coneR, coneH, 14),
      mat
    );
    cone.position.y = shaftH + coneH / 2;
    axisGroup.add(cone);

    axisGroup.quaternion.setFromUnitVectors(_vUp, dir);
    return axisGroup;
  };

  group.add(makeAxis(mats.axisX, new THREE.Vector3(1, 0, 0)));
  group.add(makeAxis(mats.axisY, new THREE.Vector3(0, 1, 0)));
  group.add(makeAxis(mats.axisZ, new THREE.Vector3(0, 0, 1)));

  const originSphere = new THREE.Mesh(
    new THREE.SphereGeometry(radius * 2.15, 16, 16),
    mats.chromeSteel
  );
  group.add(originSphere);

  const ring = new THREE.Mesh(
    new THREE.TorusGeometry(length * 0.4, 0.0028, 10, 32),
    mats.highlightRing
  );
  ring.name = 'selectionRing';
  ring.visible = false;
  group.add(ring);

  return group;
}

/** High-detail composite industrial base mount with bolted flange, bearing race & junction gland. */
function buildBasePedestal(mats: SharedMaterials, mountHeight: number, baseRadius: number): THREE.Group {
  const group = new THREE.Group();
  const h = Math.max(0.04, mountHeight);
  const r = Math.max(0.1, baseRadius);

  // Heavy cast-graphite octagonal mounting base plate resting flush on y = 0
  const plateH = Math.min(0.024, h * 0.35);
  const plate = new THREE.Mesh(
    new THREE.CylinderGeometry(r * 1.06, r * 1.12, plateH, 8),
    mats.matteGraphite
  );
  plate.position.y = plateH / 2;
  plate.castShadow = true;
  plate.receiveShadow = true;
  group.add(plate);

  // Machined brushed-aluminium bearing seat flange
  const flangeH = Math.min(0.016, h * 0.25);
  const flange = new THREE.Mesh(
    new THREE.CylinderGeometry(r * 0.88, r * 0.94, flangeH, 28),
    mats.brushedAlum
  );
  flange.position.y = plateH + flangeH / 2;
  flange.castShadow = true;
  group.add(flange);

  // Tapered main dark-steel pedestal column up to Frame {0}
  const colH = Math.max(0.008, h - plateH - flangeH);
  const colTopR = Math.min(0.088, r * 0.62);
  const colBotR = Math.min(0.115, r * 0.76);
  const column = new THREE.Mesh(
    new THREE.CylinderGeometry(colTopR, colBotR, colH, 28),
    mats.darkSteelHousing
  );
  column.position.y = plateH + flangeH + colH / 2;
  column.castShadow = true;
  column.receiveShadow = true;
  group.add(column);

  // Top precision chrome bearing collar + cyan datum ring
  const topBearing = new THREE.Mesh(
    new THREE.CylinderGeometry(colTopR * 1.04, colTopR * 1.04, 0.012, 28),
    mats.chromeSteel
  );
  topBearing.position.y = h - 0.006;
  group.add(topBearing);

  const datumRing = new THREE.Mesh(
    new THREE.TorusGeometry(colTopR * 1.06, 0.0038, 10, 32),
    mats.cyanIndicator
  );
  datumRing.rotation.x = Math.PI / 2;
  datumRing.position.y = h - 0.014;
  group.add(datumRing);

  // Side electrical conduit / junction box detail
  const gland = new THREE.Mesh(
    new THREE.BoxGeometry(0.036, Math.min(0.044, h * 0.55), 0.042),
    mats.matteGraphite
  );
  gland.position.set(-colBotR - 0.012, plateH + flangeH + Math.min(0.024, colH * 0.45), 0);
  gland.castShadow = true;
  group.add(gland);

  // 8 hex socket mounting bolts via InstancedMesh
  const boltGeo = new THREE.CylinderGeometry(0.0068, 0.0068, 0.012, 6);
  const bolts = new THREE.InstancedMesh(boltGeo, mats.chromeSteel, 8);
  const dummy = new THREE.Object3D();
  for (let i = 0; i < 8; i++) {
    const ang = (i / 8) * Math.PI * 2 + Math.PI / 8;
    dummy.position.set(Math.cos(ang) * (r * 0.96), plateH + 0.005, Math.sin(ang) * (r * 0.96));
    dummy.updateMatrix();
    bolts.setMatrixAt(i, dummy.matrix);
  }
  bolts.instanceMatrix.needsUpdate = true;
  bolts.computeBoundingSphere();
  group.add(bolts);

  return group;
}

/** High-detail composite harmonic-drive revolute joint assembly aligned along local +Z. */
function buildRevoluteJointMesh(mats: SharedMaterials, scale = 1): THREE.Group {
  const group = new THREE.Group();
  const r = 0.048 * scale;
  const len = 0.096 * scale;

  // Main matte-graphite servo housing barrel (aligned to Z)
  const housing = new THREE.Mesh(
    new THREE.CylinderGeometry(r, r, len, 28),
    mats.matteGraphite
  );
  housing.rotation.x = Math.PI / 2;
  housing.castShadow = true;
  group.add(housing);

  // Stepped brushed-aluminium harmonic-drive end plates + chrome bearing rings
  for (const sgn of [-1, 1]) {
    const endPlate = new THREE.Mesh(
      new THREE.CylinderGeometry(r * 0.88, r * 0.96, 0.013 * scale, 28),
      mats.brushedAlum
    );
    endPlate.rotation.x = Math.PI / 2;
    endPlate.position.z = sgn * (len * 0.5 + 0.005 * scale);
    endPlate.castShadow = true;
    group.add(endPlate);

    const race = new THREE.Mesh(
      new THREE.TorusGeometry(r * 0.66, 0.004 * scale, 10, 28),
      mats.chromeSteel
    );
    race.position.z = sgn * (len * 0.5 + 0.011 * scale);
    group.add(race);
  }

  // 12 radial cap bolts (6 per side) via InstancedMesh
  const boltGeo = new THREE.CylinderGeometry(0.0034 * scale, 0.0034 * scale, 0.007 * scale, 6);
  const bolts = new THREE.InstancedMesh(boltGeo, mats.chromeSteel, 12);
  const dummy = new THREE.Object3D();
  let bi = 0;
  for (const sgn of [-1, 1]) {
    for (let k = 0; k < 6; k++) {
      const a = (k / 6) * Math.PI * 2;
      dummy.position.set(
        Math.cos(a) * r * 0.78,
        Math.sin(a) * r * 0.78,
        sgn * (len * 0.5 + 0.012 * scale)
      );
      dummy.rotation.set(Math.PI / 2, 0, 0);
      dummy.updateMatrix();
      bolts.setMatrixAt(bi++, dummy.matrix);
    }
  }
  bolts.instanceMatrix.needsUpdate = true;
  bolts.computeBoundingSphere();
  group.add(bolts);

  // Recessed encoder band (cyan default, amber when selected)
  const band = new THREE.Mesh(
    new THREE.CylinderGeometry(r * 1.03, r * 1.03, 0.011 * scale, 28),
    mats.cyanIndicator
  );
  band.name = 'indicatorBand';
  band.rotation.x = Math.PI / 2;
  group.add(band);

  // Rotating output rotor shaft + machined index pointer
  const rotor = new THREE.Group();
  rotor.name = 'rotor';

  const shaft = new THREE.Mesh(
    new THREE.CylinderGeometry(r * 0.4, r * 0.4, len + 0.034 * scale, 20),
    mats.chromeSteel
  );
  shaft.rotation.x = Math.PI / 2;
  rotor.add(shaft);

  const yokeCap = new THREE.Mesh(
    new THREE.CylinderGeometry(r * 0.56, r * 0.56, 0.012 * scale, 20),
    mats.darkSteelHousing
  );
  yokeCap.rotation.x = Math.PI / 2;
  yokeCap.position.z = len * 0.5 + 0.016 * scale;
  rotor.add(yokeCap);

  const indexFin = new THREE.Mesh(
    new THREE.BoxGeometry(r * 0.92, 0.008 * scale, 0.008 * scale),
    mats.cyanIndicator
  );
  indexFin.name = 'rotorIndicator';
  indexFin.position.set(r * 0.44, 0, len * 0.5 + 0.022 * scale);
  rotor.add(indexFin);

  group.add(rotor);
  return group;
}

/** High-detail composite prismatic linear guide & telescoping actuator carriage along local +Z. */
function buildPrismaticJointMesh(mats: SharedMaterials, scale = 1): THREE.Group {
  const group = new THREE.Group();
  const w = 0.074 * scale;
  const h = 0.074 * scale;
  const len = 0.11 * scale;

  // Anodized extruded guide block
  const housing = new THREE.Mesh(
    new THREE.BoxGeometry(w, h, len),
    mats.matteGraphite
  );
  housing.castShadow = true;
  group.add(housing);

  // Brushed aluminium pillow-block end flanges
  for (const sgn of [-1, 1]) {
    const flange = new THREE.Mesh(
      new THREE.BoxGeometry(w * 1.12, h * 1.12, 0.014 * scale),
      mats.brushedAlum
    );
    flange.position.z = sgn * (len * 0.5 + 0.004 * scale);
    flange.castShadow = true;
    group.add(flange);
  }

  // Twin side brushed aluminium guide channels
  for (const sgn of [-1, 1]) {
    const rail = new THREE.Mesh(
      new THREE.BoxGeometry(0.013 * scale, h * 0.46, len * 1.15),
      mats.darkSteelHousing
    );
    rail.position.x = sgn * (w * 0.5 + 0.005 * scale);
    group.add(rail);
  }

  // Status indicator collar (amber default for prismatic, cyan/amber on selection)
  const collar = new THREE.Mesh(
    new THREE.BoxGeometry(w * 1.07, h * 1.07, 0.013 * scale),
    mats.amberHighlight
  );
  collar.name = 'indicatorBand';
  collar.position.z = len * 0.25;
  group.add(collar);

  return group;
}

/** High-detail industrial structural link beam or telescoping prismatic rod assembly. */
function buildLinkBeam(mats: SharedMaterials, isPrismaticRod: boolean): THREE.Group {
  const group = new THREE.Group();
  if (isPrismaticRod) {
    // Central ground-chrome actuator rod + twin parallel guide rails + end stop flange
    const mainRod = new THREE.Mesh(
      new THREE.CylinderGeometry(0.018, 0.018, 1, 20),
      mats.chromeSteel
    );
    mainRod.position.y = 0.5;
    mainRod.castShadow = true;
    group.add(mainRod);

    for (const sgn of [-1, 1]) {
      const guide = new THREE.Mesh(
        new THREE.CylinderGeometry(0.0065, 0.0065, 1, 12),
        mats.brushedAlum
      );
      guide.position.set(sgn * 0.028, 0.5, 0);
      guide.castShadow = true;
      group.add(guide);
    }

    // Telescoping mid-sleeve housing
    const sleeve = new THREE.Mesh(
      new THREE.CylinderGeometry(0.024, 0.024, 0.32, 20),
      mats.darkSteelHousing
    );
    sleeve.position.y = 0.18;
    sleeve.castShadow = true;
    group.add(sleeve);
  } else {
    // Sculpted I-beam / boxed-truss brushed aluminium & matte graphite arm link
    const web = new THREE.Mesh(
      new THREE.BoxGeometry(0.044, 0.94, 0.028),
      mats.matteGraphite
    );
    web.position.y = 0.5;
    web.castShadow = true;
    group.add(web);

    // Upper & lower brushed aluminium structural load flanges
    for (const sgn of [-1, 1]) {
      const flange = new THREE.Mesh(
        new THREE.BoxGeometry(0.056, 0.92, 0.011),
        mats.brushedAlum
      );
      flange.position.set(0, 0.5, sgn * 0.019);
      flange.castShadow = true;
      group.add(flange);
    }

    // Machined end clevis knuckles at y=0.05 and y=0.95
    for (const yPos of [0.04, 0.96]) {
      const clevis = new THREE.Mesh(
        new THREE.BoxGeometry(0.06, 0.07, 0.052),
        mats.darkSteelHousing
      );
      clevis.position.y = yPos;
      group.add(clevis);
    }

    // Twin chrome side stiffening tie-rods
    for (const sgn of [-1, 1]) {
      const tie = new THREE.Mesh(
        new THREE.CylinderGeometry(0.0045, 0.0045, 0.84, 10),
        mats.chromeSteel
      );
      tie.position.set(sgn * 0.029, 0.5, 0);
      group.add(tie);
    }
  }
  return group;
}

/** High-detail parallel-jaw industrial servo gripper aligned with Frame {n}. */
function buildEndEffector(mats: SharedMaterials): THREE.Group {
  const group = new THREE.Group();

  // ISO-style bolted wrist mounting flange
  const flange = new THREE.Mesh(
    new THREE.CylinderGeometry(0.032, 0.036, 0.016, 24),
    mats.chromeSteel
  );
  flange.rotation.x = Math.PI / 2;
  flange.position.z = 0.008;
  flange.castShadow = true;
  group.add(flange);

  // Machined actuator palm housing
  const body = new THREE.Mesh(
    new THREE.BoxGeometry(0.082, 0.036, 0.032),
    mats.matteGraphite
  );
  body.position.z = 0.032;
  body.castShadow = true;
  group.add(body);

  // Linear finger slide track
  const rail = new THREE.Mesh(
    new THREE.BoxGeometry(0.086, 0.012, 0.008),
    mats.brushedAlum
  );
  rail.position.z = 0.05;
  group.add(rail);

  // Twin parallel aluminum fingers with matte rubber grip pads
  for (const sgn of [-1, 1]) {
    const jawBase = new THREE.Mesh(
      new THREE.BoxGeometry(0.014, 0.022, 0.024),
      mats.darkSteelHousing
    );
    jawBase.position.set(sgn * 0.029, 0, 0.062);
    jawBase.castShadow = true;
    group.add(jawBase);

    const finger = new THREE.Mesh(
      new THREE.BoxGeometry(0.009, 0.018, 0.036),
      mats.brushedAlum
    );
    finger.position.set(sgn * 0.022, 0, 0.084);
    finger.castShadow = true;
    group.add(finger);

    const pad = new THREE.Mesh(
      new THREE.BoxGeometry(0.004, 0.016, 0.026),
      mats.rubberGrip
    );
    pad.position.set(sgn * 0.016, 0, 0.088);
    group.add(pad);
  }

  // Tool-Center-Point (TCP) indicator cone
  const tcpTip = new THREE.Mesh(
    new THREE.ConeGeometry(0.0065, 0.016, 14),
    mats.cyanIndicator
  );
  tcpTip.rotation.x = Math.PI / 2;
  tcpTip.position.z = 0.105;
  group.add(tcpTip);

  return group;
}

/** Direct Matrix Mode wireframe cube + triad (visibly shears/scales on non-SE(3) inputs). */
function buildDirectMatrixGhost(mats: SharedMaterials): THREE.Group {
  const group = new THREE.Group();
  group.matrixAutoUpdate = false;

  const boxGeo = new THREE.BoxGeometry(0.115, 0.115, 0.115);
  const edges = new THREE.EdgesGeometry(boxGeo);
  const wire = new THREE.LineSegments(edges, mats.directWireValid);
  wire.name = 'directWireCube';
  group.add(wire);

  const triad = buildFrameTriad(mats, 0.18, true);
  group.add(triad);

  return group;
}

/** IK Target Pose Marker: wireframe octahedron + target triad distinct from EE and Direct Matrix ghost. */
function buildIKTargetMarker(mats: SharedMaterials): THREE.Group {
  const group = new THREE.Group();
  group.matrixAutoUpdate = false;

  const octGeo = new THREE.OctahedronGeometry(0.065, 0);
  const edges = new THREE.EdgesGeometry(octGeo);
  const wireMat = new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.92 });
  const wire = new THREE.LineSegments(edges, wireMat);
  wire.name = 'ikTargetWire';
  group.add(wire);

  const triad = buildFrameTriad(mats, 0.145, false);
  triad.name = 'ikTargetTriad';
  group.add(triad);

  return group;
}

function disposeObjectTree(obj: THREE.Object3D) {
  obj.traverse((child) => {
    if (
      (child as THREE.Mesh).isMesh ||
      (child as THREE.Line).isLine ||
      (child as THREE.Points).isPoints
    ) {
      const mesh = child as THREE.Mesh;
      mesh.geometry?.dispose();
    }
  });
}

function orientBeamBetween(beam: THREE.Group, p1: Vec3, p2: Vec3): boolean {
  _vA.set(p1[0], p1[1], p1[2]);
  _vB.set(p2[0], p2[1], p2[2]);
  _vDir.subVectors(_vB, _vA);
  const len = _vDir.length();
  if (len < 0.004) {
    beam.visible = false;
    return false;
  }
  beam.visible = true;
  beam.position.copy(_vA);
  _vDir.normalize();
  _quat.setFromUnitVectors(_vUp, _vDir);
  beam.quaternion.copy(_quat);
  beam.scale.set(1, len, 1);
  return true;
}

export function Viewport3D() {
  const mountRef = useRef<HTMLDivElement | null>(null);
  const [hudCollapsed, setHudCollapsed] = useState(false);
  const [labels, setLabels] = useState<ProjectedLabel[]>([]);
  const [simStatus, setSimStatus] = useState<'Ready' | 'Moving' | 'Sweeping'>('Ready');
  const [contextLost, setContextLost] = useState(false);

  const robotId = useLabStore((s) => s.robotId);
  const dhRows = useLabStore((s) => s.dhRows);
  const q = useLabStore((s) => s.q);
  const baseHeight = useLabStore((s) => s.baseHeight);
  const baseRadius = useLabStore((s) => s.baseRadius);
  const transformMode = useLabStore((s) => s.transformMode);
  const directMatrix = useLabStore((s) => s.directMatrix);
  const selectedFrameIndex = useLabStore((s) => s.selectedFrameIndex);

  const showAxis = useLabStore((s) => s.showAxis);
  const showWorldFrame = useLabStore((s) => s.showWorldFrame);
  const showJointFrames = useLabStore((s) => s.showJointFrames);
  const showEEFrame = useLabStore((s) => s.showEEFrame);
  const showGroundGrid = useLabStore((s) => s.showGroundGrid);
  const showLabels = useLabStore((s) => s.showLabels);
  const showWorkspace = useLabStore((s) => s.showWorkspace);
  const workspaceDensity = useLabStore((s) => s.workspaceDensity);
  const showTrail = useLabStore((s) => s.showTrail);
  const ikTarget = useLabStore((s) => s.ikTarget);
  const showIKTarget = useLabStore((s) => s.showIKTarget);

  const obstacles = useLabStore((s) => s.obstacles);
  const cartResult = useLabStore((s) => s.cartResult);
  const cartWaypoints = useLabStore((s) => s.cartWaypoints);
  const qDot = useLabStore((s) => s.qDot);
  const dynQDot = useLabStore((s) => s.dynQDot);
  const dynQDDot = useLabStore((s) => s.dynQDDot);
  const linkInertialParams = useLabStore((s) => s.linkInertialParams);
  const gravityVec = useLabStore((s) => s.gravityVec);
  const showCollisionProxies = useLabStore((s) => s.showCollisionProxies);
  const showObstacles = useLabStore((s) => s.showObstacles);
  const showComMarkers = useLabStore((s) => s.showComMarkers);
  const showEEVelocityVectors = useLabStore((s) => s.showEEVelocityVectors);
  const showTorqueIndicators = useLabStore((s) => s.showTorqueIndicators);
  const showDesiredVsActualPath = useLabStore((s) => s.showDesiredVsActualPath);
  const showSingularityIndicator = useLabStore((s) => s.showSingularityIndicator);

  const multiRobotEnabled = useLabStore((s) => s.multiRobotEnabled);
  const robotInstances = useLabStore((s) => s.robotInstances);
  const manipulatedObject = useLabStore((s) => s.manipulatedObject);
  const plannerResult = useLabStore((s) => s.plannerResult);
  const showPlannerOverlay = useLabStore((s) => s.showPlannerOverlay);
  const graspPlanResult = useLabStore((s) => s.graspPlanResult);
  const activeInspectorTab = useLabStore((s) => s.activeInspectorTab);

  // Mobile Robotics state
  const mobileModeEnabled = useLabStore((s) => s.mobileModeEnabled);
  const mobileRobotParams = useLabStore((s) => s.mobileRobotParams);
  const mobilePose = useLabStore((s) => s.mobilePose);
  const mobileWheelAngleL = useLabStore((s) => s.mobileWheelAngleL);
  const mobileWheelAngleR = useLabStore((s) => s.mobileWheelAngleR);
  const mobileTrail = useLabStore((s) => s.mobileTrail);
  const mobileObstacles = useLabStore((s) => s.mobileObstacles);
  const mobileOdomPose = useLabStore((s) => s.mobileOdomPose);
  const mobileEkfState = useLabStore((s) => s.mobileEkfState);
  const lidarScan = useLabStore((s) => s.lidarScan);
  const mobileShowLidarRays = useLabStore((s) => s.mobileShowLidarRays);
  const occupancyGrid = useLabStore((s) => s.occupancyGrid);
  const mobileShowGridOverlay = useLabStore((s) => s.mobileShowGridOverlay);
  const mobilePlanResult = useLabStore((s) => s.mobilePlanResult);
  const mobileLastPPCommand = useLabStore((s) => s.mobileLastPPCommand);
  const mobileGoalXY = useLabStore((s) => s.mobileGoalXY);
  const mobileManipScenario = useLabStore((s) => s.mobileManipScenario);
  const mobileManipState = useLabStore((s) => s.mobileManipState);
  const cameraMountMode = useLabStore((s) => s.cameraMountMode);
  const cameraIntrinsics = useLabStore((s) => s.cameraIntrinsics);
  const cameraCustomPos = useLabStore((s) => s.cameraCustomPos);
  const cameraCustomRpy = useLabStore((s) => s.cameraCustomRpy);
  const showCameraFrustum = useLabStore((s) => s.showCameraFrustum);
  const showAssemblyWorkstation = useLabStore((s) => s.showAssemblyWorkstation);
  const assemblyPartPositions = useLabStore((s) => s.assemblyPartPositions);
  const visionCaptureNonce = useLabStore((s) => s.visionCaptureNonce);

  const leftPanelOpen = useLabStore((s) => s.leftPanelOpen);
  const rightPanelOpen = useLabStore((s) => s.rightPanelOpen);
  const isAnimatingDemo = useLabStore((s) => s.isAnimatingDemo);
  const isViewportFullscreen = useLabStore((s) => s.isViewportFullscreen);
  const cameraPreset = useLabStore((s) => s.cameraPreset);
  const cameraResetNonce = useLabStore((s) => s.cameraResetNonce);
  const trailNonce = useLabStore((s) => s.trailNonce);

  const toggleLeftPanel = useLabStore((s) => s.toggleLeftPanel);
  const toggleRightPanel = useLabStore((s) => s.toggleRightPanel);
  const setAnimatingDemo = useLabStore((s) => s.setAnimatingDemo);
  const toggleViewportFullscreen = useLabStore((s) => s.toggleViewportFullscreen);
  const setViewportFullscreen = useLabStore((s) => s.setViewportFullscreen);
  const triggerCameraPreset = useLabStore((s) => s.triggerCameraPreset);
  const clearTrail = useLabStore((s) => s.clearTrail);
  const setAllJoints = useLabStore((s) => s.setAllJoints);

  // Sync latest Zustand state into a ref so WebGL renderer is never torn down
  const stateRef = useRef({
    robotId,
    dhRows,
    q,
    baseHeight,
    baseRadius,
    transformMode,
    directMatrix,
    selectedFrameIndex,
    showAxis,
    showWorldFrame,
    showJointFrames,
    showEEFrame,
    showGroundGrid,
    showLabels,
    showWorkspace,
    workspaceDensity,
    showTrail,
    ikTarget,
    showIKTarget,
    isAnimatingDemo,
    obstacles,
    cartResult,
    cartWaypoints,
    qDot,
    dynQDot,
    dynQDDot,
    linkInertialParams,
    gravityVec,
    showCollisionProxies,
    showObstacles,
    showComMarkers,
    showEEVelocityVectors,
    showTorqueIndicators,
    showDesiredVsActualPath,
    showSingularityIndicator,
    multiRobotEnabled,
    robotInstances,
    manipulatedObject,
    plannerResult,
    showPlannerOverlay,
    graspPlanResult,
    activeInspectorTab,
    mobileModeEnabled,
    mobileRobotParams,
    mobilePose,
    mobileWheelAngleL,
    mobileWheelAngleR,
    mobileTrail,
    mobileObstacles,
    mobileOdomPose,
    mobileEkfState,
    lidarScan,
    mobileShowLidarRays,
    occupancyGrid,
    mobileShowGridOverlay,
    mobilePlanResult,
    mobileLastPPCommand,
    mobileGoalXY,
    mobileManipScenario,
    mobileManipState,
    cameraMountMode,
    cameraIntrinsics,
    cameraCustomPos,
    cameraCustomRpy,
    showCameraFrustum,
    showAssemblyWorkstation,
    assemblyPartPositions,
  });

  stateRef.current = {
    robotId,
    dhRows,
    q,
    baseHeight,
    baseRadius,
    transformMode,
    directMatrix,
    selectedFrameIndex,
    showAxis,
    showWorldFrame,
    showJointFrames,
    showEEFrame,
    showGroundGrid,
    showLabels,
    showWorkspace,
    workspaceDensity,
    showTrail,
    ikTarget,
    showIKTarget,
    isAnimatingDemo,
    obstacles,
    cartResult,
    cartWaypoints,
    qDot,
    dynQDot,
    dynQDDot,
    linkInertialParams,
    gravityVec,
    showCollisionProxies,
    showObstacles,
    showComMarkers,
    showEEVelocityVectors,
    showTorqueIndicators,
    showDesiredVsActualPath,
    showSingularityIndicator,
    multiRobotEnabled,
    robotInstances,
    manipulatedObject,
    plannerResult,
    showPlannerOverlay,
    graspPlanResult,
    activeInspectorTab,
    mobileModeEnabled,
    mobileRobotParams,
    mobilePose,
    mobileWheelAngleL,
    mobileWheelAngleR,
    mobileTrail,
    mobileObstacles,
    mobileOdomPose,
    mobileEkfState,
    lidarScan,
    mobileShowLidarRays,
    occupancyGrid,
    mobileShowGridOverlay,
    mobilePlanResult,
    mobileLastPPCommand,
    mobileGoalXY,
    mobileManipScenario,
    mobileManipState,
    cameraMountMode,
    cameraIntrinsics,
    cameraCustomPos,
    cameraCustomRpy,
    showCameraFrustum,
    showAssemblyWorkstation,
    assemblyPartPositions,
  };

  const [singularityStatus, setSingularityStatus] = useState<JacobianAnalysis['status']>('Nominal');
  const lastSingularityRef = useRef<JacobianAnalysis['status']>('Nominal');

  const sceneApiRef = useRef<{
    requestRender: () => void;
    rebuildRobot: (rows: DHRow[], bh: number, br: number) => void;
    rebuildPedestal: (bh: number, br: number) => void;
    rebuildWorkspace: (rows: DHRow[], count: number) => void;
    rebuildOverlays: () => void;
    clearTrail: () => void;
    animateToCamera: (preset: CameraPreset, bh: number) => void;
    captureVisionCamera: () => void;
  } | null>(null);

  useEffect(() => {
    const onKeyDown = (e: KeyboardEvent) => {
      if (e.key === 'Escape' && useLabStore.getState().isViewportFullscreen) {
        setViewportFullscreen(false);
      }
    };
    window.addEventListener('keydown', onKeyDown);
    return () => window.removeEventListener('keydown', onKeyDown);
  }, [setViewportFullscreen]);

  // Initialize Three.js WebGL scene once
  useEffect(() => {
    const container = mountRef.current;
    if (!container) return;

    const isSoftwareGl = detectSoftwareGl();

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x141e2b);
    scene.fog = new THREE.Fog(0x141e2b, 4.4, 11.0);

    const width = Math.max(1, container.clientWidth);
    const height = Math.max(1, container.clientHeight);

    const camera = new THREE.PerspectiveCamera(40, width / height, 0.02, 40);
    const initPreset = ROBOT_PRESETS[stateRef.current.robotId];
    camera.position.set(...initPreset.defaultCamera.position);

    const renderer = new THREE.WebGLRenderer({
      antialias: !isSoftwareGl,
      powerPreference: 'high-performance',
    });
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.15;
    renderer.setPixelRatio(isSoftwareGl ? 1 : Math.min(window.devicePixelRatio, 2));
    renderer.setSize(width, height);
    renderer.shadowMap.enabled = !isSoftwareGl;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    container.appendChild(renderer.domElement);

    const onContextLost = (e: Event) => {
      e.preventDefault();
      setContextLost(true);
    };
    const onContextRestored = () => {
      setContextLost(false);
      requestRender();
    };
    renderer.domElement.addEventListener('webglcontextlost', onContextLost);
    renderer.domElement.addEventListener('webglcontextrestored', onContextRestored);

    // Studio RoomEnvironment PMREM reflections
    const pmrem = new THREE.PMREMGenerator(renderer);
    const envTex = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    scene.environment = envTex;
    pmrem.dispose();

    // Three-point warm/cool industrial lighting rig
    const hemiLight = new THREE.HemisphereLight(0xdbeafe, 0x0f172a, 0.78);
    scene.add(hemiLight);

    const keyLight = new THREE.DirectionalLight(0xfff5e8, 1.95);
    keyLight.position.set(2.3, 3.7, 2.3);
    if (!isSoftwareGl) {
      keyLight.castShadow = true;
      keyLight.shadow.mapSize.set(1024, 1024);
      keyLight.shadow.camera.near = 0.4;
      keyLight.shadow.camera.far = 10;
      keyLight.shadow.camera.left = -1.6;
      keyLight.shadow.camera.right = 1.6;
      keyLight.shadow.camera.top = 1.6;
      keyLight.shadow.camera.bottom = -1.6;
      keyLight.shadow.bias = -0.0005;
      keyLight.shadow.normalBias = 0.02;
    }
    scene.add(keyLight);

    const rimLight = new THREE.DirectionalLight(0x7dd3fc, 0.85);
    rimLight.position.set(-2.5, 2.0, -2.3);
    scene.add(rimLight);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.target.set(...initPreset.defaultCamera.target);
    controls.enableDamping = !isSoftwareGl;
    controls.dampingFactor = 0.08;
    controls.minDistance = 0.35;
    controls.maxDistance = 6.5;
    controls.maxPolarAngle = Math.PI * 0.49;
    controls.update();

    const mats = createMaterials();

    // Ground calibration grid
    const gridTex = createFloorGridTexture(renderer.capabilities.getMaxAnisotropy());
    const floorMat = new THREE.MeshStandardMaterial({
      map: gridTex,
      roughness: 0.84,
      metalness: 0.12,
      polygonOffset: true,
      polygonOffsetFactor: 1,
      polygonOffsetUnits: 1,
    });
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(8, 8), floorMat);
    floor.rotation.x = -Math.PI / 2;
    floor.receiveShadow = true;
    scene.add(floor);

    // Subtle matte studio floor disc beneath grid when grid is hidden
    const matteFloor = new THREE.Mesh(
      new THREE.PlaneGeometry(8, 8),
      new THREE.MeshStandardMaterial({ color: 0x26394d, roughness: 0.92, metalness: 0.08 })
    );
    matteFloor.rotation.x = -Math.PI / 2;
    matteFloor.position.y = -0.003;
    matteFloor.receiveShadow = true;
    scene.add(matteFloor);

    // Contact shadow plane grounded under pedestal
    const shadowTex = createContactShadowTexture();
    const shadowPlane = new THREE.Mesh(
      new THREE.PlaneGeometry(1.05, 1.05),
      new THREE.MeshBasicMaterial({
        map: shadowTex,
        transparent: true,
        depthWrite: false,
        opacity: 0.68,
      })
    );
    shadowPlane.rotation.x = -Math.PI / 2;
    shadowPlane.position.y = 0.004;
    scene.add(shadowPlane);

    const pedestalGroup = new THREE.Group();
    scene.add(pedestalGroup);

    // Robotics Frame {0} -> Three.js Y-up right-handed bridge: RotX(-pi/2)
    const robotRoot = new THREE.Group();
    robotRoot.rotation.x = -Math.PI / 2;
    robotRoot.position.y = stateRef.current.baseHeight;
    scene.add(robotRoot);

    const dynamicRobotGroup = new THREE.Group();
    robotRoot.add(dynamicRobotGroup);

    const workspaceGroup = new THREE.Group();
    robotRoot.add(workspaceGroup);

    // Trajectory trail
    const MAX_TRAIL = 280;
    const trailPositions = new Float32Array(MAX_TRAIL * 3);
    const trailGeo = new THREE.BufferGeometry();
    trailGeo.setAttribute('position', new THREE.BufferAttribute(trailPositions, 3));
    trailGeo.setDrawRange(0, 0);
    const trailMat = new THREE.LineBasicMaterial({
      color: 0x22d3ee,
      transparent: true,
      opacity: 0.72,
    });
    const trailLine = new THREE.Line(trailGeo, trailMat);
    trailLine.frustumCulled = false;
    robotRoot.add(trailLine);
    let trailCount = 0;

    // Direct Matrix Mode Ghost Frame
    const directGhost = buildDirectMatrixGhost(mats);
    directGhost.visible = false;
    robotRoot.add(directGhost);

    // IK Target Pose Marker
    const ikTargetMarker = buildIKTargetMarker(mats);
    ikTargetMarker.visible = false;
    robotRoot.add(ikTargetMarker);

    // Engineering Overlays, Multi-Robot & Mobile-Robot Viewport Controllers
    const engOverlays = createEngineeringOverlays(robotRoot);
    const multiCtrl = createMultiRobotViewportController(scene, robotRoot);
    const mobileCtrl = createMobileRobotViewportController(scene);
    const visionCtrl = createAssemblyVisionController(scene, renderer);
    const rebuildOverlays = () => {
      const s = stateRef.current;
      engOverlays.rebuildCartesianAndObstacles({
        obstacles: s.obstacles,
        cartResult: s.cartResult,
        cartWaypoints: s.cartWaypoints,
        dhRows: s.dhRows,
        q: s.q,
        robotId: s.robotId,
        baseHeight: s.baseHeight,
      });
      multiCtrl.rebuildRobotsAndObject(
        s.robotInstances,
        s.manipulatedObject,
        s.plannerResult,
        s.graspPlanResult
      );
      mobileCtrl.rebuildObstacles(s.mobileObstacles);
    };
    rebuildOverlays();

    let jointMeshes: THREE.Group[] = [];
    let dLinkBeams: THREE.Group[] = [];
    let aLinkBeams: THREE.Group[] = [];
    let frameTriads: THREE.Group[] = [];
    let endEffectorMesh: THREE.Group | null = null;
    let displayQ: number[] = [...stateRef.current.q];

    const clearTrailInternal = () => {
      trailCount = 0;
      trailGeo.setDrawRange(0, 0);
    };

    const rebuildPedestal = (bh: number, br: number) => {
      while (pedestalGroup.children.length > 0) {
        const ch = pedestalGroup.children[0];
        pedestalGroup.remove(ch);
        disposeObjectTree(ch);
      }
      pedestalGroup.add(buildBasePedestal(mats, bh, br));
      robotRoot.position.y = bh;
      const shadowScale = Math.max(0.75, br / 0.16);
      shadowPlane.scale.set(shadowScale, shadowScale, 1);
    };

    const rebuildRobot = (rows: DHRow[], bh: number, br: number) => {
      rebuildPedestal(bh, br);

      while (dynamicRobotGroup.children.length > 0) {
        const ch = dynamicRobotGroup.children[0];
        dynamicRobotGroup.remove(ch);
        disposeObjectTree(ch);
      }

      jointMeshes = [];
      dLinkBeams = [];
      aLinkBeams = [];
      frameTriads = [];

      // World / Base Frame {0}
      const baseTriad = buildFrameTriad(mats, 0.2, true);
      dynamicRobotGroup.add(baseTriad);
      frameTriads.push(baseTriad);

      for (let i = 0; i < rows.length; i++) {
        const row = rows[i];
        const jScale =
          rows.length === 6 && i >= 3
            ? i === 3
              ? 0.8
              : i === 4
              ? 0.68
              : 0.56
            : i === 0
            ? 1.08
            : 0.92;
        const jMesh =
          row.jointType === 'R'
            ? buildRevoluteJointMesh(mats, jScale)
            : buildPrismaticJointMesh(mats, 0.98);
        dynamicRobotGroup.add(jMesh);
        jointMeshes.push(jMesh);

        const dBeam = buildLinkBeam(mats, row.jointType === 'P');
        dynamicRobotGroup.add(dBeam);
        dLinkBeams.push(dBeam);

        const aBeam = buildLinkBeam(mats, false);
        dynamicRobotGroup.add(aBeam);
        aLinkBeams.push(aBeam);

        const isEE = i === rows.length - 1;
        const triad = buildFrameTriad(mats, isEE ? 0.165 : 0.125, false);
        dynamicRobotGroup.add(triad);
        frameTriads.push(triad);
      }

      endEffectorMesh = buildEndEffector(mats);
      dynamicRobotGroup.add(endEffectorMesh);

      displayQ = [...stateRef.current.q];
      clearTrailInternal();
    };

    const rebuildWorkspace = (rows: DHRow[], count = stateRef.current.workspaceDensity) => {
      while (workspaceGroup.children.length > 0) {
        const ch = workspaceGroup.children[0];
        workspaceGroup.remove(ch);
        disposeObjectTree(ch);
      }
      const pts = sampleWorkspacePoints(rows, count);
      const arr = new Float32Array(pts.length * 3);
      for (let i = 0; i < pts.length; i++) {
        arr[i * 3] = pts[i][0];
        arr[i * 3 + 1] = pts[i][1];
        arr[i * 3 + 2] = pts[i][2];
      }
      const geo = new THREE.BufferGeometry();
      geo.setAttribute('position', new THREE.BufferAttribute(arr, 3));
      const pMat = new THREE.PointsMaterial({
        color: 0x06b6d4,
        size: 0.015,
        transparent: true,
        opacity: 0.45,
        sizeAttenuation: true,
      });
      workspaceGroup.add(new THREE.Points(geo, pMat));
    };

    rebuildRobot(stateRef.current.dhRows, stateRef.current.baseHeight, stateRef.current.baseRadius);
    rebuildWorkspace(stateRef.current.dhRows, stateRef.current.workspaceDensity);

    // Camera transition state
    let camAnimating = false;
    controls.addEventListener('start', () => {
      camAnimating = false;
    });

    const animateToCamera = (preset: CameraPreset, bh: number) => {
      const cfg = ROBOT_PRESETS[stateRef.current.robotId];
      const ty = bh + 0.16;
      if (preset === 'iso') {
        _camTargetPos.set(...cfg.defaultCamera.position);
        _camTargetLook.set(...cfg.defaultCamera.target);
      } else if (preset === 'top') {
        _camTargetPos.set(0.01, bh + 1.85, 0.01);
        _camTargetLook.set(0.18, bh, -0.08);
      } else if (preset === 'front') {
        _camTargetPos.set(0.18, ty + 0.12, 1.58);
        _camTargetLook.set(0.18, ty, 0);
      } else {
        _camTargetPos.set(1.58, ty + 0.12, 0.0);
        _camTargetLook.set(0, ty, 0);
      }
      camAnimating = true;
      requestRender();
    };

    let lastLabelSync = 0;
    let lastStatus: 'Ready' | 'Moving' | 'Sweeping' = 'Ready';
    let frameId = 0;
    let renderBusy = false;
    let renderDirty = false;
    let disposed = false;
    let lastTime = performance.now();
    let demoPhase = 0;

    const afterDraw = (cb: () => void) => {
      const gl = renderer.getContext() as WebGL2RenderingContext;
      if (!gl || typeof gl.fenceSync !== 'function') {
        frameId = window.setTimeout(cb, 80);
        return;
      }
      const sync = gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE, 0);
      gl.flush();
      const poll = () => {
        if (disposed) return;
        const status = sync && gl.getSyncParameter(sync, gl.SYNC_STATUS);
        if (status === gl.UNSIGNALED) {
          frameId = window.setTimeout(poll, 5);
        } else {
          if (sync) gl.deleteSync(sync);
          frameId = window.setTimeout(cb, 80);
        }
      };
      frameId = window.setTimeout(poll, 5);
    };

    const updateRobotPoseAndLabels = (dt: number): boolean => {
      const st = stateRef.current;
      let needsMoreFrames = false;
      let jointsMoving = false;

      // Ground grid visibility toggle
      floor.visible = st.showGroundGrid;

      if (st.isAnimatingDemo) {
        demoPhase += dt * 0.9;
        const sweepQ = st.dhRows.map((row, idx) => {
          const mid = 0.5 * (row.min + row.max);
          const span = 0.34 * (row.max - row.min);
          return mid + span * Math.sin(demoPhase * (1 + idx * 0.35) + idx * 1.1);
        });
        displayQ = sweepQ;
        if (performance.now() - lastLabelSync > 50) {
          setAllJoints(sweepQ);
        }
        needsMoreFrames = true;
      } else {
        if (displayQ.length !== st.q.length) {
          displayQ = [...st.q];
        }
        // High-responsiveness critically-damped interpolation (lambda = 28)
        for (let i = 0; i < st.q.length; i++) {
          const nextVal = THREE.MathUtils.damp(displayQ[i], st.q[i], 28, dt);
          if (Math.abs(nextVal - st.q[i]) > 2e-4) {
            displayQ[i] = nextVal;
            needsMoreFrames = true;
            jointsMoving = true;
          } else {
            displayQ[i] = st.q[i];
          }
        }
      }

      const nextStatus: 'Ready' | 'Moving' | 'Sweeping' = st.isAnimatingDemo
        ? 'Sweeping'
        : jointsMoving
        ? 'Moving'
        : 'Ready';
      if (nextStatus !== lastStatus) {
        lastStatus = nextStatus;
        setSimStatus(nextStatus);
      }

      const fk = computeForwardKinematics(st.dhRows, displayQ);

      // Granular coordinate axis visibility controlled by master showAxis + sub-toggles
      const worldVisible = st.showAxis && st.showWorldFrame;
      if (frameTriads[0]) {
        frameTriads[0].visible = worldVisible;
        const ring = frameTriads[0].getObjectByName('selectionRing');
        if (ring) ring.visible = worldVisible && st.selectedFrameIndex === 0;
      }

      const labelItems: Array<{
        id: string;
        text: string;
        pos: THREE.Vector3;
        kind: ProjectedLabel['kind'];
      }> = [];

      // Explicit X, Y, Z labels on World Frame {0} whenever World Axis is enabled
      if (worldVisible) {
        labelItems.push(
          { id: 'world-x', text: 'X', pos: new THREE.Vector3(0.225, 0, 0), kind: 'axisX' },
          { id: 'world-y', text: 'Y', pos: new THREE.Vector3(0, 0.225, 0), kind: 'axisY' },
          { id: 'world-z', text: 'Z', pos: new THREE.Vector3(0, 0, 0.225), kind: 'axisZ' }
        );
      }

      if (st.showLabels) {
        labelItems.push({
          id: 'frame-0',
          text: 'World {0}',
          pos: new THREE.Vector3(0, 0, -0.055),
          kind: st.selectedFrameIndex === 0 ? 'selected' : 'frame',
        });
      }

      for (let i = 0; i < st.dhRows.length; i++) {
        const Tprev = fk.cumulativeTransforms[i];
        const Tcurr = fk.cumulativeTransforms[i + 1];
        const row = st.dhRows[i];
        const eff = effectiveDHValues(row, displayQ[i]);
        const isSelectedJoint = st.selectedFrameIndex === i + 1;

        // Place joint actuator at Frame {i-1} and highlight selected joint in warm amber
        const jMesh = jointMeshes[i];
        if (jMesh) {
          mat4ToThree(Tprev, _mat4);
          _mat4.decompose(jMesh.position, jMesh.quaternion, _vA);
          const rotor = jMesh.getObjectByName('rotor');
          if (rotor && row.jointType === 'R') {
            rotor.rotation.z = eff.theta;
          }
          const band = jMesh.getObjectByName('indicatorBand') as THREE.Mesh | undefined;
          if (band) {
            band.material =
              isSelectedJoint || row.jointType === 'P'
                ? mats.amberHighlight
                : mats.cyanIndicator;
          }
          const rotorInd = jMesh.getObjectByName('rotorIndicator') as THREE.Mesh | undefined;
          if (rotorInd) {
            rotorInd.material = isSelectedJoint ? mats.amberHighlight : mats.cyanIndicator;
          }
        }

        // Standard DH physical segments
        const oPrev = fk.origins[i];
        const zPrev = fk.zAxes[i];
        const pMid: Vec3 = [
          oPrev[0] + eff.d * zPrev[0],
          oPrev[1] + eff.d * zPrev[1],
          oPrev[2] + eff.d * zPrev[2],
        ];
        const oCurr = fk.origins[i + 1];

        if (dLinkBeams[i]) {
          orientBeamBetween(dLinkBeams[i], oPrev, pMid);
        }
        const aVisible = aLinkBeams[i] ? orientBeamBetween(aLinkBeams[i], pMid, oCurr) : false;

        // Place Frame {i+1} with individual visibility controls
        const isEE = i === st.dhRows.length - 1;
        const triadVisible = st.showAxis && (isEE ? st.showEEFrame : st.showJointFrames);
        const triad = frameTriads[i + 1];
        if (triad) {
          triad.visible = triadVisible;
          mat4ToThree(Tcurr, _mat4);
          _mat4.decompose(triad.position, triad.quaternion, _vA);
          const ring = triad.getObjectByName('selectionRing');
          if (ring) ring.visible = triadVisible && isSelectedJoint;
        }

        // Add X/Y/Z axis tip letters on End-Effector frame when visible
        if (triadVisible && isEE) {
          const tipLen = 0.185;
          labelItems.push(
            {
              id: 'ee-x',
              text: 'Xₑ',
              pos: new THREE.Vector3(
                oCurr[0] + Tcurr[0][0] * tipLen,
                oCurr[1] + Tcurr[1][0] * tipLen,
                oCurr[2] + Tcurr[2][0] * tipLen
              ),
              kind: 'axisX',
            },
            {
              id: 'ee-y',
              text: 'Yₑ',
              pos: new THREE.Vector3(
                oCurr[0] + Tcurr[0][1] * tipLen,
                oCurr[1] + Tcurr[1][1] * tipLen,
                oCurr[2] + Tcurr[2][1] * tipLen
              ),
              kind: 'axisY',
            },
            {
              id: 'ee-z',
              text: 'Zₑ',
              pos: new THREE.Vector3(
                oCurr[0] + Tcurr[0][2] * tipLen,
                oCurr[1] + Tcurr[1][2] * tipLen,
                oCurr[2] + Tcurr[2][2] * tipLen
              ),
              kind: 'axisZ',
            }
          );
        }

        if (st.showLabels) {
          if (aVisible) {
            labelItems.push({
              id: `link-${i + 1}`,
              text: `L${i + 1} (${eff.a.toFixed(2)}m)`,
              pos: new THREE.Vector3(
                0.5 * (pMid[0] + oCurr[0]),
                0.5 * (pMid[1] + oCurr[1]),
                0.5 * (pMid[2] + oCurr[2]) + 0.06
              ),
              kind: 'link',
            });
          } else if (Math.abs(eff.d) > 0.04) {
            labelItems.push({
              id: `link-${i + 1}`,
              text: `J${i + 1} (${eff.d.toFixed(2)}m)`,
              pos: new THREE.Vector3(
                0.5 * (oPrev[0] + pMid[0]) + 0.055,
                0.5 * (oPrev[1] + pMid[1]),
                0.5 * (oPrev[2] + pMid[2])
              ),
              kind: 'link',
            });
          }

          labelItems.push({
            id: `frame-${i + 1}`,
            text: isEE ? `EE {${i + 1}}` : `J${i + 1} {${i + 1}}`,
            pos: new THREE.Vector3(oCurr[0], oCurr[1], oCurr[2] + (isEE ? 0.11 : 0.08)),
            kind: isSelectedJoint ? 'selected' : isEE ? 'ee' : 'frame',
          });
        }
      }

      if (endEffectorMesh) {
        mat4ToThree(fk.endEffector, _mat4);
        _mat4.decompose(endEffectorMesh.position, endEffectorMesh.quaternion, _vA);
      }

      workspaceGroup.visible = st.showWorkspace;

      trailLine.visible = st.showTrail;
      const eePos = fk.position;
      const lastIdx = (trailCount - 1) * 3;
      const movedDist =
        trailCount === 0
          ? 1
          : Math.hypot(
              eePos[0] - trailPositions[lastIdx],
              eePos[1] - trailPositions[lastIdx + 1],
              eePos[2] - trailPositions[lastIdx + 2]
            );
      if (movedDist > 0.005) {
        if (trailCount < MAX_TRAIL) {
          trailPositions[trailCount * 3] = eePos[0];
          trailPositions[trailCount * 3 + 1] = eePos[1];
          trailPositions[trailCount * 3 + 2] = eePos[2];
          trailCount++;
        } else {
          trailPositions.copyWithin(0, 3);
          trailPositions[(MAX_TRAIL - 1) * 3] = eePos[0];
          trailPositions[(MAX_TRAIL - 1) * 3 + 1] = eePos[1];
          trailPositions[(MAX_TRAIL - 1) * 3 + 2] = eePos[2];
        }
        trailGeo.setDrawRange(0, trailCount);
        (trailGeo.attributes.position as THREE.BufferAttribute).needsUpdate = true;
      }

      // Singularity analysis visual cue (mathematical Jacobian is source of truth)
      const jacAnalysis = analyzeJacobian(st.dhRows, displayQ, st.robotId);
      if (jacAnalysis.status !== lastSingularityRef.current) {
        lastSingularityRef.current = jacAnalysis.status;
        setSingularityStatus(jacAnalysis.status);
      }
      engOverlays.updateDynamicFrame({
        fk,
        dhRows: st.dhRows,
        q: displayQ,
        qDot: st.qDot,
        dynQDot: st.dynQDot,
        dynQDDot: st.dynQDDot,
        links: st.linkInertialParams,
        gravityVec: st.gravityVec,
        robotId: st.robotId,
        baseHeight: st.baseHeight,
        obstacles: st.obstacles,
        jacAnalysis,
        showCollisionProxies: st.showCollisionProxies,
        showObstacles: st.showObstacles,
        showComMarkers: st.showComMarkers,
        showEEVelocityVectors: st.showEEVelocityVectors,
        showTorqueIndicators: st.showTorqueIndicators,
        showDesiredVsActualPath: st.showDesiredVsActualPath,
        showSingularityIndicator: st.showSingularityIndicator,
      });

      const singleManipVisible = !st.multiRobotEnabled && !st.mobileModeEnabled;
      pedestalGroup.visible = singleManipVisible;
      dynamicRobotGroup.visible = singleManipVisible;
      multiCtrl.updateFrame({
        multiRobotEnabled: st.multiRobotEnabled && !st.mobileModeEnabled,
        instances: st.robotInstances,
        obj: st.manipulatedObject,
        plannerRes: st.plannerResult,
        showPlannerOverlay: st.showPlannerOverlay,
        graspPlan: st.graspPlanResult,
        showGraspOverlay: st.activeInspectorTab === 'grasp',
      });
      mobileCtrl.updateFrame({
        mobileModeEnabled: st.mobileModeEnabled,
        robotParams: st.mobileRobotParams,
        pose: st.mobilePose,
        wheelAngleL: st.mobileWheelAngleL,
        wheelAngleR: st.mobileWheelAngleR,
        trail: st.mobileTrail,
        odomPose: st.mobileOdomPose,
        ekfState: st.mobileEkfState,
        lidarScan: st.lidarScan,
        showLidarRays: st.mobileShowLidarRays,
        occupancyGrid: st.occupancyGrid,
        showGridOverlay: st.mobileShowGridOverlay,
        planResult: st.mobilePlanResult,
        lastPPCommand: st.mobileLastPPCommand,
        goalXY: st.mobileGoalXY,
        showArmOverlay: st.activeInspectorTab === 'mobile-manip' || st.activeInspectorTab === 'vision-mission' || Boolean(st.mobileManipState && st.mobileModeEnabled),
        manipScenario: st.mobileManipScenario,
        manipState: st.mobileManipState,
      });

      const activeArmPose = st.mobileModeEnabled && st.mobileManipState
        ? undefined
        : fk.endEffector;
      const camWorldPose = getCameraPresetWorldPose(
        st.cameraMountMode,
        { pos: st.cameraCustomPos, rpy: st.cameraCustomRpy },
        activeArmPose,
        mobilePoseToMat4(st.mobilePose, 0)
      );
      visionCtrl.updateFrame({
        showAssemblyWorkstation: st.showAssemblyWorkstation,
        showCameraFrustum: st.showCameraFrustum,
        cameraWorldPose: camWorldPose,
        cameraIntrinsics: st.cameraIntrinsics,
        partPositions: st.assemblyPartPositions,
        mobileSceneVisible: st.mobileModeEnabled,
        camAttachedToEE: st.cameraMountMode === 'wrist-ee',
        eeWorldMat4: fk.endEffector,
      });
      const eeTriad = frameTriads[st.dhRows.length];
      if (eeTriad) {
        const eeRing = eeTriad.getObjectByName('selectionRing') as THREE.Mesh | undefined;
        if (eeRing) {
          if (jacAnalysis.status === 'Singular') {
            eeRing.visible = eeTriad.visible;
            eeRing.material = mats.directWireInvalid;
          } else if (jacAnalysis.status === 'Near Singularity') {
            eeRing.visible = eeTriad.visible;
            eeRing.material = mats.amberHighlight;
          } else {
            eeRing.material = mats.amberHighlight;
          }
        }
      }

      // IK Target Pose Marker
      const showTarget = st.showIKTarget;
      ikTargetMarker.visible = showTarget;
      if (showTarget) {
        const tgt = st.ikTarget;
        const R = tgt.useOrientation
          ? rpyToMat3(tgt.roll, tgt.pitch, tgt.yaw)
          : [
              [1, 0, 0],
              [0, 1, 0],
              [0, 0, 1],
            ] as [[number, number, number], [number, number, number], [number, number, number]];
        const M = mat4FromRAndP(R, [tgt.x, tgt.y, tgt.z]);
        mat4ToThree(M, ikTargetMarker.matrix);
        ikTargetMarker.matrixWorldNeedsUpdate = true;
        const triadObj = ikTargetMarker.getObjectByName('ikTargetTriad');
        if (triadObj) triadObj.visible = tgt.useOrientation;
        if (st.showLabels || st.showAxis) {
          labelItems.push({
            id: 'ik-target',
            text: 'Target {IK}',
            pos: new THREE.Vector3(tgt.x, tgt.y, tgt.z + 0.1),
            kind: 'ee',
          });
        }
      }

      // Direct Matrix Mode Ghost Frame
      const showDirect = st.transformMode === 'direct-matrix';
      directGhost.visible = showDirect;
      if (showDirect) {
        const val = validateSE3(st.directMatrix);
        if (val.hasFiniteValues) {
          mat4ToThree(st.directMatrix, directGhost.matrix);
          directGhost.matrixWorldNeedsUpdate = true;
          const wire = directGhost.getObjectByName('directWireCube') as THREE.LineSegments | undefined;
          if (wire) {
            wire.material = val.isValidSE3 ? mats.directWireValid : mats.directWireInvalid;
          }
          if (st.showLabels || st.showAxis) {
            labelItems.push({
              id: 'direct-m',
              text: val.isValidSE3 ? 'Direct {M}' : 'Direct {M} (Invalid SE3)',
              pos: new THREE.Vector3(
                st.directMatrix[0][3],
                st.directMatrix[1][3],
                st.directMatrix[2][3] + 0.12
              ),
              kind: 'direct',
            });
          }
        }
      }

      if (camAnimating) {
        camera.position.x = THREE.MathUtils.damp(camera.position.x, _camTargetPos.x, 10, dt);
        camera.position.y = THREE.MathUtils.damp(camera.position.y, _camTargetPos.y, 10, dt);
        camera.position.z = THREE.MathUtils.damp(camera.position.z, _camTargetPos.z, 10, dt);
        controls.target.x = THREE.MathUtils.damp(controls.target.x, _camTargetLook.x, 10, dt);
        controls.target.y = THREE.MathUtils.damp(controls.target.y, _camTargetLook.y, 10, dt);
        controls.target.z = THREE.MathUtils.damp(controls.target.z, _camTargetLook.z, 10, dt);
        if (
          camera.position.distanceTo(_camTargetPos) < 0.004 &&
          controls.target.distanceTo(_camTargetLook) < 0.004
        ) {
          camera.position.copy(_camTargetPos);
          controls.target.copy(_camTargetLook);
          camAnimating = false;
        } else {
          needsMoreFrames = true;
        }
      }

      controls.update();
      robotRoot.updateMatrixWorld(true);

      const now = performance.now();
      if (now - lastLabelSync > 42) {
        lastLabelSync = now;
        const w = container.clientWidth;
        const h = container.clientHeight;
        const projected: ProjectedLabel[] = [];
        for (const item of labelItems) {
          _vProj.copy(item.pos).applyMatrix4(robotRoot.matrixWorld).project(camera);
          if (_vProj.z > -1 && _vProj.z < 1) {
            const sx = (_vProj.x * 0.5 + 0.5) * w;
            const sy = (-_vProj.y * 0.5 + 0.5) * h;
            if (sx > 10 && sx < w - 10 && sy > 10 && sy < h - 10) {
              projected.push({ id: item.id, text: item.text, x: sx, y: sy, kind: item.kind });
            }
          }
        }
        setLabels(projected);
      }

      return needsMoreFrames;
    };

    const requestRender = () => {
      if (disposed) return;
      if (renderBusy) {
        renderDirty = true;
        return;
      }
      renderBusy = true;
      frameId = requestAnimationFrame(() => {
        if (disposed) return;
        renderDirty = false;
        const now = performance.now();
        const dt = Math.min(0.05, Math.max(0.001, (now - lastTime) / 1000));
        lastTime = now;

        const keepGoing = updateRobotPoseAndLabels(dt);
        renderer.render(scene, camera);

        const done = () => {
          if (disposed) return;
          renderBusy = false;
          if (renderDirty || keepGoing) {
            requestRender();
          }
        };
        if (isSoftwareGl) afterDraw(done);
        else done();
      });
    };

    controls.addEventListener('change', () => {
      lastLabelSync = 0;
      requestRender();
    });

    if (!isSoftwareGl) {
      renderer.compile(scene, camera);
    }

    const ro = new ResizeObserver(() => {
      if (disposed) return;
      const w = Math.max(1, container.clientWidth);
      const h = Math.max(1, container.clientHeight);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
      lastLabelSync = 0;
      requestRender();
    });
    ro.observe(container);

    sceneApiRef.current = {
      requestRender,
      rebuildRobot,
      rebuildPedestal,
      rebuildWorkspace,
      rebuildOverlays,
      clearTrail: clearTrailInternal,
      animateToCamera,
      captureVisionCamera: () => {
        if (disposed) return;
        const st = stateRef.current;
        const fkCur = computeForwardKinematics(st.dhRows, st.q);
        const camW = getCameraPresetWorldPose(
          st.cameraMountMode,
          { pos: st.cameraCustomPos, rpy: st.cameraCustomRpy },
          fkCur.endEffector,
          mobilePoseToMat4(st.mobilePose, 0)
        );
        updateRobotPoseAndLabels(0.016);
        const frame = visionCtrl.captureCameraFrame(camW, st.cameraIntrinsics);
        useLabStore.getState().processVisionFrame(frame);
      },
    };

    requestRender();

    return () => {
      disposed = true;
      cancelAnimationFrame(frameId);
      clearTimeout(frameId);
      ro.disconnect();
      renderer.domElement.removeEventListener('webglcontextlost', onContextLost);
      renderer.domElement.removeEventListener('webglcontextrestored', onContextRestored);
      engOverlays.dispose();
      multiCtrl.dispose();
      mobileCtrl.dispose();
      visionCtrl.dispose();
      controls.dispose();
      disposeObjectTree(scene);
      mats.dispose();
      gridTex.dispose();
      shadowTex.dispose();
      envTex.dispose();
      floorMat.dispose();
      trailMat.dispose();
      renderer.dispose();
      if (renderer.domElement.parentNode === container) {
        container.removeChild(renderer.domElement);
      }
      sceneApiRef.current = null;
    };
  }, [setAllJoints]);

  // Rebuild full manipulator when robot topology changes (e.g., Planar 2R -> RRP -> RPP -> SCARA -> PUMA 560)
  const topologyKey = `${robotId}:${dhRows.map((r) => r.jointType).join('')}`;
  useEffect(() => {
    sceneApiRef.current?.rebuildRobot(dhRows, baseHeight, baseRadius);
    sceneApiRef.current?.rebuildWorkspace(dhRows, workspaceDensity);
    sceneApiRef.current?.requestRender();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [topologyKey]);

  // Rebuild base pedestal dynamically when baseHeight or baseRadius changes
  useEffect(() => {
    sceneApiRef.current?.rebuildPedestal(baseHeight, baseRadius);
    sceneApiRef.current?.requestRender();
  }, [baseHeight, baseRadius]);

  // Rebuild workspace cloud when DH dimensions or density change
  const dhDimsKey = dhRows
    .map((r) => `${r.a.toFixed(3)},${r.dOffset.toFixed(3)},${r.alpha.toFixed(3)},${r.min.toFixed(3)},${r.max.toFixed(3)}`)
    .join('|');
  useEffect(() => {
    if (showWorkspace) {
      sceneApiRef.current?.rebuildWorkspace(dhRows, workspaceDensity);
    }
    sceneApiRef.current?.requestRender();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [dhDimsKey, showWorkspace, workspaceDensity]);

  // Rebuild Cartesian paths, obstacles, multi-robot geometries & planner lines when changed
  const multiTopologyKey = robotInstances
    .map((r) => `${r.id}:${r.modelId}:${r.basePose.position.join(',')}:${r.basePose.rpy.yaw.toFixed(3)}`)
    .join('|');
  useEffect(() => {
    sceneApiRef.current?.rebuildOverlays();
    sceneApiRef.current?.requestRender();
  }, [obstacles, cartResult, cartWaypoints, dhRows, multiTopologyKey, manipulatedObject.shape, manipulatedObject.dimensions, plannerResult, graspPlanResult, mobileObstacles]);

  // Re-render on every kinematic or visualization flag change
  useEffect(() => {
    sceneApiRef.current?.requestRender();
  }, [
    q,
    dhRows,
    transformMode,
    directMatrix,
    selectedFrameIndex,
    showAxis,
    showWorldFrame,
    showJointFrames,
    showEEFrame,
    showGroundGrid,
    showLabels,
    showTrail,
    ikTarget,
    showIKTarget,
    isAnimatingDemo,
    qDot,
    dynQDot,
    dynQDDot,
    linkInertialParams,
    gravityVec,
    showCollisionProxies,
    showObstacles,
    showComMarkers,
    showEEVelocityVectors,
    showTorqueIndicators,
    showDesiredVsActualPath,
    showSingularityIndicator,
    multiRobotEnabled,
    robotInstances,
    manipulatedObject,
    showPlannerOverlay,
    activeInspectorTab,
    mobileModeEnabled,
    mobileRobotParams,
    mobilePose,
    mobileWheelAngleL,
    mobileWheelAngleR,
    mobileTrail,
    mobileOdomPose,
    mobileEkfState,
    lidarScan,
    mobileShowLidarRays,
    occupancyGrid,
    mobileShowGridOverlay,
    mobilePlanResult,
    mobileLastPPCommand,
    mobileGoalXY,
    mobileManipState,
    cameraMountMode,
    cameraIntrinsics,
    cameraCustomPos,
    cameraCustomRpy,
    showCameraFrustum,
    showAssemblyWorkstation,
    assemblyPartPositions,
  ]);

  useEffect(() => {
    if (visionCaptureNonce === 0) return;
    sceneApiRef.current?.captureVisionCamera();
  }, [visionCaptureNonce]);

  useEffect(() => {
    sceneApiRef.current?.clearTrail();
    sceneApiRef.current?.requestRender();
  }, [trailNonce]);

  useEffect(() => {
    if (cameraResetNonce === 0) return;
    sceneApiRef.current?.animateToCamera(cameraPreset, baseHeight);
  }, [cameraPreset, cameraResetNonce, baseHeight]);

  const activePreset = ROBOT_PRESETS[robotId];

  return (
    <div
      className={
        isViewportFullscreen
          ? 'fixed inset-0 z-50 bg-[#141E2B] flex flex-col'
          : 'relative w-full h-full min-h-[480px] bg-[#141E2B] overflow-hidden select-none'
      }
    >
      {/* Dedicated empty Three.js WebGL canvas mount */}
      <div
        ref={mountRef}
        className="absolute inset-0 w-full h-full cursor-grab active:cursor-grabbing"
      />

      {contextLost && (
        <div className="absolute inset-0 z-30 flex items-center justify-center bg-[#141E2B]/95 text-xs text-[#B2C1C5]">
          WebGL rendering context paused — restoring scene automatically.
        </div>
      )}

      {/* Projected 3D Axis, Frame & Link Labels (pointer-events-none, no backdrop-filter) */}
      <div className="pointer-events-none absolute inset-0 overflow-hidden">
        {labels.map((lbl) => (
          <span
            key={lbl.id}
            style={{
              transform: `translate(${Math.round(lbl.x)}px, ${Math.round(lbl.y)}px) translate(-50%, -100%)`,
            }}
            className={`absolute top-0 left-0 font-mono leading-none whitespace-nowrap ${
              lbl.kind === 'axisX'
                ? 'text-[11px] font-bold text-red-400 px-1 py-0.5 bg-[#141E2B]/85 rounded-sm'
                : lbl.kind === 'axisY'
                ? 'text-[11px] font-bold text-emerald-400 px-1 py-0.5 bg-[#141E2B]/85 rounded-sm'
                : lbl.kind === 'axisZ'
                ? 'text-[11px] font-bold text-blue-400 px-1 py-0.5 bg-[#141E2B]/85 rounded-sm'
                : lbl.kind === 'selected'
                ? 'text-[11px] px-1.5 py-0.5 rounded-sm bg-[#26394D]/95 text-amber-200 border border-amber-400/75'
                : lbl.kind === 'direct'
                ? 'text-[11px] px-1.5 py-0.5 rounded-sm bg-[#26394D]/95 text-amber-200 border border-amber-400/75'
                : lbl.kind === 'ee'
                ? 'text-[11px] px-1.5 py-0.5 rounded-sm bg-[#26394D]/95 text-[#E8E9E2] border border-[#71899B]'
                : lbl.kind === 'link'
                ? 'text-[10px] px-1.5 py-0.5 rounded-sm bg-[#141E2B]/85 text-[#E8E9E2] border border-[#405B72]'
                : 'text-[10px] px-1.5 py-0.5 rounded-sm bg-[#141E2B]/85 text-[#B2C1C5]'
            }`}
          >
            {lbl.text}
          </span>
        ))}
      </div>

      {/* Minimal Top-Left Simulation Status Strip (clean static typography, zero pulsing dots) */}
      <div className="pointer-events-none absolute top-3.5 left-4 z-10 flex items-center gap-2.5 text-xs text-[#B2C1C5] bg-[#26394D]/95 px-3 py-1.5 rounded-md border border-[#71899B]/55">
        <span className="font-medium text-[#E8E9E2]">{activePreset.name}</span>
        <span aria-hidden="true">·</span>
        <span className="font-mono text-[#B2C1C5]">
          {dhRows.map((r) => r.jointType).join('-')}
        </span>
        <span aria-hidden="true">·</span>
        <span
          className={
            simStatus === 'Sweeping'
              ? 'text-amber-300 font-medium'
              : simStatus === 'Moving'
              ? 'text-[#E8E9E2] font-medium'
              : 'text-[#B2C1C5]'
          }
        >
          {simStatus}
        </span>
        {showAxis && (
          <>
            <span aria-hidden="true">·</span>
            <span className="font-mono">
              <span className="text-red-400">X</span>{' '}
              <span className="text-emerald-400">Y</span>{' '}
              <span className="text-blue-400">Z</span>
            </span>
          </>
        )}
        {transformMode === 'direct-matrix' && (
          <>
            <span aria-hidden="true">·</span>
            <span className="text-amber-400 font-medium">Direct Matrix</span>
          </>
        )}
        {singularityStatus !== 'Nominal' && (
          <>
            <span aria-hidden="true">·</span>
            <span
              className={
                singularityStatus === 'Singular'
                  ? 'text-rose-400 font-semibold'
                  : 'text-amber-300 font-medium'
              }
            >
              {singularityStatus}
            </span>
          </>
        )}
      </div>

      {/* Unobtrusive Edge Expand/Collapse Handles for Side Panels */}
      {!isViewportFullscreen && (
        <>
          <button
            type="button"
            onClick={toggleLeftPanel}
            title={leftPanelOpen ? 'Collapse Robot Configuration Panel' : 'Expand Robot Configuration Panel'}
            aria-label={leftPanelOpen ? 'Collapse Left Panel' : 'Expand Left Panel'}
            className="hidden lg:flex items-center justify-center absolute top-1/2 -translate-y-1/2 left-0 z-20 w-5 h-14 bg-[#26394D] hover:bg-[#405B72] text-[#B2C1C5] hover:text-[#E8E9E2] border-y border-r border-[#71899B]/60 rounded-r-md transition-colors cursor-pointer"
          >
            {leftPanelOpen ? <ChevronLeft className="w-3.5 h-3.5" /> : <ChevronRight className="w-3.5 h-3.5" />}
          </button>

          <button
            type="button"
            onClick={toggleRightPanel}
            title={rightPanelOpen ? 'Collapse Mathematical Inspector Panel' : 'Expand Mathematical Inspector Panel'}
            aria-label={rightPanelOpen ? 'Collapse Right Panel' : 'Expand Right Panel'}
            className="hidden lg:flex items-center justify-center absolute top-1/2 -translate-y-1/2 right-0 z-20 w-5 h-14 bg-[#26394D] hover:bg-[#405B72] text-[#B2C1C5] hover:text-[#E8E9E2] border-y border-l border-[#71899B]/60 rounded-l-md transition-colors cursor-pointer"
          >
            {rightPanelOpen ? <ChevronRight className="w-3.5 h-3.5" /> : <ChevronLeft className="w-3.5 h-3.5" />}
          </button>
        </>
      )}

      {/* Collapsible Unified Bottom Camera & Simulation Dock (zero backdrop-filter over WebGL) */}
      <div className="absolute bottom-3 left-1/2 -translate-x-1/2 z-20 flex flex-col items-center max-w-[95%]">
        <button
          type="button"
          onClick={() => setHudCollapsed((v) => !v)}
          className="mb-1 flex items-center gap-1.5 px-2.5 py-1 text-[11px] font-medium text-[#E8E9E2] bg-[#26394D] hover:bg-[#405B72] border border-[#71899B]/60 rounded-md transition-colors whitespace-nowrap cursor-pointer"
          aria-expanded={!hudCollapsed}
        >
          {hudCollapsed ? <ChevronUp className="w-3.5 h-3.5" /> : <ChevronDown className="w-3.5 h-3.5" />}
          <span>{hudCollapsed ? 'Show Camera Bar' : 'Hide Camera Bar'}</span>
        </button>

        {!hudCollapsed && (
          <div className="flex flex-wrap items-center justify-center gap-1.5 px-2.5 py-2 bg-[#26394D] border border-[#71899B]/60 rounded-lg shadow-md">
            {/* Camera View Presets */}
            <div className="flex items-center gap-0.5 pr-2 border-r border-[#405B72]">
              {(['iso', 'front', 'side', 'top'] as CameraPreset[]).map((p) => (
                <button
                  key={p}
                  type="button"
                  onClick={() => triggerCameraPreset(p)}
                  className={`px-2.5 py-1 text-[11px] font-medium rounded transition-colors whitespace-nowrap cursor-pointer ${
                    cameraPreset === p
                      ? 'bg-[#71899B] text-[#141E2B] font-semibold border border-[#B2C1C5]/60'
                      : 'text-[#B2C1C5] hover:text-[#E8E9E2] hover:bg-[#405B72] border border-transparent'
                  }`}
                >
                  {p === 'iso' ? 'Isometric' : p.charAt(0).toUpperCase() + p.slice(1)}
                </button>
              ))}
              <button
                type="button"
                onClick={() => triggerCameraPreset('iso')}
                title="Reset Camera View"
                className="flex items-center gap-1 px-2 py-1 text-[11px] text-[#B2C1C5] hover:text-[#E8E9E2] hover:bg-[#405B72] rounded transition-colors whitespace-nowrap cursor-pointer"
              >
                <RotateCcw className="w-3 h-3" />
                <span>Reset Cam</span>
              </button>
            </div>

            {/* Playback, Trail & Fullscreen */}
            <div className="flex items-center gap-1">
              <button
                type="button"
                onClick={() => setAnimatingDemo(!isAnimatingDemo)}
                className={`flex items-center gap-1 px-2.5 py-1 text-[11px] font-medium rounded transition-colors whitespace-nowrap cursor-pointer ${
                  isAnimatingDemo
                    ? 'bg-[#71899B] text-[#141E2B] font-semibold border border-[#B2C1C5]'
                    : 'text-[#E8E9E2] hover:bg-[#405B72] border border-transparent'
                }`}
              >
                {isAnimatingDemo ? <Pause className="w-3 h-3" /> : <Play className="w-3 h-3" />}
                <span>{isAnimatingDemo ? 'Pause' : 'Sweep'}</span>
              </button>

              <button
                type="button"
                onClick={clearTrail}
                className="px-2 py-1 text-[11px] text-[#B2C1C5] hover:text-[#E8E9E2] hover:bg-[#405B72] rounded transition-colors whitespace-nowrap cursor-pointer"
              >
                Clear Trail
              </button>

              <button
                type="button"
                onClick={toggleViewportFullscreen}
                title={isViewportFullscreen ? 'Exit Fullscreen (Esc)' : 'Expand Viewport Fullscreen'}
                className="flex items-center gap-1 px-2.5 py-1 text-[11px] font-medium text-[#E8E9E2] bg-[#405B72] hover:bg-[#71899B] hover:text-[#141E2B] border border-[#71899B] rounded transition-colors whitespace-nowrap cursor-pointer"
              >
                {isViewportFullscreen ? (
                  <>
                    <Minimize2 className="w-3 h-3" />
                    <span>Exit Full</span>
                  </>
                ) : (
                  <>
                    <Maximize2 className="w-3 h-3" />
                    <span>Fullscreen</span>
                  </>
                )}
              </button>
            </div>
          </div>
        )}
      </div>
    </div>
  );
}
