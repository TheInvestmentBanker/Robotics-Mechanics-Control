import * as THREE from 'three';
import { effectiveDHValues } from '../math/dh';
import { extractRPY, Mat4, mat4Multiply, mat4Trans, Vec3 } from '../math/matrix';
import {
  computeRobotInstanceWorldFK,
  GraspPlanResult,
  ManipulatedObject,
  RobotInstance,
} from '../math/multiRobot';
import type { SamplingPlanResult } from '../math/planners';

const _vA = new THREE.Vector3();
const _vB = new THREE.Vector3();
const _vDir = new THREE.Vector3();
const _vUp = new THREE.Vector3(0, 1, 0);
const _quat = new THREE.Quaternion();
const _mat = new THREE.Matrix4();

function setGroupFromMat4(obj: THREE.Object3D, M: Mat4) {
  _mat.set(
    M[0][0], M[0][1], M[0][2], M[0][3],
    M[1][0], M[1][1], M[1][2], M[1][3],
    M[2][0], M[2][1], M[2][2], M[2][3],
    M[3][0], M[3][1], M[3][2], M[3][3]
  );
  _mat.decompose(obj.position, obj.quaternion, _vA);
}

function orientBeam(beam: THREE.Mesh, a: Vec3, b: Vec3) {
  _vA.set(a[0], a[1], a[2]);
  _vB.set(b[0], b[1], b[2]);
  _vDir.subVectors(_vB, _vA);
  const len = _vDir.length();
  if (len < 0.005) {
    beam.visible = false;
    return;
  }
  beam.visible = true;
  beam.position.copy(_vA).addScaledVector(_vDir, 0.5);
  _vDir.normalize();
  _quat.setFromUnitVectors(_vUp, _vDir);
  beam.quaternion.copy(_quat);
  beam.scale.set(1, len, 1);
}

function disposeChildren(group: THREE.Group) {
  while (group.children.length > 0) {
    const ch = group.children[0];
    group.remove(ch);
    ch.traverse((node) => {
      const m = node as THREE.Mesh | THREE.Line;
      m.geometry?.dispose?.();
    });
  }
}

interface BuiltRobotVisual {
  root: THREE.Group;
  pedestal: THREE.Mesh;
  jointCyls: THREE.Mesh[];
  beams: THREE.Mesh[];
  eeGroup: THREE.Group;
  leftFinger: THREE.Mesh;
  rightFinger: THREE.Mesh;
  accentMat: THREE.MeshStandardMaterial;
}

export interface MultiRobotViewportController {
  rebuildRobotsAndObject: (
    instances: RobotInstance[],
    obj: ManipulatedObject,
    plannerRes: SamplingPlanResult | null,
    graspPlan: GraspPlanResult | null
  ) => void;
  updateFrame: (params: {
    multiRobotEnabled: boolean;
    instances: RobotInstance[];
    obj: ManipulatedObject;
    plannerRes: SamplingPlanResult | null;
    showPlannerOverlay: boolean;
    graspPlan: GraspPlanResult | null;
    showGraspOverlay: boolean;
  }) => void;
  dispose: () => void;
}

export function createMultiRobotViewportController(
  scene: THREE.Scene,
  localRobotRoot: THREE.Group
): MultiRobotViewportController {
  // Floor-referenced World {W} group (Z_W up -> RotX(-pi/2) at floor y = 0)
  const worldRoot = new THREE.Group();
  worldRoot.rotation.x = -Math.PI / 2;
  worldRoot.position.y = 0;
  scene.add(worldRoot);

  const robotsGroup = new THREE.Group();
  const objectGroup = new THREE.Group();
  const graspGroup = new THREE.Group();
  worldRoot.add(robotsGroup, objectGroup, graspGroup);

  // Sampling planner overlays live inside localRobotRoot ({0} frame of active robot)
  const plannerGroup = new THREE.Group();
  localRobotRoot.add(plannerGroup);

  const metalDarkMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.45, metalness: 0.55 });
  const linkAlumMat = new THREE.MeshStandardMaterial({ color: 0xcbd5e1, roughness: 0.35, metalness: 0.65 });
  const objMatFree = new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.35, metalness: 0.2 });
  const objMatA = new THREE.MeshStandardMaterial({ color: 0x22d3ee, roughness: 0.35, metalness: 0.2 });
  const objMatB = new THREE.MeshStandardMaterial({ color: 0x34d399, roughness: 0.35, metalness: 0.2 });

  const treeLineMat = new THREE.LineBasicMaterial({ color: 0x475569, transparent: true, opacity: 0.45 });
  const finalPathMat = new THREE.LineBasicMaterial({ color: 0x34d399, transparent: true, opacity: 0.95 });

  const unitCylGeo = new THREE.CylinderGeometry(0.022, 0.022, 1, 14);
  const jointGeo = new THREE.CylinderGeometry(0.042, 0.042, 0.078, 20);
  const fingerGeo = new THREE.BoxGeometry(0.012, 0.014, 0.055);
  const palmGeo = new THREE.BoxGeometry(0.085, 0.024, 0.02);

  const robotVisuals = new Map<string, BuiltRobotVisual>();
  let objectMesh: THREE.Mesh | null = null;
  let objectAxes: THREE.AxesHelper | null = null;

  const disposeRobotVisual = (vis: BuiltRobotVisual) => {
    vis.pedestal.geometry.dispose();
    vis.accentMat.dispose();
    robotsGroup.remove(vis.root);
  };

  const rebuildRobotsAndObject: MultiRobotViewportController['rebuildRobotsAndObject'] = (
    instances,
    obj,
    plannerRes,
    graspPlan
  ) => {
    // Rebuild robot visuals
    for (const vis of robotVisuals.values()) disposeRobotVisual(vis);
    robotVisuals.clear();

    for (const inst of instances) {
      const root = new THREE.Group();
      const accentMat = new THREE.MeshStandardMaterial({
        color: new THREE.Color(inst.accentColor),
        roughness: 0.3,
        metalness: 0.4,
      });

      const pedH = Math.max(0.04, inst.basePose.position[2]);
      const pedGeo = new THREE.CylinderGeometry(0.068, 0.11, pedH, 20);
      const pedestal = new THREE.Mesh(pedGeo, metalDarkMat);
      pedestal.rotation.x = Math.PI / 2; // align cylinder Y with Z_W
      pedestal.position.set(inst.basePose.position[0], inst.basePose.position[1], pedH * 0.5);
      root.add(pedestal);

      const jointCyls: THREE.Mesh[] = [];
      const beams: THREE.Mesh[] = [];

      for (let i = 0; i < inst.dhRows.length; i++) {
        const jMesh = new THREE.Mesh(jointGeo, i === 0 ? accentMat : metalDarkMat);
        root.add(jMesh);
        jointCyls.push(jMesh);

        const dBeam = new THREE.Mesh(unitCylGeo, linkAlumMat);
        root.add(dBeam);
        beams.push(dBeam);

        const aBeam = new THREE.Mesh(unitCylGeo, i % 2 === 0 ? linkAlumMat : accentMat);
        root.add(aBeam);
        beams.push(aBeam);
      }

      const eeGroup = new THREE.Group();
      const palm = new THREE.Mesh(palmGeo, accentMat);
      palm.position.z = 0.01;
      const leftFinger = new THREE.Mesh(fingerGeo, linkAlumMat);
      const rightFinger = new THREE.Mesh(fingerGeo, linkAlumMat);
      leftFinger.position.set(-0.03, 0, 0.045);
      rightFinger.position.set(0.03, 0, 0.045);
      eeGroup.add(palm, leftFinger, rightFinger, new THREE.AxesHelper(0.11));
      root.add(eeGroup);

      robotsGroup.add(root);
      robotVisuals.set(inst.id, {
        root,
        pedestal,
        jointCyls,
        beams,
        eeGroup,
        leftFinger,
        rightFinger,
        accentMat,
      });
    }

    // Rebuild object mesh
    disposeChildren(objectGroup);
    let objGeo: THREE.BufferGeometry;
    if (obj.shape === 'sphere') {
      objGeo = new THREE.SphereGeometry(Math.max(0.02, obj.dimensions[0]), 20, 16);
    } else if (obj.shape === 'cylinder') {
      objGeo = new THREE.CylinderGeometry(
        Math.max(0.02, obj.dimensions[0]),
        Math.max(0.02, obj.dimensions[0]),
        Math.max(0.03, obj.dimensions[2]),
        20
      );
    } else {
      objGeo = new THREE.BoxGeometry(
        Math.max(0.03, obj.dimensions[0]),
        Math.max(0.03, obj.dimensions[1]),
        Math.max(0.03, obj.dimensions[2])
      );
    }
    objectMesh = new THREE.Mesh(objGeo, objMatFree);
    objectAxes = new THREE.AxesHelper(0.12);
    objectMesh.add(objectAxes);
    objectGroup.add(objectMesh);

    // Rebuild grasp triad markers
    disposeChildren(graspGroup);
    if (graspPlan) {
      const addMarker = (M: Mat4, scale: number) => {
        const g = new THREE.Group();
        setGroupFromMat4(g, M);
        g.add(new THREE.AxesHelper(scale));
        graspGroup.add(g);
      };
      addMarker(graspPlan.preGraspWorldPose, 0.09);
      addMarker(graspPlan.graspWorldPose, 0.13);
      addMarker(graspPlan.retreatWorldPose, 0.07);
    }

    // Rebuild sampling planner edges + final path in local Robot Frame {0}
    disposeChildren(plannerGroup);
    if (plannerRes) {
      if (plannerRes.edgesEE.length > 0) {
        const verts: number[] = [];
        for (const e of plannerRes.edgesEE) {
          verts.push(e.fromEE[0], e.fromEE[1], e.fromEE[2], e.toEE[0], e.toEE[1], e.toEE[2]);
        }
        const geo = new THREE.BufferGeometry();
        geo.setAttribute('position', new THREE.Float32BufferAttribute(verts, 3));
        plannerGroup.add(new THREE.LineSegments(geo, treeLineMat));
      }
      if (plannerRes.finalPathEE.length >= 2) {
        const pts = plannerRes.finalPathEE.map((p) => new THREE.Vector3(p[0], p[1], p[2]));
        const pGeo = new THREE.BufferGeometry().setFromPoints(pts);
        plannerGroup.add(new THREE.Line(pGeo, finalPathMat));
      }
    }
  };

  const updateFrame: MultiRobotViewportController['updateFrame'] = ({
    multiRobotEnabled,
    instances,
    obj,
    plannerRes,
    showPlannerOverlay,
    graspPlan,
    showGraspOverlay,
  }) => {
    worldRoot.visible = multiRobotEnabled;
    plannerGroup.visible = Boolean(showPlannerOverlay && plannerRes);
    graspGroup.visible = Boolean(multiRobotEnabled && showGraspOverlay && graspPlan);

    if (!multiRobotEnabled) return;

    for (const inst of instances) {
      const vis = robotVisuals.get(inst.id);
      if (!vis) continue;
      vis.root.visible = inst.visible;
      if (!inst.visible) continue;

      const fk = computeRobotInstanceWorldFK(inst);
      for (let i = 0; i < inst.dhRows.length; i++) {
        const row = inst.dhRows[i];
        const eff = effectiveDHValues(row, inst.q[i] ?? row.home);
        const TwPrev = fk.worldTransforms[i];
        const oPrev = fk.worldOrigins[i];
        const zPrev = fk.worldZAxes[i];
        const pMid: Vec3 = [
          oPrev[0] + eff.d * zPrev[0],
          oPrev[1] + eff.d * zPrev[1],
          oPrev[2] + eff.d * zPrev[2],
        ];
        const oCurr = fk.worldOrigins[i + 1];

        const jc = vis.jointCyls[i];
        if (jc && TwPrev) {
          setGroupFromMat4(jc, TwPrev);
          // Align Cylinder Y to joint Z axis
          const rotMat = mat4Multiply(TwPrev, mat4Trans(0, 0, 0));
          const rpy = extractRPY(rotMat);
          void rpy;
          jc.rotateX(Math.PI / 2);
        }

        const dBeam = vis.beams[i * 2];
        const aBeam = vis.beams[i * 2 + 1];
        if (dBeam) orientBeam(dBeam, oPrev, pMid);
        if (aBeam) orientBeam(aBeam, pMid, oCurr);
      }

      setGroupFromMat4(vis.eeGroup, fk.worldEndEffector);
      const isOwner = obj.graspState === 'grasped' && obj.attachedRobotId === inst.id;
      const halfOpen = isOwner ? obj.gripperOpening * 0.52 : 0.042;
      vis.leftFinger.position.x = -halfOpen;
      vis.rightFinger.position.x = halfOpen;
    }

    if (objectMesh) {
      setGroupFromMat4(objectMesh, obj.worldPose);
      objectMesh.material =
        obj.graspState === 'free'
          ? objMatFree
          : obj.attachedRobotId === 'robot-a'
          ? objMatA
          : objMatB;
    }
  };

  const dispose = () => {
    for (const vis of robotVisuals.values()) disposeRobotVisual(vis);
    robotVisuals.clear();
    disposeChildren(objectGroup);
    disposeChildren(graspGroup);
    disposeChildren(plannerGroup);
    unitCylGeo.dispose();
    jointGeo.dispose();
    fingerGeo.dispose();
    palmGeo.dispose();
    metalDarkMat.dispose();
    linkAlumMat.dispose();
    objMatFree.dispose();
    objMatA.dispose();
    objMatB.dispose();
    treeLineMat.dispose();
    finalPathMat.dispose();
    scene.remove(worldRoot);
    localRobotRoot.remove(plannerGroup);
  };

  return { rebuildRobotsAndObject, updateFrame, dispose };
}
