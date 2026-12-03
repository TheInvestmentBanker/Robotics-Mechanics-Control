import * as THREE from 'three';
import type { CartesianPlanResult, CartesianWaypoint } from '../math/cartesian';
import {
  buildRobotCollisionProxies,
  CollisionObstacle,
  evaluateRobotCollisions,
} from '../math/collision';
import type { DHRow, ForwardKinematicsResult } from '../math/dh';
import {
  computeInverseDynamicsRNEA,
  LinkInertialParams,
} from '../math/dynamics';
import {
  computeGeometricJacobian,
  JacobianAnalysis,
  mapJointVelocities,
} from '../math/kinematics';
import type { RobotId } from '../math/robots';
import type { Vec3 } from '../math/matrix';

const _vA = new THREE.Vector3();
const _vB = new THREE.Vector3();
const _vDir = new THREE.Vector3();
const _vUp = new THREE.Vector3(0, 1, 0);
const _quat = new THREE.Quaternion();

function disposeGroupChildren(group: THREE.Group) {
  while (group.children.length > 0) {
    const ch = group.children[0];
    group.remove(ch);
    ch.traverse((node) => {
      const m = node as THREE.Mesh | THREE.Line;
      m.geometry?.dispose?.();
    });
  }
}

function orientSegmentMesh(mesh: THREE.Object3D, a: Vec3, b: Vec3, radius: number) {
  _vA.set(a[0], a[1], a[2]);
  _vB.set(b[0], b[1], b[2]);
  _vDir.subVectors(_vB, _vA);
  const len = _vDir.length();
  const midX = 0.5 * (a[0] + b[0]);
  const midY = 0.5 * (a[1] + b[1]);
  const midZ = 0.5 * (a[2] + b[2]);
  mesh.position.set(midX, midY, midZ);
  if (len > 1e-5) {
    _vDir.normalize();
    _quat.setFromUnitVectors(_vUp, _vDir);
    mesh.quaternion.copy(_quat);
  } else {
    mesh.quaternion.identity();
  }
  mesh.scale.set(radius, Math.max(0.01, len + 2 * radius), radius);
}

export interface EngineeringOverlaysController {
  rootGroup: THREE.Group;
  rebuildCartesianAndObstacles: (params: {
    obstacles: CollisionObstacle[];
    cartResult: CartesianPlanResult | null;
    cartWaypoints: CartesianWaypoint[];
    dhRows: DHRow[];
    q: number[];
    robotId: RobotId;
    baseHeight: number;
  }) => void;
  updateDynamicFrame: (params: {
    fk: ForwardKinematicsResult;
    dhRows: DHRow[];
    q: number[];
    qDot: number[];
    dynQDot: number[];
    dynQDDot: number[];
    links: LinkInertialParams[];
    gravityVec: Vec3;
    robotId: RobotId;
    baseHeight: number;
    obstacles: CollisionObstacle[];
    jacAnalysis: JacobianAnalysis;
    showCollisionProxies: boolean;
    showObstacles: boolean;
    showComMarkers: boolean;
    showEEVelocityVectors: boolean;
    showTorqueIndicators: boolean;
    showDesiredVsActualPath: boolean;
    showSingularityIndicator: boolean;
  }) => void;
  dispose: () => void;
}

export function createEngineeringOverlays(parent: THREE.Group): EngineeringOverlaysController {
  const rootGroup = new THREE.Group();
  rootGroup.name = 'engineeringOverlays';
  parent.add(rootGroup);

  const pathGroup = new THREE.Group();
  const obstacleGroup = new THREE.Group();
  const proxyGroup = new THREE.Group();
  const comGroup = new THREE.Group();
  const vectorGroup = new THREE.Group();
  rootGroup.add(pathGroup, obstacleGroup, proxyGroup, comGroup, vectorGroup);

  // Shared disposable materials
  const matDesiredLine = new THREE.LineBasicMaterial({ color: 0xf59e0b, transparent: true, opacity: 0.9 });
  const matActualLine = new THREE.LineBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.9 });
  const matWaypoint = new THREE.MeshBasicMaterial({ color: 0xf59e0b });
  const matProxyClear = new THREE.MeshBasicMaterial({
    color: 0x22d3ee,
    wireframe: true,
    transparent: true,
    opacity: 0.35,
  });
  const matProxyHit = new THREE.MeshBasicMaterial({
    color: 0xf43f5e,
    wireframe: true,
    transparent: true,
    opacity: 0.78,
  });
  const matObsClear = new THREE.MeshStandardMaterial({
    color: 0xf59e0b,
    transparent: true,
    opacity: 0.36,
    roughness: 0.45,
  });
  const matObsHit = new THREE.MeshStandardMaterial({
    color: 0xf43f5e,
    transparent: true,
    opacity: 0.58,
    roughness: 0.35,
  });
  const matComSphere = new THREE.MeshBasicMaterial({ color: 0xfbbf24 });
  const matSingAmber = new THREE.MeshBasicMaterial({
    color: 0xf59e0b,
    side: THREE.DoubleSide,
    transparent: true,
    opacity: 0.65,
  });
  const matSingRed = new THREE.MeshBasicMaterial({
    color: 0xf43f5e,
    side: THREE.DoubleSide,
    transparent: true,
    opacity: 0.8,
  });

  // Reusable primitive geometries
  const unitCylinderGeo = new THREE.CylinderGeometry(1, 1, 1, 12, 1, false);
  const comGeo = new THREE.SphereGeometry(0.022, 12, 12);
  const wpGeo = new THREE.SphereGeometry(0.016, 10, 10);
  const haloGeo = new THREE.RingGeometry(0.085, 0.115, 32);

  // Pooled proxy meshes (up to 10 links + base)
  const proxyPool: THREE.Mesh[] = [];
  for (let i = 0; i < 12; i++) {
    const m = new THREE.Mesh(unitCylinderGeo, matProxyClear);
    m.visible = false;
    proxyGroup.add(m);
    proxyPool.push(m);
  }

  // Pooled COM spheres & Torque/Gravity arrows
  const comPool: THREE.Mesh[] = [];
  const torqueArrows: THREE.ArrowHelper[] = [];
  for (let i = 0; i < 10; i++) {
    const c = new THREE.Mesh(comGeo, matComSphere);
    c.visible = false;
    comGroup.add(c);
    comPool.push(c);

    const ta = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), 0.15, 0xf59e0b, 0.035, 0.02);
    ta.visible = false;
    vectorGroup.add(ta);
    torqueArrows.push(ta);
  }

  const gravArrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(0, 0, 0.05), 0.18, 0xfbbf24, 0.04, 0.024);
  gravArrow.visible = false;
  comGroup.add(gravArrow);

  const linVelArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0.2, 0x22d3ee, 0.04, 0.024);
  linVelArrow.visible = false;
  const angVelArrow = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(), 0.2, 0xa855f7, 0.04, 0.024);
  angVelArrow.visible = false;
  const singularityHalo = new THREE.Mesh(haloGeo, matSingAmber);
  singularityHalo.visible = false;
  vectorGroup.add(linVelArrow, angVelArrow, singularityHalo);

  const obstacleMeshes: Array<{ id: string; mesh: THREE.Mesh }> = [];

  const rebuildCartesianAndObstacles: EngineeringOverlaysController['rebuildCartesianAndObstacles'] = ({
    obstacles,
    cartResult,
    cartWaypoints,
  }) => {
    // 1. Rebuild Desired vs FK path + Waypoints
    disposeGroupChildren(pathGroup);
    if (cartResult && cartResult.samples.length > 1) {
      const desPts = cartResult.samples.map(
        (s) => new THREE.Vector3(s.desiredPosition[0], s.desiredPosition[1], s.desiredPosition[2])
      );
      const actPts = cartResult.samples.map(
        (s) => new THREE.Vector3(s.fkPosition[0], s.fkPosition[1], s.fkPosition[2])
      );
      pathGroup.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(desPts), matDesiredLine));
      pathGroup.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(actPts), matActualLine));
    }
    for (const wp of cartWaypoints) {
      const marker = new THREE.Mesh(wpGeo, matWaypoint);
      marker.position.set(wp.position[0], wp.position[1], wp.position[2]);
      pathGroup.add(marker);
    }

    // 2. Rebuild Obstacles
    disposeGroupChildren(obstacleGroup);
    obstacleMeshes.length = 0;
    for (const obs of obstacles) {
      if (!obs.visible) continue;
      let geo: THREE.BufferGeometry;
      if (obs.shape === 'sphere') {
        geo = new THREE.SphereGeometry(Math.max(0.02, obs.radius), 20, 16);
      } else if (obs.shape === 'box') {
        geo = new THREE.BoxGeometry(
          Math.max(0.04, obs.halfExtents[0] * 2),
          Math.max(0.04, obs.halfExtents[1] * 2),
          Math.max(0.04, obs.halfExtents[2] * 2)
        );
      } else {
        geo = new THREE.CapsuleGeometry(
          Math.max(0.02, obs.radius),
          Math.max(0.02, obs.capsuleLength),
          8,
          16
        );
      }
      const mesh = new THREE.Mesh(geo, matObsClear);
      mesh.position.set(obs.center[0], obs.center[1], obs.center[2]);
      if (obs.shape === 'capsule') {
        if (obs.capsuleAxis === 'x') mesh.rotation.z = Math.PI / 2;
        else if (obs.capsuleAxis === 'z') mesh.rotation.x = Math.PI / 2;
      }
      obstacleGroup.add(mesh);
      obstacleMeshes.push({ id: obs.id, mesh });
    }
  };

  const updateDynamicFrame: EngineeringOverlaysController['updateDynamicFrame'] = ({
    fk,
    dhRows,
    q,
    qDot,
    dynQDot,
    dynQDDot,
    links,
    gravityVec,
    robotId,
    baseHeight,
    obstacles,
    jacAnalysis,
    showCollisionProxies,
    showObstacles,
    showComMarkers,
    showEEVelocityVectors,
    showTorqueIndicators,
    showDesiredVsActualPath,
    showSingularityIndicator,
  }) => {
    pathGroup.visible = showDesiredVsActualPath;
    obstacleGroup.visible = showObstacles;
    proxyGroup.visible = showCollisionProxies;
    comGroup.visible = showComMarkers;

    // 1. Update collision state colors & proxies
    if (showCollisionProxies || showObstacles) {
      const colReport = evaluateRobotCollisions(dhRows, q, obstacles, robotId, baseHeight);
      const hitObsIds = new Set(colReport.obstacleCollisions.map((c) => c.obstacleId));
      const hitProxyIds = new Set<string>([
        ...colReport.obstacleCollisions.map((c) => c.proxyId),
        ...colReport.selfCollisions.flatMap((s) => [s.proxyAId, s.proxyBId]),
      ]);

      for (const item of obstacleMeshes) {
        item.mesh.material = hitObsIds.has(item.id) ? matObsHit : matObsClear;
      }

      if (showCollisionProxies) {
        const proxies = buildRobotCollisionProxies(dhRows, q, robotId, baseHeight);
        for (let i = 0; i < proxyPool.length; i++) {
          const m = proxyPool[i];
          const p = proxies[i];
          if (!p) {
            m.visible = false;
            continue;
          }
          m.visible = true;
          m.material = hitProxyIds.has(p.id) ? matProxyHit : matProxyClear;
          orientSegmentMesh(m, p.primitive.a, p.primitive.b, p.primitive.radius);
        }
      }
    }

    // 2. Link COM markers + gravity direction arrow
    if (showComMarkers) {
      for (let i = 0; i < comPool.length; i++) {
        const c = comPool[i];
        const link = links[i];
        const T0i = fk.cumulativeTransforms[i + 1];
        if (!link || !T0i) {
          c.visible = false;
          continue;
        }
        const rc = link.com;
        c.position.set(
          T0i[0][0] * rc[0] + T0i[0][1] * rc[1] + T0i[0][2] * rc[2] + T0i[0][3],
          T0i[1][0] * rc[0] + T0i[1][1] * rc[1] + T0i[1][2] * rc[2] + T0i[1][3],
          T0i[2][0] * rc[0] + T0i[2][1] * rc[1] + T0i[2][2] * rc[2] + T0i[2][3]
        );
        c.visible = true;
      }
      const gNorm = Math.hypot(gravityVec[0], gravityVec[1], gravityVec[2]);
      if (gNorm > 0.1) {
        gravArrow.visible = true;
        gravArrow.setDirection(
          new THREE.Vector3(gravityVec[0] / gNorm, gravityVec[1] / gNorm, gravityVec[2] / gNorm)
        );
      } else {
        gravArrow.visible = false;
      }
    }

    // 3. EE linear & angular velocity twist arrows
    if (showEEVelocityVectors) {
      const J = computeGeometricJacobian(dhRows, q);
      const activeVel = qDot.some((v) => Math.abs(v) > 1e-4) ? qDot : dynQDot;
      const twist = mapJointVelocities(J, activeVel);
      const vNorm = Math.hypot(...twist.linear);
      const wNorm = Math.hypot(...twist.angular);
      const ee = fk.position;

      if (vNorm > 1e-4) {
        linVelArrow.visible = true;
        linVelArrow.position.set(ee[0], ee[1], ee[2]);
        linVelArrow.setDirection(
          new THREE.Vector3(twist.linear[0] / vNorm, twist.linear[1] / vNorm, twist.linear[2] / vNorm)
        );
        linVelArrow.setLength(Math.min(0.45, Math.max(0.08, vNorm * 0.25)), 0.04, 0.022);
      } else {
        linVelArrow.visible = false;
      }

      if (wNorm > 1e-4) {
        angVelArrow.visible = true;
        angVelArrow.position.set(ee[0], ee[1], ee[2]);
        angVelArrow.setDirection(
          new THREE.Vector3(twist.angular[0] / wNorm, twist.angular[1] / wNorm, twist.angular[2] / wNorm)
        );
        angVelArrow.setLength(Math.min(0.4, Math.max(0.08, wNorm * 0.2)), 0.036, 0.02);
      } else {
        angVelArrow.visible = false;
      }
    } else {
      linVelArrow.visible = false;
      angVelArrow.visible = false;
    }

    // 4. Joint torque indicators
    if (showTorqueIndicators && links.length >= dhRows.length) {
      const tau = computeInverseDynamicsRNEA(dhRows, q, dynQDot, dynQDDot, links, {
        gravity: gravityVec,
        includeFriction: true,
      });
      for (let i = 0; i < torqueArrows.length; i++) {
        const ta = torqueArrows[i];
        if (i >= dhRows.length || Math.abs(tau[i] ?? 0) < 0.05) {
          ta.visible = false;
          continue;
        }
        const oPrev = fk.origins[i];
        const zPrev = fk.zAxes[i];
        const sgn = Math.sign(tau[i]);
        ta.visible = true;
        ta.position.set(oPrev[0], oPrev[1], oPrev[2]);
        ta.setDirection(new THREE.Vector3(zPrev[0] * sgn, zPrev[1] * sgn, zPrev[2] * sgn));
        const len = Math.min(0.28, Math.max(0.08, Math.abs(tau[i]) * 0.015));
        ta.setLength(len, 0.032, 0.018);
      }
    } else {
      for (const ta of torqueArrows) ta.visible = false;
    }

    // 5. Singularity halo around end-effector
    if (showSingularityIndicator && jacAnalysis.status !== 'Nominal') {
      singularityHalo.visible = true;
      singularityHalo.position.set(fk.position[0], fk.position[1], fk.position[2]);
      singularityHalo.material = jacAnalysis.status === 'Singular' ? matSingRed : matSingAmber;
    } else {
      singularityHalo.visible = false;
    }
  };

  const dispose = () => {
    disposeGroupChildren(pathGroup);
    disposeGroupChildren(obstacleGroup);
    unitCylinderGeo.dispose();
    comGeo.dispose();
    wpGeo.dispose();
    haloGeo.dispose();
    matDesiredLine.dispose();
    matActualLine.dispose();
    matWaypoint.dispose();
    matProxyClear.dispose();
    matProxyHit.dispose();
    matObsClear.dispose();
    matObsHit.dispose();
    matComSphere.dispose();
    matSingAmber.dispose();
    matSingRed.dispose();
    parent.remove(rootGroup);
  };

  return { rootGroup, rebuildCartesianAndObstacles, updateDynamicFrame, dispose };
}
