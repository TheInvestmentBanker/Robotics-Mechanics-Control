import * as THREE from 'three';
import { effectiveDHValues } from '../math/dh';
import type { LidarObstacle2D, LidarScanResult } from '../math/lidar';
import { DEFAULT_LOCALIZATION_LANDMARKS, EKFState } from '../math/localization';
import { Mat4 } from '../math/matrix';
import type { MobileManipEvalState, MobileManipScenario } from '../math/mobileManipulation';
import type { MobilePlanResult, PurePursuitCommand } from '../math/mobilePlanning';
import type { DiffDriveParams, MobilePose2D } from '../math/mobileRobot';
import { computeRobotInstanceWorldFK } from '../math/multiRobot';
import { logOddsToProb, OccupancyGrid } from '../math/occupancyGrid';

const MAX_LIDAR_RAYS = 360;
const MAX_PATH_VERTS = 512;

export interface MobileViewportController {
  rebuildObstacles: (obstacles: LidarObstacle2D[]) => void;
  updateFrame: (params: {
    mobileModeEnabled: boolean;
    robotParams: DiffDriveParams;
    pose: MobilePose2D;
    wheelAngleL: number;
    wheelAngleR: number;
    trail: Array<[number, number]>;
    odomPose: MobilePose2D;
    ekfState: EKFState;
    lidarScan: LidarScanResult | null;
    showLidarRays: boolean;
    occupancyGrid: OccupancyGrid;
    showGridOverlay: boolean;
    planResult: MobilePlanResult | null;
    lastPPCommand: PurePursuitCommand | null;
    goalXY: [number, number];
    showArmOverlay: boolean;
    manipScenario: MobileManipScenario | null;
    manipState: MobileManipEvalState | null;
  }) => void;
  dispose: () => void;
}

const _tmpMat = new THREE.Matrix4();
const _tmpPos = new THREE.Vector3();
const _tmpQuat = new THREE.Quaternion();
const _tmpScale = new THREE.Vector3();
const _vA = new THREE.Vector3();
const _vB = new THREE.Vector3();
const _vDir = new THREE.Vector3();
const _vUp = new THREE.Vector3(0, 1, 0);

function setObjFromMat4(obj: THREE.Object3D, M: Mat4) {
  _tmpMat.set(
    M[0][0], M[0][1], M[0][2], M[0][3],
    M[1][0], M[1][1], M[1][2], M[1][3],
    M[2][0], M[2][1], M[2][2], M[2][3],
    M[3][0], M[3][1], M[3][2], M[3][3]
  );
  _tmpMat.decompose(obj.position, obj.quaternion, _tmpScale);
}

function orientBeam(beam: THREE.Mesh, a: [number, number, number], b: [number, number, number]) {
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
  _tmpQuat.setFromUnitVectors(_vUp, _vDir);
  beam.quaternion.copy(_tmpQuat);
  beam.scale.set(1, len, 1);
}

export function createMobileRobotViewportController(scene: THREE.Scene): MobileViewportController {
  // Floor-referenced World {W} group (Z_W up -> RotX(-pi/2))
  const worldRoot = new THREE.Group();
  worldRoot.rotation.x = -Math.PI / 2;
  worldRoot.position.y = 0;
  worldRoot.visible = false;
  scene.add(worldRoot);

  const obstaclesGroup = new THREE.Group();
  const landmarksGroup = new THREE.Group();
  const armGroup = new THREE.Group();
  armGroup.visible = false;
  worldRoot.add(obstaclesGroup, landmarksGroup, armGroup);

  // Materials
  const obsMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.72, metalness: 0.25 });
  const wallMat = new THREE.MeshStandardMaterial({ color: 0x162030, roughness: 0.8, metalness: 0.15 });
  const bodyMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.45, metalness: 0.65 });
  const trimMat = new THREE.MeshStandardMaterial({ color: 0x06b6d4, roughness: 0.35, metalness: 0.4, emissive: 0x083344, emissiveIntensity: 0.35 });
  const tireMat = new THREE.MeshStandardMaterial({ color: 0x0b0f17, roughness: 0.9, metalness: 0.1 });
  const hubMat = new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.4, metalness: 0.6 });
  const lidarMat = new THREE.MeshStandardMaterial({ color: 0x22d3ee, roughness: 0.25, metalness: 0.75 });
  const landmarkMat = new THREE.MeshStandardMaterial({ color: 0xa855f7, emissive: 0x581c87, emissiveIntensity: 0.5, roughness: 0.35 });
  const armMat = new THREE.MeshStandardMaterial({ color: 0x38bdf8, roughness: 0.35, metalness: 0.55 });
  const armJointMat = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.35, metalness: 0.65 });
  const payloadFreeMat = new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.4, metalness: 0.2 });
  const payloadHeldMat = new THREE.MeshStandardMaterial({ color: 0x22d3ee, roughness: 0.35, metalness: 0.3 });

  // Landmark corner pylons
  const beaconGeo = new THREE.CylinderGeometry(0.05, 0.07, 0.48, 12);
  beaconGeo.rotateX(Math.PI / 2);
  for (const lm of DEFAULT_LOCALIZATION_LANDMARKS) {
    const m = new THREE.Mesh(beaconGeo, landmarkMat);
    m.position.set(lm.x, lm.y, 0.24);
    landmarksGroup.add(m);
  }

  // Occupancy Grid Floor Mesh via DataTexture
  const gridTexData = new Uint8Array(76 * 76 * 4);
  const gridTex = new THREE.DataTexture(gridTexData, 76, 76, THREE.RGBAFormat);
  gridTex.magFilter = THREE.NearestFilter;
  gridTex.minFilter = THREE.NearestFilter;
  gridTex.needsUpdate = true;

  const gridPlaneGeo = new THREE.PlaneGeometry(7.6, 7.6);
  const gridPlaneMat = new THREE.MeshBasicMaterial({
    map: gridTex,
    transparent: true,
    opacity: 0.82,
    depthWrite: false,
  });
  const gridMesh = new THREE.Mesh(gridPlaneGeo, gridPlaneMat);
  gridMesh.position.set(0, 0, 0.006);
  worldRoot.add(gridMesh);
  let lastGridScanNonce = -1;
  let lastGridW = 76;
  let lastGridH = 76;

  // Mobile Robot Procedural Assembly in body frame {B}
  const robotGroup = new THREE.Group();
  worldRoot.add(robotGroup);

  const chassisGeo = new THREE.BoxGeometry(1, 1, 1);
  const chassisMesh = new THREE.Mesh(chassisGeo, bodyMat);
  robotGroup.add(chassisMesh);

  const bumperGeo = new THREE.BoxGeometry(0.06, 0.26, 0.06);
  const headingArrowMesh = new THREE.Mesh(bumperGeo, trimMat);
  robotGroup.add(headingArrowMesh);

  const wheelGeo = new THREE.CylinderGeometry(1, 1, 0.045, 20);
  const wheelL = new THREE.Group();
  const wheelR = new THREE.Group();
  const tireL = new THREE.Mesh(wheelGeo, tireMat);
  const tireR = new THREE.Mesh(wheelGeo, tireMat);
  const spokeGeo = new THREE.BoxGeometry(0.02, 0.055, 1.5);
  const spokeL = new THREE.Mesh(spokeGeo, hubMat);
  const spokeR = new THREE.Mesh(spokeGeo, hubMat);
  wheelL.add(tireL, spokeL);
  wheelR.add(tireR, spokeR);
  robotGroup.add(wheelL, wheelR);

  const casterGeo = new THREE.SphereGeometry(0.032, 12, 12);
  const casterMesh = new THREE.Mesh(casterGeo, armJointMat);
  robotGroup.add(casterMesh);

  const lidarGeo = new THREE.CylinderGeometry(0.055, 0.062, 0.065, 16);
  lidarGeo.rotateX(Math.PI / 2);
  const lidarMesh = new THREE.Mesh(lidarGeo, lidarMat);
  robotGroup.add(lidarMesh);

  // Body Axes {B}
  const bodyAxes = new THREE.AxesHelper(0.38);
  bodyAxes.position.set(0, 0, 0.04);
  robotGroup.add(bodyAxes);

  // Ghost markers for Odometry (amber ring) & EKF (purple ring)
  const ringGeo = new THREE.RingGeometry(0.22, 0.26, 28);
  const odomRingMat = new THREE.MeshBasicMaterial({ color: 0xf59e0b, side: THREE.DoubleSide, transparent: true, opacity: 0.75 });
  const odomGhost = new THREE.Mesh(ringGeo, odomRingMat);
  odomGhost.position.z = 0.015;
  const ekfRingMat = new THREE.MeshBasicMaterial({ color: 0xc084fc, side: THREE.DoubleSide, transparent: true, opacity: 0.85 });
  const ekfGhost = new THREE.Mesh(ringGeo, ekfRingMat);
  ekfGhost.position.z = 0.018;
  worldRoot.add(odomGhost, ekfGhost);

  // Lookahead & Goal markers
  const markerGeo = new THREE.SphereGeometry(0.075, 14, 14);
  const lookaheadMarker = new THREE.Mesh(markerGeo, new THREE.MeshBasicMaterial({ color: 0x38bdf8 }));
  const goalMarker = new THREE.Mesh(new THREE.CylinderGeometry(0.11, 0.14, 0.04, 18).rotateX(Math.PI / 2), new THREE.MeshBasicMaterial({ color: 0x10b981 }));
  worldRoot.add(lookaheadMarker, goalMarker);

  // LiDAR rays & hit point cloud
  const rayPosArr = new Float32Array(MAX_LIDAR_RAYS * 2 * 3);
  const rayGeo = new THREE.BufferGeometry();
  rayGeo.setAttribute('position', new THREE.BufferAttribute(rayPosArr, 3));
  const rayMat = new THREE.LineBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.32 });
  const rayLines = new THREE.LineSegments(rayGeo, rayMat);

  const hitPosArr = new Float32Array(MAX_LIDAR_RAYS * 3);
  const hitGeo = new THREE.BufferGeometry();
  hitGeo.setAttribute('position', new THREE.BufferAttribute(hitPosArr, 3));
  const hitMat = new THREE.PointsMaterial({ color: 0xf59e0b, size: 0.065, sizeAttenuation: true });
  const hitPoints = new THREE.Points(hitGeo, hitMat);
  worldRoot.add(rayLines, hitPoints);

  // Planned A* & Actual Trail polylines
  const pathPosArr = new Float32Array(MAX_PATH_VERTS * 3);
  const pathGeo = new THREE.BufferGeometry();
  pathGeo.setAttribute('position', new THREE.BufferAttribute(pathPosArr, 3));
  const pathLine = new THREE.Line(pathGeo, new THREE.LineBasicMaterial({ color: 0x10b981 }));

  const rawPathPosArr = new Float32Array(MAX_PATH_VERTS * 3);
  const rawPathGeo = new THREE.BufferGeometry();
  rawPathGeo.setAttribute('position', new THREE.BufferAttribute(rawPathPosArr, 3));
  const rawPathLine = new THREE.Line(rawPathGeo, new THREE.LineBasicMaterial({ color: 0xf59e0b, transparent: true, opacity: 0.55 }));

  const trailPosArr = new Float32Array(MAX_PATH_VERTS * 3);
  const trailGeo = new THREE.BufferGeometry();
  trailGeo.setAttribute('position', new THREE.BufferAttribute(trailPosArr, 3));
  const trailLine = new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ color: 0x38bdf8 }));
  worldRoot.add(pathLine, rawPathLine, trailLine);

  // Onboard PUMA 560 Arm + Payload Visuals (Mobile Manipulation)
  const pedColGeo = new THREE.CylinderGeometry(0.085, 0.11, 0.50, 16);
  const pedColMesh = new THREE.Mesh(pedColGeo, bodyMat);
  const unitLinkGeo = new THREE.CylinderGeometry(0.036, 0.04, 1, 14);
  const unitJointGeo = new THREE.CylinderGeometry(0.045, 0.045, 0.085, 16);
  unitJointGeo.rotateX(Math.PI / 2);

  const armJointMeshes: THREE.Mesh[] = [];
  const armBeamMeshes: THREE.Mesh[] = [];
  for (let i = 0; i < 6; i++) {
    armJointMeshes.push(new THREE.Mesh(unitJointGeo, armJointMat));
    armBeamMeshes.push(new THREE.Mesh(unitLinkGeo, armMat));
  }
  const eeGroup = new THREE.Group();
  const fingerGeo = new THREE.BoxGeometry(0.016, 0.022, 0.065);
  const gripperL = new THREE.Mesh(fingerGeo, armJointMat);
  const gripperR = new THREE.Mesh(fingerGeo, armJointMat);
  eeGroup.add(gripperL, gripperR);

  const payloadGeo = new THREE.BoxGeometry(0.08, 0.08, 0.08);
  const payloadMesh = new THREE.Mesh(payloadGeo, payloadFreeMat);
  const stationPickGeo = new THREE.CylinderGeometry(0.18, 0.2, 0.12, 18).rotateX(Math.PI / 2);
  const stationPickMesh = new THREE.Mesh(stationPickGeo, obsMat);
  stationPickMesh.position.set(0.2, 2.12, 0.06);
  const stationDropMesh = new THREE.Mesh(stationPickGeo, obsMat);
  stationDropMesh.position.set(1.75, -1.65, 0.06);

  armGroup.add(pedColMesh, ...armJointMeshes, ...armBeamMeshes, eeGroup, payloadMesh, stationPickMesh, stationDropMesh);

  function rebuildObstacles(obstacles: LidarObstacle2D[]) {
    while (obstaclesGroup.children.length > 0) {
      const c = obstaclesGroup.children[0] as THREE.Mesh;
      obstaclesGroup.remove(c);
      c.geometry.dispose();
    }
    for (const obs of obstacles) {
      const h = obs.height ?? 0.45;
      if (obs.kind === 'rect') {
        const w = Math.max(0.05, obs.maxX - obs.minX);
        const d = Math.max(0.05, obs.maxY - obs.minY);
        const g = new THREE.BoxGeometry(w, d, h);
        const m = new THREE.Mesh(g, obsMat);
        m.position.set(0.5 * (obs.minX + obs.maxX), 0.5 * (obs.minY + obs.maxY), 0.5 * h);
        obstaclesGroup.add(m);
      } else if (obs.kind === 'circle') {
        const g = new THREE.CylinderGeometry(obs.radius, obs.radius, h, 24).rotateX(Math.PI / 2);
        const m = new THREE.Mesh(g, obsMat);
        m.position.set(obs.cx, obs.cy, 0.5 * h);
        obstaclesGroup.add(m);
      } else if (obs.kind === 'segment') {
        const len = Math.hypot(obs.x2 - obs.x1, obs.y2 - obs.y1);
        const ang = Math.atan2(obs.y2 - obs.y1, obs.x2 - obs.x1);
        const g = new THREE.BoxGeometry(Math.max(0.05, len), 0.08, h);
        const m = new THREE.Mesh(g, wallMat);
        m.position.set(0.5 * (obs.x1 + obs.x2), 0.5 * (obs.y1 + obs.y2), 0.5 * h);
        m.rotation.z = ang;
        obstaclesGroup.add(m);
      }
    }
  }

  function updateGridTexture(grid: OccupancyGrid) {
    if (grid.width !== lastGridW || grid.height !== lastGridH) {
      lastGridW = grid.width;
      lastGridH = grid.height;
      gridMesh.scale.set((grid.width * grid.resolution) / 7.6, (grid.height * grid.resolution) / 7.6, 1);
    }
    gridMesh.position.set(
      grid.originX + 0.5 * grid.width * grid.resolution,
      grid.originY + 0.5 * grid.height * grid.resolution,
      0.006
    );
    const total = Math.min(76 * 76, grid.width * grid.height);
    for (let i = 0; i < total; i++) {
      const p = logOddsToProb(grid.logOdds[i]);
      const o = i * 4;
      if (p >= grid.occThresholdProb) {
        gridTexData[o] = 244;
        gridTexData[o + 1] = 63;
        gridTexData[o + 2] = 94;
        gridTexData[o + 3] = 215;
      } else if (p <= grid.freeThresholdProb) {
        gridTexData[o] = 34;
        gridTexData[o + 1] = 211;
        gridTexData[o + 2] = 238;
        gridTexData[o + 3] = 48;
      } else {
        gridTexData[o] = 15;
        gridTexData[o + 1] = 23;
        gridTexData[o + 2] = 42;
        gridTexData[o + 3] = 95;
      }
    }
    gridTex.needsUpdate = true;
  }

  function updateFrame(params: Parameters<MobileViewportController['updateFrame']>[0]) {
    worldRoot.visible = params.mobileModeEnabled;
    if (!params.mobileModeEnabled) return;

    const rp = params.robotParams;
    const pose = params.pose;

    // Robot chassis & wheels
    robotGroup.position.set(pose.x, pose.y, 0);
    robotGroup.rotation.set(0, 0, pose.theta);
    chassisMesh.scale.set(rp.chassisLength, rp.chassisWidth, rp.chassisHeight);
    chassisMesh.position.set(0, 0, rp.wheelRadius + 0.5 * rp.chassisHeight - 0.02);
    headingArrowMesh.position.set(0.5 * rp.chassisLength - 0.015, 0, rp.wheelRadius + rp.chassisHeight - 0.01);

    wheelL.position.set(0, 0.5 * rp.wheelSeparation, rp.wheelRadius);
    wheelL.rotation.set(0, params.wheelAngleL, 0);
    tireL.scale.set(rp.wheelRadius, 1, rp.wheelRadius);
    spokeL.scale.set(1, 1, rp.wheelRadius);

    wheelR.position.set(0, -0.5 * rp.wheelSeparation, rp.wheelRadius);
    wheelR.rotation.set(0, params.wheelAngleR, 0);
    tireR.scale.set(rp.wheelRadius, 1, rp.wheelRadius);
    spokeR.scale.set(1, 1, rp.wheelRadius);

    casterMesh.position.set(-0.42 * rp.chassisLength, 0, 0.032);
    lidarMesh.position.set(rp.lidarMountOffset[0], rp.lidarMountOffset[1], rp.lidarMountOffset[2]);

    // Ghost odometry & EKF indicators
    odomGhost.position.set(params.odomPose.x, params.odomPose.y, 0.015);
    ekfGhost.position.set(params.ekfState.pose.x, params.ekfState.pose.y, 0.018);

    // Goal & Lookahead markers
    goalMarker.position.set(params.goalXY[0], params.goalXY[1], 0.025);
    if (params.lastPPCommand) {
      lookaheadMarker.visible = true;
      lookaheadMarker.position.set(
        params.lastPPCommand.lookaheadPoint[0],
        params.lastPPCommand.lookaheadPoint[1],
        0.09
      );
    } else {
      lookaheadMarker.visible = false;
    }

    // Occupancy grid texture sync
    gridMesh.visible = params.showGridOverlay;
    if (params.showGridOverlay && params.occupancyGrid.scanCount !== lastGridScanNonce) {
      lastGridScanNonce = params.occupancyGrid.scanCount;
      updateGridTexture(params.occupancyGrid);
    }

    // LiDAR beams & hit point cloud
    rayLines.visible = params.showLidarRays && Boolean(params.lidarScan);
    hitPoints.visible = params.showLidarRays && Boolean(params.lidarScan);
    if (params.showLidarRays && params.lidarScan) {
      const sc = params.lidarScan;
      const nRays = Math.min(MAX_LIDAR_RAYS, sc.rays.length);
      let hitVerts = 0;
      for (let i = 0; i < nRays; i++) {
        const r = sc.rays[i];
        const o = i * 6;
        rayPosArr[o] = sc.sensorOrigin[0];
        rayPosArr[o + 1] = sc.sensorOrigin[1];
        rayPosArr[o + 2] = sc.sensorHeight;
        rayPosArr[o + 3] = r.hitX;
        rayPosArr[o + 4] = r.hitY;
        rayPosArr[o + 5] = sc.sensorHeight;
        if (r.valid && r.hit) {
          const ho = hitVerts * 3;
          hitPosArr[ho] = r.hitX;
          hitPosArr[ho + 1] = r.hitY;
          hitPosArr[ho + 2] = sc.sensorHeight;
          hitVerts++;
        }
      }
      rayGeo.setDrawRange(0, nRays * 2);
      rayGeo.attributes.position.needsUpdate = true;
      hitGeo.setDrawRange(0, hitVerts);
      hitGeo.attributes.position.needsUpdate = true;
    }

    // Paths & driven trail
    const pr = params.planResult;
    if (pr && pr.success && pr.path.length >= 2) {
      const nP = Math.min(MAX_PATH_VERTS, pr.path.length);
      for (let i = 0; i < nP; i++) {
        pathPosArr[i * 3] = pr.path[i][0];
        pathPosArr[i * 3 + 1] = pr.path[i][1];
        pathPosArr[i * 3 + 2] = 0.032;
      }
      pathGeo.setDrawRange(0, nP);
      pathGeo.attributes.position.needsUpdate = true;
      pathLine.visible = true;

      const nR = Math.min(MAX_PATH_VERTS, pr.rawPath.length);
      for (let i = 0; i < nR; i++) {
        rawPathPosArr[i * 3] = pr.rawPath[i][0];
        rawPathPosArr[i * 3 + 1] = pr.rawPath[i][1];
        rawPathPosArr[i * 3 + 2] = 0.022;
      }
      rawPathGeo.setDrawRange(0, nR);
      rawPathGeo.attributes.position.needsUpdate = true;
      rawPathLine.visible = nR >= 2;
    } else {
      pathLine.visible = false;
      rawPathLine.visible = false;
    }

    const nTr = Math.min(MAX_PATH_VERTS, params.trail.length);
    if (nTr >= 2) {
      for (let i = 0; i < nTr; i++) {
        trailPosArr[i * 3] = params.trail[i][0];
        trailPosArr[i * 3 + 1] = params.trail[i][1];
        trailPosArr[i * 3 + 2] = 0.026;
      }
      trailGeo.setDrawRange(0, nTr);
      trailGeo.attributes.position.needsUpdate = true;
      trailLine.visible = true;
    } else {
      trailLine.visible = false;
    }

    // Onboard Mobile Manipulation Arm + Payload
    armGroup.visible = params.showArmOverlay && Boolean(params.manipState);
    if (params.showArmOverlay && params.manipState) {
      const st = params.manipState;
      const fk = computeRobotInstanceWorldFK(st.armInstance);
      const pts = fk.worldOrigins;
      const baseP = pts[0];
      pedColMesh.position.set(baseP[0], baseP[1], baseP[2] * 0.55);
      pedColMesh.rotation.set(Math.PI / 2, 0, 0);

      for (let i = 0; i < st.armInstance.dhRows.length && i < 6; i++) {
        const eff = effectiveDHValues(st.armInstance.dhRows[i], st.armInstance.q[i] ?? 0);
        const orig = pts[i];
        const nextOrig = pts[i + 1] ?? orig;
        setObjFromMat4(armJointMeshes[i], fk.worldTransforms[i]);
        armJointMeshes[i].visible = true;

        // If prismatic vs revolute link span
        if (Math.hypot(nextOrig[0] - orig[0], nextOrig[1] - orig[1], nextOrig[2] - orig[2]) > 0.01) {
          orientBeam(armBeamMeshes[i], orig, nextOrig);
        } else if (Math.abs(eff.d) > 0.01) {
          orientBeam(armBeamMeshes[i], orig, nextOrig);
        } else {
          armBeamMeshes[i].visible = false;
        }
      }

      setObjFromMat4(eeGroup, fk.worldEndEffector);
      const halfGrip = Math.max(0.016, st.object.gripperOpening * 0.5);
      gripperL.position.set(0, halfGrip, 0.03);
      gripperR.position.set(0, -halfGrip, 0.03);

      setObjFromMat4(payloadMesh, st.object.worldPose);
      payloadMesh.material = st.object.graspState === 'grasped' ? payloadHeldMat : payloadFreeMat;
    }
  }

  function dispose() {
    worldRoot.traverse((n) => {
      const m = n as THREE.Mesh | THREE.Line | THREE.Points;
      m.geometry?.dispose?.();
    });
    gridTex.dispose();
    obsMat.dispose();
    wallMat.dispose();
    bodyMat.dispose();
    trimMat.dispose();
    tireMat.dispose();
    hubMat.dispose();
    lidarMat.dispose();
    landmarkMat.dispose();
    armMat.dispose();
    armJointMat.dispose();
    payloadFreeMat.dispose();
    payloadHeldMat.dispose();
    odomRingMat.dispose();
    ekfRingMat.dispose();
    rayMat.dispose();
    hitMat.dispose();
    gridPlaneMat.dispose();
    scene.remove(worldRoot);
  }

  return { rebuildObstacles, updateFrame, dispose };
}
