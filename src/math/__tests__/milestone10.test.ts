import { describe, expect, it } from 'vitest';
import {
  DEFAULT_DIFF_DRIVE_PARAMS,
  simulateDiffDriveConstant,
  stepDiffDriveRK4,
  twistToWheelSpeeds,
  validateDiffDriveParams,
  wheelSpeedsToTwist,
  wrapAngle,
} from '../mobileRobot';
import {
  castRay2D,
  DEFAULT_MOBILE_ARENA_OBSTACLES,
  LidarObstacle2D,
  serializeLidarScanCSV,
  simulateLidarScan,
} from '../lidar';
import {
  classifyCell,
  computeGridStats,
  createOccupancyGrid,
  gridToWorld,
  logOddsToProb,
  updateGridFromLidarScan,
  worldToGrid,
} from '../occupancyGrid';
import {
  computePurePursuitCommand,
  planAStarGrid,
  simulatePurePursuitNavigation,
} from '../mobilePlanning';
import {
  DEFAULT_LOCALIZATION_LANDMARKS,
  ekfPredictStep,
  ekfUpdateLandmark,
  isValidCovariance3x3,
  simulateLocalizationExperiment,
  stepWheelOdometry,
} from '../localization';
import {
  buildMobileManipScenario,
  evaluateMobileManipAtTime,
  syncArmInstanceToMobileBase,
  validateMobileManipCollisions,
} from '../mobileManipulation';
import type { CollisionObstacle } from '../collision';
import { computeRobotInstanceWorldFK } from '../multiRobot';
import { mat4ExtractP } from '../matrix';
import { useLabStore } from '../../store/useLabStore';

describe('Milestone 10 — Mobile Robotics, LiDAR, Occupancy Grid, A*, Pure Pursuit, EKF & Mobile Manipulation', () => {
  describe('Differential-Drive Kinematics & Integration', () => {
    it('computes forward, reverse, pure rotation, stationary, and unequal wheel kinematics accurately', () => {
      const r = 0.1;
      const L = 0.4;

      // Forward straight: omegaL = omegaR = 5 rad/s -> v = 0.5 m/s, omega = 0
      const fwd = wheelSpeedsToTwist(5, 5, r, L);
      expect(fwd.v).toBeCloseTo(0.5, 6);
      expect(fwd.omega).toBeCloseTo(0, 6);

      // Reverse straight
      const rev = wheelSpeedsToTwist(-4, -4, r, L);
      expect(rev.v).toBeCloseTo(-0.4, 6);
      expect(rev.omega).toBeCloseTo(0, 6);

      // Pure CCW spin-in-place: omegaR = +2, omegaL = -2 -> v = 0, omega = (0.1/0.4)*4 = 1 rad/s
      const spin = wheelSpeedsToTwist(-2, 2, r, L);
      expect(spin.v).toBeCloseTo(0, 6);
      expect(spin.omega).toBeCloseTo(1.0, 6);

      // Stationary wheels
      const stop = wheelSpeedsToTwist(0, 0, r, L);
      expect(stop.v).toBe(0);
      expect(stop.omega).toBe(0);

      // Unequal wheel inverse round-trip
      const wheels = twistToWheelSpeeds(0.6, -0.8, r, L);
      const rt = wheelSpeedsToTwist(wheels.omegaL, wheels.omegaR, r, L);
      expect(rt.v).toBeCloseTo(0.6, 6);
      expect(rt.omega).toBeCloseTo(-0.8, 6);
    });

    it('rejects invalid parameters and integrates stable RK4 motion', () => {
      expect(
        validateDiffDriveParams({ ...DEFAULT_DIFF_DRIVE_PARAMS, wheelRadius: 0 })
      ).not.toBeNull();
      expect(
        validateDiffDriveParams({ ...DEFAULT_DIFF_DRIVE_PARAMS, wheelSeparation: -0.2 })
      ).not.toBeNull();

      const badSim = simulateDiffDriveConstant({
        initialPose: { x: 0, y: 0, theta: 0 },
        command: { mode: 'twist', v: 0.5, omega: 0, omegaL: 0, omegaR: 0 },
        durationSec: 2,
        dt: 0,
      });
      expect(badSim.status).toBe('invalid');

      // Straight X travel: x(2s) = 0.5 * 2 = 1.0 m
      const straightSim = simulateDiffDriveConstant({
        initialPose: { x: 0, y: 0, theta: 0 },
        command: { mode: 'twist', v: 0.5, omega: 0, omegaL: 0, omegaR: 0 },
        durationSec: 2,
        dt: 0.02,
      });
      expect(straightSim.status).toBe('ok');
      expect(straightSim.finalPose.x).toBeCloseTo(1.0, 4);
      expect(straightSim.finalPose.y).toBeCloseTo(0.0, 4);

      // Exact unicycle circle closure (v = 0.5 m/s, omega = 0.5 rad/s -> R = 1 m; T = 4*pi -> full circle return)
      let pose = { x: 0, y: 0, theta: 0 };
      const T = 4 * Math.PI;
      const steps = 400;
      const dt = T / steps;
      for (let i = 0; i < steps; i++) {
        pose = stepDiffDriveRK4(pose, 0.5, 0.5, dt);
      }
      expect(Math.hypot(pose.x, pose.y)).toBeLessThan(1e-3);
      expect(Math.abs(wrapAngle(pose.theta))).toBeLessThan(1e-3);
    });
  });

  describe('2D LiDAR Ray Casting, Noise & Serialization', () => {
    it('intersects walls, circles, and rectangles accurately, handles max-range & dropouts, and reproduces seeded noise', () => {
      const obs: LidarObstacle2D[] = [
        { id: 'w', label: 'East Wall', kind: 'segment', x1: 3, y1: -3, x2: 3, y2: 3 },
        { id: 'c', label: 'Circle', kind: 'circle', cx: 0, cy: 2, radius: 0.5 },
        { id: 'r', label: 'Box', kind: 'rect', minX: -2.5, minY: -0.5, maxX: -1.5, maxY: 0.5 },
      ];

      // East wall hit at x = 3 -> range = 3.0 m
      const hitWall = castRay2D(0, 0, 0, obs, 0.05, 6.0);
      expect(hitWall.hit).toBe(true);
      expect(hitWall.range).toBeCloseTo(3.0, 5);

      // North circle center (0,2), radius 0.5 -> hit at y = 1.5
      const hitCircle = castRay2D(0, 0, Math.PI / 2, obs, 0.05, 6.0);
      expect(hitCircle.hit).toBe(true);
      expect(hitCircle.range).toBeCloseTo(1.5, 5);

      // West rect x=[-2.5,-1.5] -> hit at x = -1.5 -> range 1.5
      const hitRect = castRay2D(0, 0, Math.PI, obs, 0.05, 6.0);
      expect(hitRect.hit).toBe(true);
      expect(hitRect.range).toBeCloseTo(1.5, 5);

      // South has no obstacle -> maxRange without hit
      const missSouth = castRay2D(0, 0, -Math.PI / 2, obs, 0.05, 4.5);
      expect(missSouth.hit).toBe(false);
      expect(missSouth.range).toBeCloseTo(4.5, 5);

      // Sensor mounting offset transforms beam origin
      const pose = { x: 1.0, y: 0.0, theta: 0 };
      const scanA = simulateLidarScan(pose, obs, {
        fovRad: Math.PI,
        numRays: 37,
        noiseStdM: 0.02,
        dropoutProb: 0.1,
        seed: 777,
        mountOffset: [0.2, 0, 0.2],
      });
      const scanB = simulateLidarScan(pose, obs, {
        fovRad: Math.PI,
        numRays: 37,
        noiseStdM: 0.02,
        dropoutProb: 0.1,
        seed: 777,
        mountOffset: [0.2, 0, 0.2],
      });
      expect(scanA.sensorOrigin[0]).toBeCloseTo(1.2, 6);
      expect(scanA.invalidCount).toBeGreaterThanOrEqual(0);
      expect(scanA.rays.map((r) => r.range)).toEqual(scanB.rays.map((r) => r.range));

      const csv = serializeLidarScanCSV(scanA);
      expect(csv.split('\n').length).toBe(38);
    });
  });

  describe('2D Occupancy Grid Mapping', () => {
    it('performs exact coordinate conversions, log-odds clamping, free/occupied updates, and multi-scan buildup', () => {
      const grid = createOccupancyGrid({ width: 60, height: 60, resolution: 0.1 });
      const [wx, wy] = gridToWorld(grid, 30, 30);
      const back = worldToGrid(grid, wx, wy);
      expect(back).toEqual({ gx: 30, gy: 30, inBounds: true });

      const out = worldToGrid(grid, 99, 99);
      expect(out.inBounds).toBe(false);
      expect(classifyCell(grid, 10, 10)).toBe('unknown');

      const scan = simulateLidarScan(
        { x: -1.5, y: 0, theta: 0 },
        DEFAULT_MOBILE_ARENA_OBSTACLES,
        { fovRad: (270 * Math.PI) / 180, numRays: 91, noiseStdM: 0, dropoutProb: 0, seed: 1 }
      );
      const after1 = updateGridFromLidarScan(grid, scan);
      const s1 = computeGridStats(after1);
      expect(s1.freeCells).toBeGreaterThan(20);
      expect(s1.occupiedCells).toBeGreaterThan(5);
      expect(s1.unknownCells).toBeGreaterThan(100);

      // Repeated stationary scans saturate log-odds within [lMin, lMax]
      let multi = after1;
      for (let i = 0; i < 15; i++) {
        multi = updateGridFromLidarScan(multi, scan);
      }
      for (let i = 0; i < multi.logOdds.length; i++) {
        expect(multi.logOdds[i]).toBeGreaterThanOrEqual(multi.lMin - 1e-6);
        expect(multi.logOdds[i]).toBeLessThanOrEqual(multi.lMax + 1e-6);
        const p = logOddsToProb(multi.logOdds[i]);
        expect(p).toBeGreaterThan(0);
        expect(p).toBeLessThan(1);
      }
    });
  });

  describe('A* Grid Planning & Pure Pursuit Control', () => {
    it('finds obstacle-avoiding paths, prevents diagonal corner-cutting, enforces unknown policy, and rejects blocked goals', () => {
      // Build deterministic known map matching arena with dense multi-view coverage
      let grid = createOccupancyGrid({ width: 76, height: 76, resolution: 0.1 });
      const poses = [
        { x: -1.5, y: 0.2, theta: 0 },
        { x: -1.5, y: 1.5, theta: -0.4 },
        { x: -0.8, y: 1.6, theta: -0.2 },
        { x: 0.0, y: 1.6, theta: -1.2 },
        { x: 0.8, y: 1.6, theta: -1.5 },
        { x: 1.5, y: 2.0, theta: -2.2 },
        { x: 2.2, y: 0.2, theta: 2.5 },
        { x: 1.8, y: -1.2, theta: 2.5 },
        { x: 0.0, y: -2.2, theta: 1.57 },
      ];
      for (const p of poses) {
        const sc = simulateLidarScan(p, DEFAULT_MOBILE_ARENA_OBSTACLES, {
          fovRad: 2 * Math.PI,
          numRays: 240,
          noiseStdM: 0,
          dropoutProb: 0,
        });
        grid = updateGridFromLidarScan(grid, sc);
      }

      const planA = planAStarGrid(grid, [-1.5, 0.2], [2.2, 0.2], {
        allowDiagonal: true,
        inflationRadiusM: 0.25,
        unknownPolicy: 'treat-unknown-as-obstacle',
        smoothPath: true,
      });
      const planB = planAStarGrid(grid, [-1.5, 0.2], [2.2, 0.2], {
        allowDiagonal: true,
        inflationRadiusM: 0.25,
        unknownPolicy: 'treat-unknown-as-obstacle',
        smoothPath: true,
      });
      expect(planA.success).toBe(true);
      expect(planA.path).toEqual(planB.path);
      expect(planA.pathLengthM).toBeGreaterThan(3.5);
      // Center baffle x in [-0.25, 0.25], y in [-0.65, 1.05] forces path detour around baffle
      expect(planA.pathLengthM).toBeLessThanOrEqual(planA.rawPathLengthM + 1e-4);

      // Corner-cutting prevention test on 10x10 grid (res 0.5 m) splitting quadrants at index 5:
      // Bottom-left free (gx<=4,gy<=4), Top-right free (gx>=5,gy>=5); top-left & bottom-right quads ALL blocked.
      // Only geometric connection is the diagonal crack (4,4) <-> (5,5), which must be forbidden!
      const cornerGrid = createOccupancyGrid({ width: 10, height: 10, resolution: 0.5, originX: 0, originY: 0 });
      for (let gy = 0; gy < 10; gy++) {
        for (let gx = 0; gx < 10; gx++) {
          const inBL = gx <= 4 && gy <= 4;
          const inTR = gx >= 5 && gy >= 5;
          cornerGrid.logOdds[gy * 10 + gx] = inBL || inTR ? cornerGrid.lMin : cornerGrid.lMax;
        }
      }
      const ccPlan = planAStarGrid(cornerGrid, [2.25, 2.25], [2.75, 2.75], {
        allowDiagonal: true,
        inflationRadiusM: 0,
        unknownPolicy: 'treat-unknown-as-obstacle',
        smoothPath: false,
      });
      expect(ccPlan.success).toBe(false);

      // Unreachable goal inside center baffle
      const blocked = planAStarGrid(grid, [-1.5, 0.2], [0.0, 0.2], {
        inflationRadiusM: 0.25,
        unknownPolicy: 'treat-unknown-as-obstacle',
      });
      expect(blocked.success).toBe(false);
      expect(blocked.failureReason).toBeTruthy();

      // Unknown space policy: completely unknown map rejects under treat-unknown-as-obstacle
      const blankGrid = createOccupancyGrid({ width: 30, height: 30, resolution: 0.1 });
      const unkStrict = planAStarGrid(blankGrid, [-0.5, 0], [0.5, 0], {
        unknownPolicy: 'treat-unknown-as-obstacle',
      });
      expect(unkStrict.success).toBe(false);
      const unkAllow = planAStarGrid(blankGrid, [-0.5, 0], [0.5, 0], {
        unknownPolicy: 'allow-unknown',
      });
      expect(unkAllow.success).toBe(true);
    });

    it('follows straight and curved paths accurately with Pure Pursuit while obeying velocity bounds', () => {
      const straightSim = simulatePurePursuitNavigation({
        startPose: { x: 0, y: 0.15, theta: 0.1 },
        path: [
          [0, 0],
          [1.5, 0],
          [3.0, 0],
        ],
      });
      expect(straightSim.status).toBe('reached');
      expect(straightSim.finalGoalErrorM).toBeLessThan(0.12);
      expect(straightSim.rmsCrossTrackErrorM).toBeLessThan(0.12);

      const curvedSim = simulatePurePursuitNavigation({
        startPose: { x: -1.5, y: 0, theta: Math.PI / 2 },
        path: [
          [-1.5, 0],
          [-1.2, 1.4],
          [0.0, 1.8],
          [1.5, 1.4],
          [1.8, 0.0],
        ],
      });
      expect(curvedSim.status).toBe('reached');
      for (const s of curvedSim.samples) {
        expect(Math.abs(s.v)).toBeLessThanOrEqual(DEFAULT_DIFF_DRIVE_PARAMS.maxLinearSpeed + 1e-6);
        expect(Math.abs(s.omega)).toBeLessThanOrEqual(DEFAULT_DIFF_DRIVE_PARAMS.maxAngularSpeed + 1e-6);
      }

      const cmd = computePurePursuitCommand(
        { x: 0, y: 0, theta: 0 },
        [
          [0, 0],
          [1, 1],
        ]
      );
      expect(Number.isFinite(cmd.curvature)).toBe(true);
      expect(cmd.omega).toBeGreaterThan(0);
    });
  });

  describe('Wheel Odometry & EKF Localization Foundations', () => {
    it('verifies odometry drift vs EKF convergence, PSD covariance, and invalid measurement rejection', () => {
      const sim = simulateLocalizationExperiment({ durationSec: 12 });
      expect(sim.finalCovarianceValid).toBe(true);
      expect(sim.rmsEkfPosErrorM).toBeLessThan(sim.rmsOdomPosErrorM);
      expect(sim.finalEkfPosErrorM).toBeLessThan(0.15);

      const init = {
        pose: { x: 0, y: 0, theta: 0 },
        covariance: [
          [0.05, 0, 0],
          [0, 0.05, 0],
          [0, 0, 0.02],
        ] as [[number, number, number], [number, number, number], [number, number, number]],
      };
      const pred = ekfPredictStep(init, 4, 4, 0.05, {
        wheelBiasLeftPct: 0,
        wheelBiasRightPct: 0,
        encoderNoiseStd: 0,
        landmarkRangeNoiseStd: 0.05,
        landmarkBearingNoiseStd: 0.03,
        maxLandmarkRange: 6,
        processNoisePos: 1e-4,
        processNoiseTheta: 1e-4,
        seed: 1,
      });
      expect(isValidCovariance3x3(pred.covariance)).toBe(true);

      // Invalid measurement must be safely rejected without altering state
      const rej = ekfUpdateLandmark(
        pred,
        DEFAULT_LOCALIZATION_LANDMARKS[0],
        { landmarkId: 'lm-nw', range: Number.NaN, bearing: 0, valid: false },
        0.05,
        0.03
      );
      expect(rej.accepted).toBe(false);
      expect(rej.state).toBe(pred);

      // Straight odometry integration step
      const o = stepWheelOdometry({ x: 0, y: 0, theta: 0 }, 5, 5, 0.1, {
        ...DEFAULT_DIFF_DRIVE_PARAMS,
        wheelRadius: 0.1,
      });
      expect(o.x).toBeCloseTo(0.05, 5);
    });
  });

  describe('Mobile Manipulation (Base + PUMA 560 World Composition)', () => {
    it('composes base + arm FK, builds feasible 7-stage pickup-transit-place mission, and validates combined collisions', () => {
      const armA = syncArmInstanceToMobileBase({ x: 1.0, y: -0.5, theta: Math.PI / 2 }, [0, 0.5, -0.5, 0, 0.5, 0]);
      const fkA = computeRobotInstanceWorldFK(armA);
      // Moving mobile base translates the onboard end-effector in World {W} identically
      const armB = syncArmInstanceToMobileBase({ x: 2.0, y: -0.5, theta: Math.PI / 2 }, [0, 0.5, -0.5, 0, 0.5, 0]);
      const fkB = computeRobotInstanceWorldFK(armB);
      expect(fkB.worldPosition[0] - fkA.worldPosition[0]).toBeCloseTo(1.0, 5);
      expect(fkB.worldPosition[1] - fkA.worldPosition[1]).toBeCloseTo(0.0, 5);
      expect(fkB.worldPosition[2] - fkA.worldPosition[2]).toBeCloseTo(0.0, 5);

      const scenario = buildMobileManipScenario();
      expect(scenario.allIKOk).toBe(true);
      expect(scenario.stages.length).toBe(7);

      const stTransit = evaluateMobileManipAtTime(scenario, 6.2);
      expect(stTransit.object.graspState).toBe('grasped');
      expect(stTransit.object.attachedRobotId).toBe('mobile-arm');

      const stEnd = evaluateMobileManipAtTime(scenario, scenario.totalDuration);
      expect(stEnd.object.graspState).toBe('free');
      const endPos = mat4ExtractP(stEnd.object.worldPose);
      expect(endPos[0]).toBeCloseTo(1.75, 2);
      expect(endPos[1]).toBeCloseTo(-1.65, 2);

      const testObs3D: CollisionObstacle[] = [
        {
          id: 'obs-3d-1',
          label: 'High Pillar',
          shape: 'sphere',
          center: [3.0, 3.0, 0.5],
          radius: 0.25,
          halfExtents: [0.25, 0.25, 0.25],
          capsuleEndB: [3.0, 3.0, 0.5],
          capsuleAxis: 'z',
          capsuleLength: 0.5,
          enabled: true,
          visible: true,
        },
      ];

      // Collision validation against base inside obstacle vs clear pose
      const safeCol = validateMobileManipCollisions(
        { x: -1.45, y: -0.95, theta: 0 },
        syncArmInstanceToMobileBase({ x: -1.45, y: -0.95, theta: 0 }, [0, 0.5, -0.8, 0, 0.5, 0]),
        DEFAULT_MOBILE_ARENA_OBSTACLES,
        testObs3D
      );
      expect(safeCol.baseColliding).toBe(false);

      const hitCol = validateMobileManipCollisions(
        { x: 0.0, y: 0.2, theta: 0 }, // inside center baffle
        syncArmInstanceToMobileBase({ x: 0.0, y: 0.2, theta: 0 }, [0, 0.5, -0.8, 0, 0.5, 0]),
        DEFAULT_MOBILE_ARENA_OBSTACLES,
        testObs3D
      );
      expect(hitCol.baseColliding).toBe(true);
      expect(hitCol.anyColliding).toBe(true);
    });
  });

  describe('Workbench Store Integration & Guided Demo Isolation', () => {
    it('runs mobile base, LiDAR, multi-scan mapping, A*, EKF, mobile manipulation and restores cleanly after Guided Demo', () => {
      const store = useLabStore.getState();
      store.resetMobileRobot();
      store.setActiveInspectorTab('mobile-lidar');
      expect(useLabStore.getState().mobileModeEnabled).toBe(true);
      expect(useLabStore.getState().lidarScan).not.toBeNull();

      store.runMultiScanMappingDemo();
      const mapScans = useLabStore.getState().occupancyGrid.scanCount;
      expect(mapScans).toBeGreaterThanOrEqual(8);

      const plan = store.planMobileAStarAction();
      expect(plan.success).toBe(true);
      expect(plan.path.length).toBeGreaterThanOrEqual(2);

      const ekfRep = store.runLocalizationComparisonAction();
      expect(ekfRep.finalCovarianceValid).toBe(true);
      expect(ekfRep.rmsEkfPosErrorM).toBeLessThan(ekfRep.rmsOdomPosErrorM);

      const mm = store.buildMobileManipAction();
      expect(mm.allIKOk).toBe(true);

      // Verify Guided Demo isolates mobileModeEnabled cleanly
      store.enterGuidedDemo();
      expect(useLabStore.getState().guidedDemoActive).toBe(true);
      expect(useLabStore.getState().mobileModeEnabled).toBe(false);
      expect(useLabStore.getState().robotId).toBe('puma-560');

      store.exitGuidedDemo();
      expect(useLabStore.getState().guidedDemoActive).toBe(false);
      expect(useLabStore.getState().mobileModeEnabled).toBe(true);
      expect(useLabStore.getState().activeInspectorTab).toBe('mobile-lidar');

      // Leave clean default manipulator mode afterward
      store.setActiveInspectorTab('inspector');
      expect(useLabStore.getState().mobileModeEnabled).toBe(false);
    });
  });
});
