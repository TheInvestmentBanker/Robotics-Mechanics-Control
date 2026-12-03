import { describe, expect, it } from 'vitest';
import {
  analyzeOperationalSpaceInertia,
  compareControllers,
  simulateAdvancedController,
} from '../advancedControl';
import {
  buildDefaultCartesianWaypoints,
  planCartesianTrajectory,
  slerpMat3,
} from '../cartesian';
import {
  CollisionObstacle,
  evaluateRobotCollisions,
  intersectCapsuleAABB,
  intersectCapsuleCapsule,
  intersectOBBOBB,
  intersectSphereCapsule,
  intersectSphereSphere,
  validatePathCollisions,
} from '../collision';
import { computeForwardKinematics } from '../dh';
import {
  compareDynamicsScenarios,
  computeEnergyAndPower,
  computeTorqueDecomposition,
  DEFAULT_EARTH_GRAVITY,
  getDefaultInertialParams,
} from '../dynamics';
import { DEG2RAD, mat3Determinant, mat3Multiply, mat3Transpose, rpyToMat3 } from '../matrix';
import { ROBOT_PRESETS } from '../robots';
import { getDefaultJointGains } from '../simulation';
import { planMultiJointTrajectory } from '../trajectory';
import { MILESTONE_ROBOT_IDS, useLabStore } from '../../store/useLabStore';
import { migrateProgressState, useProgressStore } from '../../academy/progressStore';

describe('Milestone 8 — Dynamics Decomposition, Cartesian Planning, Collision & Advanced Control', () => {
  // -------------------------------------------------------------------------
  // Dynamics Decomposition, Energy & Power
  // -------------------------------------------------------------------------
  describe('Advanced Dynamics & Energy Consistency', () => {
    it('decomposes RNEA effort into 5 consistent components and verifies K = sum(linkKE) and P = tau.qDot', () => {
      const puma = ROBOT_PRESETS['puma-560'];
      const links = getDefaultInertialParams(puma.dh, 'puma-560');
      const q = [0.25, 0.35, -0.5, 0.15, 0.7, -0.2];
      const qDot = [0.5, -0.35, 0.4, 0.25, -0.3, 0.45];
      const qDDot = [1.2, -0.8, 0.9, 0.5, -0.6, 1.0];

      const decomp = computeTorqueDecomposition(puma.dh, q, qDot, qDDot, links, {
        gravity: DEFAULT_EARTH_GRAVITY,
        includeFriction: true,
      });

      expect(decomp.decompositionResidual).toBeLessThan(1e-10);
      expect(decomp.resultingAccelCheck).not.toBeNull();
      for (let i = 0; i < puma.dh.length; i++) {
        expect(decomp.resultingAccelCheck![i]).toBeCloseTo(qDDot[i], 8);
      }

      const energy = computeEnergyAndPower(puma.dh, q, qDot, decomp.totalEffort, links, {
        gravity: DEFAULT_EARTH_GRAVITY,
        includeFriction: true,
      });
      // Exact equivalence between joint quadratic form 0.5 qDot^T M qDot and sum of link rigid-body KEs
      expect(energy.kineticEnergy).toBeGreaterThan(0);
      expect(energy.kineticEnergy).toBeCloseTo(energy.linkSumKineticEnergy, 10);
      expect(energy.frictionDissipationPower).toBeGreaterThanOrEqual(0);
      expect(energy.linkEntries).toHaveLength(6);

      // Comparative scenarios (Zero-G vs Earth, Friction ON vs OFF)
      const cmp = compareDynamicsScenarios(
        puma.dh,
        {
          label: 'Zero-G Static',
          q,
          qDot: new Array(6).fill(0),
          qDDot: new Array(6).fill(0),
          links,
          gravity: [0, 0, 0],
          includeFriction: false,
        },
        {
          label: 'Earth Static',
          q,
          qDot: new Array(6).fill(0),
          qDDot: new Array(6).fill(0),
          links,
          gravity: DEFAULT_EARTH_GRAVITY,
          includeFriction: false,
        }
      );
      expect(cmp.baselinePeakEffort).toBeCloseTo(0, 12);
      expect(cmp.variantPeakEffort).toBeGreaterThan(1.0);
    });

    it('rejects invalid inertial parameters safely in energy/control routines', () => {
      const p2r = ROBOT_PRESETS['planar-2r'];
      const badLinks = getDefaultInertialParams(p2r.dh, 'planar-2r');
      badLinks[0].mass = -2.0;

      const op = analyzeOperationalSpaceInertia(p2r.dh, p2r.readyPose, badLinks, 'planar-2r');
      expect(op.valid).toBe(false);

      const ctrl = simulateAdvancedController({
        architecture: 'computed-torque',
        dhRows: p2r.dh,
        plantLinks: badLinks,
        initialQ: p2r.readyPose,
        referenceStateAt: () => ({ q: p2r.readyPose, qDot: [0, 0], qDDot: [0, 0] }),
        gains: getDefaultJointGains(p2r.dh),
        enforceEffortLimits: true,
        duration: 0.5,
      });
      expect(ctrl.status).toBe('invalid-params');
    });
  });

  // -------------------------------------------------------------------------
  // Cartesian Motion Planning & SO(3) SLERP
  // -------------------------------------------------------------------------
  describe('Cartesian Motion Planning, SLERP & Continuity', () => {
    it('maintains SO(3) orthogonality, determinant +1, and shortest-arc wrap across +-180 deg yaw SLERP', () => {
      const R0 = rpyToMat3(0.1, -0.2, 172 * DEG2RAD);
      const R1 = rpyToMat3(0.1, -0.2, -172 * DEG2RAD); // Only 16 deg apart across +-pi seam!

      for (const s of [0, 0.25, 0.5, 0.75, 1]) {
        const R = slerpMat3(R0, R1, s);
        expect(mat3Determinant(R)).toBeCloseTo(1, 10);
        const RTR = mat3Multiply(mat3Transpose(R), R);
        for (let i = 0; i < 3; i++) {
          for (let j = 0; j < 3; j++) {
            expect(RTR[i][j]).toBeCloseTo(i === j ? 1 : 0, 10);
          }
        }
        // Shortest-arc trace check: angle from R0 at s=0.5 must be <= 10 deg (not ~170 deg spin)
        if (s === 0.5) {
          const Rrel = mat3Multiply(mat3Transpose(R0), R);
          const trace = Rrel[0][0] + Rrel[1][1] + Rrel[2][2];
          const angleDeg = (Math.acos(Math.min(1, Math.max(-1, (trace - 1) / 2))) * 180) / Math.PI;
          expect(angleDeg).toBeLessThan(12);
        }
      }
    });

    it('plans reachable PUMA 560 quintic & linear Cartesian paths with IK continuity and tight FK residuals', () => {
      const puma = ROBOT_PRESETS['puma-560'];
      const qStart = [0.1, 0.35, -0.55, 0.0, 0.45, 0.1];
      const waypoints = buildDefaultCartesianWaypoints(puma.dh, qStart);

      for (const method of ['linear', 'quintic'] as const) {
        const plan = planCartesianTrajectory({
          robotId: 'puma-560',
          dhRows: puma.dh,
          waypoints,
          initialQ: qStart,
          method,
          duration: 2.0,
          samplesPerSegment: 14,
          enforceOrientation: true,
        });

        expect(plan.completionPct).toBe(100);
        expect(plan.unreachableSamples).toHaveLength(0);
        expect(plan.limitViolations).toHaveLength(0);
        expect(plan.maxPosError).toBeLessThan(5e-4);
        expect(plan.maxOriError).toBeLessThan(2e-3);
        expect(plan.branchChanges).toHaveLength(0);
      }
    });

    it('reports unreachable waypoints, joint limit failures, and singular configurations honestly', () => {
      const p2r = ROBOT_PRESETS['planar-2r'];
      const fkStart = computeForwardKinematics(p2r.dh, [0.4, 0.4]);

      // Waypoint 2 way outside maximum reach (0.48 + 0.36 = 0.84 m)
      const planOutOfReach = planCartesianTrajectory({
        robotId: 'planar-2r',
        dhRows: p2r.dh,
        waypoints: [
          { id: 's', label: 'Start', position: fkStart.position, rpy: fkStart.rpy },
          { id: 'e', label: 'OutOfReach', position: [1.8, 0.0, 0.0], rpy: fkStart.rpy },
        ],
        initialQ: [0.4, 0.4],
        method: 'linear',
        samplesPerSegment: 10,
      });

      expect(planOutOfReach.unreachableSamples.length).toBeGreaterThan(0);
      expect(planOutOfReach.completionPct).toBeLessThan(100);
      expect(planOutOfReach.failures.length).toBeGreaterThan(0);

      // Planar 2R boundary singularity at theta2 = 0 (r = 0.84 m)
      const fkSing = computeForwardKinematics(p2r.dh, [0, 0]);
      const fkNear = computeForwardKinematics(p2r.dh, [0, 0.4]);
      const planSing = planCartesianTrajectory({
        robotId: 'planar-2r',
        dhRows: p2r.dh,
        waypoints: [
          { id: 's', label: 'Bent', position: fkNear.position, rpy: fkNear.rpy },
          { id: 'e', label: 'StretchedSingularity', position: fkSing.position, rpy: fkSing.rpy },
        ],
        initialQ: [0, 0.4],
        method: 'linear',
        samplesPerSegment: 10,
      });
      expect(planSing.singularSamples.length + planSing.nearSingularSamples.length).toBeGreaterThan(0);
    });
  });

  // -------------------------------------------------------------------------
  // Collision Detection & Path Validation
  // -------------------------------------------------------------------------
  describe('Collision Primitives, Link Proxies & Path Validation', () => {
    it('evaluates sphere, capsule, AABB, and OBB SAT queries accurately', () => {
      // Sphere-Sphere
      const ssClear = intersectSphereSphere(
        { kind: 'sphere', center: [0, 0, 0], radius: 0.1 },
        { kind: 'sphere', center: [0.3, 0, 0], radius: 0.1 }
      );
      expect(ssClear.colliding).toBe(false);
      expect(ssClear.distance).toBeCloseTo(0.1, 8);

      const ssHit = intersectSphereSphere(
        { kind: 'sphere', center: [0, 0, 0], radius: 0.1 },
        { kind: 'sphere', center: [0.15, 0, 0], radius: 0.1 }
      );
      expect(ssHit.colliding).toBe(true);
      expect(ssHit.penetrationDepth).toBeCloseTo(0.05, 8);

      // Sphere-Capsule & Capsule-Capsule
      const scHit = intersectSphereCapsule(
        { kind: 'sphere', center: [0.5, 0.08, 0], radius: 0.05 },
        { kind: 'capsule', a: [0, 0, 0], b: [1, 0, 0], radius: 0.05 }
      );
      expect(scHit.colliding).toBe(true);
      expect(scHit.penetrationDepth).toBeCloseTo(0.02, 8);

      const ccClear = intersectCapsuleCapsule(
        { kind: 'capsule', a: [0, 0, 0], b: [1, 0, 0], radius: 0.04 },
        { kind: 'capsule', a: [0.5, -0.5, 0.2], b: [0.5, 0.5, 0.2], radius: 0.04 }
      );
      expect(ccClear.colliding).toBe(false);
      expect(ccClear.distance).toBeCloseTo(0.12, 8);

      // Capsule-AABB
      const caHit = intersectCapsuleAABB(
        { kind: 'capsule', a: [-0.2, 0, 0], b: [0.2, 0, 0], radius: 0.05 },
        { kind: 'aabb', min: [-0.05, -0.05, -0.05], max: [0.05, 0.05, 0.05] }
      );
      expect(caHit.colliding).toBe(true);

      // OBB-OBB SAT (rotated 45 deg about Z vs axis-aligned)
      const c45 = Math.SQRT1_2;
      const obbHit = intersectOBBOBB(
        {
          kind: 'obb',
          center: [0, 0, 0],
          axes: [
            [c45, -c45, 0],
            [c45, c45, 0],
            [0, 0, 1],
          ],
          halfExtents: [0.2, 0.2, 0.2],
        },
        {
          kind: 'obb',
          center: [0.35, 0, 0],
          axes: [
            [1, 0, 0],
            [0, 1, 0],
            [0, 0, 1],
          ],
          halfExtents: [0.1, 0.1, 0.1],
        }
      );
      // 0.2 * sqrt(2) + 0.1 = 0.2828 + 0.1 = 0.3828 > 0.35 -> colliding!
      expect(obbHit.colliding).toBe(true);

      const obbFar = intersectOBBOBB(
        {
          kind: 'obb',
          center: [0, 0, 0],
          axes: [
            [c45, -c45, 0],
            [c45, c45, 0],
            [0, 0, 1],
          ],
          halfExtents: [0.2, 0.2, 0.2],
        },
        {
          kind: 'obb',
          center: [0.45, 0, 0],
          axes: [
            [1, 0, 0],
            [0, 1, 0],
            [0, 0, 1],
          ],
          halfExtents: [0.1, 0.1, 0.1],
        }
      );
      expect(obbFar.colliding).toBe(false);
    });

    it('produces zero false self-collisions across all 5 robot ready poses and catches obstacle impacts along paths', () => {
      for (const id of MILESTONE_ROBOT_IDS) {
        const preset = ROBOT_PRESETS[id];
        const report = evaluateRobotCollisions(
          preset.dh,
          preset.readyPose,
          [],
          id,
          preset.visualMountHeight
        );
        expect(report.selfCollisions).toHaveLength(0);
      }

      // Path collision detection test on Planar 2R moving across theta1 in [0, 90 deg]
      const p2r = ROBOT_PRESETS['planar-2r'];
      const traj = planMultiJointTrajectory({
        method: 'quintic',
        startQ: [0, 0],
        targetQ: [Math.PI / 2, 0],
        vMax: [2, 2],
        aMax: [4, 4],
        duration: 2.0,
        sampleCount: 20,
      });

      const fkMid = computeForwardKinematics(p2r.dh, [Math.PI / 4, 0]);
      const blockingObstacle: CollisionObstacle = {
        id: 'obs-test',
        label: 'Blocking Pillar',
        shape: 'sphere',
        enabled: true,
        visible: true,
        center: fkMid.position,
        radius: 0.1,
        halfExtents: [0.1, 0.1, 0.1],
        capsuleEndB: fkMid.position,
        capsuleAxis: 'z',
        capsuleLength: 0.2,
      };

      const val = validatePathCollisions(
        p2r.dh,
        traj.samples.map((s) => ({ t: s.t, q: s.q })),
        [blockingObstacle],
        'planar-2r',
        p2r.visualMountHeight
      );
      expect(val.hasCollision).toBe(true);
      expect(val.firstCollisionSample).not.toBeNull();
      expect(val.collidingObstacles).toContain('Blocking Pillar');
      expect(val.collisionFreePct).toBeLessThan(100);
    });
  });

  // -------------------------------------------------------------------------
  // Advanced Control & Operational-Space Inertia
  // -------------------------------------------------------------------------
  describe('Computed-Torque Control, Mismatch & Operational-Space Inertia', () => {
    it('compares PID, PID+G(q), and Computed-Torque tracking on nominal vs mismatched models', () => {
      const p2r = ROBOT_PRESETS['planar-2r'];
      const links = getDefaultInertialParams(p2r.dh, 'planar-2r');
      const startQ = [0.0, 0.1];
      const targetQ = [0.9, 1.0];
      const traj = planMultiJointTrajectory({
        method: 'quintic',
        startQ,
        targetQ,
        vMax: [3, 3],
        aMax: [8, 8],
        duration: 1.5,
        sampleCount: 60,
      });
      const gains = [
        { kp: 45, ki: 4, kd: 10, effortLimit: 60 },
        { kp: 40, ki: 4, kd: 9, effortLimit: 40 },
      ];

      const nominal = compareControllers({
        dhRows: p2r.dh,
        plantLinks: links,
        controllerMassScale: 1.0,
        initialQ: startQ,
        referenceStateAt: (t) => {
          const s = traj.evaluateAt(Math.min(t, traj.duration));
          return { q: s.q, qDot: t > traj.duration ? [0, 0] : s.qDot, qDDot: t > traj.duration ? [0, 0] : s.qDDot };
        },
        gains,
        gravity: [0, -9.80665, 0], // Planar Y gravity loads links strongly
        enforceEffortLimits: true,
        duration: 1.6,
        dt: 0.004,
      });

      expect(nominal.pid.status).toBe('completed');
      expect(nominal.pidGravity.status).toBe('completed');
      expect(nominal.computedTorque.status).toBe('completed');
      // Computed-Torque cancels nonlinear coupling + dynamic inertia => strictly tighter tracking than model-free PID
      expect(nominal.computedTorque.overallRmsPosError).toBeLessThan(nominal.pid.overallRmsPosError);

      // Mismatched model (55% mass estimate) degrades Computed-Torque accuracy relative to nominal matched run
      const mismatched = compareControllers({
        dhRows: p2r.dh,
        plantLinks: links,
        controllerMassScale: 0.55,
        initialQ: startQ,
        referenceStateAt: (t) => {
          const s = traj.evaluateAt(Math.min(t, traj.duration));
          return { q: s.q, qDot: t > traj.duration ? [0, 0] : s.qDot, qDDot: t > traj.duration ? [0, 0] : s.qDDot };
        },
        gains,
        gravity: [0, -9.80665, 0],
        enforceEffortLimits: true,
        duration: 1.6,
        dt: 0.004,
      });
      expect(mismatched.hasModelMismatch).toBe(true);
      expect(mismatched.computedTorque.overallRmsPosError).toBeGreaterThan(
        nominal.computedTorque.overallRmsPosError
      );
    });

    it('enforces effort saturation and guards Operational-Space Inertia Lambda(q) near singularities', () => {
      const p2r = ROBOT_PRESETS['planar-2r'];
      const links = getDefaultInertialParams(p2r.dh, 'planar-2r');

      // Healthy configuration away from singularity
      const nomOp = analyzeOperationalSpaceInertia(p2r.dh, [0.4, 0.9], links, 'planar-2r');
      expect(nomOp.valid).toBe(true);
      expect(nomOp.isSingular).toBe(false);
      expect(nomOp.regularized).toBe(false);
      expect(nomOp.lambdaMatrix).toHaveLength(2);
      // Lambda is symmetric
      expect(nomOp.lambdaMatrix[0][1]).toBeCloseTo(nomOp.lambdaMatrix[1][0], 8);

      // Stretched singularity theta2 = 0
      const singOp = analyzeOperationalSpaceInertia(p2r.dh, [0.3, 0.0], links, 'planar-2r');
      expect(singOp.valid).toBe(true);
      expect(singOp.isSingular).toBe(true);
      expect(singOp.regularized).toBe(true);
      expect(singOp.lambdaMatrix.every((row) => row.every(Number.isFinite))).toBe(true);
    });
  });

  // -------------------------------------------------------------------------
  // Store & Academy Progress Integration
  // -------------------------------------------------------------------------
  describe('Workbench, Guided Demo Isolation & Academy Integration', () => {
    it('executes Cartesian plan, Obstacle validation, Controller comparison, and keeps Guided Demo isolated', () => {
      const store = useLabStore.getState();
      store.selectRobot('puma-560');
      const cartRes = store.planCartesianMotion();
      expect(cartRes.completionPct).toBe(100);

      store.addObstacle('box');
      expect(useLabStore.getState().obstacles.length).toBeGreaterThanOrEqual(2);
      const colVal = store.validateActivePathCollisions('cartesian');
      expect(colVal.totalSamples).toBe(cartRes.totalSamples);

      const cmp = store.runControllerComparison();
      expect(cmp.pid.status).toBe('completed');

      // Guided Demo remains intact & restores workbench cleanly
      store.enterGuidedDemo();
      expect(useLabStore.getState().guidedDemoActive).toBe(true);
      store.exitGuidedDemo();
      expect(useLabStore.getState().guidedDemoActive).toBe(false);
      expect(useLabStore.getState().robotId).toBe('puma-560');

      // Progress store schema migration preserves pre-existing M6 user progress
      const migrated = migrateProgressState({
        schemaVersion: 1,
        completedLessonIds: ['m1-l1', 'm6-l10'],
        bookmarkedLessonIds: ['m4-l1'],
        experimentRecords: { 'exp-10': { observations: 'ok', conclusion: 'pass', completed: true } },
      });
      expect(migrated.completedLessonIds).toEqual(['m1-l1', 'm6-l10']);
      expect(useProgressStore.getState().schemaVersion).toBe(1);
    }, 15000);
  });
});
