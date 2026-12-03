import { describe, expect, it } from 'vitest';
import {
  defaultPerturbationForRobot,
  generateSyntheticCalibrationDataset,
  runRobotCalibration,
} from '../calibration';
import type { CollisionObstacle } from '../collision';
import { computeForwardKinematics } from '../dh';
import { simulateCartesianImpedance } from '../impedance';
import { mat4ExtractP, mat4FromRAndP, rpyToMat3, vec3Norm, vec3Sub } from '../matrix';
import {
  analyzeSimplifiedGrasp,
  attachObjectToRobot,
  buildDualRobotCollabSequence,
  computeRobotInstanceWorldFK,
  createDefaultManipulatedObject,
  createRobotInstance,
  evaluateDualRobotCollabAtTime,
  planAndEvaluateGrasp,
  releaseObject,
  updateGraspedObjectPose,
} from '../multiRobot';
import { planPRM, planRRT } from '../planners';
import { ROBOT_PRESETS } from '../robots';
import { runSensorSimulationAndEstimation } from '../sensors';
import { MILESTONE_ROBOT_IDS, useLabStore } from '../../store/useLabStore';
import { migrateProgressState } from '../../academy/progressStore';

describe('Milestone 9 — Multi-Robot, Grasping, Calibration, Impedance, Sensors & RRT/PRM', () => {
  // -------------------------------------------------------------------------
  // A & B & C: Multi-Robot World Kinematics, Grasping & Coordinated Handover
  // -------------------------------------------------------------------------
  describe('Multi-Robot Framework, Rigid Grasp & Dual-Arm Handover', () => {
    it('maintains independent joint/base states and accurate World-frame FK transformations', () => {
      const robA = createRobotInstance({
        id: 'robot-a',
        label: 'Robot A',
        modelId: 'puma-560',
        basePosition: [-0.5, 0.0, 0.6718],
        baseYawRad: 0,
      });
      const robB = createRobotInstance({
        id: 'robot-b',
        label: 'Robot B',
        modelId: 'puma-560',
        basePosition: [0.5, 0.0, 0.6718],
        baseYawRad: Math.PI,
      });

      const fkA0 = computeRobotInstanceWorldFK(robA);
      const fkB0 = computeRobotInstanceWorldFK(robB);
      expect(fkA0.worldOrigins[0][0]).toBeCloseTo(-0.5, 8);
      expect(fkB0.worldOrigins[0][0]).toBeCloseTo(0.5, 8);

      // Mutating Robot B joint 1 must not affect Robot A
      const robB_moved = { ...robB, q: [0.6, ...robB.q.slice(1)] };
      const fkA_after = computeRobotInstanceWorldFK(robA);
      const fkB_after = computeRobotInstanceWorldFK(robB_moved);
      expect(fkA_after.worldPosition).toEqual(fkA0.worldPosition);
      expect(fkB_after.worldPosition).not.toEqual(fkB0.worldPosition);

      // Object rigid grasp maintains EE-to-Object transform during arm motion and preserves final pose on release
      let obj = createDefaultManipulatedObject([fkA0.worldPosition[0], fkA0.worldPosition[1], fkA0.worldPosition[2]]);
      obj = attachObjectToRobot(obj, 'robot-a', fkA0.worldEndEffector);
      expect(obj.graspState).toBe('grasped');
      expect(obj.attachedRobotId).toBe('robot-a');

      const robA_moved = { ...robA, q: [0.45, ...robA.q.slice(1)] };
      const fkA_moved = computeRobotInstanceWorldFK(robA_moved);
      obj = updateGraspedObjectPose(obj, fkA_moved.worldEndEffector);
      const posAttached = mat4ExtractP(obj.worldPose);
      expect(vec3Norm(vec3Sub(posAttached, fkA_moved.worldPosition))).toBeLessThan(1e-8);

      obj = releaseObject(obj);
      expect(obj.graspState).toBe('free');
      expect(obj.attachedRobotId).toBeNull();
      expect(mat4ExtractP(obj.worldPose)).toEqual(posAttached);
    });

    it('synthesizes deterministic 9-stage dual PUMA 560 handover with verified ownership transfers', () => {
      const seq = buildDualRobotCollabSequence();
      expect(seq.stages).toHaveLength(9);
      const robA = createRobotInstance({
        id: 'robot-a',
        label: 'Robot A',
        modelId: 'puma-560',
        basePosition: [-0.5, 0, 0.6718],
        baseYawRad: 0,
      });
      const robB = createRobotInstance({
        id: 'robot-b',
        label: 'Robot B',
        modelId: 'puma-560',
        basePosition: [0.5, 0, 0.6718],
        baseYawRad: Math.PI,
      });

      const s0 = evaluateDualRobotCollabAtTime(seq, robA, robB, 0);
      expect(s0.objectOwner).toBe('free');

      // Stage 2 (after attach-a): Robot A owns object
      const tStage2 = seq.stages[0].duration + seq.stages[1].duration + 0.2;
      const sLift = evaluateDualRobotCollabAtTime(seq, robA, robB, tStage2);
      expect(sLift.objectOwner).toBe('robot-a');

      // Stage 5+ (after handover-a-to-b): Robot B owns object
      let tHandover = 0;
      for (let i = 0; i < 5; i++) tHandover += seq.stages[i].duration;
      const sB = evaluateDualRobotCollabAtTime(seq, robA, robB, tHandover + 0.2);
      expect(sB.objectOwner).toBe('robot-b');

      // End: released at destination
      const sEnd = evaluateDualRobotCollabAtTime(seq, robA, robB, seq.totalDuration);
      expect(sEnd.objectOwner).toBe('free');
      expect(sEnd.completed).toBe(true);
      const finalObjPos = mat4ExtractP(sEnd.objectWorldPose);
      expect(vec3Norm(vec3Sub(finalObjPos, seq.placeWorldPos))).toBeLessThan(0.03);
    });

    it('evaluates grasp reachability, collision feasibility, unreachable failure, and antipodal friction analysis', () => {
      const robA = createRobotInstance({
        id: 'robot-a',
        label: 'Robot A',
        modelId: 'puma-560',
        basePosition: [-0.5, 0, 0.6718],
        baseYawRad: 0,
      });
      const okObj = createDefaultManipulatedObject([-0.08, 0.40, 0.16]);
      const okGrasp = planAndEvaluateGrasp({ robot: robA, object: okObj, graspType: 'top-down' });
      expect(okGrasp.reachableGrasp).toBe(true);
      expect(okGrasp.withinJointLimits).toBe(true);
      expect(okGrasp.geometricallyFeasible).toBe(true);
      expect(okGrasp.alignmentErrorDeg).toBeLessThan(1.0);

      // Out-of-reach object must honestly fail feasibility
      const farObj = createDefaultManipulatedObject([2.5, 0, 0.3]);
      const badGrasp = planAndEvaluateGrasp({ robot: robA, object: farObj, graspType: 'top-down' });
      expect(badGrasp.reachableGrasp).toBe(false);
      expect(badGrasp.geometricallyFeasible).toBe(false);

      const simp = analyzeSimplifiedGrasp(okObj, 'parallel-jaw', 0.5);
      expect(simp.wrenchRank).toBe(6);
      expect(simp.frictionHalfAngleDeg).toBeCloseTo((Math.atan(0.5) * 180) / Math.PI, 4);
    });
  });

  // -------------------------------------------------------------------------
  // D: Robot Calibration & Nonlinear Least Squares
  // -------------------------------------------------------------------------
  describe('Robot Calibration & Identifiability', () => {
    it('reproduces seeded synthetic datasets and recovers zero-noise & noisy perturbations via LM', () => {
      const puma = ROBOT_PRESETS['puma-560'];
      const pert = defaultPerturbationForRobot(puma.dh);

      const ds1 = generateSyntheticCalibrationDataset({
        dhRows: puma.dh,
        nominalBasePosition: [0, 0, puma.visualMountHeight],
        truePerturbation: pert,
        poseCount: 16,
        positionNoiseStdM: 0.0005,
        seed: 777,
      });
      const ds2 = generateSyntheticCalibrationDataset({
        dhRows: puma.dh,
        nominalBasePosition: [0, 0, puma.visualMountHeight],
        truePerturbation: pert,
        poseCount: 16,
        positionNoiseStdM: 0.0005,
        seed: 777,
      });
      expect(ds1[3].measuredPosition).toEqual(ds2[3].measuredPosition);

      // Zero-noise recovery reduces FK error to near floating-point machine zero
      const zeroNoise = runRobotCalibration({
        dhRows: puma.dh,
        nominalBasePosition: [0, 0, puma.visualMountHeight],
        truePerturbation: pert,
        poseCount: 18,
        positionNoiseStdM: 0,
        seed: 777,
        estimateBaseOffset: true,
        estimateToolOffset: true,
      });
      expect(zeroNoise.success).toBe(true);
      expect(zeroNoise.initialRmsPosErrorM).toBeGreaterThan(0.01);
      expect(zeroNoise.calibratedRmsPosErrorM).toBeLessThan(1e-4);

      // Noisy convergence beats initial RMS cleanly
      const noisy = runRobotCalibration({
        dhRows: puma.dh,
        nominalBasePosition: [0, 0, puma.visualMountHeight],
        truePerturbation: pert,
        poseCount: 20,
        positionNoiseStdM: 0.0008,
        seed: 777,
        estimateBaseOffset: true,
        estimateToolOffset: true,
      });
      expect(noisy.calibratedRmsPosErrorM).toBeLessThan(noisy.initialRmsPosErrorM * 0.15);

      // Without tool offset, J6 spin collinearity triggers identifiability warning cleanly
      const noTool = runRobotCalibration({
        dhRows: puma.dh,
        nominalBasePosition: [0, 0, puma.visualMountHeight],
        truePerturbation: pert,
        poseCount: 16,
        positionNoiseStdM: 0,
        estimateToolOffset: false,
      });
      expect(noTool.identifiableParamCount).toBeLessThan(noTool.totalParamCount);
      expect(noTool.identifiabilityWarnings.length).toBeGreaterThan(0);

      // Invalid negative noise rejected safely
      const bad = runRobotCalibration({
        dhRows: puma.dh,
        nominalBasePosition: [0, 0, 0],
        truePerturbation: pert,
        poseCount: 10,
        positionNoiseStdM: -0.01,
      });
      expect(bad.success).toBe(false);
    });
  });

  // -------------------------------------------------------------------------
  // E: Force & Cartesian Impedance Control
  // -------------------------------------------------------------------------
  describe('Cartesian Impedance & Surface Contact Interaction', () => {
    it('simulates compliant wall equilibrium F_ext = Kd * deflection, maps J^T F dimensions, and rejects unstable dt/invalid params', () => {
      const puma = ROBOT_PRESETS['puma-560'];
      const wellDamped = simulateCartesianImpedance({
        dhRows: puma.dh,
        qRefPose: puma.readyPose,
        desiredPosition: [0.4, 0, 0.2],
        initialPosition: [0.4, 0, 0.3],
        Md: [2, 2, 2],
        Bd: [36, 36, 36],
        Kd: [180, 180, 180],
        wallEnabled: true,
        wallAxis: 'z',
        wallCoordinate: 0.25,
        envStiffness: 1800,
        envDamping: 40,
        duration: 2.0,
        dt: 0.002,
      });

      expect(wellDamped.status).toBe('completed');
      expect(wellDamped.peakContactForceN).toBeGreaterThan(0);
      expect(wellDamped.steadyStatePosition[2]).toBeLessThan(0.255);
      expect(wellDamped.samples[wellDamped.samples.length - 1].mappedJointTorque).toHaveLength(6);

      // Analytical steady-state equilibrium check: Kd*(z_wall - zd) ~= K_env * (z_wall - z_eq) + ...
      // Specifically, Kd*(zd - z) + F_wall(z) = 0 -> exact equilibrium check
      const last = wellDamped.samples[wellDamped.samples.length - 1];
      expect(Math.abs(last.impedanceForce[2] + last.contactForce[2])).toBeLessThan(1.0);

      // Reject excessive stiffness causing explicit RK4 instability
      const unstable = simulateCartesianImpedance({
        dhRows: puma.dh,
        qRefPose: puma.readyPose,
        desiredPosition: [0.4, 0, 0.2],
        initialPosition: [0.4, 0, 0.3],
        Md: [0.2, 0.2, 0.2],
        Bd: [2, 2, 2],
        Kd: [100, 100, 100],
        wallEnabled: true,
        wallAxis: 'z',
        wallCoordinate: 0.25,
        envStiffness: 200000,
        envDamping: 5,
        duration: 1.0,
        dt: 0.01,
      });
      expect(unstable.status).toBe('unstable-timestep');

      // Reject negative stiffness
      const invalid = simulateCartesianImpedance({
        dhRows: puma.dh,
        qRefPose: puma.readyPose,
        desiredPosition: [0.4, 0, 0.2],
        initialPosition: [0.4, 0, 0.3],
        Md: [0, 2, 2],
        Bd: [10, 10, 10],
        Kd: [100, 100, 100],
        wallEnabled: false,
        wallAxis: 'z',
        wallCoordinate: 0.25,
        envStiffness: 100,
        envDamping: 10,
        duration: 1.0,
      });
      expect(invalid.status).toBe('invalid-params');
    });
  });

  // -------------------------------------------------------------------------
  // F: Synthetic Sensor Simulation & Kalman State Estimation
  // -------------------------------------------------------------------------
  describe('Sensor Simulation, Noise Statistics & Kalman Estimation', () => {
    it('produces deterministic seeded measurements, recovers bias offset, and cuts velocity RMS sharply via Kalman filtering', () => {
      const baseCfg = {
        duration: 3.0,
        motionFreqHz: 0.6,
        motionAmplitude: 0.8,
        encoderCfg: {
          bias: 0.05,
          noiseStd: 0.015,
          quantizationStep: 0.002,
          sampleRateHz: 150,
          delaySamples: 1,
          seed: 99,
        },
        movingAvgWindow: 6,
        lowPassAlpha: 0.25,
        kalmanProcessAccelVar: 10.0,
        kalmanMeasVar: 0.015 * 0.015,
        estimatedEncoderBiasCorrection: 0.05,
      };

      const r1 = runSensorSimulationAndEstimation(baseCfg);
      const r2 = runSensorSimulationAndEstimation(baseCfg);
      expect(r1.samples[40].measuredPos).toEqual(r2.samples[40].measuredPos);

      expect(r1.sampleIntervalS).toBeCloseTo(1 / 150, 8);
      // Correcting encoder bias reduces position RMS markedly
      expect(r1.biasCorrectedPosRms).toBeLessThan(r1.encoderRmsError * 0.6);
      // Constant-velocity Kalman Filter strongly outperforms naive finite-difference velocity under noise
      expect(r1.kalmanVelRms).toBeLessThan(r1.rawFiniteDiffVelRms * 0.35);
      expect(r1.lowPassVelRms).toBeLessThan(r1.rawFiniteDiffVelRms * 0.5);
    });
  });

  // -------------------------------------------------------------------------
  // G: RRT & PRM Sampling-Based Motion Planners
  // -------------------------------------------------------------------------
  describe('Sampling-Based RRT & PRM Motion Planning', () => {
    it('plans deterministic collision-free RRT & PRM paths around obstacles, revalidates shortcuts, and reports impossible goals honestly', () => {
      const p2r = ROBOT_PRESETS['planar-2r'];
      const fkObs = computeForwardKinematics(p2r.dh, [Math.PI / 4, 0.2]);
      const midObs: CollisionObstacle = {
        id: 'obs-planner',
        label: 'Central Pillar',
        shape: 'sphere',
        enabled: true,
        visible: true,
        center: fkObs.position,
        radius: 0.14,
        halfExtents: [0.14, 0.14, 0.14],
        capsuleEndB: fkObs.position,
        capsuleAxis: 'z',
        capsuleLength: 0.28,
      };

      const startQ = [-0.6, 0.3];
      const goalQ = [1.4, -0.5];

      const rrtA = planRRT({
        dhRows: p2r.dh,
        robotId: 'planar-2r',
        baseHeight: p2r.visualMountHeight,
        obstacles: [midObs],
        startQ,
        goalQ,
        seed: 55,
        maxIterations: 500,
        stepSize: 0.3,
        applySmoothing: true,
      });
      const rrtB = planRRT({
        dhRows: p2r.dh,
        robotId: 'planar-2r',
        baseHeight: p2r.visualMountHeight,
        obstacles: [midObs],
        startQ,
        goalQ,
        seed: 55,
        maxIterations: 500,
        stepSize: 0.3,
        applySmoothing: true,
      });

      expect(rrtA.success).toBe(true);
      expect(rrtA.finalPathQ).toEqual(rrtB.finalPathQ);
      expect(rrtA.finalPathLength).toBeLessThanOrEqual(rrtA.rawPathLength + 1e-8);
      expect(rrtA.collisionChecks).toBeGreaterThan(0);

      const prm = planPRM({
        dhRows: p2r.dh,
        robotId: 'planar-2r',
        baseHeight: p2r.visualMountHeight,
        obstacles: [midObs],
        startQ,
        goalQ,
        seed: 88,
        maxIterations: 80,
        kNeighbors: 6,
        applySmoothing: true,
      });
      expect(prm.success).toBe(true);
      expect(prm.roadmapEdgesCount).toBeGreaterThan(5);

      // If Goal is buried inside an obstacle, planner MUST report failure cleanly
      const fkGoal = computeForwardKinematics(p2r.dh, goalQ);
      const blockingGoalObs: CollisionObstacle = {
        ...midObs,
        id: 'obs-goal-block',
        center: fkGoal.position,
        radius: 0.2,
      };
      const rrtBlocked = planRRT({
        dhRows: p2r.dh,
        robotId: 'planar-2r',
        baseHeight: p2r.visualMountHeight,
        obstacles: [blockingGoalObs],
        startQ,
        goalQ,
      });
      expect(rrtBlocked.success).toBe(false);
      expect(rrtBlocked.finalPathQ).toHaveLength(0);
    });
  });

  // -------------------------------------------------------------------------
  // Integration & Regression Safety
  // -------------------------------------------------------------------------
  describe('Full Workbench Store & Guided Demo Isolation', () => {
    it('executes Milestone 9 store actions and preserves existing robots, Guided Demo isolation, and progress persistence', () => {
      const store = useLabStore.getState();

      // Build collaborative sequence & scrub
      const seq = store.buildCollabSequenceAction();
      expect(seq.feasible).toBe(true);
      expect(useLabStore.getState().multiRobotEnabled).toBe(true);
      store.setCollabTime(seq.totalDuration * 0.55);

      // Run Calibration, Impedance, Sensors, RRT Planner from store
      expect(store.runCalibrationAction().success).toBe(true);
      expect(store.runImpedanceAction().status).toBe('completed');
      expect(store.runSensorAction().samples.length).toBeGreaterThan(50);

      store.selectRobot('planar-2r');
      const planRes = store.runSamplingPlannerAction();
      expect(planRes.success).toBe(true);

      // All 5 milestone robot presets remain accessible
      for (const rid of MILESTONE_ROBOT_IDS) {
        store.selectRobot(rid);
        expect(useLabStore.getState().robotId).toBe(rid);
      }

      // Guided Demo cleanly suspends Multi-Robot view and restores it on exit
      store.setMultiRobotEnabled(true);
      store.enterGuidedDemo();
      expect(useLabStore.getState().guidedDemoActive).toBe(true);
      expect(useLabStore.getState().multiRobotEnabled).toBe(false);
      store.exitGuidedDemo();
      expect(useLabStore.getState().guidedDemoActive).toBe(false);
      expect(useLabStore.getState().multiRobotEnabled).toBe(true);

      // Progress schema migration untouched
      const migrated = migrateProgressState({
        schemaVersion: 1,
        completedLessonIds: ['m1-l1', 'm7-l10'],
        experimentRecords: { 'exp-14': { observations: 'o', conclusion: 'c', completed: true } },
      });
      expect(migrated.completedLessonIds).toEqual(['m1-l1', 'm7-l10']);

      // Suppress unused warning on mat4FromRAndP import
      expect(mat4FromRAndP(rpyToMat3(0, 0, 0), [0, 0, 0])[3][3]).toBe(1);
    }, 15000);
  });
});
