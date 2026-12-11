import { describe, expect, it } from 'vitest';
import { readFileSync, existsSync } from 'node:fs';
import { resolve } from 'node:path';
import {
  computeGuidedDemoBundle,
  DEMO_JOINT_VELOCITIES,
  DEMO_STAGE2_Q,
  GUIDED_DEMO_STAGES,
} from '../../demo/guidedDemo';
import { computeForwardKinematics } from '../dh';
import { mat4Clone, validateSE3 } from '../matrix';
import { useLabStore } from '../../store/useLabStore';
import { useProgressStore } from '../../academy/progressStore';

describe('Milestone 7 — Guided Engineering Demonstration & Showcase', () => {
  it('defines 8 sequential guided demonstration stages mapped to inspector tabs', () => {
    expect(GUIDED_DEMO_STAGES).toHaveLength(8);
    expect(GUIDED_DEMO_STAGES.map((s) => s.number)).toEqual([1, 2, 3, 4, 5, 6, 7, 8]);
    expect(GUIDED_DEMO_STAGES[0].title).toBe('Robot Introduction');
    expect(GUIDED_DEMO_STAGES[2].inspectorTab).toBe('inspector');
    expect(GUIDED_DEMO_STAGES[3].inspectorTab).toBe('ik');
    expect(GUIDED_DEMO_STAGES[4].inspectorTab).toBe('jacobian');
    expect(GUIDED_DEMO_STAGES[5].inspectorTab).toBe('trajectory');
    expect(GUIDED_DEMO_STAGES[6].inspectorTab).toBe('control');
  });

  it('computes a deterministic PUMA 560 demonstration bundle strictly from the math engines', () => {
    const a = computeGuidedDemoBundle();
    const b = computeGuidedDemoBundle();

    expect(a.fkStage3.position).toEqual(b.fkStage3.position);
    expect(a.ikReport.validCount).toBe(b.ikReport.validCount);
    expect(a.ikReport.validCount).toBeGreaterThanOrEqual(2);
    const se3 = validateSE3(a.fkStage3.endEffector);
    expect(se3.isValidSE3).toBe(true);
    expect(se3.orthogonalityError).toBeLessThan(1e-12);

    // Every reported valid IK solution verifies against FK within tight millimeter/millirad tolerance
    for (const sol of a.ikReport.solutions.filter((s) => s.success)) {
      expect(sol.fkVerified).toBe(true);
      expect(sol.withinLimits).toBe(true);
      expect(sol.positionError).toBeLessThan(1e-4);
      expect(sol.orientationError).toBeLessThan(1e-3);
    }

    // Differential kinematics rank 6 & positive manipulability at non-singular Stage 2 configuration
    expect(a.jacobianMatrix).toHaveLength(6);
    expect(a.jacobianAnalysis.rank).toBe(6);
    expect(a.jacobianAnalysis.manipulability).toBeGreaterThan(0.01);
    expect(Number.isFinite(a.jacobianAnalysis.conditionNumber)).toBe(true);
    expect(DEMO_JOINT_VELOCITIES).toHaveLength(6);

    // Trajectory & RK4 control outputs are valid and non-divergent
    expect(a.trajectory.duration).toBeCloseTo(2.5, 6);
    expect(a.trajectory.samples.length).toBeGreaterThanOrEqual(150);
    expect(a.controlSim.status).toBe('completed');
    expect(a.controlSim.dt).toBeCloseTo(0.002, 8);
    expect(a.controlSim.samples.length).toBeGreaterThan(200);
    expect(a.controlSim.jointMetrics).toHaveLength(6);
    for (const metric of a.controlSim.jointMetrics) {
      expect(Number.isFinite(metric.rmsError)).toBe(true);
      expect(Number.isFinite(metric.peakEffort)).toBe(true);
    }
  });

  it('enters PUMA 560 ready state, steps through all 8 stages, and restores prior user state cleanly on exit', () => {
    const store = useLabStore.getState();

    // Seed custom prior user state (Planar 2R + non-home joints + Direct Matrix Mode)
    store.selectRobot('planar-2r');
    store.setAllJoints([0.42, -0.35]);
    store.setTransformMode('direct-matrix');
    store.setDirectMatrixCell(0, 3, 0.55);
    store.setDirectMatrixCell(1, 3, 0.25);
    const savedDirectMatrix = mat4Clone(useLabStore.getState().directMatrix);

    const priorProgressCompleted = [...useProgressStore.getState().completedLessonIds];

    // Enter Guided Demo
    store.enterGuidedDemo();
    let cur = useLabStore.getState();
    expect(cur.guidedDemoActive).toBe(true);
    expect(cur.guidedDemoStage).toBe(0);
    expect(cur.robotId).toBe('puma-560');
    expect(cur.transformMode).toBe('robot');
    expect(cur.q).toEqual(cur.guidedDemoBundle?.readyQ);

    // Step through stages 1..8
    for (let idx = 0; idx < GUIDED_DEMO_STAGES.length; idx++) {
      store.setGuidedDemoStage(idx);
      cur = useLabStore.getState();
      expect(cur.guidedDemoStage).toBe(idx);
      expect(cur.activeInspectorTab).toBe(GUIDED_DEMO_STAGES[idx].inspectorTab);

      if (idx === 1 || idx === 2 || idx === 4) {
        expect(cur.q).toEqual(DEMO_STAGE2_Q);
        const fkNow = computeForwardKinematics(cur.dhRows, cur.q);
        expect(fkNow.position[0]).toBeCloseTo(cur.guidedDemoBundle!.fkStage3.position[0], 9);
      }
      if (idx === 3) {
        expect(cur.showIKTarget).toBe(true);
      }
      if (idx === 5) {
        expect(cur.trajMethod).toBe('quintic');
      }
      if (idx === 6) {
        expect(cur.ctrlGravityComp).toBe(true);
      }
    }

    // Exit Guided Demo -> exact restoration of prior workbench configuration
    store.exitGuidedDemo();
    cur = useLabStore.getState();
    expect(cur.guidedDemoActive).toBe(false);
    expect(cur.guidedDemoBundle).toBeNull();
    expect(cur.robotId).toBe('planar-2r');
    expect(cur.q[0]).toBeCloseTo(0.42, 8);
    expect(cur.q[1]).toBeCloseTo(-0.35, 8);
    expect(cur.transformMode).toBe('direct-matrix');
    expect(cur.directMatrix).toEqual(savedDirectMatrix);

    // Student progress store unaffected by demo walkthrough
    expect(useProgressStore.getState().completedLessonIds).toEqual(priorProgressCompleted);
  });

  it('ships offline-first manifest, local icons, service worker, and zero remote Google Fonts CDN links in index.html', () => {
    const root = resolve(__dirname, '../../..');
    const indexHtml = readFileSync(resolve(root, 'index.html'), 'utf-8');
    expect(indexHtml).not.toMatch(/fonts\.googleapis\.com|fonts\.gstatic\.com/);
    expect(indexHtml).toMatch(/manifest\.webmanifest/);
    expect(indexHtml).toMatch(/favicon\.ico/);
    expect(indexHtml).toMatch(/favicon-32x32\.png/);
    expect(indexHtml).not.toMatch(/icon\.svg/);

    expect(existsSync(resolve(root, 'public/favicon.ico'))).toBe(true);
    expect(existsSync(resolve(root, 'public/favicon-32x32.png'))).toBe(true);
    expect(existsSync(resolve(root, 'public/favicon-16x16.png'))).toBe(true);
    expect(existsSync(resolve(root, 'public/apple-touch-icon.png'))).toBe(true);
    expect(existsSync(resolve(root, 'public/icon-192x192.png'))).toBe(true);
    expect(existsSync(resolve(root, 'public/icon-512x512.png'))).toBe(true);
    expect(existsSync(resolve(root, 'public/images/robotics-manipulator-logo.png'))).toBe(true);
    expect(existsSync(resolve(root, 'public/sw.js'))).toBe(true);

    const manifestRaw = readFileSync(resolve(root, 'public/manifest.webmanifest'), 'utf-8');
    const manifest = JSON.parse(manifestRaw);
    expect(manifest.display).toBe('standalone');
    expect(manifest.icons?.[0]?.src).toBe('/icon-192x192.png');
  });
});
