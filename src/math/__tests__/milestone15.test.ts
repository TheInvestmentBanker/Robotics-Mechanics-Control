import { describe, expect, it } from 'vitest';
import { readFileSync } from 'node:fs';
import { resolve } from 'node:path';
import { ASSESSMENT_QUESTIONS } from '../../academy/assessments';
import { ALL_LESSONS, LEARNING_MODULES } from '../../academy/curriculum';
import { EXPERIMENTS } from '../../academy/experiments';
import { ROBOT_PRESETS } from '../robots';
import { useLabStore } from '../../store/useLabStore';
import { useProgressStore } from '../../academy/progressStore';

describe('Milestone 15 — Platform Identity, About Us & Engineering Showcase', () => {
  it('derives live platform metrics consistently from existing registries', () => {
    expect(LEARNING_MODULES.length).toBe(14);
    expect(ALL_LESSONS.length).toBe(205);
    expect(EXPERIMENTS.length).toBe(53);
    expect(ASSESSMENT_QUESTIONS.length).toBeGreaterThanOrEqual(121);
    expect(Object.keys(ROBOT_PRESETS).length).toBe(6);
  });

  it('AboutUsView includes accurate creator & faculty profiles, safe official link, and graceful image fallbacks', () => {
    const src = readFileSync(resolve(process.cwd(), 'src/components/AboutUsView.tsx'), 'utf-8');
    expect(src).toContain('Engineering Beyond the Textbook.');
    expect(src).toContain('Rahul Gupta');
    expect(src).toContain('/images/rahul-gupta.jpg');
    expect(src).toContain('Professor Joseph Anand Vaz');
    expect(src).toContain('/images/joseph-anand-vaz.jpg');
    expect(src).toContain('https://departments.nitj.ac.in/dept/me/Faculty/6430445a38bff038a7806685');
    expect(src).toContain('rel="noopener noreferrer"');
    expect(src).toContain('From Mathematical Foundations to Intelligent Machines.');
    expect(src).toContain('Learn by Experimenting');
    expect(src).toContain('does not imply co-founding, official supervision, sponsorship, or institutional endorsement');
  });

  it('preserves Guided Demo isolation and Academy progress state', () => {
    const prog = useProgressStore.getState();
    prog.resetAllProgress();
    prog.markLessonComplete('m1-l1');
    expect(useProgressStore.getState().completedLessonIds).toContain('m1-l1');

    const lab = useLabStore.getState();
    lab.enterGuidedDemo();
    expect(useLabStore.getState().guidedDemoActive).toBe(true);
    lab.exitGuidedDemo();
    expect(useLabStore.getState().guidedDemoActive).toBe(false);
    expect(useProgressStore.getState().completedLessonIds).toContain('m1-l1');
  });
});
