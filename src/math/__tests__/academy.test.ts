import { describe, expect, it } from 'vitest';
import {
  ASSESSMENT_QUESTIONS,
  buildExperimentReport,
  evaluateAssessmentAnswer,
  scoreAssessment,
  serializeReportCSV,
  serializeReportJSON,
  shuffleQuestions,
} from '../../academy/assessments';
import { ALL_LESSONS, LEARNING_MODULES } from '../../academy/curriculum';
import { EXPERIMENTS, getExperimentById } from '../../academy/experiments';
import {
  computeModuleProgress,
  CURRENT_PROGRESS_SCHEMA_VERSION,
  migrateProgressState,
  useProgressStore,
} from '../../academy/progressStore';

describe('Milestone 6, 8, 9, 10, 11, 12, 13, 14 & 16 Learning Academy, Assessments, Progress & Report Exports', () => {
  it('validates integrity of all 14 modules, 205 lessons, and 53 guided experiments', () => {
    expect(LEARNING_MODULES.length).toBe(14);
    expect(ALL_LESSONS.length).toBe(205);
    expect(EXPERIMENTS.length).toBe(53);
    expect(ASSESSMENT_QUESTIONS.length).toBeGreaterThanOrEqual(121);

    const seenIds = new Set<string>();
    for (const lesson of ALL_LESSONS) {
      expect(seenIds.has(lesson.id)).toBe(false);
      seenIds.add(lesson.id);
      expect(lesson.objectives.length).toBeGreaterThanOrEqual(1);
      expect(lesson.mathLatex.length).toBeGreaterThan(0);
      expect(lesson.knowledgeCheck.options.length).toBeGreaterThanOrEqual(2);
      expect(lesson.knowledgeCheck.correctIndex).toBeGreaterThanOrEqual(0);
      expect(lesson.knowledgeCheck.correctIndex).toBeLessThan(lesson.knowledgeCheck.options.length);
      expect(getExperimentById(lesson.relatedExperimentId)).toBeDefined();
    }
  });

  it('scores MCQ, multi-select, numerical tolerance, predict, and short-answer assessments accurately', () => {
    expect(ASSESSMENT_QUESTIONS.length).toBeGreaterThanOrEqual(24);

    // Numerical tolerance verification (q-m1-2: answer 0.5 +/- 0.001)
    const numQ = ASSESSMENT_QUESTIONS.find((q) => q.id === 'q-m1-2')!;
    expect(evaluateAssessmentAnswer(numQ, 0.5005).correct).toBe(true);
    expect(evaluateAssessmentAnswer(numQ, 0.52).correct).toBe(false);
    expect(evaluateAssessmentAnswer(numQ, 'not-a-number').correct).toBe(false);

    // Multi-select verification (q-m1-3: indices [1, 2, 3])
    const msQ = ASSESSMENT_QUESTIONS.find((q) => q.id === 'q-m1-3')!;
    expect(evaluateAssessmentAnswer(msQ, [3, 1, 2]).correct).toBe(true);
    expect(evaluateAssessmentAnswer(msQ, [1, 2]).correct).toBe(false);

    // Short-answer keyword verification (q-m1-4)
    const saQ = ASSESSMENT_QUESTIONS.find((q) => q.id === 'q-m1-4')!;
    expect(
      evaluateAssessmentAnswer(saQ, 'The bottom row must be [0,0,0,1] to avoid homogeneous scale distortion.').correct
    ).toBe(true);
    expect(evaluateAssessmentAnswer(saQ, 'idk').correct).toBe(false);

    // Full scoring summary & deterministic shuffle
    const shuffled = shuffleQuestions(ASSESSMENT_QUESTIONS, 42);
    expect(shuffled.length).toBe(ASSESSMENT_QUESTIONS.length);
    const summary = scoreAssessment([numQ, msQ], { 'q-m1-2': 0.5, 'q-m1-3': [1, 2, 3] });
    expect(summary.score).toBe(2);
    expect(summary.total).toBe(2);
    expect(summary.percentage).toBe(100);
  });

  it('computes module progress, migrates legacy schemas safely, and resets cleanly', () => {
    const store = useProgressStore.getState();
    store.resetAllProgress();

    store.markLessonComplete('m1-l1');
    store.markLessonComplete('m1-l2');
    store.toggleBookmarkLesson('m1-l2');
    store.saveExperimentNotes('exp-1', 'Yaw equals J1 + J2', 'Verified FK formula', true);

    const m1Ids = LEARNING_MODULES[0].lessons.map((l) => l.id);
    const prog = computeModuleProgress(m1Ids, useProgressStore.getState().completedLessonIds);
    expect(prog.completed).toBe(2);
    expect(prog.total).toBe(6);
    expect(prog.percentage).toBe(33);
    expect(useProgressStore.getState().bookmarkedLessonIds).toContain('m1-l2');

    // Schema migration from partial/unversioned payload
    const migrated = migrateProgressState({
      completedLessonIds: ['m1-l1', 123, 'm1-l1'],
      bookmarkedLessonIds: ['m2-l1'],
      experimentRecords: {
        'exp-1': { observations: 'Obs, with comma', conclusion: 'Done', completed: true },
      },
    });
    expect(migrated.schemaVersion).toBe(CURRENT_PROGRESS_SCHEMA_VERSION);
    expect(migrated.completedLessonIds).toEqual(['m1-l1']);
    expect(migrated.bookmarkedLessonIds).toEqual(['m2-l1']);
    expect(migrated.experimentRecords['exp-1'].completed).toBe(true);

    // Reset clears everything cleanly
    store.resetAllProgress();
    const afterReset = useProgressStore.getState();
    expect(afterReset.completedLessonIds).toEqual([]);
    expect(afterReset.bookmarkedLessonIds).toEqual([]);
    expect(Object.keys(afterReset.experimentRecords).length).toBe(0);
    expect(afterReset.assessmentHistory).toEqual([]);
  });

  it('serializes experiment reports accurately in JSON and CSV formats', () => {
    const exp = EXPERIMENTS[0];
    const report = buildExperimentReport({
      experiment: exp,
      robotId: 'planar-2r',
      initialConditions: { q: [0.5, 0.8] },
      parametersUsed: { dof: 2, gravity: [0, 0, -9.80665] },
      numericalResults: [{ metric: 'EE Position', value: '0.4696, 0.6089, 0.0000', unit: 'm' }],
      observations: 'Observed planar Z = 0, and smooth motion',
      conclusion: 'Matches analytical 2R trigonometry.',
    });

    const jsonStr = serializeReportJSON(report);
    const parsed = JSON.parse(jsonStr);
    expect(parsed.experimentId).toBe('exp-1');
    expect(parsed.robotName).toContain('Planar 2R');

    const csvStr = serializeReportCSV(report);
    expect(csvStr).toContain('Section,Metric,Value,Unit');
    expect(csvStr).toContain('"0.4696, 0.6089, 0.0000"');
    expect(csvStr).toContain('"Observed planar Z = 0, and smooth motion"');
    expect(csvStr).toContain('Educational Disclaimer');
  });
});
