import { MODULES_1_TO_3 } from './curriculumPart1';
import { MODULES_4_TO_6 } from './curriculumPart2';
import { MODULE_7_ADVANCED } from './curriculumPart3';
import type { LearningModule, Lesson } from './types';

export const LEARNING_MODULES: LearningModule[] = [
  ...MODULES_1_TO_3,
  ...MODULES_4_TO_6,
  MODULE_7_ADVANCED,
];

export const ALL_LESSONS: Lesson[] = LEARNING_MODULES.flatMap((m) => m.lessons);

export function getLessonById(id: string): Lesson | undefined {
  return ALL_LESSONS.find((l) => l.id === id);
}

export function getModuleById(id: string): LearningModule | undefined {
  return LEARNING_MODULES.find((m) => m.id === id);
}
