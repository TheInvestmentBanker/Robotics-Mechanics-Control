import { MODULES_1_TO_3 } from './curriculumPart1';
import { MODULES_4_TO_6 } from './curriculumPart2';
import { MODULE_7_ADVANCED } from './curriculumPart3';
import { MODULE_8_COLLAB_AUTONOMY } from './curriculumPart4';
import { MODULE_9_MOBILE_AUTONOMY } from './curriculumPart5';
import { MODULE_10_VISION_AUTOMATION } from './curriculumPart6';
import type { LearningModule, Lesson } from './types';

export const LEARNING_MODULES: LearningModule[] = [
  ...MODULES_1_TO_3,
  ...MODULES_4_TO_6,
  MODULE_7_ADVANCED,
  MODULE_8_COLLAB_AUTONOMY,
  MODULE_9_MOBILE_AUTONOMY,
  MODULE_10_VISION_AUTOMATION,
];

export const ALL_LESSONS: Lesson[] = LEARNING_MODULES.flatMap((m) => m.lessons);

export function getLessonById(id: string): Lesson | undefined {
  return ALL_LESSONS.find((l) => l.id === id);
}

export function getModuleById(id: string): LearningModule | undefined {
  return LEARNING_MODULES.find((m) => m.id === id);
}
