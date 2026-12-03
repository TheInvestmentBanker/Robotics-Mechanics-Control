import { create } from 'zustand';
import type { AssessmentAttempt, ExperimentRecord, StudentProgressState } from './types';

export const PROGRESS_STORAGE_KEY = 'robotics-lab-academy-progress-v1';
export const CURRENT_PROGRESS_SCHEMA_VERSION = 1;

export function createInitialProgressState(): StudentProgressState {
  return {
    schemaVersion: CURRENT_PROGRESS_SCHEMA_VERSION,
    completedLessonIds: [],
    bookmarkedLessonIds: [],
    lastAccessedLessonId: 'm1-l1',
    experimentRecords: {},
    assessmentHistory: [],
  };
}

/**
 * Safely migrates persisted student progress across schema versions without
 * losing completed lessons, bookmarks, or experiment notes.
 */
export function migrateProgressState(raw: unknown): StudentProgressState {
  const base = createInitialProgressState();
  if (!raw || typeof raw !== 'object') return base;
  const obj = raw as Record<string, unknown>;

  const completedLessonIds = Array.isArray(obj.completedLessonIds)
    ? obj.completedLessonIds.filter((x): x is string => typeof x === 'string')
    : [];
  const bookmarkedLessonIds = Array.isArray(obj.bookmarkedLessonIds)
    ? obj.bookmarkedLessonIds.filter((x): x is string => typeof x === 'string')
    : [];
  const lastAccessedLessonId =
    typeof obj.lastAccessedLessonId === 'string' && obj.lastAccessedLessonId.length > 0
      ? obj.lastAccessedLessonId
      : base.lastAccessedLessonId;

  const experimentRecords: Record<string, ExperimentRecord> = {};
  if (obj.experimentRecords && typeof obj.experimentRecords === 'object') {
    for (const [k, v] of Object.entries(obj.experimentRecords as Record<string, unknown>)) {
      if (v && typeof v === 'object') {
        const rec = v as Record<string, unknown>;
        experimentRecords[k] = {
          experimentId: k,
          observations: typeof rec.observations === 'string' ? rec.observations : '',
          conclusion: typeof rec.conclusion === 'string' ? rec.conclusion : '',
          completed: Boolean(rec.completed),
          updatedAt: typeof rec.updatedAt === 'string' ? rec.updatedAt : new Date().toISOString(),
        };
      }
    }
  }

  const assessmentHistory: AssessmentAttempt[] = Array.isArray(obj.assessmentHistory)
    ? obj.assessmentHistory
        .filter((a): a is Record<string, unknown> => Boolean(a && typeof a === 'object'))
        .map((a, idx) => ({
          id: typeof a.id === 'string' ? a.id : `attempt-${idx}`,
          moduleId: typeof a.moduleId === 'string' ? a.moduleId : 'all',
          score: typeof a.score === 'number' && Number.isFinite(a.score) ? a.score : 0,
          total: typeof a.total === 'number' && Number.isFinite(a.total) ? a.total : 1,
          percentage:
            typeof a.percentage === 'number' && Number.isFinite(a.percentage) ? a.percentage : 0,
          timestamp: typeof a.timestamp === 'string' ? a.timestamp : new Date().toISOString(),
        }))
    : [];

  return {
    schemaVersion: CURRENT_PROGRESS_SCHEMA_VERSION,
    completedLessonIds: Array.from(new Set(completedLessonIds)),
    bookmarkedLessonIds: Array.from(new Set(bookmarkedLessonIds)),
    lastAccessedLessonId,
    experimentRecords,
    assessmentHistory: assessmentHistory.slice(0, 50),
  };
}

function loadFromStorage(): StudentProgressState {
  try {
    if (typeof window === 'undefined' || !window.localStorage) {
      return createInitialProgressState();
    }
    const raw = window.localStorage.getItem(PROGRESS_STORAGE_KEY);
    if (!raw) return createInitialProgressState();
    return migrateProgressState(JSON.parse(raw));
  } catch {
    return createInitialProgressState();
  }
}

function saveToStorage(state: StudentProgressState): void {
  try {
    if (typeof window !== 'undefined' && window.localStorage) {
      window.localStorage.setItem(PROGRESS_STORAGE_KEY, JSON.stringify(state));
    }
  } catch {
    // Ignore storage quota errors in restricted contexts
  }
}

export interface ProgressStore extends StudentProgressState {
  setLastAccessedLesson: (lessonId: string) => void;
  toggleLessonComplete: (lessonId: string) => void;
  markLessonComplete: (lessonId: string) => void;
  toggleBookmarkLesson: (lessonId: string) => void;
  saveExperimentNotes: (
    experimentId: string,
    observations: string,
    conclusion: string,
    completed?: boolean
  ) => void;
  recordAssessmentAttempt: (attempt: AssessmentAttempt) => void;
  resetAllProgress: () => void;
}

function snapshot(s: ProgressStore): StudentProgressState {
  return {
    schemaVersion: s.schemaVersion,
    completedLessonIds: s.completedLessonIds,
    bookmarkedLessonIds: s.bookmarkedLessonIds,
    lastAccessedLessonId: s.lastAccessedLessonId,
    experimentRecords: s.experimentRecords,
    assessmentHistory: s.assessmentHistory,
  };
}

export const useProgressStore = create<ProgressStore>((set, get) => ({
  ...loadFromStorage(),

  setLastAccessedLesson: (lessonId) => {
    set({ lastAccessedLessonId: lessonId });
    saveToStorage(snapshot(get()));
  },

  toggleLessonComplete: (lessonId) => {
    set((s) => {
      const exists = s.completedLessonIds.includes(lessonId);
      const next = exists
        ? s.completedLessonIds.filter((id) => id !== lessonId)
        : [...s.completedLessonIds, lessonId];
      return { completedLessonIds: next };
    });
    saveToStorage(snapshot(get()));
  },

  markLessonComplete: (lessonId) => {
    set((s) => {
      if (s.completedLessonIds.includes(lessonId)) return s;
      return { completedLessonIds: [...s.completedLessonIds, lessonId] };
    });
    saveToStorage(snapshot(get()));
  },

  toggleBookmarkLesson: (lessonId) => {
    set((s) => {
      const exists = s.bookmarkedLessonIds.includes(lessonId);
      const next = exists
        ? s.bookmarkedLessonIds.filter((id) => id !== lessonId)
        : [...s.bookmarkedLessonIds, lessonId];
      return { bookmarkedLessonIds: next };
    });
    saveToStorage(snapshot(get()));
  },

  saveExperimentNotes: (experimentId, observations, conclusion, completed) => {
    set((s) => {
      const prev = s.experimentRecords[experimentId];
      return {
        experimentRecords: {
          ...s.experimentRecords,
          [experimentId]: {
            experimentId,
            observations,
            conclusion,
            completed: completed !== undefined ? completed : Boolean(prev?.completed),
            updatedAt: new Date().toISOString(),
          },
        },
      };
    });
    saveToStorage(snapshot(get()));
  },

  recordAssessmentAttempt: (attempt) => {
    set((s) => ({
      assessmentHistory: [attempt, ...s.assessmentHistory].slice(0, 50),
    }));
    saveToStorage(snapshot(get()));
  },

  resetAllProgress: () => {
    const fresh = createInitialProgressState();
    set(fresh);
    saveToStorage(fresh);
  },
}));

export function computeModuleProgress(
  moduleLessonIds: string[],
  completedLessonIds: string[]
): { completed: number; total: number; percentage: number } {
  const total = moduleLessonIds.length;
  if (total === 0) return { completed: 0, total: 0, percentage: 0 };
  const completed = moduleLessonIds.filter((id) => completedLessonIds.includes(id)).length;
  return {
    completed,
    total,
    percentage: Math.round((completed / total) * 100),
  };
}
