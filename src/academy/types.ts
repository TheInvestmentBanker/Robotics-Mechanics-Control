import type { RobotId } from '../math/robots';

export type AppViewMode =
  | 'workbench'
  | 'factory'
  | 'plc'
  | 'network'
  | 'research'
  | 'academy'
  | 'experiments'
  | 'assessments'
  | 'progress'
  | 'about';

export type VisualizerKind =
  | 'transforms'
  | 'dh'
  | 'ik'
  | 'jacobian'
  | 'dynamics'
  | 'trajectory';

export type QuestionKind =
  | 'mcq'
  | 'multi-select'
  | 'numerical'
  | 'short-answer'
  | 'predict';

export interface KnowledgeCheck {
  prompt: string;
  options: string[];
  correctIndex: number;
  explanation: string;
}

export interface Lesson {
  id: string;
  moduleId: string;
  order: number;
  title: string;
  durationMin: number;
  objectives: string[];
  conceptExplanation: string;
  mathLatex: string;
  variables: Array<{ symbol: string; meaning: string; unit: string }>;
  derivationSteps: string[];
  engineeringInterpretation: string;
  commonMistakes: string[];
  practicalExample: string;
  visualizer: VisualizerKind;
  relatedExperimentId: string;
  knowledgeCheck: KnowledgeCheck;
}

export interface LearningModule {
  id: string;
  order: number;
  title: string;
  subtitle: string;
  lessons: Lesson[];
}

export interface ExperimentSpec {
  id: string;
  number: number;
  title: string;
  moduleId: string;
  objective: string;
  theory: string;
  robotId: RobotId;
  initialQ: number[];
  instructions: string[];
  expectedObservations: string[];
  reflectionQuestions: string[];
  completionCriteria: string;
  focusMode:
    | 'fk'
    | 'dh'
    | 'ik'
    | 'cartesian'
    | 'jacobian'
    | 'singularity'
    | 'workspace'
    | 'dynamics'
    | 'collision'
    | 'trajectory'
    | 'pid'
    | 'gravity-comp'
    | 'computed-torque'
    | 'multi-robot'
    | 'grasp'
    | 'calibration'
    | 'impedance'
    | 'sensors'
    | 'mobile-base'
    | 'mobile-lidar'
    | 'mobile-nav'
    | 'mobile-ekf'
    | 'mobile-manip'
    | 'vision-cam'
    | 'vision-cv'
    | 'vision-servo'
    | 'vision-bt'
    | 'vision-mission'
    | 'factory-designer'
    | 'factory-stations'
    | 'factory-sched'
    | 'factory-faults'
    | 'factory-oee'
    | 'factory-workflow'
    | 'plc-scan'
    | 'plc-io'
    | 'plc-ladder'
    | 'plc-timers'
    | 'plc-hmi'
    | 'plc-robot'
    | 'net-topology'
    | 'net-modbus'
    | 'net-opcua'
    | 'net-scada'
    | 'net-historian'
    | 'net-security'
    | 'res-daq'
    | 'res-signal'
    | 'res-sysid'
    | 'res-opt'
    | 'res-mc'
    | 'res-design';
}

export interface AssessmentQuestion {
  id: string;
  moduleId: string;
  kind: QuestionKind;
  prompt: string;
  mathLatex?: string;
  options?: string[];
  correctIndex?: number;
  correctIndices?: number[];
  numericAnswer?: number;
  tolerance?: number;
  unit?: string;
  keywords?: string[];
  modelAnswer?: string;
  explanation: string;
}

export interface AssessmentAttempt {
  id: string;
  moduleId: string;
  score: number;
  total: number;
  percentage: number;
  timestamp: string;
}

export interface ExperimentRecord {
  experimentId: string;
  observations: string;
  conclusion: string;
  completed: boolean;
  updatedAt: string;
}

export interface StudentProgressState {
  schemaVersion: number;
  completedLessonIds: string[];
  bookmarkedLessonIds: string[];
  lastAccessedLessonId: string;
  experimentRecords: Record<string, ExperimentRecord>;
  assessmentHistory: AssessmentAttempt[];
}

export interface ExperimentReportData {
  generatedAt: string;
  experimentId: string;
  experimentTitle: string;
  objective: string;
  robotId: RobotId;
  robotName: string;
  initialConditions: Record<string, unknown>;
  parametersUsed: Record<string, unknown>;
  numericalResults: Array<{ metric: string; value: string; unit: string }>;
  observations: string;
  conclusion: string;
  educationalDisclaimer: string;
}
