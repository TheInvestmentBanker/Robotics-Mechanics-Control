import { useMemo, useState } from 'react';
import {
  Award,
  Bookmark,
  BookmarkCheck,
  CheckCircle2,
  Download,
  ExternalLink,
  FileSpreadsheet,
  FlaskConical,
  Play,
  Printer,
  RotateCcw,
  Shuffle,
  Trash2,
} from 'lucide-react';
import {
  ASSESSMENT_QUESTIONS,
  buildExperimentReport,
  evaluateAssessmentAnswer,
  scoreAssessment,
  serializeReportCSV,
  serializeReportJSON,
  shuffleQuestions,
  type UserAnswerValue,
} from '../academy/assessments';
import { ALL_LESSONS, getLessonById, LEARNING_MODULES } from '../academy/curriculum';
import { EXPERIMENTS, getExperimentById } from '../academy/experiments';
import { computeModuleProgress, useProgressStore } from '../academy/progressStore';
import type { AppViewMode, ExperimentSpec } from '../academy/types';
import { computeForwardKinematics } from '../math/dh';
import { evaluateManipulatorDynamics } from '../math/dynamics';
import { analyzeJacobian, sampleWorkspaceMetrics, solveAllInverseKinematics } from '../math/kinematics';
import { cleanZero, RAD2DEG } from '../math/matrix';
import { ROBOT_PRESETS } from '../math/robots';
import { useLabStore, type InspectorTab } from '../store/useLabStore';
import { EquationBlock, MathRichText, MathTex } from './MathTex';
import { LessonVisualizer } from './VisualExplainers';

function triggerDownload(filename: string, content: string, mime: string) {
  const blob = new Blob([content], { type: mime });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  URL.revokeObjectURL(url);
}

// ============================================================================
// 1. LEARNING ACADEMY VIEW (6 Modules, 48 Lessons + Inline Visualizers)
// ============================================================================

export function AcademyView({
  onSwitchMode,
  onSelectExperiment,
}: {
  onSwitchMode: (mode: AppViewMode) => void;
  onSelectExperiment: (expId: string) => void;
}) {
  const lastAccessedLessonId = useProgressStore((s) => s.lastAccessedLessonId);
  const completedLessonIds = useProgressStore((s) => s.completedLessonIds);
  const bookmarkedLessonIds = useProgressStore((s) => s.bookmarkedLessonIds);
  const setLastAccessedLesson = useProgressStore((s) => s.setLastAccessedLesson);
  const toggleLessonComplete = useProgressStore((s) => s.toggleLessonComplete);
  const markLessonComplete = useProgressStore((s) => s.markLessonComplete);
  const toggleBookmarkLesson = useProgressStore((s) => s.toggleBookmarkLesson);

  const activeLesson = getLessonById(lastAccessedLessonId) ?? ALL_LESSONS[0];
  const [selectedModuleId, setSelectedModuleId] = useState(activeLesson.moduleId);
  const [kcSelection, setKcSelection] = useState<number | null>(null);

  const activeModule =
    LEARNING_MODULES.find((m) => m.id === selectedModuleId) ?? LEARNING_MODULES[0];

  const selectLesson = (lessonId: string) => {
    const l = getLessonById(lessonId);
    if (l) {
      setSelectedModuleId(l.moduleId);
      setLastAccessedLesson(l.id);
      setKcSelection(null);
    }
  };

  const isCompleted = completedLessonIds.includes(activeLesson.id);
  const isBookmarked = bookmarkedLessonIds.includes(activeLesson.id);
  const kc = activeLesson.knowledgeCheck;

  return (
    <div className="flex-1 min-h-0 flex flex-col lg:flex-row bg-[#080B11] overflow-hidden">
      {/* Left Module & Lesson Sidebar */}
      <aside className="w-full lg:w-[300px] xl:w-[320px] shrink-0 bg-[#0D111A] border-b lg:border-b-0 lg:border-r border-slate-800/90 flex flex-col max-h-[38vh] lg:max-h-none overflow-hidden">
        <div className="p-3 border-b border-slate-800/90 bg-[#0A0E16]">
          <div className="text-xs font-semibold text-slate-200 mb-2">
            Course Modules ({completedLessonIds.length}/{ALL_LESSONS.length} lessons)
          </div>
          <div className="grid grid-cols-2 gap-1">
            {LEARNING_MODULES.map((mod) => {
              const prog = computeModuleProgress(
                mod.lessons.map((l) => l.id),
                completedLessonIds
              );
              const active = mod.id === activeModule.id;
              return (
                <button
                  key={mod.id}
                  type="button"
                  onClick={() => {
                    setSelectedModuleId(mod.id);
                    if (mod.lessons[0]) selectLesson(mod.lessons[0].id);
                  }}
                  className={`p-1.5 text-left rounded border transition-colors cursor-pointer ${
                    active
                      ? 'bg-[#152233] border-cyan-500/50 text-cyan-200'
                      : 'bg-[#080B11] border-slate-800 text-slate-400 hover:text-slate-200'
                  }`}
                >
                  <div className="text-[10px] font-mono">
                    M{mod.order} · {prog.completed}/{prog.total}
                  </div>
                  <div className="text-[11px] font-medium truncate">{mod.title}</div>
                </button>
              );
            })}
          </div>
        </div>

        <div className="flex-1 overflow-y-auto p-2.5 space-y-1">
          <div className="px-1.5 py-1 text-[10px] font-mono uppercase tracking-wider text-slate-500">
            Module {activeModule.order}: {activeModule.title}
          </div>
          {activeModule.lessons.map((lesson) => {
            const active = lesson.id === activeLesson.id;
            const done = completedLessonIds.includes(lesson.id);
            const bm = bookmarkedLessonIds.includes(lesson.id);
            return (
              <button
                key={lesson.id}
                type="button"
                onClick={() => selectLesson(lesson.id)}
                className={`w-full flex items-center justify-between gap-2 px-2.5 py-2 rounded-md border text-left text-xs transition-colors cursor-pointer ${
                  active
                    ? 'bg-[#132030] border-cyan-500/55 text-slate-100'
                    : 'bg-[#090D15] border-slate-800/80 text-slate-300 hover:border-slate-700'
                }`}
              >
                <div className="min-w-0 flex items-center gap-2">
                  <span className="font-mono text-[10px] text-slate-500 shrink-0">
                    {activeModule.order}.{lesson.order}
                  </span>
                  <span className="truncate"><MathRichText text={lesson.title} /></span>
                </div>
                <div className="flex items-center gap-1 shrink-0">
                  {bm && <Bookmark className="w-3 h-3 text-amber-400" />}
                  {done && <CheckCircle2 className="w-3.5 h-3.5 text-emerald-400" />}
                </div>
              </button>
            );
          })}
        </div>
      </aside>

      {/* Main Lesson Content Area */}
      <main className="flex-1 min-w-0 overflow-y-auto px-5 py-5 lg:px-8 lg:py-6">
        <div className="max-w-4xl mx-auto space-y-5">
          {/* Lesson Header */}
          <div className="flex flex-wrap items-start justify-between gap-3 pb-4 border-b border-slate-800">
            <div>
              <div className="text-[11px] font-mono text-cyan-400">
                Module {activeModule.order}: {activeModule.title} · Lesson {activeLesson.order} · ~{activeLesson.durationMin} min
              </div>
              <h1 className="text-xl font-display font-semibold text-slate-100 mt-1">
                <MathRichText text={activeLesson.title} />
              </h1>
            </div>
            <div className="flex items-center gap-2">
              <button
                type="button"
                onClick={() => toggleBookmarkLesson(activeLesson.id)}
                className={`flex items-center gap-1.5 px-2.5 py-1.5 text-xs rounded border cursor-pointer ${
                  isBookmarked
                    ? 'bg-amber-500/15 text-amber-200 border-amber-500/45'
                    : 'bg-[#111622] text-slate-300 border-slate-700 hover:text-slate-100'
                }`}
              >
                {isBookmarked ? <BookmarkCheck className="w-3.5 h-3.5" /> : <Bookmark className="w-3.5 h-3.5" />}
                <span>{isBookmarked ? 'Bookmarked' : 'Bookmark'}</span>
              </button>
              <button
                type="button"
                onClick={() => toggleLessonComplete(activeLesson.id)}
                className={`flex items-center gap-1.5 px-3 py-1.5 text-xs font-medium rounded border cursor-pointer ${
                  isCompleted
                    ? 'bg-emerald-500/20 text-emerald-200 border-emerald-500/50'
                    : 'bg-cyan-400 text-slate-950 border-cyan-400 hover:bg-cyan-300'
                }`}
              >
                <CheckCircle2 className="w-3.5 h-3.5" />
                <span>{isCompleted ? 'Completed' : 'Mark Complete'}</span>
              </button>
            </div>
          </div>

          {/* Learning Objectives */}
          <section className="p-3.5 rounded-lg bg-[#0D111A] border border-slate-800 space-y-1.5">
            <h2 className="text-xs font-semibold uppercase tracking-wider text-cyan-300">
              Learning Objectives
            </h2>
            <ul className="list-disc list-inside text-xs text-slate-300 space-y-1">
              {activeLesson.objectives.map((obj, idx) => (
                <li key={idx}><MathRichText text={obj} /></li>
              ))}
            </ul>
          </section>

          {/* Concept & Mathematical Formulation */}
          <section className="space-y-3">
            <h2 className="text-sm font-semibold text-slate-100">Concept &amp; Formulation</h2>
            <p className="text-sm text-slate-300 leading-relaxed">
              <MathRichText text={activeLesson.conceptExplanation} />
            </p>
            <EquationBlock
              variant="governing"
              title="Governing Mathematical Formulation"
              math={activeLesson.mathLatex}
            />

            {activeLesson.variables.length > 0 && (
              <div className="rounded-lg border border-slate-800 overflow-hidden">
                <table className="w-full text-left text-xs border-collapse">
                  <thead>
                    <tr className="bg-[#0D111A] border-b border-slate-800 text-slate-400">
                      <th className="py-2 px-3 font-medium">Symbol</th>
                      <th className="py-2 px-3 font-medium">Engineering Meaning</th>
                      <th className="py-2 px-3 font-medium">SI Unit</th>
                    </tr>
                  </thead>
                  <tbody className="divide-y divide-slate-800/70 bg-[#080B11]">
                    {activeLesson.variables.map((v, i) => (
                      <tr key={i}>
                        <td className="py-2 px-3 font-mono text-cyan-300">
                          <MathTex math={v.symbol} />
                        </td>
                        <td className="py-2 px-3 text-slate-300">{v.meaning}</td>
                        <td className="py-2 px-3 font-mono text-amber-200">{v.unit}</td>
                      </tr>
                    ))}
                  </tbody>
                </table>
              </div>
            )}
          </section>

          {/* Interactive Mathematical Visualizer */}
          <LessonVisualizer
            kind={activeLesson.visualizer}
            onOpenWorkbench={() => onSwitchMode('workbench')}
          />

          {/* Step-by-Step Derivation & Engineering Context */}
          <div className="grid grid-cols-1 md:grid-cols-2 gap-4">
            <section className="p-3.5 rounded-lg bg-[#0D111A] border border-slate-800 space-y-2">
              <h3 className="text-xs font-semibold text-slate-100">Step-by-Step Derivation</h3>
              <ol className="list-decimal list-inside text-xs text-slate-300 space-y-1.5 leading-relaxed">
                {activeLesson.derivationSteps.map((s, i) => (
                  <li key={i}><MathRichText text={s} /></li>
                ))}
              </ol>
            </section>
            <section className="p-3.5 rounded-lg bg-[#0D111A] border border-slate-800 space-y-2">
              <h3 className="text-xs font-semibold text-amber-300">Engineering &amp; Common Mistakes</h3>
              <p className="text-xs text-slate-300 leading-relaxed">
                <MathRichText text={activeLesson.engineeringInterpretation} />
              </p>
              <ul className="list-disc list-inside text-xs text-rose-200/90 space-y-1">
                {activeLesson.commonMistakes.map((m, i) => (
                  <li key={i}><MathRichText text={m} /></li>
                ))}
              </ul>
              <p className="text-xs text-cyan-200/90 pt-1 border-t border-slate-800">
                <strong>Practical Example:</strong> <MathRichText text={activeLesson.practicalExample} />
              </p>
            </section>
          </div>

          {/* Short Knowledge Check + Experiment Launch */}
          <section className="p-4 rounded-lg bg-[#0D111A] border border-slate-800 space-y-3">
            <div className="flex flex-wrap items-center justify-between gap-2">
              <h3 className="text-xs font-semibold uppercase tracking-wider text-cyan-300">
                Lesson Knowledge Check
              </h3>
              <button
                type="button"
                onClick={() => {
                  onSelectExperiment(activeLesson.relatedExperimentId);
                  onSwitchMode('experiments');
                }}
                className="flex items-center gap-1.5 px-2.5 py-1 text-xs text-amber-200 bg-[#251B0D] hover:bg-[#332410] border border-amber-500/40 rounded cursor-pointer"
              >
                <FlaskConical className="w-3.5 h-3.5" />
                <span>Launch Related Experiment</span>
              </button>
            </div>

            <p className="text-sm text-slate-100"><MathRichText text={kc.prompt} /></p>
            <div className="grid grid-cols-1 sm:grid-cols-2 gap-2">
              {kc.options.map((opt, idx) => {
                const picked = kcSelection === idx;
                const correct = idx === kc.correctIndex;
                return (
                  <button
                    key={idx}
                    type="button"
                    onClick={() => {
                      setKcSelection(idx);
                      if (idx === kc.correctIndex) {
                        markLessonComplete(activeLesson.id);
                      }
                    }}
                    className={`p-2.5 text-left text-xs rounded border transition-colors cursor-pointer ${
                      kcSelection === null
                        ? 'bg-[#080B11] border-slate-800 text-slate-200 hover:border-cyan-500/50'
                        : picked && correct
                        ? 'bg-emerald-500/20 border-emerald-500 text-emerald-100'
                        : picked && !correct
                        ? 'bg-rose-500/20 border-rose-500 text-rose-100'
                        : correct
                        ? 'bg-emerald-500/10 border-emerald-500/45 text-emerald-200'
                        : 'bg-[#080B11] border-slate-800 text-slate-500'
                    }`}
                  >
                    <MathRichText text={opt} />
                  </button>
                );
              })}
            </div>
            {kcSelection !== null && (
              <div
                className={`p-2.5 rounded border text-xs ${
                  kcSelection === kc.correctIndex
                    ? 'bg-[#0B1E1A] border-emerald-500/40 text-emerald-200'
                    : 'bg-[#1D1014] border-rose-500/40 text-rose-200'
                }`}
              >
                {kcSelection === kc.correctIndex ? 'Correct! ' : 'Not quite. '}
                <MathRichText text={kc.explanation} />
              </div>
            )}
          </section>
        </div>
      </main>
    </div>
  );
}

// ============================================================================
// 2. GUIDED VIRTUAL EXPERIMENTS VIEW (10 Real-Engine Labs + CSV/JSON/Print)
// ============================================================================

export function ExperimentsView({
  selectedExperimentId,
  onSelectExperiment,
  onOpenWorkbenchTab,
}: {
  selectedExperimentId: string;
  onSelectExperiment: (id: string) => void;
  onOpenWorkbenchTab: (tab: InspectorTab) => void;
}) {
  const experiment: ExperimentSpec =
    getExperimentById(selectedExperimentId) ?? EXPERIMENTS[0];

  const robotId = useLabStore((s) => s.robotId);
  const dhRows = useLabStore((s) => s.dhRows);
  const q = useLabStore((s) => s.q);
  const qDot = useLabStore((s) => s.qDot);
  const linkInertialParams = useLabStore((s) => s.linkInertialParams);
  const gravityVec = useLabStore((s) => s.gravityVec);
  const workspaceDensity = useLabStore((s) => s.workspaceDensity);
  const ctrlSimResult = useLabStore((s) => s.ctrlSimResult);
  const trajResult = useLabStore((s) => s.trajResult);
  const selectRobot = useLabStore((s) => s.selectRobot);

  const experimentRecords = useProgressStore((s) => s.experimentRecords);
  const saveExperimentNotes = useProgressStore((s) => s.saveExperimentNotes);

  const rec = experimentRecords[experiment.id];
  const [observations, setObservations] = useState(rec?.observations ?? '');
  const [conclusion, setConclusion] = useState(rec?.conclusion ?? '');

  const selectExp = (exp: ExperimentSpec) => {
    onSelectExperiment(exp.id);
    const nextRec = experimentRecords[exp.id];
    setObservations(nextRec?.observations ?? '');
    setConclusion(nextRec?.conclusion ?? '');
  };

  // Real-time calculated outputs from the actual active math state
  const liveResults = useMemo(() => {
    const fk = computeForwardKinematics(dhRows, q);
    const jac = analyzeJacobian(dhRows, q, robotId);
    const dyn = evaluateManipulatorDynamics(
      dhRows,
      q,
      dhRows.map(() => 0),
      dhRows.map(() => 0),
      linkInertialParams,
      gravityVec,
      false
    );
    const rows: Array<{ metric: string; value: string; unit: string }> = [
      { metric: 'EE Position (X, Y, Z)', value: fk.position.map((v) => cleanZero(v, 1e-8).toFixed(4)).join(', '), unit: 'm' },
      { metric: 'EE RPY (R, P, Y)', value: `${(fk.rpy.roll * RAD2DEG).toFixed(1)}, ${(fk.rpy.pitch * RAD2DEG).toFixed(1)}, ${(fk.rpy.yaw * RAD2DEG).toFixed(1)}`, unit: 'deg' },
      { metric: 'Jacobian Status / Rank', value: `${jac.status} (${jac.rank}/${jac.maxRank})`, unit: '' },
      { metric: 'Manipulability / Cond κ', value: `${jac.manipulability.toFixed(4)} / ${Number.isFinite(jac.conditionNumber) ? jac.conditionNumber.toFixed(2) : 'Inf'}`, unit: '' },
      { metric: 'Static Gravity G(q)', value: dyn.gravityVec.map((v) => v.toFixed(3)).join(', '), unit: 'N·m / N' },
    ];

    if (experiment.focusMode === 'ik') {
      const ik = solveAllInverseKinematics(robotId, dhRows, { position: fk.position }, q);
      rows.push({ metric: 'IK Valid Branches', value: `${ik.validCount} / ${ik.solutions.length}`, unit: '' });
    }
    if (experiment.focusMode === 'workspace') {
      const ws = sampleWorkspaceMetrics(dhRows, workspaceDensity);
      rows.push({ metric: 'Workspace Radial [r_min, r_max]', value: `[${ws.minRadius.toFixed(3)}, ${ws.maxRadius.toFixed(3)}]`, unit: 'm' });
    }
    if (trajResult) {
      rows.push({ metric: `Trajectory (${trajResult.method})`, value: `${trajResult.duration.toFixed(2)}`, unit: 's' });
    }
    if (ctrlSimResult && ctrlSimResult.jointMetrics[0]) {
      const m0 = ctrlSimResult.jointMetrics[0];
      rows.push({ metric: 'J1 Control RMS Error', value: `${(m0.rmsError * (m0.jointType === 'R' ? RAD2DEG : 1)).toFixed(3)}`, unit: m0.jointType === 'R' ? 'deg' : 'm' });
      rows.push({ metric: 'J1 Saturation Time', value: `${m0.saturationDurationS.toFixed(2)}`, unit: 's' });
    }
    return rows;
  }, [dhRows, q, robotId, linkInertialParams, gravityVec, experiment.focusMode, workspaceDensity, trajResult, ctrlSimResult]);

  const targetWorkbenchTab: InspectorTab =
    experiment.focusMode === 'ik'
      ? 'ik'
      : experiment.focusMode === 'cartesian'
      ? 'cartesian'
      : experiment.focusMode === 'jacobian' || experiment.focusMode === 'singularity'
      ? 'jacobian'
      : experiment.focusMode === 'workspace'
      ? 'workspace'
      : experiment.focusMode === 'dynamics'
      ? 'dynamics'
      : experiment.focusMode === 'collision'
      ? 'collision'
      : experiment.focusMode === 'trajectory'
      ? 'trajectory'
      : experiment.focusMode === 'pid' ||
        experiment.focusMode === 'gravity-comp' ||
        experiment.focusMode === 'computed-torque'
      ? 'control'
      : experiment.focusMode === 'multi-robot'
      ? 'multi-robot'
      : experiment.focusMode === 'grasp'
      ? 'grasp'
      : experiment.focusMode === 'calibration'
      ? 'calibration'
      : experiment.focusMode === 'impedance'
      ? 'impedance'
      : experiment.focusMode === 'sensors'
      ? 'sensors'
      : experiment.focusMode === 'mobile-base'
      ? 'mobile-base'
      : experiment.focusMode === 'mobile-lidar'
      ? 'mobile-lidar'
      : experiment.focusMode === 'mobile-nav'
      ? 'mobile-nav'
      : experiment.focusMode === 'mobile-ekf'
      ? 'mobile-ekf'
      : experiment.focusMode === 'mobile-manip'
      ? 'mobile-manip'
      : experiment.focusMode === 'vision-cam'
      ? 'vision-cam'
      : experiment.focusMode === 'vision-cv'
      ? 'vision-cv'
      : experiment.focusMode === 'vision-servo'
      ? 'vision-servo'
      : experiment.focusMode === 'vision-bt'
      ? 'vision-bt'
      : experiment.focusMode === 'vision-mission'
      ? 'vision-mission'
      : 'inspector';

  const makeReport = () =>
    buildExperimentReport({
      experiment,
      robotId,
      initialConditions: {
        presetRobot: ROBOT_PRESETS[experiment.robotId].name,
        q,
        qDot,
      },
      parametersUsed: {
        dof: dhRows.length,
        gravity: gravityVec,
        workspaceDensity,
      },
      numericalResults: liveResults,
      observations,
      conclusion,
    });

  return (
    <div className="flex-1 min-h-0 flex flex-col lg:flex-row bg-[#080B11] overflow-hidden">
      {/* Left Experiment Selector */}
      <aside className="w-full lg:w-[290px] shrink-0 bg-[#0D111A] border-b lg:border-b-0 lg:border-r border-slate-800/90 overflow-y-auto p-2.5 space-y-1.5 max-h-[34vh] lg:max-h-none no-print">
        <div className="px-1.5 py-1 text-xs font-semibold text-slate-200">
          Guided Virtual Experiments ({EXPERIMENTS.length})
        </div>
        {EXPERIMENTS.map((exp) => {
          const active = exp.id === experiment.id;
          const done = Boolean(experimentRecords[exp.id]?.completed);
          return (
            <button
              key={exp.id}
              type="button"
              onClick={() => selectExp(exp)}
              className={`w-full flex items-center justify-between gap-2 px-2.5 py-2 rounded-md border text-left text-xs cursor-pointer ${
                active
                  ? 'bg-[#152233] border-cyan-500/55 text-slate-100'
                  : 'bg-[#090D15] border-slate-800/80 text-slate-300 hover:border-slate-700'
              }`}
            >
              <div className="min-w-0">
                <div className="text-[10px] font-mono text-cyan-400">
                  EXP {exp.number} · {ROBOT_PRESETS[exp.robotId].shortName}
                </div>
                <div className="truncate font-medium">{exp.title}</div>
              </div>
              {done && <CheckCircle2 className="w-3.5 h-3.5 text-emerald-400 shrink-0" />}
            </button>
          );
        })}
      </aside>

      {/* Main Experiment Lab Sheet */}
      <main className="flex-1 min-w-0 overflow-y-auto px-5 py-5 lg:px-8 print-area">
        <div className="max-w-4xl mx-auto space-y-4">
          <div className="flex flex-wrap items-start justify-between gap-3 pb-3 border-b border-slate-800">
            <div>
              <div className="text-[11px] font-mono text-cyan-400">
                Experiment {experiment.number} · Target Robot: {ROBOT_PRESETS[experiment.robotId].name}
              </div>
              <h1 className="text-xl font-display font-semibold text-slate-100 mt-1">
                {experiment.title}
              </h1>
            </div>
            <div className="flex flex-wrap items-center gap-2 no-print">
              <button
                type="button"
                onClick={() => {
                  selectRobot(experiment.robotId, experiment.initialQ);
                  onOpenWorkbenchTab(targetWorkbenchTab);
                }}
                className="flex items-center gap-1.5 px-3 py-1.5 text-xs font-semibold text-slate-950 bg-cyan-400 hover:bg-cyan-300 rounded cursor-pointer"
              >
                <Play className="w-3.5 h-3.5" />
                <span>Initialize &amp; Open in 3D Workbench</span>
              </button>
            </div>
          </div>

          <div className="grid grid-cols-1 md:grid-cols-2 gap-3">
            <div className="p-3.5 rounded-lg bg-[#0D111A] border border-slate-800 space-y-2">
              <h2 className="text-xs font-semibold text-cyan-300">Objective &amp; Theory</h2>
              <p className="text-xs text-slate-200 leading-relaxed">
                <MathRichText text={experiment.objective} />
              </p>
              <p className="text-xs text-slate-300 leading-relaxed">
                <MathRichText text={experiment.theory} />
              </p>
            </div>
            <div className="p-3.5 rounded-lg bg-[#0D111A] border border-slate-800 space-y-1.5">
              <h2 className="text-xs font-semibold text-amber-300">Procedure</h2>
              <ol className="list-decimal list-inside text-xs text-slate-300 space-y-1.5 leading-relaxed">
                {experiment.instructions.map((step, i) => (
                  <li key={i}><MathRichText text={step} /></li>
                ))}
              </ol>
            </div>
          </div>

          {/* Live Numerical Capture from Active Simulator */}
          <div className="p-3.5 rounded-lg bg-[#0D111A] border border-slate-800 space-y-2">
            <div className="flex items-center justify-between">
              <h2 className="text-xs font-semibold text-slate-100">
                Live Simulator Outputs ({ROBOT_PRESETS[robotId].shortName})
              </h2>
              <button
                type="button"
                onClick={() => selectRobot(experiment.robotId, experiment.initialQ)}
                className="text-[11px] text-cyan-300 hover:underline cursor-pointer no-print"
              >
                Reset to Experiment Preset
              </button>
            </div>
            <div className="grid grid-cols-1 sm:grid-cols-2 gap-2 text-xs font-mono">
              {liveResults.map((row) => (
                <div key={row.metric} className="p-2 rounded bg-[#080B11] border border-slate-800 flex justify-between gap-2">
                  <span className="text-slate-400 font-sans">{row.metric}</span>
                  <span className="text-cyan-200 text-right">{row.value} {row.unit}</span>
                </div>
              ))}
            </div>
          </div>

          {/* Expected Observations & Reflection */}
          <div className="grid grid-cols-1 md:grid-cols-2 gap-3">
            <div className="p-3.5 rounded-lg bg-[#0D111A] border border-slate-800 space-y-1.5">
              <h2 className="text-xs font-semibold text-emerald-300">Expected Observations</h2>
              <ul className="list-disc list-inside text-xs text-slate-300 space-y-1">
                {experiment.expectedObservations.map((o, i) => (
                  <li key={i}><MathRichText text={o} /></li>
                ))}
              </ul>
            </div>
            <div className="p-3.5 rounded-lg bg-[#0D111A] border border-slate-800 space-y-1.5">
              <h2 className="text-xs font-semibold text-slate-200">Reflection Questions</h2>
              <ul className="list-disc list-inside text-xs text-slate-300 space-y-1">
                {experiment.reflectionQuestions.map((qText, i) => (
                  <li key={i}><MathRichText text={qText} /></li>
                ))}
              </ul>
            </div>
          </div>

          {/* Student Lab Report Form & Exports */}
          <div className="p-4 rounded-lg bg-[#0D111A] border border-slate-800 space-y-3">
            <div className="flex flex-wrap items-center justify-between gap-2">
              <h2 className="text-xs font-semibold uppercase tracking-wider text-cyan-300">
                Lab Notebook &amp; Report Export
              </h2>
              <span className="text-[10px] text-slate-400">
                Completion: {experiment.completionCriteria}
              </span>
            </div>

            <div className="grid grid-cols-1 md:grid-cols-2 gap-3 text-xs">
              <label className="block">
                <span className="text-slate-300 font-medium block mb-1">Observations</span>
                <textarea
                  rows={3}
                  value={observations}
                  onChange={(e) => setObservations(e.target.value)}
                  placeholder="Record measured poses, singular values, RMS errors, or torque behavior..."
                  className="w-full p-2 rounded bg-[#080B11] border border-slate-700 text-slate-100 focus:border-cyan-400 focus:outline-none"
                />
              </label>
              <label className="block">
                <span className="text-slate-300 font-medium block mb-1">Conclusion</span>
                <textarea
                  rows={3}
                  value={conclusion}
                  onChange={(e) => setConclusion(e.target.value)}
                  placeholder="Summarize engineering takeaways and answers to reflection questions..."
                  className="w-full p-2 rounded bg-[#080B11] border border-slate-700 text-slate-100 focus:border-cyan-400 focus:outline-none"
                />
              </label>
            </div>

            <div className="flex flex-wrap items-center justify-between gap-2 pt-1 no-print">
              <button
                type="button"
                onClick={() => saveExperimentNotes(experiment.id, observations, conclusion, true)}
                className="flex items-center gap-1.5 px-3 py-1.5 text-xs font-medium text-slate-950 bg-emerald-400 hover:bg-emerald-300 rounded cursor-pointer"
              >
                <CheckCircle2 className="w-3.5 h-3.5" />
                <span>Save &amp; Mark Experiment Complete</span>
              </button>

              <div className="flex flex-wrap items-center gap-1.5">
                <button
                  type="button"
                  onClick={() =>
                    triggerDownload(
                      `${experiment.id}-report.csv`,
                      serializeReportCSV(makeReport()),
                      'text/csv;charset=utf-8'
                    )
                  }
                  className="flex items-center gap-1 px-2.5 py-1.5 text-xs text-slate-200 bg-[#141C2B] hover:bg-[#1C273C] border border-slate-700 rounded cursor-pointer"
                >
                  <FileSpreadsheet className="w-3.5 h-3.5 text-emerald-400" />
                  <span>Export CSV</span>
                </button>
                <button
                  type="button"
                  onClick={() =>
                    triggerDownload(
                      `${experiment.id}-report.json`,
                      serializeReportJSON(makeReport()),
                      'application/json'
                    )
                  }
                  className="flex items-center gap-1 px-2.5 py-1.5 text-xs text-slate-200 bg-[#141C2B] hover:bg-[#1C273C] border border-slate-700 rounded cursor-pointer"
                >
                  <Download className="w-3.5 h-3.5 text-cyan-400" />
                  <span>Export JSON</span>
                </button>
                <button
                  type="button"
                  onClick={() => window.print()}
                  className="flex items-center gap-1 px-2.5 py-1.5 text-xs text-slate-200 bg-[#141C2B] hover:bg-[#1C273C] border border-slate-700 rounded cursor-pointer"
                >
                  <Printer className="w-3.5 h-3.5 text-amber-400" />
                  <span>Print / Save PDF</span>
                </button>
              </div>
            </div>
          </div>
        </div>
      </main>
    </div>
  );
}

// ============================================================================
// 3. ASSESSMENTS VIEW (All 5 Question Types + Tolerances + Scoring History)
// ============================================================================

export function AssessmentsView() {
  const [moduleFilter, setModuleFilter] = useState<string>('all');
  const [seed, setSeed] = useState<number | null>(null);
  const [answers, setAnswers] = useState<Record<string, UserAnswerValue>>({});
  const [submitted, setSubmitted] = useState(false);

  const assessmentHistory = useProgressStore((s) => s.assessmentHistory);
  const recordAssessmentAttempt = useProgressStore((s) => s.recordAssessmentAttempt);

  const questions = useMemo(() => {
    const filtered =
      moduleFilter === 'all'
        ? ASSESSMENT_QUESTIONS
        : ASSESSMENT_QUESTIONS.filter((q) => q.moduleId === moduleFilter);
    return seed !== null ? shuffleQuestions(filtered, seed) : filtered;
  }, [moduleFilter, seed]);

  const result = useMemo(
    () => (submitted ? scoreAssessment(questions, answers) : null),
    [submitted, questions, answers]
  );

  const handleSubmit = () => {
    const scored = scoreAssessment(questions, answers);
    setSubmitted(true);
    recordAssessmentAttempt({
      id: `attempt-${Date.now()}`,
      moduleId: moduleFilter,
      score: scored.score,
      total: scored.total,
      percentage: scored.percentage,
      timestamp: new Date().toISOString(),
    });
  };

  const handleRetry = (randomize = false) => {
    setAnswers({});
    setSubmitted(false);
    setSeed(randomize ? Date.now() : null);
  };

  return (
    <div className="flex-1 min-h-0 overflow-y-auto bg-[#080B11] px-5 py-5 lg:px-8">
      <div className="max-w-4xl mx-auto space-y-5">
        <div className="flex flex-wrap items-center justify-between gap-3 pb-3 border-b border-slate-800">
          <div>
            <h1 className="text-xl font-display font-semibold text-slate-100">
              Robotics Mechanics &amp; Control Assessments
            </h1>
            <p className="text-xs text-slate-400">
              Offline bundled question bank · Numerical tolerance checking · Immediate mathematical feedback
            </p>
          </div>
          <div className="flex flex-wrap items-center gap-2">
            <select
              aria-label="Filter assessment module"
              value={moduleFilter}
              onChange={(e) => {
                setModuleFilter(e.target.value);
                setAnswers({});
                setSubmitted(false);
              }}
              className="px-2.5 py-1.5 text-xs bg-[#0D111A] border border-slate-700 rounded text-slate-200"
            >
              <option value="all">
                All {LEARNING_MODULES.length} Modules ({ASSESSMENT_QUESTIONS.length} Qs)
              </option>
              {LEARNING_MODULES.map((m) => (
                <option key={m.id} value={m.id}>
                  M{m.order}: {m.title}
                </option>
              ))}
            </select>
            <button
              type="button"
              onClick={() => handleRetry(true)}
              className="flex items-center gap-1 px-2.5 py-1.5 text-xs text-slate-200 bg-[#141C2B] hover:bg-[#1C273C] border border-slate-700 rounded cursor-pointer"
            >
              <Shuffle className="w-3.5 h-3.5 text-cyan-400" />
              <span>Shuffle &amp; Reset</span>
            </button>
          </div>
        </div>

        {result && (
          <div className="p-4 rounded-lg bg-[#0D111A] border border-cyan-500/45 flex flex-wrap items-center justify-between gap-3">
            <div>
              <div className="text-sm font-semibold text-slate-100">
                Score: {result.score} / {result.total} ({result.percentage}%)
              </div>
              <div className="text-xs text-slate-400">
                Attempt saved locally to your Learning Progress history.
              </div>
            </div>
            <button
              type="button"
              onClick={() => handleRetry(false)}
              className="flex items-center gap-1.5 px-3 py-1.5 text-xs font-medium text-slate-950 bg-cyan-400 hover:bg-cyan-300 rounded cursor-pointer"
            >
              <RotateCcw className="w-3.5 h-3.5" />
              <span>Retry Quiz</span>
            </button>
          </div>
        )}

        <div className="space-y-4">
          {questions.map((q, qIdx) => {
            const val = answers[q.id];
            const evalRes = submitted ? evaluateAssessmentAnswer(q, val) : null;
            return (
              <div key={q.id} className="p-4 rounded-lg bg-[#0D111A] border border-slate-800 space-y-2.5">
                <div className="flex items-center justify-between text-[10px] font-mono text-cyan-400">
                  <span>Question {qIdx + 1} · {q.moduleId.toUpperCase()} · {q.kind}</span>
                  {evalRes && (
                    <span className={evalRes.correct ? 'text-emerald-400 font-semibold' : 'text-rose-400 font-semibold'}>
                      {evalRes.correct ? 'CORRECT' : 'INCORRECT'}
                    </span>
                  )}
                </div>
                <p className="text-sm text-slate-100"><MathRichText text={q.prompt} /></p>
                {q.mathLatex && <EquationBlock compact math={q.mathLatex} />}

                {(q.kind === 'mcq' || q.kind === 'predict') && q.options && (
                  <div className="grid grid-cols-1 sm:grid-cols-2 gap-2">
                    {q.options.map((opt, idx) => (
                      <button
                        key={idx}
                        type="button"
                        disabled={submitted}
                        onClick={() => setAnswers((a) => ({ ...a, [q.id]: idx }))}
                        className={`p-2 text-left text-xs rounded border cursor-pointer ${
                          val === idx
                            ? 'bg-cyan-500/20 border-cyan-400 text-cyan-100'
                            : 'bg-[#080B11] border-slate-800 text-slate-300 hover:border-slate-700'
                        }`}
                      >
                        <MathRichText text={opt} />
                      </button>
                    ))}
                  </div>
                )}

                {q.kind === 'multi-select' && q.options && (
                  <div className="grid grid-cols-1 sm:grid-cols-2 gap-2">
                    {q.options.map((opt, idx) => {
                      const arr = Array.isArray(val) ? val : [];
                      const checked = arr.includes(idx);
                      return (
                        <label
                          key={idx}
                          className={`flex items-center gap-2 p-2 text-xs rounded border cursor-pointer ${
                            checked ? 'bg-cyan-500/15 border-cyan-400 text-cyan-100' : 'bg-[#080B11] border-slate-800 text-slate-300'
                          }`}
                        >
                          <input
                            type="checkbox"
                            disabled={submitted}
                            checked={checked}
                            onChange={() => {
                              const next = checked ? arr.filter((x) => x !== idx) : [...arr, idx];
                              setAnswers((a) => ({ ...a, [q.id]: next }));
                            }}
                            className="accent-cyan-400"
                          />
                          <span><MathRichText text={opt} /></span>
                        </label>
                      );
                    })}
                  </div>
                )}

                {q.kind === 'numerical' && (
                  <div className="flex items-center gap-2">
                    <input
                      type="number"
                      step="any"
                      disabled={submitted}
                      aria-label={`Answer ${q.id}`}
                      value={val === undefined ? '' : String(val)}
                      onChange={(e) => setAnswers((a) => ({ ...a, [q.id]: e.target.value }))}
                      placeholder="Enter numerical value..."
                      className="w-48 px-2.5 py-1.5 text-xs font-mono bg-[#080B11] border border-slate-700 rounded text-slate-100"
                    />
                    {q.unit && <span className="text-xs font-mono text-slate-400">{q.unit} (±{q.tolerance})</span>}
                  </div>
                )}

                {q.kind === 'short-answer' && (
                  <textarea
                    rows={2}
                    disabled={submitted}
                    aria-label={`Answer ${q.id}`}
                    value={typeof val === 'string' ? val : ''}
                    onChange={(e) => setAnswers((a) => ({ ...a, [q.id]: e.target.value }))}
                    placeholder="Write concise engineering reasoning..."
                    className="w-full p-2 text-xs bg-[#080B11] border border-slate-700 rounded text-slate-100"
                  />
                )}

                {evalRes && (
                  <div className={`p-2.5 rounded border text-xs ${evalRes.correct ? 'bg-[#0B1E1A] border-emerald-500/40 text-emerald-200' : 'bg-[#1D1014] border-rose-500/40 text-rose-200'}`}>
                    <MathRichText text={evalRes.feedback} />
                  </div>
                )}
              </div>
            );
          })}
        </div>

        {!submitted && (
          <div className="flex justify-end pb-6">
            <button
              type="button"
              onClick={handleSubmit}
              className="px-5 py-2 text-xs font-semibold text-slate-950 bg-cyan-400 hover:bg-cyan-300 rounded-md cursor-pointer"
            >
              Submit Assessment
            </button>
          </div>
        )}

        {assessmentHistory.length > 0 && (
          <div className="p-4 rounded-lg bg-[#0D111A] border border-slate-800 space-y-2">
            <h2 className="text-xs font-semibold text-slate-200">Recent Assessment History</h2>
            <div className="space-y-1 text-xs font-mono">
              {assessmentHistory.slice(0, 8).map((att) => (
                <div key={att.id} className="flex justify-between p-1.5 rounded bg-[#080B11] border border-slate-800/70">
                  <span className="text-slate-300">{att.moduleId.toUpperCase()}</span>
                  <span className="text-cyan-300">{att.score}/{att.total} ({att.percentage}%)</span>
                  <span className="text-slate-500">{new Date(att.timestamp).toLocaleString()}</span>
                </div>
              ))}
            </div>
          </div>
        )}
      </div>
    </div>
  );
}

// ============================================================================
// 4. MY LEARNING PROGRESS VIEW
// ============================================================================

export function ProgressView({
  onOpenLesson,
}: {
  onOpenLesson: (lessonId: string) => void;
}) {
  const completedLessonIds = useProgressStore((s) => s.completedLessonIds);
  const bookmarkedLessonIds = useProgressStore((s) => s.bookmarkedLessonIds);
  const experimentRecords = useProgressStore((s) => s.experimentRecords);
  const assessmentHistory = useProgressStore((s) => s.assessmentHistory);
  const resetAllProgress = useProgressStore((s) => s.resetAllProgress);
  const [confirmReset, setConfirmReset] = useState(false);

  const completedExpCount = Object.values(experimentRecords).filter((r) => r.completed).length;
  const avgScore =
    assessmentHistory.length > 0
      ? Math.round(
          assessmentHistory.reduce((acc, a) => acc + a.percentage, 0) /
            assessmentHistory.length
        )
      : 0;

  return (
    <div className="flex-1 min-h-0 overflow-y-auto bg-[#080B11] px-5 py-5 lg:px-8">
      <div className="max-w-4xl mx-auto space-y-5">
        <div className="flex flex-wrap items-center justify-between gap-3 pb-3 border-b border-slate-800">
          <div>
            <h1 className="text-xl font-display font-semibold text-slate-100">
              My Learning Progress
            </h1>
            <p className="text-xs text-slate-400">
              Stored 100% locally in your browser · Zero telemetry · Zero PII collected
            </p>
          </div>

          {!confirmReset ? (
            <button
              type="button"
              onClick={() => setConfirmReset(true)}
              className="flex items-center gap-1.5 px-3 py-1.5 text-xs text-rose-300 bg-[#1D1014] hover:bg-[#2A151B] border border-rose-500/40 rounded cursor-pointer"
            >
              <Trash2 className="w-3.5 h-3.5" />
              <span>Reset Progress</span>
            </button>
          ) : (
            <div className="flex items-center gap-2">
              <span className="text-xs text-rose-300">Confirm reset?</span>
              <button
                type="button"
                onClick={() => {
                  resetAllProgress();
                  setConfirmReset(false);
                }}
                className="px-2.5 py-1 text-xs font-semibold bg-rose-500 text-white rounded cursor-pointer"
              >
                Yes, Reset
              </button>
              <button
                type="button"
                onClick={() => setConfirmReset(false)}
                className="px-2.5 py-1 text-xs bg-[#141C2B] text-slate-300 rounded cursor-pointer"
              >
                Cancel
              </button>
            </div>
          )}
        </div>

        {/* Summary Cards */}
        <div className="grid grid-cols-1 sm:grid-cols-3 gap-3">
          <div className="p-4 rounded-lg bg-[#0D111A] border border-slate-800">
            <div className="text-xs text-slate-400">Lessons Completed</div>
            <div className="text-2xl font-mono font-semibold text-cyan-300 mt-1">
              {completedLessonIds.length} / {ALL_LESSONS.length}
            </div>
          </div>
          <div className="p-4 rounded-lg bg-[#0D111A] border border-slate-800">
            <div className="text-xs text-slate-400">Experiments Completed</div>
            <div className="text-2xl font-mono font-semibold text-amber-300 mt-1">
              {completedExpCount} / {EXPERIMENTS.length}
            </div>
          </div>
          <div className="p-4 rounded-lg bg-[#0D111A] border border-slate-800">
            <div className="text-xs text-slate-400">Average Assessment Score</div>
            <div className="text-2xl font-mono font-semibold text-emerald-300 mt-1 flex items-center gap-2">
              <Award className="w-5 h-5" />
              <span>{assessmentHistory.length > 0 ? `${avgScore}%` : '—'}</span>
            </div>
          </div>
        </div>

        {/* Per-Module Progress */}
        <div className="p-4 rounded-lg bg-[#0D111A] border border-slate-800 space-y-3">
          <h2 className="text-xs font-semibold uppercase tracking-wider text-slate-300">
            Module Breakdown
          </h2>
          {LEARNING_MODULES.map((mod) => {
            const p = computeModuleProgress(
              mod.lessons.map((l) => l.id),
              completedLessonIds
            );
            return (
              <div key={mod.id} className="space-y-1">
                <div className="flex justify-between text-xs">
                  <span className="text-slate-200">
                    Module {mod.order}: {mod.title}
                  </span>
                  <span className="font-mono text-cyan-300">
                    {p.completed}/{p.total} ({p.percentage}%)
                  </span>
                </div>
                <div className="h-2 rounded-full bg-[#080B11] overflow-hidden border border-slate-800">
                  <div
                    className="h-full bg-cyan-400 transition-all"
                    style={{ width: `${p.percentage}%` }}
                  />
                </div>
              </div>
            );
          })}
        </div>

        {/* Bookmarked Lessons */}
        <div className="p-4 rounded-lg bg-[#0D111A] border border-slate-800 space-y-2">
          <h2 className="text-xs font-semibold uppercase tracking-wider text-amber-300">
            Bookmarked Lessons ({bookmarkedLessonIds.length})
          </h2>
          {bookmarkedLessonIds.length === 0 ? (
            <p className="text-xs text-slate-500">
              No lessons bookmarked yet. Bookmark any lesson in the Learning Academy for quick review.
            </p>
          ) : (
            <div className="flex flex-wrap gap-2">
              {bookmarkedLessonIds.map((id) => {
                const l = getLessonById(id);
                if (!l) return null;
                return (
                  <button
                    key={id}
                    type="button"
                    onClick={() => onOpenLesson(id)}
                    className="flex items-center gap-1.5 px-2.5 py-1.5 text-xs bg-[#080B11] hover:bg-[#141C2B] border border-slate-700 rounded text-slate-200 cursor-pointer"
                  >
                    <ExternalLink className="w-3 h-3 text-amber-400" />
                    <span>{l.title}</span>
                  </button>
                );
              })}
            </div>
          )}
        </div>
      </div>
    </div>
  );
}
