# Contributing to Robotics Lab

## 1. Local Setup

```bash
npm install --legacy-peer-deps
npm run dev
```

Run checks before committing any change:

```bash
npm test      # Vitest suite
npm run lint  # TypeScript tsc --noEmit
npm run build # Production Vite build
```

---

## 2. Code & Math Conventions

1. **Keep `src/math/` pure:** Never import `react`, `zustand`, `three`, DOM globals, or `localStorage` inside `src/math/`.
2. **SI units everywhere internally:** Radians (`rad`), meters (`m`), seconds (`s`), kilograms (`kg`), Newtons (`N`), Newton-meters (`N·m`). Convert to/from degrees only in UI components.
3. **Standard DH only:** All robot presets follow $A_i = R_z(\theta_i) T_z(d_i) T_x(a_i) R_x(\alpha_i)$.
4. **Independent verification:** Validate any new kinematic or dynamic routine against analytical derivations or central finite differences in `src/math/__tests__/`.

---

## 3. How to Add a New Robot Model

1. Add the new `RobotId` union member and `RobotPreset` entry in `src/math/robots.ts` using Standard DH parameters, explicit provenance (`provenanceKind`), `readyPose`, `singularPose`, and `defaultCamera`.
2. Add its `RobotId` to `MILESTONE_ROBOT_IDS` in `src/store/useLabStore.ts` and expose it in `RobotConfigPanel.tsx` / `App.tsx`.
3. Add analytical IK branch support in `solveInverseKinematics` / `solveAllInverseKinematics` in `src/math/kinematics.ts` (or document numerical DLS fallback).
4. Add unit tests verifying DH structure, FK SE(3), finite-difference Jacobian, IK round-trip, and SPD mass matrix in `src/math/__tests__/`.

---

## 4. How to Add a Lesson or Experiment

- **Lessons:** Add a `Lesson` entry to the target module in `src/academy/curriculumPart1.ts` or `src/academy/curriculumPart2.ts` with `objectives`, `mathLatex`, `variables` (with SI units), `derivationSteps`, `commonMistakes`, `visualizer`, `relatedExperimentId`, and `knowledgeCheck`.
- **Experiments:** Add an `ExperimentSpec` entry to `EXPERIMENTS` in `src/academy/experiments.ts` linking to an existing `RobotId` and `focusMode`.
- **Assessments:** Add an `AssessmentQuestion` entry in `src/academy/assessments.ts` and verify scoring in `src/math/__tests__/academy.test.ts`.
