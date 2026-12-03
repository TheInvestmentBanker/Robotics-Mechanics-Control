# System Architecture — Robotics Lab

## 1. High-Level Structure

The codebase enforces a strict separation between the **pure TypeScript mathematical core (`src/math/`)**, **application state (`src/store/`, `src/academy/progressStore.ts`)**, **curriculum/assessment data (`src/academy/`)**, and **React / Three.js presentation (`src/components/`)**.

```
src/
├── math/                  # Pure, deterministic, framework-free robotics core
│   ├── matrix.ts          # 4x4/3x3 algebra, SE(3) validation & projection, RPY, Jacobi eigenvalues
│   ├── dh.ts              # Standard DH transforms and forward kinematics
│   ├── robots.ts          # Documented manipulator presets (Planar 2R, RRP, RPP, SCARA, PUMA 560)
│   ├── kinematics.ts      # Geometric Jacobian, SVD singularity analysis, analytical & DLS IK, workspace
│   ├── dynamics.ts        # MOI, 2-link Lagrangian, general n-DOF Standard-DH RNEA & M(q)
│   ├── trajectory.ts      # Cubic, quintic, trapezoidal/triangular LSPB, synchronized & Cartesian paths
│   ├── simulation.ts      # Fixed-timestep RK4 closed-loop PID + RNEA simulator
│   ├── control.ts         # 2nd-order step response, single-DOF PID, optical encoder, DC motor
│   └── __tests__/         # Vitest unit, regression, and independent reference verification suites
├── academy/               # Zero-cost offline educational content, experiments, assessments & persistence
│   ├── types.ts
│   ├── curriculumPart1.ts # Modules 1–3 (Foundations, Kinematics, Differential Kinematics)
│   ├── curriculumPart2.ts # Modules 4–6 (Dynamics, Trajectory Planning, Control)
│   ├── curriculum.ts
│   ├── experiments.ts     # 10 guided virtual laboratory specifications
│   ├── assessments.ts     # Bundled question bank, tolerance grading, JSON/CSV report serialization
│   └── progressStore.ts   # Versioned localStorage progress persistence (schemaVersion = 1)
├── store/
│   └── useLabStore.ts     # Zustand store for active robot, DH, Direct Matrix, IK/Jac/Dyn/Traj/Ctrl state
└── components/
    ├── Viewport3D.tsx     # Procedural Three.js manipulator renderer, frames, workspace, target marker
    ├── RobotConfigPanel.tsx
    ├── MathInspectorPanel.tsx
    ├── KinematicsLabTabs.tsx
    ├── DynamicsControlTabs.tsx
    ├── VisualExplainers.tsx
    ├── AcademyViews.tsx
    └── MathTex.tsx        # KaTeX wrapper
```

---

## 2. Pure Mathematics Core Guarantee

`src/math/` contains **zero imports** of `react`, `zustand`, `three`, DOM APIs, or `localStorage`. Every mathematical function accepts plain TypeScript arrays/records in SI units (`m`, `rad`, `kg`, `s`, `N`, `N·m`) and returns deterministic outputs. This keeps the mathematics engine portable to desktop targets such as Rust/Tauri or C++/Qt.

---

## 3. Three.js Rendering Architecture (`Viewport3D.tsx`)

- **Frame Convention Bridge:** Robotics mathematics uses Z-up Standard DH Frame `{0}`; `Viewport3D.tsx` mounts `robotRoot` with `rotation.x = -Math.PI / 2` to bridge into Three.js Y-up coordinates without altering any DH math.
- **Procedural Geometry:** Links (`dLinkBeams`, `aLinkBeams`), revolute/prismatic joint housings (`jointMeshes`), coordinate triads (`frameTriads`), nested spherical wrist housings for 6R arms, Direct Matrix `{M}` wireframe ghost, `Target {IK}` octahedron marker, and `BufferGeometry` workspace point cloud are built once on topology change and decomposed via `mat4ToThree` in the render loop.
- **Zero Per-Frame Allocations:** Scratch `THREE.Vector3`, `THREE.Quaternion`, and `THREE.Matrix4` objects are preallocated at module scope.

---

## 4. Simulation & Playback Clock Separation

- **Closed-Loop Physics (`src/math/simulation.ts`):** Runs offline/pre-stepped at a fixed integration timestep (`dt = 0.004 s`) using 4-stage Runge-Kutta (RK4) with zero-order hold controller output. Browser frame rate never affects ODE integration.
- **Playback (`src/App.tsx`):** Uses `requestAnimationFrame` with wall-clock `performance.now()` delta time (`dt` clamped `<= 0.1 s`) solely to advance the timeline cursor `t` over pre-generated closed-form trajectories or pre-integrated simulation samples.

---

## 5. Local Persistence

- **Workbench Configuration:** Stored in `localStorage` under `robotics-lab-kinematics-config-v2`.
- **Academy Progress:** Stored in `localStorage` under `robotics-lab-academy-progress-v1` with explicit `schemaVersion` migration (`migrateProgressState`), collecting zero PII and making zero network requests.

---

## 6. Testing Strategy

- **`src/math/__tests__/robotics.test.ts`:** Unit & store regression tests covering SE(3) algebra, all 6 robot FK/IK benchmarks, Jacobian finite differences, 2-link energy conservation, Direct Matrix isolation, Milestone 3 features, and Milestone 4 RNEA/trajectory/control integration.
- **`src/math/__tests__/verification.test.ts`:** Independent analytical reference systems (single-R, single-P, RRP closed-form, single-link pendulum, 2-DOF Polar R-P Euler–Lagrange), central finite-difference `Jv` and `Jw`, `NaN`/`Inf` safety checks, 180° axis-angle and gimbal-lock RPY checks, and RK4 timestep convergence.
- **`src/math/__tests__/academy.test.ts`:** Lesson/curriculum integrity, progress schema migration, numerical tolerance scoring, report CSV/JSON serialization, and reset behavior.


## 7. Guided Demonstration & Offline PWA Layer

- **`src/demo/guidedDemo.ts`**: Pure TypeScript scenario builder executing `computeForwardKinematics`, `solveAllInverseKinematics`, `computeGeometricJacobian`, `analyzeJacobian`, `mapJointVelocities`, `planMultiJointTrajectory`, and `simulateClosedLoopControl` on the Unimation PUMA 560 (`6R`) model. Zero mock outputs.
- **`src/store/useLabStore.ts` (`enterGuidedDemo`, `setGuidedDemoStage`, `exitGuidedDemo`)**: Captures a snapshot of the user's current workbench configuration (`robotId`, `dhRows`, `q`, `transformMode`, `directMatrix`, `ikTarget`, panel visibility) prior to launching the 8-stage demonstration and restores it verbatim upon exit without touching `useProgressStore`.
- **`src/components/GuidedDemoOverlay.tsx`**: Accessible keyboard-navigable presenter strip (`ArrowLeft`, `ArrowRight`, `Escape`) displaying live mathematical telemetry and direct stage controls.
- **Offline App Shell (`public/manifest.webmanifest`, `public/icon.svg`, `public/sw.js`, `src/main.tsx`)**: Registers the local service worker strictly in production builds (`import.meta.env.PROD`), eliminates remote font CDNs, and relies solely on local KaTeX fonts and system typography.
