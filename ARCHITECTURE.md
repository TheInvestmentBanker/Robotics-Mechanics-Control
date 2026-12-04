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


---

## 8. Milestone 8 Architecture Additions

- **Pure Math Extensions (`src/math/`):**
  - `src/math/cartesian.ts`: Waypoint task-space generator using World `{0}` linear/cubic/quintic time-scaling paired with unit-quaternion SLERP on $SO(3)$ and sequential FK-verified IK seeding (`planCartesianTrajectory`).
  - `src/math/collision.ts`: Analytic primitive intersections (Sphere, Capsule, AABB, OBB 15-axis SAT), DH link capsule proxy builder (`buildRobotCollisionProxies`), mechanical-adjacency-aware self-collision checks (`evaluateRobotCollisions`), and path collision sampler (`validatePathCollisions`).
  - `src/math/advancedControl.ts`: Multi-architecture fixed-step RK4 comparator (`pid`, `pid-gravity`, `computed-torque`), plant-vs-controller inertial mismatch scaling, and operational-space inertia $\Lambda(q)$ analysis (`analyzeOperationalSpaceInertia`).
  - `src/math/dynamics.ts`: Extended with `computeTorqueDecomposition`, `computeEnergyAndPower`, and `compareDynamicsScenarios`.
- **UI & 3D Overlays (`src/components/`):**
  - `src/components/CartesianCollisionTabs.tsx`: `CartesianLabPanel` and `CollisionLabPanel`.
  - `src/components/DynamicsControlTabs.tsx`: Extended `DynamicsLabPanel` (5-term decomposition, energy/power, 5 comparative experiments) and `MotionControlLabPanel` (Computed-Torque selector, mismatch slider, 3-way comparison table & chart, $\Lambda(q)$ analyzer).
  - `src/components/ViewportOverlays3D.ts`: Pooled, leak-free Three.js engineering overlays (`cartResult` desired vs FK lines, link collision capsules, obstacles, COM spheres, gravity/velocity/torque vectors, singularity halo) mounted inside `Viewport3D`.
- **Academy Expansion (`src/academy/curriculumPart3.ts`, `experiments.ts`, `assessments.ts`):** Module 7 adds 10 new lessons (`m7-l1`–`m7-l10`), 4 experiments (`exp-11`–`exp-14`), and 6 assessment items (`q-m7-1`–`q-m7-6`) while preserving all prior IDs (`m1`–`m6`, `exp-1`–`exp-10`) and schema migration guarantees.
- **Test Verification (`src/math/__tests__/milestone8.test.ts`):** 56 total tests across 5 test files verified passing (`robotics.test.ts`, `verification.test.ts`, `academy.test.ts`, `demo.test.ts`, `milestone8.test.ts`).

---

## 9. Milestone 9 Architecture Additions

- **Pure Math Extensions (`src/math/`):**
  - `src/math/multiRobot.ts`: World `{W}` multi-robot frame composition (`RobotInstance`, `buildWorldBaseTransform`, `computeRobotInstanceWorldFK`, `solveRobotInstanceWorldIK`), simplified rigid object attachment (`attachObjectToRobot`, `updateGraspedObjectPose`, `releaseObject`), 9-stage dual-PUMA 560 Pick $\to$ Handover $\to$ Place planner (`buildDualRobotCollabSequence`, `evaluateDualRobotCollabAtTime`), and grasp pose synthesis + simplified antipodal check (`planAndEvaluateGrasp`).
  - `src/math/calibration.ts`: Synthetic measurement generator and damped Levenberg–Marquardt DH calibration solver (`simulateCalibrationMeasurements`, `solveKinematicCalibration`) with central-difference parameter Jacobian condition/rank identifiability warnings.
  - `src/math/impedance.ts`: Cartesian spring-damper impedance + unilateral virtual contact wall + fixed-step RK4 RNEA plant integration (`simulateCartesianImpedance`) mapped via $J_v^T F_{\text{cart}}$.
  - `src/math/sensors.ts`: Seeded Mulberry32 PRNG + Box–Muller Gaussian noise, quantization, sample-rate ZOH, and integer delay (`simulateNoisySensorStream`), plus Moving-Average, 1st-order LPF, and 2-state Constant-Velocity Kalman filter (`filterSensorStream`).
  - `src/math/planners.ts`: Deterministic seeded joint-space RRT and PRM planners (`planJointSpaceRRT`, `planJointSpacePRM`) integrated against `validatePathCollisions` with collision-re-validated shortcut smoothing and polyline FK visualization.
- **UI & 3D Multi-Robot Rendering (`src/components/`):**
  - `src/components/ViewportMultiRobot3D.ts`: World `{W}` floor-referenced Three.js renderer for two independent PUMA 560 instances (Robot A cyan / Robot B emerald), manipulated object + ownership materials + parallel gripper fingers + grasp/handover frame triads, and RRT/PRM search trees & obstacle-avoidance paths, mounted cleanly inside `Viewport3D`.
  - `src/components/MultiRobotCollabTabs.tsx` & `src/components/CalibrationSensorPlannerTabs.tsx`: Interactive workbench panels (`2-Rob`, `Grasp`, `Calib`, `Imped`, `Sens`, `RRT`) wired into `MathInspectorPanel`.
- **Academy Expansion (`src/academy/curriculumPart4.ts`, `experiments.ts`, `assessments.ts`):** Module 8 (`MODULE_8_COLLAB_AUTONOMY`) adds 14 lessons (`m8-l1`–`m8-l14`), 5 experiments (`exp-15`–`exp-19`), and 8 assessment items (`q-m8-1`–`q-m8-8`) while preserving all prior IDs (`m1`–`m7`, `exp-1`–`exp-14`) and `schemaVersion` persistence.
- **Test Verification (`src/math/__tests__/milestone9.test.ts`):** 64 total tests across 6 test files verified passing (`robotics.test.ts`, `verification.test.ts`, `academy.test.ts`, `demo.test.ts`, `milestone8.test.ts`, `milestone9.test.ts`).

---

## 10. Milestone 10 Architecture Additions

- **Pure Math Extensions (`src/math/`):**
  - `src/math/mobileRobot.ts`: Differential-drive forward/inverse wheel-twist kinematics, actuator/parameter validation, and fixed-step RK4 integration (`stepDiffDriveRK4`, `simulateDiffDriveConstant`).
  - `src/math/lidar.ts`: Analytic 2D ray intersection against segments, rectangles, and circles with deterministic Mulberry32 + Box–Muller noise, dropouts, sensor frame composition, and CSV export (`simulateLidarScan`, `serializeLidarScanCSV`).
  - `src/math/occupancyGrid.ts`: Clamped log-odds 2D occupancy grid, world/grid conversions, Bresenham inverse sensor model, and C-space obstacle inflation (`updateGridFromLidarScan`, `computeInflatedGridMask`).
  - `src/math/mobilePlanning.ts`: Bounded 4/8-connected A* planner with corner-cutting prevention, unknown-space policy, collision-re-validated shortcut smoothing, and Pure Pursuit tracking controller (`planAStarGrid`, `computePurePursuitCommand`, `simulatePurePursuitNavigation`).
  - `src/math/localization.ts`: Biased/noisy wheel odometry dead-reckoning and 3-state range-bearing EKF localization with Joseph-form PSD covariance updates and outlier gating (`ekfPredictStep`, `ekfUpdateLandmark`, `simulateLocalizationExperiment`).
  - `src/math/mobileManipulation.ts`: Combined mobile base + PUMA 560 World composition ($T_W^{\text{tool}} = T_W^{\text{base}}\,T_{\text{base}}^0\,T_0^6(q)$), 7-stage pickup-transit-place scenario (`buildMobileManipScenario`), and combined base+arm collision validation (`validateMobileManipCollisions`).
- **Mathematical Typography & UI Integration (`src/components/`, `src/index.css`):**
  - `src/components/MathTex.tsx` & `src/index.css`: Enhanced offline KaTeX typography, standardized `EquationBlock` containers with symbol notation guides, and `MathRichText` inline/display math rendering across Academy prompts, options, derivation steps, and Workbench panels.
  - `src/components/ViewportMobileRobot3D.ts`: Three.js World `{W}` mobile arena renderer (chassis, spinning wheels, caster, LiDAR turret, live ray segments/hits, `DataTexture` floor occupancy grid, A* paths, odometry/EKF rings, landmark pylons, and mounted PUMA 560 arm + payload).
  - `src/components/MobileRobotLabTabs.tsx` & `src/components/MobileNavigationManipTabs.tsx`: Interactive workbench panels (`Mob`, `LiDAR`, `Nav/A*`, `EKF`, `MobArm`) wired into `MathInspectorPanel`.
- **Academy Expansion (`src/academy/curriculumPart5.ts`, `experiments.ts`, `assessments.ts`):** Module 9 (`MODULE_9_MOBILE_AUTONOMY`) adds 16 lessons (`m9-l1`–`m9-l16`), 5 experiments (`exp-20`–`exp-24`), and 10 assessment questions (`q-m9-1`–`q-m9-10`) while preserving all prior IDs (`m1`–`m8`, `exp-1`–`exp-19`) and `schemaVersion` persistence.
- **Test Verification (`src/math/__tests__/milestone10.test.ts`):** 73 total tests across 7 test files (`robotics.test.ts`, `verification.test.ts`, `academy.test.ts`, `demo.test.ts`, `milestone8.test.ts`, `milestone9.test.ts`, `milestone10.test.ts`).

---

## 11. Milestone 11 Architecture Additions (Vision, Visual Servoing & Autonomous Missions)

- **Pure Math Extensions (`src/math/`):**
  - `src/math/camera.ts`: Pinhole intrinsics ($f_x, f_y, c_x, c_y$), optical `{C}` frame conventions ($+X_c$ right, $+Y_c$ down, $+Z_c$ forward), projection/back-projection with behind-camera rejection, mounted camera transforms (`fixed-overhead`, `eye-in-hand`, `mobile-front`), and checkerboard RMS reprojection error validation.
  - `src/math/imageProcessing.ts`: Pure-TS offline RGBA pipeline supporting grayscale, Gaussian $3\times 3$, Median $3\times 3$, adaptive integral thresholding, Sobel/Canny edges, wraparound HSV color segmentation (`segmentHsvColor`), and pure-TS pinhole Z-buffer synthetic scene rasterizer (`renderSyntheticCameraScene`).
  - `src/math/vision.ts` & `src/math/objectPose.ts`: 8-connected component BFS extraction (`extractConnectedComponents`), geometric descriptors (circularity, extent, aspect ratio), depth back-projection 3D pose estimation (`localizeDetectionToWorld`), and nearest-neighbor multi-frame object tracker with explicit track-loss detection.
  - `src/math/visualServoing.ts`: $2\times 6$ pinhole Image Jacobian $L_s$, multi-point stacking, damped pseudoinverse camera-to-joint velocity mapping, and closed-loop IBVS/PBVS simulator with FOV-loss, singularity, and joint-limit termination guards.
  - `src/math/behaviorTree.ts`, `src/math/assembly.ts` & `src/math/robotMission.ts`: Deterministic Behavior Tree (`Sequence`, `Selector`, `Condition`, `Action`, `Wait`, `Retry`, `Timeout`, explicit `idle|running|success|failure|cancelled` lifecycle), companion FSM engine, procedural assembly scenarios (`vision-pick-place`, `color-sorting`, `multi-step-assembly`) with placement tolerance verification, and end-to-end vision-guided autonomous mission connecting perception, $A^*$ navigation, collision-checked PUMA 560 IK, transport, and fault injection (`nominal`, `fault-perception`, `fault-unreachable`, `fault-collision`).
- **3D Vision Bridge & Workbench UI (`src/components/`, `src/store/useLabStore.ts`):**
  - `src/components/CameraBridge3D.ts`: Three.js offscreen `WebGLRenderTarget` (`PerspectiveCamera` synchronized with `{C}` conventions), live camera frustum wireframe overlay, and colored assembly workstation props mounted cleanly in `Viewport3D.tsx`.
  - `src/components/VisionCameraTabs.tsx` & `src/components/AutomationMissionTabs.tsx`: Workbench Row-5 panels (`Cam`, `CV/Pose`, `Servo`, `BT`, `Mission`) integrated with `MathInspectorPanel`, clock animation playback in `App.tsx`, and Guided Demo state isolation.
- **Academy Expansion (`src/academy/curriculumPart6.ts`, `experiments.ts`, `assessments.ts`):** Module 10 (`MODULE_10_VISION_AUTOMATION`) adds 18 lessons (`m10-l1`–`m10-l18`, bringing total lessons to 106), 5 experiments (`exp-25`–`exp-29`, total 29), and 12 assessment items (`q-m10-1`–`q-m10-12`, total 60) while preserving all prior IDs (`m1`–`m9`, `exp-1`–`exp-24`) and progress schema stability.
- **Test Verification (`src/math/__tests__/milestone11.test.ts`):** Expanded verification covering camera projection, filtering/HSV wraparound/3D tracking, IBVS/PBVS servoing convergence & fault halts, Behavior Tree / FSM determinism, end-to-end vision-guided mobile manipulation + fault injection, and Zustand store integration (including Guided Demo isolation).
