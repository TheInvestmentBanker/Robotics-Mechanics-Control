# Robotics Mechanics & Control Lab

A local-first, offline-capable, university-level interactive robotics engineering laboratory and learning platform covering **Denavit-Hartenberg kinematics, inverse kinematics, differential kinematics, RNEA rigid-body dynamics, multi-axis trajectory planning, and fixed-timestep RK4 closed-loop PID control**.

Operates strictly at **zero runtime cost** with zero paid APIs, zero telemetry, and zero external font or asset CDNs.

---

## Architecture Overview

```mermaid
flowchart LR
  UI["React 19 UI (Workbench, Academy, Guided Demo)"] --> Store["Zustand State (useLabStore / useProgressStore)"]
  Store --> Demo["Guided Demo Scenario (src/demo/guidedDemo.ts)"]
  Store --> Math["Pure TypeScript Math Core (src/math/)"]
  Demo --> Math
  Math --> FK["DH FK & SE(3) Algebra"]
  Math --> IK["Analytical & DLS Inverse Kinematics"]
  Math --> Jac["Geometric Jacobian & SVD"]
  Math --> Traj["Cubic / Quintic / Trapezoidal"]
  Math --> Dyn["RNEA Dynamics & RK4 Closed-Loop Control"]
  Store --> Viewport["Three.js 3D Viewport (src/components/Viewport3D.tsx)"]
  Browser["Offline Service Worker + Web App Manifest"] --> UI
```

Further technical details live in [ARCHITECTURE.md](./ARCHITECTURE.md).

---

## Core Engineering Capabilities

1. **Five Manipulator Presets + Custom DH Builder**
   - `Planar 2R`, `RRP Spherical`, `RPP Cylindrical`, `SCARA (RRPR)`, and **Unimation PUMA 560 (6R)**.
   - Standard Denavit-Hartenberg table editing with live angle/length overrides and a bidirectional **Direct Matrix Mode** with live `SE(3)` validation (`RᵀR = I`, `det(R) = +1`).
2. **Forward & Inverse Kinematics (`src/math/dh.ts`, `src/math/kinematics.ts`)**
   - Step-by-step symbolic-style link matrices $A_i(q_i)$ and cumulative world transforms $T_0^i \in SE(3)$ rendered with locally bundled KaTeX.
   - Multi-branch analytical decoupled IK (up to 8 shoulder/elbow/wrist-flip branches on PUMA 560) and damped least-squares numerical fallback, each automatically verified against FK.
3. **Differential Kinematics & Workspace (`src/math/kinematics.ts`, `src/components/Viewport3D.tsx`)**
   - `6×n` geometric Jacobian $J = [J_v; J_\omega]$, full SVD singular-value decomposition, Yoshikawa manipulability $w$, condition number $\kappa(J)$, singularity warnings, and 3D reachable workspace point-cloud sampling.
4. **RNEA Dynamics, Trajectories & Closed-Loop Control (`src/math/dynamics.ts`, `src/math/trajectory.ts`, `src/math/simulation.ts`)**
   - General `n`-DOF Recursive Newton-Euler Algorithm ($M(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q)$).
   - Synchronized Cubic, Quintic, and Trapezoidal trajectory planning.
   - Closed-loop PID, PID+G(q), and **Computed-Torque** inverse-dynamics tracking with model-mismatch sensitivity controls, actuator effort saturation, and **Operational-Space Inertia** $\Lambda(q) = [J M^{-1} J^T]^{-1}$ analysis (`src/math/advancedControl.ts`).
5. **Cartesian Planning & Geometric Collision Lab (`src/math/cartesian.ts`, `src/math/collision.ts`)**
   - Multi-waypoint linear/cubic/quintic Cartesian trajectories with **SO(3) quaternion SLERP**, previous-$q$ IK seeding, branch continuity, unreachable/singularity diagnostics, desired vs. FK-reconstructed 3D paths.
   - Pure mathematical Sphere, Capsule, AABB, and OBB (15-axis SAT) collision primitives, conservative robot link capsule proxies (excluding mechanical joint-bearing adjacency), obstacle CRUD, and path collision validation.
6. **Dual-Robot Collaboration & Grasp Planning (`src/math/multiRobot.ts`, `src/components/ViewportMultiRobot3D.ts`)**
   - World `{W}` multi-robot instance architecture ($T_W^{\text{tool}} = T_W^0 \cdot T_0^n(q)$) with two independently configurable Unimation PUMA 560 manipulators executing a 9-stage Pick $\to$ Mid-Air Handover $\to$ Place workflow (`robot-a` $\to$ `robot-b` $\to$ `free`).
   - Top-down, parallel-jaw, and side grasp pose synthesis ($T_W^{\text{grasp}} = T_W^{\text{obj}} T_{\text{obj}}^{\text{grasp}}$), gripper stroke and workspace IK feasibility verification, and simplified antipodal friction-cone checks.
7. **Calibration, Cartesian Impedance & Sensor Filtering (`src/math/calibration.ts`, `src/math/impedance.ts`, `src/math/sensors.ts`)**
   - Synthetic DH calibration ($\Delta\theta, \Delta d, \Delta a, \Delta\alpha$) via damped Levenberg–Marquardt nonlinear least squares with numeric parameter Jacobian SVD/rank identifiability diagnostics.
   - Cartesian impedance spring-damper control with unilateral virtual contact walls mapped through $\tau = J_v^T F_{\text{cart}} + G(q) - B_{\text{joint}}\dot{q}$ under fixed-step RK4.
   - Deterministic seeded encoder/IMU/F-T sensor simulation (bias, Gaussian noise, quantization, sample-rate hold, delay) paired with finite-diff, moving-average, 1st-order LPF, and 2-state Constant-Velocity Kalman filtering.
8. **Sampling-Based Motion Planning (`src/math/planners.ts`)**
   - Joint-space **RRT** (goal-biased, collision-checked edges) and **PRM** (Dijkstra shortest path over $k$-nearest collision-free roadmap) with collision-re-validated shortcut smoothing and 3D end-effector path overlays.
9. **Mobile Robotics, Mapping, A*, EKF & Mobile Manipulation (`src/math/mobile*.ts`, `src/math/lidar.ts`, `src/math/occupancyGrid.ts`, `src/math/localization.ts`)**
   - Differential-drive kinematics ($v = \frac{r}{2}(\omega_R + \omega_L),\, \omega = \frac{r}{L}(\omega_R - \omega_L)$) with fixed-step RK4 integration, wheel/twist controls, and `WASD` teleoperation.
   - 2D planar LiDAR ray casting across walls/boxes/circles with deterministic seeded Gaussian noise, dropouts, and CSV export, feeding a clamped log-odds 2D occupancy grid.
   - Inflated **A\*** planning (4/8-connected with strict diagonal corner-cutting guard, unknown-space policies, and collision-re-validated shortcut smoothing) paired with **Pure Pursuit** path tracking.
   - Wheel odometry vs. 3-state range-bearing **Extended Kalman Filter (EKF)** landmark localization (explicitly documented as SLAM foundations rather than full unknown-map SLAM), plus a 7-stage Mobile Base + PUMA 560 arm navigation-and-pick-place demo.
10. **Mathematical Typography & Interactive Learning Academy (`src/components/MathTex.tsx`, `src/academy/`)**
    - Textbook-grade offline KaTeX display & inline equation rendering (`EquationBlock`, `MathRichText`) with symbol notation guides across Workbench, Assessments, Experiments, and Lessons.
    - **9 modules (88 lessons)**, **24 guided experiments**, and **48 assessment questions**, with offline local persistence and CSV/JSON/print reports.

---

## Guided Engineering Demonstration Mode (PUMA 560)

For professor reviews, lectures, and quick technical walkthroughs, launch the built-in 8-stage demonstration directly from the top header (**`Guided Demo`**):

| Stage | Topic | Live Verified Computation |
| :---: | :--- | :--- |
| **1** | **Robot Introduction** | PUMA 560 6R geometry (shoulder frame `{0}` above `0.6718 m` pedestal, orthogonal spherical wrist `d₅ = d₆ = 0`) |
| **2** | **Joint Configuration** | Drives all 6 joints (`q₁…q₆`) from ready pose to an articulated spatial configuration |
| **3** | **Forward Kinematics** | Computes world-frame pose `T₀⁶(q)`, position, RPY orientation, `det(R)`, and orthogonality error |
| **4** | **Inverse Kinematics** | Solves a reachable 6D target pose with selectable FK-verified elbow/shoulder/wrist branches |
| **5** | **Differential Kinematics** | Computes the `6×6` geometric Jacobian, rank, manipulability `w`, condition number `κ(J)`, and spatial twist |
| **6** | **Trajectory Planning** | Plans & animates a 2.5 s 6-DOF quintic trajectory with zero boundary velocity/acceleration |
| **7** | **Motion Control** | Simulates fixed-step `2 ms` RK4 PID + RNEA `+G(q)` closed-loop tracking and reports RMS error & peak torque |
| **8** | **Results & Interpretation** | Summarizes verified numerical metrics alongside documented educational inertia assumptions |

**Keyboard Navigation:**
- `ArrowRight` / `ArrowLeft`: Advance or revisit stages
- `Escape`: Exit demonstration and restore your exact prior workbench robot, joints, panel visibility, and matrix editor state

---

## Local Development, Verification & Offline PWA

```bash
npm install
npm run dev      # Start local Vite dev server (HMR on http://localhost:3000)
npm test         # Run Vitest mathematical, academy, verification, and demo suites
npm run lint     # TypeScript strict type-check (tsc --noEmit)
npm run build    # Production build into dist/ with service worker + manifest
```

### Offline & Installable PWA Support
- Production builds register [`public/sw.js`](./public/sw.js) alongside [`public/manifest.webmanifest`](./public/manifest.webmanifest), multi-resolution favicon [`public/favicon.ico`](./public/favicon.ico), and PNG application icons (`public/icon-192x192.png`, `public/icon-512x512.png`, `public/apple-touch-icon.png`).
- All fonts rely on system UI/monospace stacks plus locally bundled KaTeX `.woff2` assets—zero requests go to external font or CDN hosts.
- Vite dev mode does not register the service worker so HMR stays fast and predictable.

---

## Completed Milestones Checklist

- [x] **Core Kinematics, Dynamics & Control (Milestones 2–5):** 5 manipulators + custom DH builder, FK/IK, geometric Jacobians, RNEA dynamics, Cubic/Quintic/Trapezoidal trajectories, and RK4 PID/computed-torque control.
- [x] **Interactive Learning Academy & Offline PWA Showcase (Milestones 6–8):** Structured Academy lessons, experiments, assessments, Guided 8-stage PUMA 560 Demo, Cartesian planning, and geometric collision detection.
- [x] **Dual-Robot Collaboration, Calibration, Impedance, Sensors & RRT/PRM (Milestone 9):** Multi-robot `{W}` workspace, pick-handover-place, LM DH calibration, impedance walls, Kalman sensor filtering, and RRT/PRM planners.
- [x] **Mobile Robotics, LiDAR Mapping, A*, EKF & KaTeX Typography (Milestone 10):** Differential-drive kinematics, 2D LiDAR occupancy mapping, A* navigation, EKF localization, mobile manipulation, and standardized KaTeX equation typography.
- [x] **Computer Vision & Autonomous Mission (Milestone 11):** `Cam`, `CV/Pose`, `Servo`, `BT`, and `Mission` Workbench tabs showing offscreen camera capture, side-by-side filtered & HSV segmentation canvases, IBVS pixel convergence, live Behavior Tree status execution, and full autonomous mobile pick-and-place verification.
- [x] **Smart Factory & Digital Twin Studio (Milestone 12):** `Factory Studio` mode running the automated Component Manufacturing & Sorting Line alongside the 3D Factory viewport, interactive layout designer, conveyor photo-eye sensors, 4-policy scheduling benchmarks, live OEE dashboard charts, fault injection recovery, and executable workflow DAG compiler.
- [x] **Industrial PLC & Automation Control Studio (Milestone 13):** `PLC Studio` mode executing deterministic virtual PLC scan cycles, Ladder Logic diagrams with TON/TOF/TP timers & CTU/CTD/CTUD counters, typed Function-Block graphs, 0–10V / 4–20mA analog scaling, operational interlocks, Sequential Function Charts (SFC), trajectory-backed robot programs, Industrial HMI & Alarm lifecycle logs connected directly to Smart Factory conveyors and workstations.
- [x] **Industrial Communication Networks, SCADA & Distributed Systems (Milestone 14):** `Net / SCADA` mode providing interactive topology design (`Star`, `Line`, `Ring`, `Bus`, `Hierarchical`), IPv4 & CIDR subnet validation, simulated Modbus TCP (`FC01–06`, `FC15–16`, MBAP/exceptions) & Modbus RTU (`CRC-16 0xA001` + serial timing), educational OPC UA address space & subscriptions, SCADA tags (`Good`/`Uncertain`/`Bad`/`Stale`) & Process Graphics, in-memory Historian (`Periodic` & `COV Deadband`, CSV/JSON export), Distributed PLCs (`PLC-1`, `PLC-2`, `PLC-3`) coupled on a single shared clock with the Smart Factory, redundant failover, partition timeout hold, and a defensive OT cybersecurity audit lab.
- [x] **Platform Identity & About Us Showcase (Milestone 15):** Dedicated `About Us` mode introducing platform creator Rahul Gupta, academic faculty profile for Professor Joseph Anand Vaz (Department of Mechanical Engineering, NIT Jalandhar), live derived platform scale metrics, engineering disciplines navigation, and educational philosophy.
- [x] **Research, System Identification & Engineering Optimization Studio (Milestone 16):** `Research` mode providing 12 physics-connected engineering case studies, deterministic DAQ with CSV/JSON export & strict unit-validated import (`simulated` vs `imported` provenance), signal processing & Hann/Rectangular FFT spectrum analysis, Levenberg–Marquardt & linear least-squares System Identification with rank/collinearity diagnostics, multi-model window comparison, constrained optimizers (`Nelder–Mead`, `Gradient Descent`, `Damped Newton`, `Coordinate Descent`, `Bounded 1D`), seeded Monte Carlo uncertainty propagation, finite-difference sensitivity, Persistent Excitation design, local Research Notebook persistence, and a 15-section Technical Report generator.

## Portfolio Screenshot Checklist

When preparing presentation slides or portfolio screenshots from a live run of `npm run dev`:
- [ ] **Workbench Hero View:** PUMA 560 in 3D canvas with link frames toggled on and Forward Kinematics matrix open.
- [ ] **Guided Demo Overlay:** Stage 4 (Inverse Kinematics) showing multiple FK-verified branch pills overlaid cleanly on the PUMA 560 viewport.
- [ ] **Closed-Loop Control Plot:** Stage 7 / Control tab showing actual vs. reference tracking curves, torque saturation bounds, and RMS tracking error.
- [ ] **Academy Module View:** A lesson in `Academy` mode displaying KaTeX derivations and interactive sandbox launch controls.
- [ ] **PWA / Offline Audit:** Browser DevTools Application panel confirming `manifest.webmanifest`, local PNG/ICO icons, and zero external network requests.
