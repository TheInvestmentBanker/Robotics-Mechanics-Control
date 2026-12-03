# Robotics Lab — Interactive Mechanics, Kinematics & Control Studio

An interactive university-level **Robotics Mechanics & Control** engineering workstation and learning academy built with **React 19, TypeScript, Three.js, Zustand, Vite, Tailwind CSS v4, KaTeX, and Vitest**.

Everything executes **100% locally in the browser** with zero paid APIs, zero backend servers, and zero external inference costs (`₹0` operational cost).

---

## Project Objectives

1. Demonstrate university-grade robotics kinematics, differential kinematics, dynamics, trajectory planning, and closed-loop control in software.
2. Connect mathematical derivations directly to interactive 3D manipulators without requiring physical laboratory hardware.
3. Provide structured academic lessons, visual explainers, guided virtual experiments, assessments, and printable/exportable lab reports.

---

## Key Features

### Engineering Workbench
- **5 Serial Manipulators (Standard DH):**
  - `Planar 2R` (2-DOF R-R)
  - `RRP Spherical` (3-DOF R-R-P)
  - `RPP Cylindrical` (3-DOF R-P-P)
  - `SCARA` (4-DOF R-R-P-R)
  - `PUMA 560` (6-DOF 6R with spherical wrist, Armstrong/Khatib/Burdick & Corke Standard DH)
- **Kinematics & Matrix Inspector:**
  - Live `4×4` homogeneous transformation matrices, Direct Matrix Mode with all 16 editable cells, `SE(3)` validation (`R^T R = I`, `det(R) = +1`, bottom row `[0,0,0,1]`), polar decomposition `Project SE(3)`, and matrix multiplication/inversion.
  - **IK Laboratory:** Multi-branch analytical solvers (up to 8 branches on PUMA 560, 2 on Planar 2R / RRP / SCARA), Numerical Damped Least-Squares (DLS) fallback, mandatory FK + SO(3) geodesic verification, and 3D target marker.
  - **Jacobian Laboratory:** `6 × n` geometric Jacobian `[Jv; Jw]` in World `{0}`, joint velocity `q̇` mapping (`V = J q̇`), SVD singular values, numerical rank, manipulability, condition number `κ`, and viewport singularity warnings.
  - **Workspace Analysis:** Deterministic Halton FK sampling (`[50, 3000]` points) rendered via Three.js `BufferGeometry`.
- **Dynamics, Trajectory & Control:**
  - **RNEA Dynamics:** General `n`-DOF Standard-DH Recursive Newton–Euler inverse/forward dynamics, `n × n` mass matrix `M(q)`, gravity vector `G(q)`, Coriolis/centrifugal `C(q, q̇) q̇`, viscous/Coulomb friction, and energy diagnostics.
  - **Trajectory Planning:** Cubic, Quintic, and Trapezoidal/Triangular (LSPB) synchronized multi-joint trajectories with interactive wall-clock 3D playback and SVG plots (`q, q̇, q̈`), plus pure Cartesian straight-line path math (`planCartesianPath`).
  - **Motion Control:** Per-joint PID (`Kp, Ki, Kd`) with derivative-on-measurement, conditional-integration anti-windup, optional RNEA gravity compensation `+G(q)`, actuator effort limits (`N·m` / `N`), and fixed-timestep RK4 (`dt = 4 ms`) simulation.

### Learning Academy & Virtual Experiment Workbench
- **6 Modules, 48 Lessons** covering Foundations, Robot Kinematics, Differential Kinematics, Robot Dynamics, Trajectory Planning, and Robot Control, complete with KaTeX derivations and inline knowledge checks.
- **Interactive Mathematical Visualizers** driven directly by the real `src/math/` engines.
- **10 Guided Virtual Experiments** with live numerical capture and **CSV / JSON / Browser Print (Save as PDF)** lab report exports.
- **Offline Assessment Bank** (MCQ, Multi-Select, Numerical with tolerance, Predict-the-Result, Short Conceptual) and local versioned progress tracking (`localStorage`).

---

## Technology Stack

- **UI & State:** React 19, TypeScript, Tailwind CSS v4, Zustand, Lucide React, KaTeX
- **3D Rendering:** Three.js (`WebGLRenderer`, `OrbitControls`, `RoomEnvironment`)
- **Build & Test:** Vite 8, Vitest 5

---

## Install & Run Locally

**Prerequisites:** Node.js `>= 20` and `npm`.

```bash
# Install dependencies (preserving existing package versions)
npm install --legacy-peer-deps

# Start local development server on http://localhost:3000
npm run dev

# Run TypeScript check
npm run lint

# Run mathematical and regression unit tests
npm test

# Build production bundle into dist/
npm run build
```

---

## Screenshots

- *Engineering Workbench (3D Manipulator Viewport + DH/Matrix Inspector):* `[Placeholder — capture from http://localhost:3000/ Workbench mode]`
- *Learning Academy & Interactive Visualizers:* `[Placeholder — capture from Academy mode]`
- *Virtual Experiments & Control Plots:* `[Placeholder — capture from Experiments / Control tab]`

---

## Current Limitations

- **Educational Dynamic Parameters:** Default link masses, COM locations, inertia tensors, and friction coefficients are illustrative educational approximations rather than commercial manufacturer CAD data.
- **Cartesian Trajectory UI:** Straight-line Cartesian path generation (`planCartesianPath`) is implemented and unit-tested in `src/math/trajectory.ts`, while the UI Trajectory tab currently exposes joint-space trajectories.
- **External Contact Wrenches:** RNEA UI assumes zero external end-effector force/moment wrench (`f_ext = 0, n_ext = 0`).
- **Fonts:** `index.html` links Google Fonts with `system-ui` / monospace CSS fallbacks, so the application remains fully functional offline.

---

## Future Roadmap

- Expose Cartesian straight-line trajectory planning directly in the Trajectory Lab UI.
- Add external end-effector payload/contact wrench inputs in RNEA Dynamics.
- Package as a cross-platform desktop binary (e.g., Tauri or Qt wrapper around the pure `src/math/` core).

---

## License & Attribution

- Educational open-source robotics software project.
- PUMA 560 Standard DH parameters follow published literature benchmarks: Armstrong, Khatib & Burdick (ICRA 1986) and Peter Corke's Robotics Toolbox (`mdl_puma560`).
- KaTeX (`MIT`), Three.js (`MIT`), React (`MIT`), Zustand (`MIT`), and Lucide (`ISC`) are used under their respective open-source licenses.
