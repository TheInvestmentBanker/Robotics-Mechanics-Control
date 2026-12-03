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
6. **Interactive Robotics Learning Academy (`src/academy/`, `src/components/AcademyViews.tsx`)**
   - 7 modules (58 lessons including Dynamics Decomposition, Cartesian SLERP, Collision Proxies, Computed-Torque, and Operational-Space Inertia), 14 guided experiments, 30+ assessment questions, local progress persistence, and JSON/CSV/print-ready lab reports.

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
- Production builds register [`public/sw.js`](./public/sw.js) alongside [`public/manifest.webmanifest`](./public/manifest.webmanifest) and vector app icon [`public/icon.svg`](./public/icon.svg).
- All fonts rely on system UI/monospace stacks plus locally bundled KaTeX `.woff2` assets—zero requests go to external font or CDN hosts.
- Vite dev mode does not register the service worker so HMR stays fast and predictable.

---

## Portfolio Screenshot Checklist

When preparing presentation slides or portfolio screenshots from a live run of `npm run dev`:
- [ ] **Workbench Hero View:** PUMA 560 in 3D canvas with link frames toggled on and Forward Kinematics matrix open.
- [ ] **Guided Demo Overlay:** Stage 4 (Inverse Kinematics) showing multiple FK-verified branch pills overlaid cleanly on the PUMA 560 viewport.
- [ ] **Closed-Loop Control Plot:** Stage 7 / Control tab showing actual vs. reference tracking curves, torque saturation bounds, and RMS tracking error.
- [ ] **Academy Module View:** A lesson in `Academy` mode displaying KaTeX derivations and interactive sandbox launch controls.
- [ ] **PWA / Offline Audit:** Browser DevTools Application panel confirming `manifest.webmanifest`, local SVG icon, and zero external network requests.
