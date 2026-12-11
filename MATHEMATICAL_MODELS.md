# Mathematical Models & Conventions

All internal mathematics in `src/math/` uses **SI units**: lengths in meters (`m`), angles in radians (`rad`), time in seconds (`s`), masses in kilograms (`kg`), linear velocities in `m/s`, angular velocities in `rad/s`, forces in Newtons (`N`), torques in `N·m`, and inertias in `kg·m²`. Degree conversions occur strictly at UI boundaries.

---

## 1. Standard Denavit–Hartenberg (SDH) Convention

Each link transform from Frame `{i-1}` to Frame `{i}` follows:

$$A_i = \operatorname{Rot}_z(\theta_i)\,\operatorname{Trans}_z(d_i)\,\operatorname{Trans}_x(a_i)\,\operatorname{Rot}_x(\alpha_i)$$

- Revolute joint (`R`): $\theta_i = q_i + \theta_{0,i}$, $d_i = d_{0,i}$.
- Prismatic joint (`P`): $\theta_i = \theta_{0,i}$, $d_i = q_i + d_{0,i}$.
- End-effector pose: $T_0^n(q) = A_1(q_1)\cdots A_n(q_n) \in SE(3)$.

### Robot Presets
- **Planar 2R (`planar-2r`):** 2R educational model ($a_1 = 0.48\text{ m}, a_2 = 0.36\text{ m}$).
- **RRP Spherical (`rrp-spherical`):** 3-DOF R-R-P educational model ($d_1 = 0.36\text{ m}, d_2 = 0.12\text{ m}, d_3 \in [0.20, 0.70]\text{ m}$).
- **RPP Cylindrical (`rpp-cylindrical`):** 3-DOF R-P-P educational model ($d_1 = 0.22\text{ m}, d_2 \in [0.05, 0.55]\text{ m}, d_3 \in [0.02, 0.65]\text{ m}$).
- **SCARA (`scara`):** 4-DOF R-R-P-R educational model ($a_1 = 0.35\text{ m}, a_2 = 0.25\text{ m}, d_1 = 0.38\text{ m}, \alpha_2 = \pi, d_3 \in [0.02, 0.24]\text{ m}, d_4 = 0.06\text{ m}$).
- **PUMA 560 (`puma-560`):** 6R literature Standard DH model (Armstrong, Khatib & Burdick 1986; Corke `mdl_puma560`: $a_2 = 0.4318\text{ m}, a_3 = 0.0203\text{ m}, d_3 = 0.15005\text{ m}, d_4 = 0.4318\text{ m}, d_5 = d_6 = 0$, $0.6718\text{ m}$ visual pedestal below Frame `{0}`).

---

## 2. Inverse Kinematics & Verification

- **Analytical Solvers:** Closed-form branches for Planar 2R (2), RRP (2), RPP (1), SCARA (2 elbow branches, `[X, Y, Z, Yaw]` only), and PUMA 560 (up to 8 branches: 2 Shoulder × 2 Elbow × 2 Wrist Flip).
- **Numerical Solver:** Damped Least-Squares $\Delta q = J^T (J J^T + \lambda^2 I)^{-1} e$ ($\lambda = 0.04$, max 120 iterations, step clamped $[-0.25, 0.25]$).
- **Mandatory FK Verification:** Every candidate solution is re-evaluated through `computeForwardKinematics` using Euclidean position residual and exact $SO(3)$ geodesic rotation error $\arccos\!\big(\operatorname{clamp}((\operatorname{tr}(R_{\text{curr}}^T R_{\text{target}}) - 1)/2, -1, 1)\big)$.

---

## 3. Geometric Jacobian & Singularity Analysis

Expressed in World/Base Frame `{0}` with ordering $[v; \omega] \in \mathbb{R}^6$:
- Revolute column $i$: $J_{v,i} = z_{i-1} \times (o_n - o_{i-1})$, $J_{\omega,i} = z_{i-1}$.
- Prismatic column $i$: $J_{v,i} = z_{i-1}$, $J_{\omega,i} = 0$.
- Task Jacobian singular values $\sigma_i = \sqrt{\lambda_i(J_{\text{task}} J_{\text{task}}^T)}$ computed via cyclic Jacobi eigenvalues (`symmetricEigenvaluesJacobi`).
- Classification: **Singular** if $\text{rank} < m$ or $\sigma_{\min} < 10^{-3}$ or $\kappa > 200$; **Near Singularity** if $\kappa > 35$ or $\sigma_{\min} < 0.03$; otherwise **Nominal**.

---

## 4. General $n$-DOF RNEA Dynamics & Mass Matrix

Using Standard DH link frames `{i}`:
- **Forward sweep ($i = 1 \dots n$):** Initializes $\omega_0 = 0, \alpha_0 = 0, a_{e,0} = -g_0$, propagates link angular velocity/acceleration, origin acceleration (including Coriolis term $2\omega_i \times (\dot{q}_i z_{i-1,\text{in } i})$ for prismatic joints), and COM acceleration $a_{c,i}$.
- **Backward sweep ($i = n \dots 1$):** Computes inertial wrench $(m_i a_{c,i}, I_i \alpha_i + \omega_i \times (I_i \omega_i))$, balances downstream wrench $(f_{i+1}, n_{i+1})$ rotated into `{i}`, and projects onto $z_{i-1,\text{in } i}$ plus viscous + Coulomb friction.
- **Mass Matrix:** $M(q) e_i = \mathrm{ID}(q, 0, e_i, g=0, \tau_f=0)$.
- **Forward Dynamics:** Solves $M(q)\ddot{q} = \tau_{\text{applied}} - C(q,\dot{q})\dot{q} - G(q) - \tau_f(\dot{q})$ via Gaussian elimination with partial pivoting (`solveLinearSystem`).

---

## 5. Trajectories & Closed-Loop RK4 Control

- **Cubic & Quintic Polynomials:** Exact boundary coefficient solutions for 4 (position, velocity) and 6 (position, velocity, acceleration) conditions.
- **Trapezoidal / Triangular LSPB:** Exact piecewise-constant acceleration solved via $t_b = \frac{1}{2}(T - \sqrt{T^2 - 4|\Delta q|/a})$, automatically switching to triangular ($t_b = T/2$) when $|\Delta q| \le v_{\max}^2 / a_{\max}$ and synchronizing multi-joint durations to $T_{\text{sync}}$.
- **PID + Gravity Compensation:** $\tau_{\text{cmd}} = K_p e + K_i \int e\,dt - K_d \dot{q} + G(q)$ with conditional-integration anti-windup and optional clamping to $\pm u_{\max}$, integrated via fixed-timestep RK4 ($\Delta t = 0.004\text{ s}$).

---

## 6. Assumptions & Limitations

- Default link inertial parameters are educational approximations, not manufacturer CAD specifications.
- Coulomb friction uses smooth $\tanh(\dot{q}/\varepsilon)$ ($\varepsilon = 0.02$) during RK4 integration to prevent chattering at $\dot{q} = 0$.
- External end-effector contact wrenches are assumed zero in the current UI.


---

## 7. Dynamics Decomposition, Energy & Power (`src/math/dynamics.ts`)

- **5-Term Torque Decomposition (`computeTorqueDecomposition`):** Evaluates $\tau = M(q)\ddot{q} + C(q,\dot{q})\dot{q} + G(q) + B\dot{q} + \tau_c\operatorname{sgn}(\dot{q})$ with zero-residual consistency against direct RNEA inverse dynamics.
  - *Honesty Note:* RNEA directly returns the generalized velocity-dependent torque vector $C(q,\dot{q})\dot{q}$; individual Christoffel matrix factorizations $C(q,\dot{q})$ are non-unique and intentionally not fabricated.
- **Mechanical Energy & Power (`computeEnergyAndPower`):** Cross-checks joint quadratic kinetic energy $\frac{1}{2}\dot{q}^T M(q)\dot{q}$ against summed per-link translational & rotational kinetic energy $\sum (\frac{1}{2}m_i\|v_{c,i}\|^2 + \frac{1}{2}\omega_i^T I_i \omega_i)$, computes World `{0}` gravitational potential energy $U = -\sum m_i g_0^T p_{c,i}^0$, actuator mechanical power $P_{\mathrm{act}} = \tau^T \dot{q}$, and friction dissipation power $P_f = \tau_f^T \dot{q} \ge 0$.

---

## 8. Cartesian Planning & $SO(3)$ SLERP (`src/math/cartesian.ts`)

- **Boundary Convention:** Waypoints accept `[X, Y, Z]` (m) and intrinsic ZYX Roll-Pitch-Yaw angles ($\mathrm{Rot}_z(\psi)\mathrm{Rot}_y(\theta)\mathrm{Rot}_x(\phi)$), converted immediately into $SO(3)$ rotation matrices before interpolation.
- **Orientation Interpolation:** Uses shortest-arc unit quaternion SLERP ($q_0 \cdot q_1 < 0 \Rightarrow q_1 \leftarrow -q_1$) so orientations remain exact orthogonal matrices ($\det R = +1$, $R^T R = I$) without Euler wrap jumps or gimbal spin.
- **IK Continuity & Failure Reporting:** Sequential IK samples are seeded by the preceding valid joint configuration $q_{k-1}$, selecting the closest FK-verified in-limit branch. Unreachable samples and joint-limit violations are recorded explicitly (`failures`), separated from Jacobian singularity/branch-flip/step warnings (`warnings`).
- **Scope:** Validates `6-DOF` orientation for PUMA 560 (`robotId === 'puma-560'`), 4D yaw for SCARA, and 2D/3D task position for 2/3-DOF arms (while always logging true FK orientation error).

---

## 9. Geometric Collision Detection (`src/math/collision.ts`)

- **Primitives:** Pure math Sphere, Capsule, Axis-Aligned Bounding Box (AABB), and Oriented Bounding Box (OBB, 15-axis SAT + surface distance).
- **Robot Proxies (`buildRobotCollisionProxies`):** Fits conservative capsule approximations along Standard DH joint spans and a base pedestal strictly beneath World `{0}`. Proxies are intentionally conservative educational approximations—they do not match detailed CAD housings and are not certified for physical robot safety.
- **Adjacency Exclusion:** Excludes consecutive links ($|i - j| \le 1$), spherical wrist axes sharing coincident centers, and links separated strictly by zero-length virtual DH frames (e.g. PUMA 560 pedestal to shoulder arm across zero-span Joint 1).
- **Path Validation (`validatePathCollisions`):** Reports first collision sample, colliding links/obstacles, minimum signed clearance, and collision-free %. Autonomous joint-space obstacle-avoidance planning is implemented separately via RRT and PRM in `src/math/planners.ts`.

---

## 10. Computed-Torque & Operational-Space Inertia (`src/math/advancedControl.ts`)

- **Computed-Torque Control Law:**
  $$\tau = \hat{M}(q)\big[\ddot{q}_d + K_d(\dot{q}_d - \dot{q}) + K_p(q_d - q)\big] + \hat{C}(q,\dot{q})\dot{q} + \hat{G}(q) + \hat{F}(\dot{q})$$
  Executed under fixed-timestep RK4 ($\Delta t = 0.004\text{ s}$ for 2–3 DOF, $\Delta t = 0.002\text{ s}$ for 4–6 DOF in UI comparisons) with actuator saturation clamping and selectable plant-vs-controller inertial mismatch scaling (`controllerMassScale`).
- **Operational-Space Inertia (`analyzeOperationalSpaceInertia`):** Computes $\Lambda(q) = [J(q) M(q)^{-1} J(q)^T]^{-1}$ over the task-relevant geometric Jacobian rows, inspecting mobility matrix eigenvalues and applying $\lambda = 10^{-3}$ Tikhonov damping cleanly when singular ($\lambda_{\min} < 10^{-5}$ or $\kappa > 10^4$). Unconstrained + unilateral wall Cartesian impedance interaction is simulated in `src/math/impedance.ts`.

---

## 11. Multi-Robot World Composition & Handover (`src/math/multiRobot.ts`)

- **World Frame Bridge:** Each `RobotInstance` defines a 6-DOF base pose $(x, y, z, \text{roll}, \text{pitch}, \text{yaw})$ forming $T_W^0$. End-effector world pose is $T_W^{\text{tool}}(q) = T_W^0 \, T_0^n(q)$; World IK transforms any target $T_W^{\text{target}}$ into base frame via $T_0^{\text{target}} = (T_W^0)^{-1} T_W^{\text{target}}$.
- **Handover & Simplified Attachment:** Dual PUMA 560 collaboration uses mutually reachable angled transfer poses at $[0, 0, 0.56]\text{ m}$ ($R_A = \mathrm{RPY}(0, 0.62\pi, 0)$, $R_B = \mathrm{RPY}(0, -0.62\pi, 0)$) and tabletop pick/place poses at $z_W = 0.16\text{ m}$ to keep PUMA 560 wrist pitch $q_5$ strictly within $[-100^\circ, +100^\circ]$. Object attachment stores a rigid relative offset $T_{\text{ee}}^{\text{obj}} = (T_W^{\text{ee}})^{-1} T_W^{\text{obj}}$; soft-contact slip, bilateral dynamic handover wrench coupling, and finger deformation are explicitly omitted.

---

## 12. Grasp Planning & Antipodal Friction Analysis (`src/math/multiRobot.ts`)

- **Grasp Synthesis:** Evaluates `top-down`, `parallel-jaw`, and `side` candidate transforms $T_W^{\text{grasp}} = T_W^{\text{obj}} T_{\text{obj}}^{\text{grasp}}$ with pre-grasp/retreat offsets, jaw-stroke clearance (`minJawWidthMm`), and World IK verification.
- **Educational Limitations:** `analyzeSimplifiedGrasp` models a planar two-contact antipodal wrench balance against gravity ($\Sigma f_{\text{max}} \ge mg$, friction cone $\theta \le \arctan \mu$); it is not full 6D Ferrario–Canny grasp wrench space optimization or deformable finger FEA.

---

## 13. Kinematic Calibration (`src/math/calibration.ts`)

- **Levenberg–Marquardt Solver:** Estimates link DH perturbations $\Delta\phi = [\Delta\theta_i, \Delta d_i, \Delta a_i, \Delta\alpha_i]$ from synthetic calibration poses $\{T_W^n\}$ using central finite-difference parameter Jacobians $J_\phi$ and adaptive-damping normal equations $(J_\phi^T J_\phi + \lambda \operatorname{diag}) \delta = -J_\phi^T r$.
- **Identifiability Diagnostics:** SVD/eigen-decomposition of $J_\phi^T J_\phi$ detects unobservable or collinear parameters (e.g. redundant final tool roll vs. base offset on sparse/ill-conditioned pose sets).

---

## 14. Cartesian Impedance & Virtual Contact Wall (`src/math/impedance.ts`)

- **Impedance Control Law:** Computes desired vs. actual translational tracking force $F_{\text{imp}} = K_x(x_d - x) + D_x(\dot{x}_d - \dot{x})$ plus unilateral spring-damper wall contact reaction $F_{\text{wall}} = k_{\text{env}} p_n - d_{\text{env}} v_n$ when penetrating a plane $n \cdot (x - p_0) < 0$, projected onto joint torques $\tau = J_v(q)^T (F_{\text{imp}} + F_{\text{wall}}) + G(q) - B_j \dot{q}$ inside a fixed-step RK4 integrator. Explicitly rejects unstable high-stiffness / coarse-step configurations.

---

## 15. Seeded Sensor Models & Kalman Filtering (`src/math/sensors.ts`)

- **Noise Synthesis:** Deterministic Mulberry32 PRNG + Box–Muller Gaussian noise combined with constant bias, uniform ADC/encoder quantization, discrete sample-rate zero-order hold, and integer-step latency.
- **2-State Constant-Velocity Kalman Filter:** Tracks state $\hat{x}_k = [q_k, \dot{q}_k]^T$ with process covariance $Q$ and scalar position measurement covariance $R$, reducing velocity jitter substantially relative to raw backward finite differences $\Delta q / \Delta t$.

---

## 16. Sampling-Based Joint-Space Planning (`src/math/planners.ts`)

- **RRT & PRM:** Both sample joint space $q \in [q_{\min}, q_{\max}]$ deterministically with seeded randomness and validate continuous edges against `validatePathCollisions` using the same conservative DH capsule proxies and environment obstacles as Milestone 8. Valid paths undergo iterative randomized shortcut smoothing (with full edge re-validation).
- **Probabilistic Completeness:** Because RRT and PRM are probabilistically complete within finite sample/iteration budgets (`maxIterations` / `numSamples`), obstructed or ultra-narrow corridors can terminate cleanly with a documented failure diagnostic rather than hanging.

---

## 17. Differential-Drive Kinematics & RK4 Integration (`src/math/mobileRobot.ts`)

- **Kinematic Model:** For wheel radius $r > 0$, wheel track $L > 0$, left/right angular speeds $(\omega_L, \omega_R)$, and planar pose $(x, y, \theta)$ in World `{W}`:
  $$v = \frac{r}{2}(\omega_R + \omega_L), \qquad \omega = \frac{r}{L}(\omega_R - \omega_L), \qquad \begin{bmatrix}\dot{x}\\\dot{y}\\\dot{\theta}\end{bmatrix} = \begin{bmatrix}v\cos\theta\\v\sin\theta\\\omega\end{bmatrix}$$
- **Integration & Constraints:** Integrated with fixed-step 4th-order Runge-Kutta (`stepDiffDriveRK4`) with angle wrapping $\theta \in (-\pi, \pi]$ and uniform wheel/linear/angular clamping. Invalid geometry ($r \le 0, L \le 0, \Delta t \le 0$) is rejected explicitly.

---

## 18. 2D LiDAR & Occupancy Grid Mapping (`src/math/lidar.ts`, `src/math/occupancyGrid.ts`)

- **Ray Casting:** Evaluates analytic beam intersection distance $t \in [r_{\min}, r_{\max}]$ against wall segments, axis-aligned rectangles (slab test), and circles from transformed world sensor origin $T_W^B T_B^S$. Applies deterministic Mulberry32 + Box–Muller range noise and configurable invalid beam dropout probabilities.
- **Inverse Sensor Model:** Log-odds belief $l_t(m_i) = \operatorname{clamp}(l_{t-1}(m_i) + \ell_{\text{inv}}, l_{\min}, l_{\max})$ updates Bresenham ray cells with free decrement $\ell_{\text{free}} < 0$ and hit endpoints with occupied increment $\ell_{\text{occ}} > 0$, mapping back to occupancy probability via $p(m_i) = (1 + e^{-l_t(m_i)})^{-1}$. Max-range non-hit rays clear free space without marking phantom endpoints.

---

## 19. A* Planning, Smoothing & Pure Pursuit (`src/math/mobilePlanning.ts`)

- **Grid A\*:** Searches over C-space obstacle-inflated occupancy masks ($R_{\text{inflate}} \ge 0$) with selectable unknown-space policy (`allow-unknown` vs `treat-unknown-as-obstacle`) and Octile/Manhattan admissible heuristics. Diagonal steps strictly require both adjacent cardinal neighbors to be free (corner-cutting prevention). Path smoothing tests sub-cell segment traversability before removing intermediate vertices.
- **Pure Pursuit:** Computes signed steering curvature $\kappa = \frac{2\,y_{\text{local}}}{L_d^2}$ and angular rate $\omega = \kappa v$ toward the farthest forward lookahead point along the route within velocity limits.

---

## 20. Wheel Odometry, EKF Localization & SLAM Boundary (`src/math/localization.ts`)

- **3-State EKF:** Tracks $\hat{x}_k = [x_k, y_k, \theta_k]^T$ with covariance $P_k \in \mathbb{R}^{3\times 3}$, propagating biased/noisy wheel encoder increments via Jacobian $F_k = \partial f/\partial x$ and fusing known beacon range-bearing measurements $z = [r, \phi]^T$ via Joseph-form symmetric PSD covariance updates and angle-wrapped innovations.
- **Honesty Boundary (SLAM Foundations vs Full SLAM):** Updating a 2D occupancy grid using ground-truth poses (`src/math/occupancyGrid.ts`) and localizing against known landmarks (`src/math/localization.ts`) serve as educational SLAM foundations—not full simultaneous joint map-pose optimization with unknown map loop closures.

---

## 21. Mobile Manipulation & Typography Conventions (`src/math/mobileManipulation.ts`, `src/components/MathTex.tsx`)

- **Combined Frame Composition:** Places the PUMA 560 base frame at $T_W^{\text{base}}(x_b, y_b, \theta_b)\,T_{\text{base}}^0$, composing $T_W^{\text{tool}}(\mathbf{x}_b, q) = T_W^{\text{base}}\,T_{\text{base}}^0\,T_0^6(q_{\text{arm}})$ and checking both 2D mobile footprint clearances and 3D DH capsule proxies (`validateMobileManipCollisions` — educational approximations only).
- **Typography Standard:** All UI and Academy equations render offline through locally bundled KaTeX (`EquationBlock`, `MathTex`, `MathRichText`) using explicit source/destination frame notation $T_{\text{from}}^{\text{to}}$, upright operators ($\det$, $\operatorname{tr}$, $\operatorname{SLERP}$), standard inverse/transpose superscripts, and compact symbol legends below complex blocks.

---

## 22. Pinhole Camera Model, Classical CV & 3D Localization (`src/math/camera.ts`, `src/math/imageProcessing.ts`, `src/math/vision.ts`, `src/math/objectPose.ts`)

- **Optical Frame Convention (`{C}`):** Aligns $+X_c$ right in the image plane, $+Y_c$ downward along rows, and $+Z_c$ forward along depth, composed with robot mounts via $T_W^C = T_W^{\text{mount}}\,T_{\text{mount}}^C$ and inverted via rigid inverse $T_C^W = (T_W^C)^{-1}$. Points with $Z_c \le 0$ are explicitly rejected.
- **Projection & Back-Projection:** Forward projection obeys $u = f_x(X_c/Z_c) + c_x$, $v = f_y(Y_c/Z_c) + c_y$. Given metric depth $Z_c > 0$, centroid $(\bar{u}, \bar{v})$ lifts to $p^C = Z_c[(\bar{u}-c_x)/f_x,\; (\bar{v}-c_y)/f_y,\; 1]^T$ and $p^W = R_{WC} p^C + t_{WC}$. Calibration verification measures RMS pixel distance against forward-projected checkerboard grids.
- **Classical Perception Boundary:** Implements Gaussian $3\times 3$, Median $3\times 3$, integral-image adaptive thresholding, Sobel/Canny edges, circular wraparound HSV masks, and 8-connected blob descriptors ($C = 4\pi A/P^2$). Explicitly operates as deterministic classical CV with transparent sensitivity limits under severe glare or heavy occlusion—without neural weights or cloud inference APIs.

---

## 23. Visual Servoing (`src/math/visualServoing.ts`)

- **Interaction Matrix ($L_s$) & Control Laws:** IBVS maps normalized coordinates $(x, y) = ((u-c_x)/f_x, (v-c_y)/f_y)$ at depth $Z_c$ through the $2\times 6$ point interaction matrix $L_s(u, v, Z_c)$ so camera twist $v_c = -\lambda L_s^+ (s - s^*)$ drives pixel error exponentially toward zero. PBVS closes the loop on reconstructed $SE(3)$ translational/rotational error in camera frame. Both map into manipulator joint rates $\dot{q} = J_e^+ \operatorname{Ad}_{EC} v_c$ with Levenberg–Marquardt damping, joint-rate clamping, and explicit termination on `fov-loss`, `invalid-depth`, or `singularity`.

---

## 24. Behavior Trees, Assembly Verification & Integrated Mission (`src/math/behaviorTree.ts`, `src/math/assembly.ts`, `src/math/robotMission.ts`)

- **Behavior Trees vs FSM:** Deterministic hierarchical tick evaluation across `Sequence`, `Selector`, `Condition`, `Action`, `Wait`, `Retry`, and `Timeout` nodes returns explicit `{idle, running, success, failure, cancelled}` status values on deterministic blackboard context, paired with a companion FSM trace.
- **Assembly Honesty Boundary & Autonomous Execution:** Assembly verification (`verifyAssemblyPlacement`) evaluates rigid-body geometric Euclidean distance $\|p_{\text{placed}} - p_{\text{target}}\|_2 \le \varepsilon_{\text{pos}}$ and color/slot correspondence upon release; elastic deformation and press-fit friction physics are not simulated. The integrated mission couples live perception, $A^*$ grid navigation, Pure Pursuit base tracking, collision-checked PUMA 560 IK (`evaluateRobotInstanceCollisions`), payload stow, destination delivery, and injected fault guards.

---

## 25. Smart Factory Discrete-Event Simulation, Conveyors, Scheduling & OEE (`src/math/factory/`, `src/simulation/`)

- **Factory Layout & Workstations:** All conveyors, racks, bins, and robot pedestals share Z-up Factory World `{F}` via rigid transforms $T_F^{\text{ws}} = \operatorname{SE}(3)(x_w, y_w, z_w, \theta_w)$. Workstations execute continuous multi-joint trajectories generated from `planMultiJointTrajectory` and FK/IK reach checks rather than instantaneous pose teleportation.
- **Conveyor Kinematics & Sensors:** Belt travel progresses fixed-step via $s_k(t+\Delta t) = \operatorname{clamp}(s_k + v_{\text{belt}}\Delta t)$ constrained behind leading parts by minimum spacing $d_{\min}$. Rising-edge triggers occur deterministically when $|s_k - s_{\text{sens}}| \le \delta_{\text{beam}}$ or occupancy exceeds belt capacity (`jam`).
- **Discrete-Event Queue & Scheduling:** Events sort deterministically by $(t, \text{seq})$ under bounded per-step processing (`MAX_EVENTS_PER_STEP = 128`). Predecessor-gated operations dispatch under configurable `FCFS`, `SPT`, `EDD`, or `PRIORITY` rules tied to identical Mulberry32 seeds.
- **Educational OEE & Technical Honesty Boundaries:** $\text{OEE} = \text{Availability} \times \text{Performance} \times \text{Quality}$ computes ratios directly from simulated operating time, downtime, ideal unit cycle time, and accepted vs total processed units. Vision inspection pairs pinhole HSV segmentation + connected components with configurable synthetic defect injection; the studio explicitly avoids claiming certified industrial PLC hardware, OPC-UA fieldbus determinism, ISO safety-rated light curtains, or mechanical press-fit deformation physics.

---

## 26. Virtual PLC Scan Model, Timers, Counters, Analog Scaling & Interlocks (`src/math/plc/`, `src/simulation/plc/`)

- **Deterministic 7-Step Scan Cycle:** At fixed simulation step $\Delta t_{\text{scan}}$, the runtime freezes field inputs and forced overrides into `inputSnapshot`, evaluates series/parallel Ladder ASTs sequentially top-to-bottom (`executeLadderProgramScan`), updates internal `%MX` memory, `P_TRIG`/`N_TRIG` edge states, timers, counters, FBD DAG, and SFC steps, gates permitted `%QX` coils against operational interlocks, steps trajectory-backed robot programs, and records virtual scan telemetry. Stopped or faulted PLCs clear motor/actuator outputs cleanly.
- **Timers & Counters (`timersCounters.ts`):** `TON` integrates `ET = min(PT, ET + dt)` while `IN=1` (`Q = ET >= PT`); `TOF` sustains `Q=1` after falling edge until `ET >= PT`; `TP` triggers a fixed non-retriggerable `PT` pulse on rising edges; `CTU`/`CTD`/`CTUD` count strictly on scan-level rising edges with explicit Reset/Load priority.
- **Educational Scope Honesty:** Analog `0–10 V` / `4–20 mA` scaling (including `< 3.6 mA` wire-break flags), software interlock latches, 17-block FBD DAG subset, virtual microsecond proxies, and educational robot instructions are strictly simulated classroom models—NOT full IEC 61131-3 ST/IL compliance, physical EtherCAT/Profinet fieldbus communication, or SIL/PL-rated functional safety hardware.

---

## 22. Industrial Communication Networks, SCADA & Distributed Automation Models (Milestone 14)

- **IPv4 32-Bit & CIDR Subnetting:** $I = o_3 \cdot 2^{24} + o_2 \cdot 2^{16} + o_1 \cdot 2^8 + o_0$; subnet mask $M_p = (\text{0xFFFFFFFF} \ll (32-p)) \ggg 0$; network $N = I \land M_p$, broadcast $B = N \lor (\neg M_p)$, usable hosts $2^{32-p} - 2$ for $p \le 30$.
- **Shortest-Latency Routing & Failover:** Evaluates Dijkstra path latency $\sum (L_e + w_{\text{backup}})$ strictly over `available` links and `online` endpoints so Ring/redundant topologies fail over automatically on primary link loss without creating silent infinite loops.
- **Modbus TCP & RTU Framing + CRC-16 (`0xA001`):** Modbus TCP wraps `[TxID, 0, Len, UnitID]` around PDU (`FC01–06`, `FC15–16`). Modbus RTU computes standard bitwise CRC-16/MODBUS ($\text{poly} = \text{0xA001}$, $\text{init} = \text{0xFFFF}$, little-endian `[Lo, Hi]`) and approximates character duration $t_{\text{char}} = (1 + N_{\text{data}} + N_{\text{parity}} + N_{\text{stop}}) / R_{\text{baud}}$ and silence interval $T_{3.5} = \max(3.5\, t_{\text{char}}, 1.75\text{ ms})$.
- **OPC UA & SCADA Quality Semantics:** Tags evaluate `Bad` on device/link unreachability, `Stale` when $(t - t_{\text{upd}}) > T_{\text{stale}}$, and `Good` on validated updates. Distributed PLC handshakes enforce watchdog hold when cross-PLC link timeouts surpass `2.5 s`.
- **In-Memory Historian Compression:** Supports fixed-interval `Periodic` logging and `COV Deadband` archival triggering when $|x(t) - x_{\text{last}}| \ge D_{\text{deadband}}$ or data quality transitions.
- **Explicit Educational Boundaries:** All Ethernet switches, serial RS-485 timing, CRC-16 error rejection, Modbus TCP/RTU protocols, OPC UA address-space nodes/subscriptions, in-memory historians, and defensive OT cybersecurity rules run deterministically in browser memory—explicitly NOT physical COM/UART ports, certified IEC 62541 OPC UA servers, Modbus Organization conformance hardware, persistent external SQL/TSDB clusters, or real offensive security tools.

---

## 23. Signal Processing, System Identification, Optimization & Uncertainty Models (Milestone 16)

- **Digital Filters & Fourier Conventions:** Bilinear 2nd-order Butterworth LPF pre-warps cutoff $\omega_a = \tan(\pi f_c / f_s)$ (`f_c < f_s / 2`). DFT computes $X[k] = \sum_{n=0}^{N-1} w[n]x[n]e^{-j 2\pi kn/N}$ with single-sided scaling $2 / (N \cdot g_{\text{coh}})$, frequency resolution $\Delta f = f_s / N$, and Nyquist bound $f_{\text{nyq}} = f_s / 2$.
- **Regression & Nonlinear Identification:** Linear ridge solver evaluates $\hat{\theta} = (X^T W X + \lambda I)^{-1} X^T W y$. Iterative Levenberg–Marquardt updates $(J_k^T J_k + \lambda_k \operatorname{diag}(J_k^T J_k))\Delta\theta = J_k^T (y - \hat{y}_k)$ within box bounds using numerical output Jacobian columns; Jacobi eigenvalues of $J^T J$ yield singular values $\sigma_i$, rank, condition number $\kappa$, and normalized parameter correlation warnings.
- **Constrained Optimization:** Supports Gradient Descent, regularized Damped Newton, Coordinate Descent, Nelder–Mead Simplex, and Bounded Golden-Section 1D directly over real RNEA dynamics and closed-loop RK4 objectives while strictly rejecting infeasible candidates (`bestFeasible === false` reports `INFEASIBLE`).
- **Uncertainty & Sensitivity:** Seeded Mulberry32 draws from Uniform, Normal (Box–Muller), and Triangular tolerances propagate through FK, RNEA, Sensor, and Diff-Drive models, computing percentiles `[p05, p95]` and mean `95% CI` ($\bar{y} \pm 1.96 s/\sqrt{N}$). Central/forward finite differences guard against $|\delta| < 10^{-8}$ IEEE-754 cancellation and evaluate lagged persistent excitation ($D$-optimality $\log\det(X^T X + \epsilon I)$).
- **Numerical & Hardware Boundaries:** Synthetic DAQ, identified lumped ODEs, seeded Monte Carlo ensembles, and technical print reports are classroom computational tools — NOT calibrated laboratory DAQ hardware or empirical experimental validation.
