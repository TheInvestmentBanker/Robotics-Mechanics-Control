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
- **Path Validation (`validatePathCollisions`):** Reports first collision sample, colliding links/obstacles, minimum signed clearance, and collision-free %. Does *not* perform autonomous obstacle-avoidance motion replanning (RRT/PRM deferred to future work).

---

## 10. Computed-Torque & Operational-Space Inertia (`src/math/advancedControl.ts`)

- **Computed-Torque Control Law:**
  $$\tau = \hat{M}(q)\big[\ddot{q}_d + K_d(\dot{q}_d - \dot{q}) + K_p(q_d - q)\big] + \hat{C}(q,\dot{q})\dot{q} + \hat{G}(q) + \hat{F}(\dot{q})$$
  Executed under fixed-timestep RK4 ($\Delta t = 0.004\text{ s}$ for 2–3 DOF, $\Delta t = 0.002\text{ s}$ for 4–6 DOF in UI comparisons) with actuator saturation clamping and selectable plant-vs-controller inertial mismatch scaling (`controllerMassScale`).
- **Operational-Space Inertia (`analyzeOperationalSpaceInertia`):** Computes $\Lambda(q) = [J(q) M(q)^{-1} J(q)^T]^{-1}$ over the task-relevant geometric Jacobian rows, inspecting mobility matrix eigenvalues and applying $\lambda = 10^{-3}$ Tikhonov damping cleanly when singular ($\lambda_{\min} < 10^{-5}$ or $\kappa > 10^4$). Full operational-space closed-loop Cartesian force control is documented as future work rather than simulated with unverified assumptions.
