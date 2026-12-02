# PID + CBF vs MPC on a 3-DOF planar arm (MATLAB)

## Big picture

A 3-link planar arm moves its end effector from A = (0.95, 0.25) m to B = (0.25, 0.95) m along a shared straight-line, minimum-jerk reference that takes 2.5 s. A circular obstacle sits on that line, so neither controller can simply follow the reference. Each one has to decide how to leave it.

Both controllers use the same hierarchy and differ only in the top layer:

| Layer | Rate | What it does |
|---|---|---|
| High level (the thing being compared) | 50 Hz | Outputs a joint acceleration command u |
| Low level (shared) | 500 Hz | Computed torque: τ = M̂(q) u + ĥ(q, q̇), using the **nominal** model |
| Plant | RK4, 2 ms | True dynamics with a heavier link 3 (+25%) and joint friction the controllers don't know about |

The two controllers being compared:

* **PID + CBF**: a task-space PID chases the reference without knowing about the obstacle. A control barrier function QP then changes its command as little as possible to keep every link outside the keep-out circle.
* **MPC**: looks 0.8 s ahead, plans 20 future accelerations that track the reference while respecting the obstacle, velocity and acceleration limits, applies the first one, and repeats.

Two optional baselines show *why* the results come out the way they do:

* **PID (no CBF)**: the same PID with the safety filter off. It drives straight through the obstacle.
* **MPC (no dist. est.)**: textbook MPC without offset-free correction. It settles about 13 mm short of the goal.

## How to run

1. Put all the .m files in one folder and make it MATLAB's current folder.
2. Run `main_compare`.
3. You'll get a results table in the command window, `comparison_results.csv`, and 4 figures: workspace paths, accuracy, clearance, and compute time.
4. Optional: uncomment the `animate_arms` line at the bottom of `main_compare.m`.

Requirements: the Optimization Toolbox (for `quadprog`), and R2020a or newer (for `boxchart`). Each controller takes a few seconds to simulate.

Every tunable number is in `arm_params.m`.

## Files

| File | Role |
|---|---|
| `main_compare.m` | Runs everything, prints the table, makes the plots |
| `arm_params.m` | All parameters (geometry, mismatch, obstacle, gains, weights) |
| `simulate_arm.m` | Closed loop: controller, then computed-torque inner loop, then RK4 plant |
| `pid_cbf_step.m` | Task-space PID plus high-order CBF safety QP |
| `mpc_setup.m`, `mpc_step.m` | Condensed LTV-MPC with linearized obstacle constraints |
| `arm_point.m` | Position, Jacobian and J̇q̇ of any point on any link |
| `arm_dynamics.m` | M(q), C(q,q̇)q̇ + G(q) |
| `arm_joints.m`, `ik_planar3.m`, `closest_on_link.m` | Kinematics helpers |
| `min_jerk_ref.m`, `posture_ref.m` | The shared reference |
| `compute_metrics.m`, `plot_results.m`, `animate_arms.m` | Evaluation |

## Expected results

I validated the same algorithms in a Python prototype using an interior-point QP solver of the same type quadprog uses. Your MATLAB numbers for path, accuracy and clearance should land very close to these. Compute times will differ in absolute terms because quadprog has more per-call overhead, but the ranking and the rough ratio between the controllers should hold.

| Metric | PID + CBF | MPC | PID (no CBF) | MPC (no dist. est.) |
|---|---|---|---|---|
| Path length / straight line | 1.157 | **1.031** | 1.059 | 1.024 |
| RMS tracking during motion | 73 mm | **19 mm** | 12 mm | 18 mm |
| Final error | 0.32 mm | **0.07 mm** | 0.15 mm | 12.8 mm |
| Settling to 2 mm | 3.34 s | **2.38 s** | 3.26 s | never |
| Min clearance (40 mm required) | **53 mm** | 39.5 mm | −25 mm (collision) | 41 mm |
| Mean compute per call (prototype) | **~1.3 ms** | ~7.5 ms | ~0.1 ms | ~7.5 ms |

### What the results show

1. **Computational speed: PID + CBF wins by roughly 5 to 6×.** Its QP has 4 variables and 9 constraints. The MPC QP has 61 variables and about 180 constraints, and it has to re-linearize 20 future arm configurations every step. Look at the 95th percentile and max columns, not just the mean, and at `overrun_pct`: any call slower than 20 ms would be a missed deadline on real hardware.
2. **Path efficiency: MPC wins.** It sees the obstacle 0.8 s ahead and bends the path gently, just enough to clear it (path only 3% longer than the blocked straight line). The CBF is reactive: it only acts once the arm is close, then brakes and pushes the arm sideways, which makes a wider detour (16% longer).
3. **Positional accuracy: MPC is better during the motion; both reach sub-millimeter final error.** The CBF pulls the arm away from the reference, which is the source of most of its tracking RMS. MPC only reaches the goal precisely because of the disturbance estimator. The "no dist. est." baseline shows that plain MPC has no integral action and settles about 13 mm off under model mismatch, while the PID's Ki term removes the error.
4. **Safety: the CBF holds its margin; the MPC dips about 0.5 mm into it.** MPC only checks the obstacle at its prediction points (every 40 ms) and on a linearized distance, so it can cut slightly inside the margin between checks. The CBF enforces its condition at every 20 ms step on the actual state. The usual fix for MPC is a few millimeters of extra margin. That trade-off (MPC needs constraint tightening, the CBF is conservative) is worth discussing in your write-up.

## The math in each controller

### Shared kinematics (`arm_point.m`)

With absolute link angles θₖ = q₁ + … + qₖ, a point a fraction s along link i is

p = Σₖ ℓₖ [cos θₖ, sin θₖ]ᵀ, where ℓₖ = Lₖ for k < i and ℓᵢ = s·Lᵢ.

Differentiating gives ṗ = J q̇, where column m of J collects ℓₖ [−sin θₖ, cos θₖ]ᵀ for every k ≥ m. Differentiating again gives p̈ = J q̈ + J̇q̇, with J̇q̇ = −Σₖ ℓₖ θ̇ₖ² [cos θₖ, sin θₖ]ᵀ (the centripetal terms).

For the obstacle, each link is watched at its single closest point to the obstacle center (`closest_on_link.m`). That gives one constraint per link instead of dozens of sample points.

### PID + CBF (`pid_cbf_step.m`)

**Nominal PID (task space).** The end-effector error is e = r − p. The PID asks for an end-effector acceleration

a = r̈ + K_d ė + K_p e + K_i ∫e.

With K_p = 75, K_d = 15, K_i = 125, the error obeys a third-order equation with all three poles at s = −5, because (s+5)³ = s³ + 15s² + 75s + 125.

That acceleration is converted to joints with the damped pseudoinverse J# = Jᵀ(JJᵀ + λI)⁻¹:

u_nom = J#(a − J̇q̇) + N(K_pn (q_post − q) − K_dn q̇), with N = I − J#J.

The second term only moves the arm in its null space, which is joint motion that leaves the end effector where it is. The arm has 3 joints but the task is only 2D, so this one leftover degree of freedom has to be controlled. Without the posture term it drifts.

**CBF safety filter.** For each link, the barrier is h = ‖p − c‖² − R² (positive means outside the keep-out circle). Because u is an acceleration, h has relative degree 2: u does not appear in ḣ = 2(p − c)ᵀJq̇. So the filter uses the high-order CBF condition

ḧ + (α₁ + α₂) ḣ + α₁α₂ h ≥ 0, with ḧ = 2‖Jq̇‖² + 2(p − c)ᵀ(J̇q̇ + J u).

This condition is linear in u. Velocity limits are first-order CBFs: −uⱼ + γ(v_max − q̇ⱼ) ≥ 0, plus the mirror image for −v_max. The QP is

min ‖u − u_nom‖² + w δ² + f δ, subject to the CBF rows (each obstacle row relaxed by −δ), |u| ≤ u_max, and δ ≥ 0.

The slack δ only exists so the QP always has a solution. If it is ever above zero, safety was not guaranteed at that step, so it is reported as `max_slack`. α₁ and α₂ set how conservative the filter is: larger values let the arm get closer before braking.

### MPC (`mpc_setup.m`, `mpc_step.m`)

**Prediction model.** After the inner loop, each joint behaves as q̈ = u + d̂, a double integrator. Discretizing exactly with step Δt = 0.04 s:

x_{k+1} = A x_k + B(u_k + d̂), with A = [I, ΔtI; 0, I] and B = [½Δt²I; ΔtI].

**Condensing.** All 20 future states are written as X = S_x x₀ + S_u U. Here U stacks all 60 future accelerations, and the optimizer searches only over U.

**Linearization (LTV-MPC).** The end-effector position and the obstacle distance are nonlinear in q. Both are linearized around q̄ₖ, the previous plan shifted one step forward:

yₖ ≈ fk(q̄ₖ) + J(q̄ₖ)(qₖ − q̄ₖ)
dₖ ≈ d(q̄ₖ) + ∇d(q̄ₖ)(qₖ − q̄ₖ), with ∇d = (p − c)ᵀ J_point / ‖p − c‖.

This turns each step into a QP, and the linearization is redone every 20 ms.

**Cost.**

Σₖ [Q_y ‖yₖ − rₖ‖² + Q_v ‖q̇ₖ‖² + Q_p ‖qₖ − q_post,ₖ‖² + R ‖uₖ‖²], with the terminal term weighted ×10.

**Offset-free correction.** Each step the controller measures d_meas = (q̇ − q̇_prev)/Δt − u_prev, which is the acceleration the model failed to predict. It then low-pass filters this into d̂ and adds d̂ to the prediction. This is what gives the MPC the same kind of integral action the PID gets from K_i.

## Fairness checklist (worth stating in your report)

* Same inner loop, same plant mismatch, same 50 Hz rate, same acceleration and velocity limits.
* Same reference, same posture preference, same keep-out radius.
* Same solver (quadprog, interior-point) for both, so compute-time differences come from the problem size.
* MATLAB's one-time warm-up is excluded (a dummy quadprog call runs first, and each controller's first call is dropped from the statistics).

## Knobs worth sweeping

* `P.pid.a1, a2`: CBF conservativeness. Values of 6, 10, 15 and 25 gave clearances of 125, 69, 52 and 44 mm, and path ratios of 1.20, 1.15, 1.14 and 1.14.
* `P.mpc.N`: horizon length. This is the main driver of MPC compute time; longer horizons give smoother avoidance.
* `P.obs.c`: obstacle position. A direct head-on block can trap either controller in a deadlock. That is a known limitation of local methods (the CBF-QP can create stable equilibria at the obstacle boundary).
* `P.m_plant`, `P.b_fric`: the amount of model mismatch.

## Natural extensions

* Monte Carlo: random obstacle positions and goals, then report the mean and spread of every metric.
* An MPC with a CBF constraint inside the horizon (instead of a distance constraint) for a direct safety-formulation comparison.
* Nonlinear MPC with `nlmpc` (MPC Toolbox) as a third point on the speed vs optimality curve.
