# PID + CBF vs MPC on a spatial 3-DOF arm (MATLAB + Simscape viewer)

## Big picture

This project compares a **PID controller with a control barrier function (CBF) safety filter** against **model predictive control (MPC)** on a spatial 3-DOF arm. The arm has a base that swivels (yaw), a shoulder and an elbow, the same layout as most real manipulators.

In every scenario, the tip follows a straight min-jerk reference from a start point A to a goal point B in 2.5 s. A sphere sits within a few centimeters of that line, well inside the 120 mm keep-out radius. Following the line would therefore collide, and each controller has to choose a way over, under or around the sphere. That choice is the most visible difference between them:

* **PID + CBF** reacts only once the arm gets close: the barrier shoves the arm away at the last moment.
* **MPC** sees the sphere 0.8 s ahead and plans a smooth detour in advance.

The two controllers are compared on **computational speed, path efficiency and positional accuracy**, plus **safety** (clearance to the sphere).

The hierarchy is the same as in the planar project. The top layer (the controller being compared) outputs joint accelerations at 50 Hz. A shared computed-torque loop at 500 Hz uses the nominal model. The plant has a 25% heavier forearm and joint friction that the controllers don't know about.

Simscape Multibody is used **only to view** the motion. The physics and all the comparison numbers come from the MATLAB simulation, which I checked against a Python prototype: with zero torque and no friction, total energy stayed constant to 8 decimal places over 2 s of free swinging, which confirms the dynamics are consistent.

## Quick start

1. Make `arm3d_compare` MATLAB's current folder. Keep it separate from the older planar `arm_compare` folder, because some file names are shared.
2. Open `main_compare.m` and set the scenario near the top:
   ```matlab
   scenario = 1;   % 1 = front sweep, 2 = swing to the back, 3 = low sweep
   ```
3. Run `main_compare`. It prints the results table, saves `comparison_results_3d_scenarioN.csv`, and opens the figures: a rotatable 3D path plot, top and side views, accuracy, clearance and compute time.
4. Type the animation commands below into the Command Window. They use `logs` and `P`, which `main_compare` leaves in the workspace.

Requirements: the Optimization Toolbox (`quadprog`) and R2020a or newer. Simscape Multibody is needed only for the Simscape viewer.

## Animation commands

**MATLAB 3D animation, PID+CBF and MPC side by side at half speed:**
```matlab
animate_arm3d(logs(1:2), P, 0.5)
```

**All four controllers, including the two baselines:**
```matlab
animate_arm3d(logs, P, 0.5)
```

**Save the animation as a video (for presentations):**
```matlab
animate_arm3d(logs(1:2), P, 0.5, 'pid_vs_mpc_3d.mp4')
```

**Simscape Mechanics Explorer, one run at a time:**
```matlab
simscape_playback(logs{1}, P)   % PID+CBF
simscape_playback(logs{2}, P)   % MPC
```

**What the arguments mean:**

* Which runs to show: 1 = PID+CBF, 2 = MPC, 3 = PID (no CBF), 4 = MPC (no dist. est.). For example, `logs([2 3])` shows MPC next to the PID without its safety filter.
* Speed: 1 = real time, 0.5 = half speed, 0.25 = quarter speed.
* `simscape_playback` takes a single run, so it uses curly braces: `logs{2}`, not `logs(2)`.
* Click and drag in the figure to rotate the 3D view while it plays.
* If the arm doesn't move, run the command from the Command Window rather than a Live Script.
* In Mechanics Explorer, use its playback bar to replay or slow down, and its record button to save a video.

**Switching scenarios:** change `scenario = 1;` near the top of `main_compare.m` to 2 or 3 and run it again. The animations always show the scenario that was run last.

## Scenarios

| # | Name | Start A [m] | Goal B [m] | Sphere center [m] | What happens |
|--|----------|-----------|-----------|-----------|------------------------------|
| 1 | Front sweep | (0.60, −0.35, 0.25) | (0.10, 0.65, 0.35) | (0.36, 0.17, 0.27) | Base swings ~110°. Both go **over** the sphere: PID+CBF on the inner side (toward the base), MPC on the outer side. |
| 2 | Swing to the back | (0.55, 0.30, 0.20) | (−0.45, 0.40, 0.40) | (0.04, 0.35, 0.26) | Base swings ~110° so the tip ends up behind the robot. The line passes close to the turret, so the upper arm and forearm both approach the sphere at different moments. |
| 3 | Low sweep | (0.70, −0.20, 0.15) | (0.20, 0.60, 0.15) | (0.45, 0.20, 0.185) | Sphere sits just above a low path. The controllers pick **opposite** routes: PID+CBF ducks **under** it on the inside, MPC goes **over** it on the outside. |

The sphere radius is 80 mm and the required clearance is 40 mm in every scenario. To make your own scenario, add a `case 4` to `arm3d_params.m` with `P.xA`, `P.xB` and `P.obs.c`. Keep every point within reach: the horizontal distance from the base and the height above the shoulder (0.30 m) must combine to less than 0.95 m, and avoid points almost directly above the base.

## Expected results

These numbers come from a Python prototype of the same code, using an interior-point QP solver of the same kind quadprog uses. Path, accuracy and clearance in MATLAB should land very close. Compute times will be higher in MATLAB because of quadprog's per-call overhead, but the ranking should hold.

### Main comparison: PID + CBF vs MPC

| Metric | Scen. 1 PID+CBF | Scen. 1 MPC | Scen. 2 PID+CBF | Scen. 2 MPC | Scen. 3 PID+CBF | Scen. 3 MPC |
|---|---|---|---|---|---|---|
| Path length / straight line | 1.22 | **1.04** | 1.17 | **1.04** | 1.31 | **1.13** |
| RMS tracking during motion | 92 mm | **26 mm** | 71 mm | **23 mm** | 141 mm | **41 mm** |
| Final error | 0.72 mm | **0.01 mm** | 0.46 mm | **0.01 mm** | 0.65 mm | **0.00 mm** |
| Settling to 2 mm | 4.48 s | **2.68 s** | 3.66 s | **2.62 s** | 3.82 s | **2.56 s** |
| Min clearance (40 mm req.) | 39.8 mm | 39.9 mm | 39.9 mm | 39.3 mm | 38.6 mm | 38.8 mm |
| Mean compute per call | **~0.9 ms** | ~5 ms | **~0.9 ms** | ~5.4 ms | **~1.0 ms** | ~5.7 ms |

### Baselines (why the results look this way)

| Metric | Scen. 1 | Scen. 2 | Scen. 3 |
|---|---|---|---|
| PID (no CBF): min clearance | −38 mm (collision) | −32 mm (collision) | −78 mm (collision) |
| MPC (no dist. est.): final error | 15.9 mm | 17.4 mm | 11.5 mm |

* **The CBF is what keeps the PID safe.** Without it, the PID drives straight through the sphere in every scenario.
* **The disturbance estimator is what makes the MPC accurate.** Without it, MPC has no integral action, so the unmodeled payload and friction leave it 1 to 2 cm short of the goal.
* **Clearances a millimeter or so under 40 mm** come from checking the constraint at discrete time steps and, for MPC, from linearizing the distance. Report them as "at the margin", not as failures of either method. Adding a few millimeters to `P.obs.margin` closes the gap.

### What to take from it

1. **Computational speed:** PID+CBF is about 5 to 6× faster in every scenario. Its QP has 4 variables, while the MPC's has 61 and must be re-linearized at 20 future poses every step.
2. **Path efficiency:** MPC is consistently shorter, because it starts the detour early instead of reacting at the last moment.
3. **Positional accuracy:** MPC tracks the reference 3 to 4× more closely during the motion and settles about 1 to 2 s sooner. Both end with sub-millimeter final error.
4. **Route choice:** this is something the planar version couldn't show. Scenario 3 is the clearest case: the reactive CBF takes whichever escape direction the local gradient points to (under the sphere), while MPC's look-ahead picks a different route (over it).

## Files

| File | Role |
|---|---|
| `main_compare.m` | Runs everything, prints the table, makes the plots |
| `arm3d_params.m` | All parameters |
| `arm3d_point.m` | Position, Jacobian and J̇q̇ of any point on any link |
| `arm3d_dynamics.m` | M(q) and C(q,q̇)q̇ + G(q) for the spatial arm |
| `arm3d_joints.m`, `ik3d.m`, `closest_on_link3d.m` | Kinematics helpers |
| `pid_cbf_step.m` | Task-space PID + high-order CBF QP |
| `mpc_setup.m`, `mpc_step.m` | Condensed LTV-MPC with linearized sphere constraints |
| `simulate_arm.m` | Controller, computed-torque inner loop, RK4 plant |
| `compute_metrics.m`, `plot_results.m` | Evaluation |
| `animate_arm3d.m` | 3D animation in base MATLAB |
| `write_arm3d_urdf.m`, `simscape_playback.m` | Simscape Multibody viewer |

## The math

### Kinematics (`arm3d_point.m`)

Every point on the arm lies in the vertical plane picked by the yaw angle q₁. Inside that plane, a point has horizontal reach r and height z above the shoulder:

* upper arm, distance ℓ from the shoulder: r = ℓ cos q₂, z = ℓ sin q₂
* forearm, distance ℓ from the elbow: r = L₂ cos q₂ + ℓ cos(q₂+q₃), z = L₂ sin q₂ + ℓ sin(q₂+q₃)

The plane is then swung about Z by q₁:

p = [r cos q₁, r sin q₁, h₀ + z]ᵀ

Differentiating:

* ∂p/∂q₁ = [−r sin q₁, r cos q₁, 0]ᵀ. This is the base swinging the point around a circle of radius r.
* ∂p/∂qⱼ = [cos q₁ ∂r/∂qⱼ, sin q₁ ∂r/∂qⱼ, ∂z/∂qⱼ]ᵀ for j = 2, 3.

J̇q̇ is the change in J along the direction q̇. It is computed as a central difference of J taken in that direction, which is accurate to about 10⁻¹⁰ here.

### Dynamics (`arm3d_dynamics.m`)

M = Σ mᵢ J_cᵢᵀ J_cᵢ + J_ωᵢᵀ Iᵢ J_ωᵢ

The yaw joint spins about z = [0, 0, 1]ᵀ. Both pitch joints spin about n = [sin q₁, −cos q₁, 0]ᵀ, the horizontal axis perpendicular to the arm's plane. That gives J_ω₂ = [z n 0] and J_ω₃ = [z n n].

Each link is modeled as a rod pointing along a unit vector e:

Iᵢ = m L²/12 (I − e eᵀ) + m r²/2 e eᵀ

The first term is tumbling end over end; the second is spinning about the rod's own axis.

Gravity G comes from the z row of each center-of-mass Jacobian. Coriolis terms use C q̇ = Ṁ q̇ − ½ ∂(q̇ᵀ M q̇)/∂q, as in the planar version.

A new effect that appears in 3D: when the arm is stretched out, M₁₁ (the base's effective inertia) grows with r², so swinging the base is much harder with the arm extended. The planar arm had nothing like this.

### Controllers

The structure is the same as the planar version, with one simplification. A 3D task on 3 joints leaves no spare freedom, so the PID's null-space posture term and the MPC's posture cost are gone. The tip position fixes the whole arm once the elbow-up branch is chosen. Both controllers watch the upper arm and the forearm against the sphere. Each link uses its single closest point to the sphere center, and the 3D distance gradient is (p − c)ᵀ J_point / ‖p − c‖.

## Simscape viewer: how it works and what to check if it errors

`simscape_playback` writes the arm as a URDF file and imports it with `smimport`, which builds the bodies, frames and colors automatically. URDF is the standard robot description format used by ROS. The script then:

1. switches each revolute joint to "motion provided by input", and
2. drives it with the logged q(t) through From Workspace → Simulink-PS Converter blocks. The converter is set to a 2nd-order input filter because a motion input also needs the angle's first and second derivatives.

After the run, Mechanics Explorer can replay, slow down, change the camera, and record a video.

This part could not be tested here. If it errors:

* **"No revolute joint block named like ..."**: open `arm3d_playback.slx`, check what the imported joint blocks are called, and edit `jointNames` near the top of `simscape_playback.m`.
* **A warning about the converter**: open each Simulink-PS Converter block. On the Input Handling tab choose "Filter input, derivatives calculated", 2nd order, time constant 0.005 s, and set the unit to rad.
* **Anything else**: send me the full error text. The fix is usually a parameter name that differs between MATLAB releases.

## Knobs worth sweeping

* `P.obs.c`: move the sphere. Put it exactly on the line to test for deadlock (local methods like these can get stuck when the obstacle is dead ahead).
* `P.pid.a1, a2`: how conservative the CBF is.
* `P.mpc.N`: the MPC horizon, which trades compute time against path quality.
* Make your own scenario: add a `case 4` in `arm3d_params.m`.
