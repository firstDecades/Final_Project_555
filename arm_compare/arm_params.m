function P = arm_params()
%ARM_PARAMS  Every tunable number for the PID+CBF vs MPC comparison lives here.
%
% Units: meters, kilograms, seconds, radians, newton-meters.
% The arm is a planar RRR (3 revolute joints) moving in a vertical plane,
% so gravity acts along -y.

%% ---------------- Arm geometry and mass ----------------
P.L     = [0.5; 0.4; 0.3];      % link lengths [m]
P.m_nom = [3.0; 2.0; 1.0];      % link masses the CONTROLLERS believe [kg]
P.g     = 9.81;                 % gravity [m/s^2]

% The "real" plant is deliberately different from the model the
% controllers use. Link 3 carries an unmodeled 25% payload, and every
% joint has viscous friction the controllers do not know about.
% This mismatch is what separates "accurate in simulation" from
% "accurate on hardware", so keep it on for the comparison.
P.m_plant = P.m_nom .* [1.0; 1.0; 1.25];   % true masses [kg]
P.b_fric  = 0.5;                           % true viscous friction [N*m*s/rad]
P.tau_max = [80; 50; 25];                  % actuator torque limits [N*m]

%% ---------------- Task: move the end effector A -> B ----------------
P.xA = [0.95; 0.25];   % start end-effector position [m]
P.xB = [0.25; 0.95];   % goal end-effector position [m]
P.T_traj = 2.5;        % duration of the min-jerk reference [s]
P.T_sim  = 5.0;        % total simulated time [s]

% Tool angle phi = q1+q2+q3 at start and goal. Chosen so link 3 points
% roughly radially outward, which keeps the arm body away from the
% obstacle. The null-space "posture" reference blends between these.
P.phiA = 0.26;
P.phiB = 1.31;
P.elbow = -1;          % -1 = elbow-up solution (q2 < 0)
P.qA = ik_planar3(P.xA, P.phiA, P.L, P.elbow);
P.qB = ik_planar3(P.xB, P.phiB, P.L, P.elbow);

%% ---------------- Obstacle (circle in the arm's plane) ----------------
% The straight line A->B passes 57 mm from the obstacle center, which is
% inside the 120 mm safety radius, so following the reference blindly
% collides. That forces both controllers to make an avoidance decision.
P.obs.c      = [0.64; 0.64];   % center [m]
P.obs.r      = 0.08;           % physical radius [m]
P.obs.margin = 0.04;           % required clearance from the surface [m]
P.obs.R      = P.obs.r + P.obs.margin;   % "keep-out" radius used in constraints

%% ---------------- Timing ----------------
P.dt    = 0.02;   % outer (high-level) control period, 50 Hz, SAME for both
P.n_sub = 10;     % inner loop / plant integration substeps per control period
                  % (inner computed-torque loop runs at 500 Hz)

%% ---------------- Shared limits (applied to BOTH controllers) ----------------
P.u_max = 15;     % joint acceleration command limit [rad/s^2]
P.v_max = 2.5;    % joint velocity limit [rad/s]

%% ---------------- PID + CBF ----------------
% Task-space PID. With the inner loop linearizing the arm, the task error
% obeys e''' + Kd e'' + Kp e' + Ki e = 0, so these gains place a triple
% pole at s = -5: (s+5)^3 = s^3 + 15 s^2 + 75 s + 125.
P.pid.Kp = 75;
P.pid.Kd = 15;
P.pid.Ki = 125;
P.pid.ei_max = 0.05;     % integrator clamp (anti-windup) [m*s]
P.pid.Kpn = 50;          % null-space posture stiffness [1/s^2]
P.pid.Kdn = 14;          % null-space posture damping   [1/s]
P.pid.lambda = 1e-4;     % damping in the damped pseudoinverse
% Second-order (high-order) CBF gains. Larger = lets the arm get closer
% before braking (less conservative); smaller = brakes earlier.
P.pid.a1 = 15;
P.pid.a2 = 15;
P.pid.gam = 10;          % velocity-limit CBF gain [1/s]
P.pid.w_slack = 1e6;     % quadratic penalty on CBF slack
P.pid.f_slack = 1e4;     % linear penalty on CBF slack
P.pid.use_cbf = true;

%% ---------------- MPC ----------------
P.mpc.N   = 20;          % prediction horizon steps
P.mpc.dtp = 0.04;        % prediction step [s]  -> 0.8 s lookahead
P.mpc.Qy  = 2000;        % weight on end-effector tracking error [1/m^2]
P.mpc.Pterm = 10;        % terminal multiplier on Qy
P.mpc.Qv  = 1;           % weight on joint velocity
P.mpc.Qp  = 1;           % weight on posture (null-space-like) error
P.mpc.Rr  = 0.01;        % weight on joint acceleration input
P.mpc.w_slack = 1e7;     % quadratic penalty on obstacle slack
P.mpc.f_slack = 1e5;     % linear penalty on obstacle slack
P.mpc.offset_free = true;   % disturbance estimator (removes steady-state error)
P.mpc.beta = 0.2;           % disturbance low-pass filter gain (0..1)

%% ---------------- Solver ----------------
P.qp_opts = optimoptions('quadprog', 'Display', 'off', ...
    'Algorithm', 'interior-point-convex');
end
