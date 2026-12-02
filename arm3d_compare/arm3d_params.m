function P = arm3d_params(scenario)
%ARM3D_PARAMS  Every tunable number for the 3D PID+CBF vs MPC comparison.
%   P = arm3d_params(1)   front sweep over a sphere (default)
%   P = arm3d_params(2)   big base swing toward the back
%   P = arm3d_params(3)   low sweep near the floor
%
% The arm is a spatial 3-DOF "anthropomorphic" arm, like most real
% manipulators:
%   joint 1 (yaw)      : the turret swivels about the vertical Z axis
%   joint 2 (shoulder) : the upper arm pitches up and down
%   joint 3 (elbow)    : the forearm pitches relative to the upper arm
% Angle conventions: q2 = 0 means the upper arm is horizontal, positive q2
% raises it. q3 is measured from the upper arm, so the forearm's absolute
% pitch is q2 + q3. Elbow-up postures have q3 < 0.
%
% Units: meters, kilograms, seconds, radians, newton-meters. Z is up.

%% ---------------- Geometry and mass ----------------
P.h0 = 0.30;          % shoulder height above the base [m]
P.L2 = 0.50;          % upper arm length [m]
P.L3 = 0.45;          % forearm length [m]
P.r_col  = 0.06;      % turret column radius (for its yaw inertia) [m]
P.r_link = 0.03;      % link radius (for inertia about the link's own axis) [m]
P.m_nom  = [2.0; 2.0; 1.2];   % turret, upper arm, forearm masses the CONTROLLERS believe [kg]
P.g = 9.81;

% The "real" plant differs from the controllers' model: a 25% heavier
% forearm (unmodeled payload) and viscous friction on every joint.
P.m_plant = P.m_nom .* [1.0; 1.0; 1.25];
P.b_fric  = 0.5;                 % [N*m*s/rad]
P.tau_max = [60; 60; 30];        % actuator torque limits [N*m]

%% ---------------- Task and obstacle (pick a scenario) ----------------
% Each scenario is a start point A, a goal point B and a sphere center.
% The sphere always sits within a few cm of the straight line A->B, well
% inside the 120 mm keep-out radius, so following the line collides and
% each controller has to choose a way over, under or around it.
if nargin < 1 || isempty(scenario)
    scenario = 1;
end
switch scenario
    case 1
        % Tip sweeps from front-right to the left, base swings ~110 deg.
        % The sphere sits just below the line: both controllers go over it,
        % but on different sides (PID+CBF inner, MPC outer).
        P.scenario_name = 'Front sweep';
        P.xA    = [0.60; -0.35; 0.25];
        P.xB    = [0.10;  0.65; 0.35];
        P.obs.c = [0.36;  0.17; 0.27];
    case 2
        % Base swings ~110 deg so the tip ends up behind the robot (x < 0).
        % The line passes close to the turret, so the upper arm and forearm
        % both get near the sphere at different moments.
        P.scenario_name = 'Swing to the back';
        P.xA    = [0.55;  0.30; 0.20];
        P.xB    = [-0.45; 0.40; 0.40];
        P.obs.c = [0.04;  0.35; 0.26];
    case 3
        % Low, level sweep with the sphere sitting just above the line.
        % The controllers pick opposite routes: PID+CBF ducks under it on the
        % inside, MPC goes over it on the outside.
        P.scenario_name = 'Low sweep';
        P.xA    = [0.70; -0.20; 0.15];
        P.xB    = [0.20;  0.60; 0.15];
        P.obs.c = [0.45;  0.20; 0.185];
    otherwise
        error('Unknown scenario %d (use 1, 2 or 3).', scenario);
end
P.scenario = scenario;
P.T_traj = 2.5;
P.T_sim  = 5.0;
P.elbow  = -1;                          % elbow-up
P.qA = ik3d(P.xA, P, P.elbow);
P.qB = ik3d(P.xB, P, P.elbow);

P.obs.r      = 0.08;
P.obs.margin = 0.04;
P.obs.R      = P.obs.r + P.obs.margin;
P.obs.links  = [2 3];     % links checked against the obstacle (the turret can't reach it)

%% ---------------- Timing and shared limits ----------------
P.dt    = 0.02;    % high-level control period (50 Hz), same for both
P.n_sub = 10;      % inner computed-torque loop at 500 Hz
P.u_max = 15;      % joint acceleration command limit [rad/s^2]
P.v_max = 2.5;     % joint velocity limit [rad/s]

%% ---------------- PID + CBF ----------------
% Triple pole at s = -5: (s+5)^3 = s^3 + 15 s^2 + 75 s + 125
P.pid.Kp = 75;
P.pid.Kd = 15;
P.pid.Ki = 125;
P.pid.ei_max = 0.05;
P.pid.lambda = 1e-4;   % damping in the damped least-squares inverse
P.pid.a1 = 15;         % high-order CBF gains
P.pid.a2 = 15;
P.pid.gam = 10;        % velocity-limit CBF gain
P.pid.w_slack = 1e6;
P.pid.f_slack = 1e4;
P.pid.use_cbf = true;

%% ---------------- MPC ----------------
P.mpc.N   = 20;
P.mpc.dtp = 0.04;
P.mpc.Qy  = 2000;
P.mpc.Pterm = 10;
P.mpc.Qv  = 1;
P.mpc.Rr  = 0.01;
P.mpc.w_slack = 1e7;
P.mpc.f_slack = 1e5;
P.mpc.offset_free = true;
P.mpc.beta = 0.2;

P.qp_opts = optimoptions('quadprog', 'Display', 'off', ...
    'Algorithm', 'interior-point-convex');
end
