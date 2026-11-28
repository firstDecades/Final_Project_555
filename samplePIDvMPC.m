%% Compare PID vs. Nonlinear MPC for Manipulator Obstacle Avoidance
% Required Toolboxes:
% - Robotics System Toolbox
% - Control System Toolbox
% - Model Predictive Control Toolbox
% - Optimization Toolbox

clear; clc; close all;
mpcverbosity('off');

%% 1. Build 2-DOF Planar Manipulator (Robotics System Toolbox)
L1 = 0.5;   % Link 1 length [m]
L2 = 0.5;   % Link 2 length [m]
m1 = 1.5;   % Link 1 mass [kg]
m2 = 1.0;   % Link 2 mass [kg]

robot = rigidBodyTree('DataFormat', 'column', 'MaxNumBodies', 3);
robot.Gravity = [0 -9.81 0]; % Planar motion in X-Y plane

% Link 1
body1 = rigidBody('link1');
joint1 = rigidBodyJoint('joint1', 'revolute');
joint1.JointAxis = [0 0 1];
body1.Joint = joint1;
body1.Mass = m1;
body1.CenterOfMass = [L1/2 0 0];
body1.Inertia = [0.01 0.01 (1/12)*m1*L1^2 0 0 0];
addBody(robot, body1, 'base');

% Link 2
body2 = rigidBody('link2');
joint2 = rigidBodyJoint('joint2', 'revolute');
joint2.JointAxis = [0 0 1];
setFixedTransform(joint2, trvec2tform([L1 0 0]));
body2.Joint = joint2;
body2.Mass = m2;
body2.CenterOfMass = [L2/2 0 0];
body2.Inertia = [0.01 0.01 (1/12)*m2*L2^2 0 0 0];
addBody(robot, body2, 'link1');

% End-Effector Frame
ee = rigidBody('end_effector');
setFixedTransform(ee.Joint, trvec2tform([L2 0 0]));
addBody(robot, ee, 'link2');

%% 2. Task & Obstacle Scenario Setup
Ts = 0.05;          % Controller sample time [s] (20 Hz)
T_sim = 3.0;        % Total simulation time [s]
t_vec = 0:Ts:T_sim;
N_steps = length(t_vec);

% Start and Goal joint configurations [rad]
q_start = [0.20; 0.30];
q_goal  = [1.35; -0.30];

x0 = [q_start; 0; 0];       % Initial state [q1; q2; dq1; dq2]
y_ref = [q_goal; 0; 0];     % Target state

% Single circular obstacle placed directly across the unconstrained path
obsCenter = [0.70; 0.68];   % [x; y] center [m]
obsRadius = 0.12;           % Physical obstacle radius [m]
safetyMargin = 0.03;        % Extra safety buffer for MPC [m]

% Motor torque limits [N*m]
tau_min = [-25; -15];
tau_max = [ 25;  15];

%% 3. Configure Joint-Space PID Controllers (Control System Toolbox)
% Two independent discrete-time PID loops with derivative filtering
pid1_c = pid(45, 15, 12, 0.02);
pid2_c = pid(30, 10,  8, 0.02);

pid1_d = ss(c2d(pid1_c, Ts, 'tustin'));
pid2_d = ss(c2d(pid2_c, Ts, 'tustin'));

%% 4. Configure Nonlinear MPC Controller (MPC + Optimization Toolboxes)
nx = 4; % States: [q1, q2, dq1, dq2]
ny = 4; % Outputs: [q1, q2, dq1, dq2]
nu = 2; % Inputs: [tau1, tau2]

nlobj = nlmpc(nx, ny, nu);
nlobj.Ts = Ts;
nlobj.PredictionHorizon = 12; % 0.6 s look-ahead window
nlobj.ControlHorizon = 4;

% Nonlinear manipulator dynamics
nlobj.Model.StateFcn = @(x, u) armStateFcn(x, u, robot);
nlobj.Model.OutputFcn = @(x, u) x;
nlobj.Model.IsContinuousTime = true;

% Hard actuator torque constraints
for i = 1:nu
    nlobj.MV(i).Min = tau_min(i);
    nlobj.MV(i).Max = tau_max(i);
end

% Cost function weights (prioritize reaching target joint angles smoothly)
nlobj.Weights.OutputVariables = [18, 18, 1.5, 1.5];
nlobj.Weights.ManipulatedVariables = [0.02, 0.02];
nlobj.Weights.ManipulatedVariablesRate = [0.08, 0.08];

% Custom nonlinear inequality constraint for obstacle avoidance
nlobj.Optimization.CustomIneqConFcn = @(X, U, e, data) ...
    obstacleIneqCon(X, U, e, data, L1, L2, obsCenter, obsRadius + safetyMargin);

% Validate NMPC functions before running simulation
validateFcns(nlobj, x0, [0; 0]);

%% 5. Run Closed-Loop Simulation: PID Baseline
X_pid = zeros(nx, N_steps);
U_pid = zeros(nu, N_steps - 1);
X_pid(:, 1) = x0;

x_pid1_state = zeros(size(pid1_d.A, 1), 1);
x_pid2_state = zeros(size(pid2_d.A, 1), 1);

fprintf('Running PID simulation...\n');
for k = 1:(N_steps - 1)
    q_curr = X_pid(1:2, k);
    err = q_goal - q_curr;
    
    % Compute discrete PID torques
    u1 = pid1_d.C * x_pid1_state + pid1_d.D * err(1);
    x_pid1_state = pid1_d.A * x_pid1_state + pid1_d.B * err(1);
    
    u2 = pid2_d.C * x_pid2_state + pid2_d.D * err(2);
    x_pid2_state = pid2_d.A * x_pid2_state + pid2_d.B * err(2);
    
    % Apply physical motor saturation limits
    u_cmd = max(tau_min, min(tau_max, [u1; u2]));
    U_pid(:, k) = u_cmd;
    
    % Integrate true nonlinear arm dynamics over [0, Ts]
    [~, x_ode] = ode45(@(~, x) armStateFcn(x, u_cmd, robot), [0 Ts], X_pid(:, k));
    X_pid(:, k+1) = x_ode(end, :)';
end

%% 6. Run Closed-Loop Simulation: Nonlinear MPC
X_mpc = zeros(nx, N_steps);
U_mpc = zeros(nu, N_steps - 1);
X_mpc(:, 1) = x0;
u_prev = [0; 0];

fprintf('Running Nonlinear MPC simulation (solving constrained OCP at each step)...\n');
tic;
for k = 1:(N_steps - 1)
    [u_opt, ~] = nlmpcmove(nlobj, X_mpc(:, k), u_prev, y_ref');
    U_mpc(:, k) = u_opt;
    u_prev = u_opt;
    
    % Integrate true nonlinear arm dynamics over [0, Ts]
    [~, x_ode] = ode45(@(~, x) armStateFcn(x, u_opt, robot), [0 Ts], X_mpc(:, k));
    X_mpc(:, k+1) = x_ode(end, :)';
end
mpc_elapsed = toc;
fprintf('MPC simulation completed in %.2f s.\n\n', mpc_elapsed);

%% 7. Compute Kinematics & Quantitative Comparison Metrics
ee_pid = zeros(2, N_steps);
ee_mpc = zeros(2, N_steps);
dist_pid = zeros(1, N_steps);
dist_mpc = zeros(1, N_steps);

for k = 1:N_steps
    % Use Robotics System Toolbox forward kinematics for end-effector pose
    T_pid = getTransform(robot, X_pid(1:2, k), 'end_effector');
    T_mpc = getTransform(robot, X_mpc(1:2, k), 'end_effector');
    ee_pid(:, k) = T_pid(1:2, 4);
    ee_mpc(:, k) = T_mpc(1:2, 4);
    
    % Minimum distance from forearm/end-effector to obstacle surface
    dist_pid(k) = minArmObstacleDist(X_pid(1:2, k), L1, L2, obsCenter) - obsRadius;
    dist_mpc(k) = minArmObstacleDist(X_mpc(1:2, k), L1, L2, obsCenter) - obsRadius;
end

% Metrics Calculation
minClearance_pid = min(dist_pid);
minClearance_mpc = min(dist_mpc);

rmse_pid = sqrt(mean(sum((X_pid(1:2, :) - q_goal).^2, 1)));
rmse_mpc = sqrt(mean(sum((X_mpc(1:2, :) - q_goal).^2, 1)));

finalErr_pid = norm(X_pid(1:2, end) - q_goal);
finalErr_mpc = norm(X_mpc(1:2, end) - q_goal);

energy_pid = sum(sum(U_pid.^2, 1)) * Ts;
energy_mpc = sum(sum(U_mpc.^2, 1)) * Ts;

sat_pid = 100 * mean(any(abs(U_pid - tau_max) < 1e-3 | abs(U_pid - tau_min) < 1e-3, 1));
sat_mpc = 100 * mean(any(abs(U_mpc - tau_max) < 1e-3 | abs(U_mpc - tau_min) < 1e-3, 1));

% Print Summary Table
fprintf('=====================================================================\n');
fprintf('                  PID vs. NONLINEAR MPC COMPARISON                   \n');
fprintf('=====================================================================\n');
fprintf('%-32s | %-15s | %-15s\n', 'Metric', 'PID Controller', 'Nonlinear MPC');
fprintf('---------------------------------------------------------------------\n');
fprintf('%-32s | %+12.4f m | %+12.4f m\n', 'Min Obstacle Clearance', minClearance_pid, minClearance_mpc);
fprintf('%-32s | %-15s | %-15s\n', 'Collision Status', ...
    ternary(minClearance_pid < 0, 'COLLISION!', 'SAFE'), ...
    ternary(minClearance_mpc < 0, 'COLLISION!', 'SAFE'));
fprintf('%-32s | %11.4f rad | %11.4f rad\n', 'Joint Tracking RMSE', rmse_pid, rmse_mpc);
fprintf('%-32s | %11.4f rad | %11.4f rad\n', 'Final Goal Error', finalErr_pid, finalErr_mpc);
fprintf('%-32s | %10.2f N^2ms| %10.2f N^2ms\n', 'Control Effort Energy', energy_pid, energy_mpc);
fprintf('%-32s | %13.1f %% | %13.1f %%\n', 'Torque Saturation Rate', sat_pid, sat_mpc);
fprintf('=====================================================================\n');

%% 8. Visualize Workspace Trajectories, Clearance, and Torques
figure('Name', 'PID vs MPC Obstacle Avoidance', 'Position', [100 100 1200 420]);

% Subplot 1: 2D Workspace Trajectory & Arm Postures
subplot(1, 3, 1); hold on; grid on; axis equal;
theta = linspace(0, 2*pi, 100);
fill(obsCenter(1) + obsRadius*cos(theta), obsCenter(2) + obsRadius*sin(theta), ...
    [0.85 0.2 0.2], 'FaceAlpha', 0.85, 'EdgeColor', 'k', 'LineWidth', 1.2);
plot(obsCenter(1) + (obsRadius+safetyMargin)*cos(theta), ...
     obsCenter(2) + (obsRadius+safetyMargin)*sin(theta), 'r--', 'LineWidth', 1);

% Plot ghost arm postures along MPC trajectory
for idx = round(linspace(1, N_steps, 6))
    q_snap = X_mpc(1:2, idx);
    p1 = [L1*cos(q_snap(1)); L1*sin(q_snap(1))];
    p2 = p1 + [L2*cos(q_snap(1)+q_snap(2)); L2*sin(q_snap(1)+q_snap(2))];
    plot([0 p1(1) p2(1)], [0 p1(2) p2(2)], '-', 'Color', [0.2 0.5 0.9 0.25], 'LineWidth', 2);
end

plot(ee_pid(1, :), ee_pid(2, :), 'm--', 'LineWidth', 2.2);
plot(ee_mpc(1, :), ee_mpc(2, :), 'b-',  'LineWidth', 2.5);
plot(ee_mpc(1, 1), ee_mpc(2, 1), 'go', 'MarkerSize', 8, 'MarkerFaceColor', 'g');
plot(ee_mpc(1, end), ee_mpc(2, end), 'ks', 'MarkerSize', 8, 'MarkerFaceColor', 'y');
xlabel('X Position [m]'); ylabel('Y Position [m]');
title('End-Effector Workspace Path');
legend('Obstacle', 'MPC Safety Margin', 'MPC Arm Posture', ...
       'PID Path (Collides)', 'MPC Path (Avoids)', 'Start', 'Goal', 'Location', 'southwest');
xlim([-0.1 1.1]); ylim([-0.1 1.1]);

% Subplot 2: Distance to Obstacle Surface Over Time
subplot(1, 3, 2); hold on; grid on;
plot(t_vec, dist_pid, 'm--', 'LineWidth', 2);
plot(t_vec, dist_mpc, 'b-',  'LineWidth', 2);
yline(0, 'r-', 'Collision Boundary (0 m)', 'LineWidth', 1.5, 'LabelVerticalAlignment', 'bottom');
yline(safetyMargin, 'k:', 'MPC Safety Buffer', 'LineWidth', 1.2);
xlabel('Time [s]'); ylabel('Surface Clearance [m]');
title('Minimum Distance to Obstacle');
legend('PID Clearance', 'MPC Clearance', 'Location', 'best');

% Subplot 3: Joint Torques Over Time
subplot(1, 3, 3); hold on; grid on;
plot(t_vec(1:end-1), U_pid(1, :), 'm--', 'LineWidth', 1.5);
plot(t_vec(1:end-1), U_mpc(1, :), 'b-',  'LineWidth', 2);
plot(t_vec(1:end-1), U_pid(2, :), 'm:',  'LineWidth', 1.5);
plot(t_vec(1:end-1), U_mpc(2, :), 'c-',  'LineWidth', 1.8);
yline(tau_max(1), 'k--', 'Joint 1 Limit');
yline(tau_min(1), 'k--');
xlabel('Time [s]'); ylabel('Motor Torque [N\cdotm]');
title('Control Effort & Saturation');
legend('PID \tau_1', 'MPC \tau_1', 'PID \tau_2', 'MPC \tau_2', 'Location', 'best');

%% ===================== Local Helper Functions =====================

function dxdt = armStateFcn(x, u, robot)
    % Continuous-time nonlinear rigid-body dynamics:
    % M(q)*ddq + C(q,dq)*dq + g(q) = u
    q = x(1:2);
    dq = x(3:4);
    ddq = forwardDynamics(robot, q, dq, u);
    dxdt = [dq; ddq];
end

function cineq = obstacleIneqCon(X, ~, e, ~, L1, L2, obsCenter, minAllowedDist)
    % Nonlinear inequality constraint: cineq <= 0
    % Evaluates clearance at elbow, mid-forearm, and end-effector across horizon
    p = size(X, 1) - 1;
    cineq = zeros(3 * p, 1);
    
    for k = 2:(p + 1)
        q1 = X(k, 1);
        q2 = X(k, 2);
        
        % Elbow position
        p_elbow = [L1*cos(q1); L1*sin(q1)];
        % Mid-forearm position (prevents link body from clipping obstacle)
        p_mid   = p_elbow + 0.5 * [L2*cos(q1 + q2); L2*sin(q1 + q2)];
        % End-effector position
        p_ee    = p_elbow + [L2*cos(q1 + q2); L2*sin(q1 + q2)];
        
        d_elbow = norm(p_elbow - obsCenter);
        d_mid   = norm(p_mid   - obsCenter);
        d_ee    = norm(p_ee    - obsCenter);
        
        idx = (k - 2) * 3;
        % Enforce distance >= minAllowedDist (with slack variable e >= 0)
        cineq(idx + 1) = minAllowedDist - d_elbow - e;
        cineq(idx + 2) = minAllowedDist - d_mid   - e;
        cineq(idx + 3) = minAllowedDist - d_ee    - e;
    end
end

function minDist = minArmObstacleDist(q, L1, L2, obsCenter)
    % Computes minimum distance from sampled points along Link 2 to obstacle center
    p_elbow = [L1*cos(q(1)); L1*sin(q(1))];
    p_ee    = p_elbow + [L2*cos(q(1) + q(2)); L2*sin(q(1) + q(2))];
    
    alphas = linspace(0, 1, 20);
    pts = p_elbow + (p_ee - p_elbow) .* alphas;
    dists = vecnorm(pts - obsCenter, 2, 1);
    minDist = min(dists);
end

function out = ternary(cond, trueVal, falseVal)
    if cond
        out = trueVal;
    else
        out = falseVal;
    end
end