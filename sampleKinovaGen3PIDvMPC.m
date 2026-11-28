%% Kinova Gen3 (3-DOF RRR) PID vs. Nonlinear MPC 3D Obstacle Avoidance
% Required Toolboxes:
% - Robotics System Toolbox (loadrobot, rigidBodyTree, forwardDynamics)
% - Control System Toolbox (discrete PID baseline)
% - Model Predictive Control Toolbox & Optimization Toolbox (fast NMPC)
% - Simscape / Simscape Multibody (3D CAD model space & path playback)

clear; clc; close all;
mpcverbosity('off');

%% 1. Load Kinova Gen3 & Build 3-DOF RRR Spatial Model
[gen3Full, robotData] = loadrobot('kinovaGen3', 'DataFormat', 'column');
gen3Full.Gravity = [0 0 -9.81];
fprintf('Loaded Kinova Gen3 reference (%s)\n\n', robotData.Source);

% Extract a 3-DOF RRR spatial positioning model from Kinova Gen3:
% Keep Joint 1 (Base Yaw), Joint 2 (Shoulder Pitch), and Joint 4 (Elbow Pitch) active;
% replace roll/wrist joints (3, 5, 6, 7) with fixed joints using replaceJoint.
gen3RRR = copy(gen3Full);
activeJointIndices = [1, 2, 4];
revCount = 0;

for i = 1:gen3RRR.NumBodies
    bodyName = gen3RRR.Bodies{i}.Name;
    jnt = gen3RRR.Bodies{i}.Joint;
    if strcmp(jnt.Type, 'revolute')
        revCount = revCount + 1;
        if ~ismember(revCount, activeJointIndices)
            fixedJnt = rigidBodyJoint([jnt.Name '_fixed'], 'fixed');
            % Preserve exact zero-angle transform between parent and child bodies
            T_static = jnt.JointToParentTransform / jnt.ChildToJointTransform;
            setFixedTransform(fixedJnt, T_static);
            replaceJoint(gen3RRR, bodyName, fixedJnt);
        end
    end
end
eeName = gen3RRR.BodyNames{end};

% Precompute static transforms for fast 3D forward kinematics inside NMPC
fkChain = buildFastRRRChain(gen3RRR, eeName);

%% 2. Task & 3D Obstacle Scenario Setup
Ts = 0.05;          % Sample time [s] (20 Hz)
T_sim = 2.5;        % Total duration [s]
t_vec = 0:Ts:T_sim;
N_steps = length(t_vec);

% Start and Goal configurations for active 3-DOF RRR joints [q1; q2; q4] [rad]
q_start = [ 0.55; 0.35; -1.25];
q_goal  = [-0.55; 0.50; -1.15];

x0    = [q_start; 0; 0; 0];   % [q1; q2; q4; dq1; dq2; dq4]
y_ref = [q_goal;  0; 0; 0];

% Motor torque limits [N*m]
tau_min = [-35; -35; -25];
tau_max = [ 35;  35;  25];

%% 3. Run Joint-Space PID Baseline
pid1_d = ss(c2d(pid(55, 18, 14, 0.02), Ts, 'tustin'));
pid2_d = ss(c2d(pid(65, 22, 16, 0.02), Ts, 'tustin'));
pid3_d = ss(c2d(pid(40, 14, 10, 0.02), Ts, 'tustin'));

X_pid = zeros(6, N_steps);
U_pid = zeros(3, N_steps - 1);
X_pid(:, 1) = x0;

s1 = zeros(size(pid1_d.A, 1), 1);
s2 = zeros(size(pid2_d.A, 1), 1);
s3 = zeros(size(pid3_d.A, 1), 1);

fprintf('Running PID baseline simulation...\n');
for k = 1:(N_steps - 1)
    err = q_goal - X_pid(1:3, k);
    
    u1 = pid1_d.C * s1 + pid1_d.D * err(1); s1 = pid1_d.A * s1 + pid1_d.B * err(1);
    u2 = pid2_d.C * s2 + pid2_d.D * err(2); s2 = pid2_d.A * s2 + pid2_d.B * err(2);
    u3 = pid3_d.C * s3 + pid3_d.D * err(3); s3 = pid3_d.A * s3 + pid3_d.B * err(3);
    
    u_cmd = max(tau_min, min(tau_max, [u1; u2; u3]));
    U_pid(:, k) = u_cmd;
    X_pid(:, k+1) = armDiscreteStep(X_pid(:, k), u_cmd, Ts, gen3RRR);
end

% Compute PID 3D end-effector path & place spherical obstacle directly across it
ee_pid = zeros(3, N_steps);
for k = 1:N_steps
    [~, ~, p_ee] = fastKinematics3D(X_pid(1:3, k), fkChain);
    ee_pid(:, k) = p_ee;
end

midIdx       = round(N_steps * 0.48);
obsCenter    = ee_pid(:, midIdx);   % Placed directly on PID's natural 3D path
obsRadius    = 0.085;              % Physical sphere radius [m]
safetyMargin = 0.025;              % NMPC safety buffer [m]

%% 4. Configure & Run Fast Discrete-Time Nonlinear MPC
nx = 6; ny = 6; nu = 3;
nlobj = nlmpc(nx, ny, nu);
nlobj.Ts = Ts;
nlobj.PredictionHorizon = 8;       % 0.40 s look-ahead window
nlobj.ControlHorizon = 2;

% Discrete-time dynamics & output functions
nlobj.Model.IsContinuousTime = false;
nlobj.Model.StateFcn  = @(x, u) armDiscreteStep(x, u, Ts, gen3RRR);
nlobj.Model.OutputFcn = @(x, u) x;

% Hard motor torque limits
for i = 1:nu
    nlobj.MV(i).Min = tau_min(i);
    nlobj.MV(i).Max = tau_max(i);
end

% Cost function weights
nlobj.Weights.OutputVariables          = [22, 22, 22, 1.5, 1.5, 1.5];
nlobj.Weights.ManipulatedVariables     = [0.01, 0.01, 0.01];
nlobj.Weights.ManipulatedVariablesRate = [0.05, 0.05, 0.05];

% Fast 3D spherical obstacle avoidance constraint
nlobj.Optimization.CustomIneqConFcn = @(X, U, e, data) ...
    obstacleIneqCon3D(X, U, e, data, fkChain, obsCenter, obsRadius + safetyMargin);

% Cap SQP solver iterations so each step solves in milliseconds
nlobj.Optimization.UseSuboptimalSolution = true;
nlobj.Optimization.SolverOptions.MaxIterations = 15;
nlobj.Optimization.SolverOptions.StepTolerance = 1e-3;
nlobj.Optimization.SolverOptions.OptimalityTolerance = 1e-3;

X_mpc = zeros(6, N_steps);
U_mpc = zeros(3, N_steps - 1);
X_mpc(:, 1) = x0;
u_prev = gravityTorque(gen3RRR, q_start);

fprintf('Running fast 3D Nonlinear MPC simulation...\n');
tic;
for k = 1:(N_steps - 1)
    [u_opt, ~] = nlmpcmove(nlobj, X_mpc(:, k), u_prev, y_ref');
    U_mpc(:, k) = u_opt;
    u_prev = u_opt;
    X_mpc(:, k+1) = armDiscreteStep(X_mpc(:, k), u_opt, Ts, gen3RRR);
end
mpc_time = toc;
fprintf('Nonlinear MPC finished in %.2f seconds!\n\n', mpc_time);

%% 5. Evaluate 3D Clearances & Quantitative Comparison Metrics
ee_mpc   = zeros(3, N_steps);
dist_pid = zeros(1, N_steps);
dist_mpc = zeros(1, N_steps);

for k = 1:N_steps
    [~, ~, ee_mpc(:, k)] = fastKinematics3D(X_mpc(1:3, k), fkChain);
    dist_pid(k) = minArmSphereDist3D(X_pid(1:3, k), fkChain, obsCenter) - obsRadius;
    dist_mpc(k) = minArmSphereDist3D(X_mpc(1:3, k), fkChain, obsCenter) - obsRadius;
end

minClear_pid = min(dist_pid);
minClear_mpc = min(dist_mpc);
rmse_pid     = sqrt(mean(sum((X_pid(1:3, :) - q_goal).^2, 1)));
rmse_mpc     = sqrt(mean(sum((X_mpc(1:3, :) - q_goal).^2, 1)));
energy_pid   = sum(sum(U_pid.^2, 1)) * Ts;
energy_mpc   = sum(sum(U_mpc.^2, 1)) * Ts;

fprintf('=====================================================================\n');
fprintf('            KINOVA GEN3 (3-DOF RRR) PID vs. NONLINEAR MPC            \n');
fprintf('=====================================================================\n');
fprintf('%-32s | %-15s | %-15s\n', 'Metric', 'PID Controller', 'Nonlinear MPC');
fprintf('---------------------------------------------------------------------\n');
fprintf('%-32s | %+12.4f m | %+12.4f m\n', 'Min 3D Obstacle Clearance', minClear_pid, minClear_mpc);
fprintf('%-32s | %-15s | %-15s\n', 'Collision Status', ...
    ternary(minClear_pid < 0, 'COLLISION!', 'SAFE'), ...
    ternary(minClear_mpc < 0, 'COLLISION!', 'SAFE'));
fprintf('%-32s | %11.4f rad | %11.4f rad\n', 'Joint Tracking RMSE', rmse_pid, rmse_mpc);
fprintf('%-32s | %10.2f N^2ms| %10.2f N^2ms\n', 'Control Effort Energy', energy_pid, energy_mpc);
fprintf('=====================================================================\n\n');

%% 6. Build 3D Simscape Model Space & Path Visualization
if exist('smimport', 'file') == 2
    fprintf('Importing 3-DOF Kinova Gen3 into Simscape Multibody...\n');
    smModelName = 'KinovaGen3_MPC_3D_Space';
    if bdIsLoaded(smModelName)
        close_system(smModelName, 0);
    end
    if exist([smModelName '.slx'], 'file')
        delete([smModelName '.slx']);
    end
    
    warnState = warning('off', 'robotics:manip:urdfimporter:MeshFilesNotFound');
    hSM = smimport(gen3RRR, 'ModelName', smModelName);
    warning(warnState);
    mdl = get_param(hSM, 'Name');
    
    % Dynamically locate World Frame block and its RConn port handle
    wf = find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', ...
        'ReferenceBlock', 'sm_lib/Frames and Transforms/World Frame');
    parentSys = get_param(wf{1}, 'Parent');
    wfPorts   = get_param(wf{1}, 'PortHandles');
    wfRConn   = wfPorts.RConn(1);
    
    % 1) Add 3D Red Spherical Obstacle to Simscape World
    obsTf = [parentSys '/Obstacle_Transform'];
    obsSp = [parentSys '/Obstacle_Sphere'];
    add_block('sm_lib/Frames and Transforms/Rigid Transform', obsTf);
    add_block('sm_lib/Body Elements/Spherical Solid', obsSp);
    setSimscapeTransform(obsTf, obsCenter);
    setSimscapeSphere(obsSp, obsRadius, [0.9 0.15 0.15 0.9]);
    
    tfPorts = get_param(obsTf, 'PortHandles');
    spPorts = get_param(obsSp, 'PortHandles');
    add_line(parentSys, wfRConn, tfPorts.LConn(1), 'autorouting', 'on');
    add_line(parentSys, tfPorts.RConn(1), spPorts.RConn(1), 'autorouting', 'on');
    
    % 2) Add 3D Cyan Path Waypoint Spheres showing the MPC trajectory in Simscape
    markerIndices = round(linspace(1, N_steps, 10));
    for m = 1:length(markerIndices)
        pt = ee_mpc(:, markerIndices(m));
        tfName = sprintf('%s/MPC_Path_Tf_%d', parentSys, m);
        spName = sprintf('%s/MPC_Path_Pt_%d', parentSys, m);
        add_block('sm_lib/Frames and Transforms/Rigid Transform', tfName);
        add_block('sm_lib/Body Elements/Spherical Solid', spName);
        setSimscapeTransform(tfName, pt);
        setSimscapeSphere(spName, 0.012, [0.0 0.75 0.95 1.0]);
        
        pTf = get_param(tfName, 'PortHandles');
        pSp = get_param(spName, 'PortHandles');
        add_line(parentSys, wfRConn, pTf.LConn(1), 'autorouting', 'on');
        add_line(parentSys, pTf.RConn(1), pSp.RConn(1), 'autorouting', 'on');
    end
    
    % 3) Wire MPC Joint Trajectories into Simscape Revolute Joints (Release-Safe)
    revJoints = find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', ...
        'ReferenceBlock', 'sm_lib/Joints/Revolute Joint');
    nJ = min(3, length(revJoints));
    for j = 1:nJ
        jBlk = revJoints{j};
        configureSimscapeRevoluteMotion(jBlk);
        
        q_j   = X_mpc(j, :)';
        dq_j  = X_mpc(j + 3, :)';
        ddq_j = gradient(dq_j, Ts);
        
        wsBlk = sprintf('%s/JointCmd_%d', parentSys, j);
        psBlk = sprintf('%s/SimPS_%d', parentSys, j);
        add_block('simulink/Sources/From Workspace', wsBlk);
        add_block('nesl_utility/Simulink-PS Converter', psBlk, 'Unit', 'rad');
        
        % Automatically detect how this MATLAB release configures Simulink-PS Converter
        dp = get_param(psBlk, 'DialogParameters');
        varName = sprintf('q_mpc_j%d', j);
        if isfield(dp, 'FilteringAndDerivatives')
            % Modern releases: 'provide' accepts [t, q, dq, ddq] directly
            opts = dp.FilteringAndDerivatives.Enum;
            if any(strcmp(opts, 'provide'))
                set_param(psBlk, 'FilteringAndDerivatives', 'provide');
                assignin('base', varName, [t_vec(:), q_j, dq_j, ddq_j]);
            else
                set_param(psBlk, 'FilteringAndDerivatives', 'filter');
                if isfield(dp, 'SimscapeFilterOrder')
                    set_param(psBlk, 'SimscapeFilterOrder', '2');
                end
                assignin('base', varName, [t_vec(:), q_j]);
            end
        else
            assignin('base', varName, [t_vec(:), q_j]);
        end
        set_param(wsBlk, 'VariableName', varName);
        
        pWs = get_param(wsBlk, 'PortHandles');
        pPs = get_param(psBlk, 'PortHandles');
        pJn = get_param(jBlk,  'PortHandles');
        
        add_line(parentSys, pWs.Outport(1), pPs.Inport(1),    'autorouting', 'on');
        add_line(parentSys, pPs.RConn(1),   pJn.LConn(end), 'autorouting', 'on');
    end
    
    set_param(mdl, 'Solver', 'daessc', 'StopTime', num2str(T_sim));
    save_system(mdl);
    fprintf('Simscape model "%s.slx" created! Launching Simscape Mechanics Explorer...\n', mdl);
    sim(mdl);
end

%% 7. Interactive 3D MATLAB CAD Visualization & Telemetry Plots
fig = figure('Name', 'Kinova Gen3 3D Model Space: PID vs MPC', 'Position', [80 80 1280 540]);

% Left Panel: 3D Kinova Gen3 CAD Robot, Spherical Obstacle & Paths
ax3d = subplot(1, 2, 1);
show(gen3RRR, X_mpc(:, 1), 'Parent', ax3d, 'PreservePlot', false, 'Frames', 'off');
hold(ax3d, 'on'); grid(ax3d, 'on');

% Draw physical obstacle sphere (solid red) + safety buffer shell (wireframe)
[sx, sy, sz] = sphere(28);
surf(ax3d, obsCenter(1) + obsRadius*sx, obsCenter(2) + obsRadius*sy, obsCenter(3) + obsRadius*sz, ...
    'FaceColor', [0.85 0.15 0.15], 'EdgeColor', 'none', 'FaceAlpha', 0.85);
surf(ax3d, obsCenter(1) + (obsRadius+safetyMargin)*sx, ...
           obsCenter(2) + (obsRadius+safetyMargin)*sy, ...
           obsCenter(3) + (obsRadius+safetyMargin)*sz, ...
    'FaceColor', 'none', 'EdgeColor', [0.9 0.4 0.4], 'EdgeAlpha', 0.35);

% Plot 3D End-Effector Trajectories
plot3(ax3d, ee_pid(1, :), ee_pid(2, :), ee_pid(3, :), 'm--', 'LineWidth', 2.4);
plot3(ax3d, ee_mpc(1, :), ee_mpc(2, :), ee_mpc(3, :), 'c-',  'LineWidth', 2.8);
plot3(ax3d, ee_mpc(1, 1), ee_mpc(2, 1), ee_mpc(3, 1), 'go', 'MarkerSize', 9, 'MarkerFaceColor', 'g');
plot3(ax3d, ee_mpc(1, end), ee_mpc(2, end), ee_mpc(3, end), 'ys', 'MarkerSize', 9, 'MarkerFaceColor', 'y');

title(ax3d, 'Kinova Gen3 (3-DOF RRR) 3D Workspace & Avoidance Path');
xlabel(ax3d, 'X [m]'); ylabel(ax3d, 'Y [m]'); zlabel(ax3d, 'Z [m]');
view(ax3d, [135 24]);
xlim(ax3d, [-0.6 0.8]); ylim(ax3d, [-0.6 0.8]); zlim(ax3d, [0.0 1.1]);
legend(ax3d, {'Obstacle Sphere', 'MPC Safety Margin', 'PID Path (Collides)', ...
              'MPC Path (Avoids)', 'Start', 'Goal'}, 'Location', 'northeast');

% Right-Top: 3D Surface Clearance Over Time
subplot(2, 2, 2); hold on; grid on;
plot(t_vec, dist_pid, 'm--', 'LineWidth', 2);
plot(t_vec, dist_mpc, 'b-',  'LineWidth', 2.2);
yline(0, 'r-', 'Collision Boundary (0 m)', 'LineWidth', 1.5);
yline(safetyMargin, 'k:', 'MPC Safety Margin', 'LineWidth', 1.2);
xlabel('Time [s]'); ylabel('Clearance [m]');
title('3D Surface Distance to Obstacle');
legend('PID Clearance', 'MPC Clearance', 'Location', 'best');

% Right-Bottom: Joint Torques Over Time
subplot(2, 2, 4); hold on; grid on;
plot(t_vec(1:end-1), U_pid(1, :), 'm--', 'LineWidth', 1.5);
plot(t_vec(1:end-1), U_mpc(1, :), 'b-',  'LineWidth', 2);
plot(t_vec(1:end-1), U_pid(2, :), 'm:',  'LineWidth', 1.5);
plot(t_vec(1:end-1), U_mpc(2, :), 'c-',  'LineWidth', 1.8);
xlabel('Time [s]'); ylabel('Torque [N\cdotm]');
title('Actuator Torques (Base Yaw & Shoulder Pitch)');
legend('PID \tau_1', 'MPC \tau_1', 'PID \tau_2', 'MPC \tau_2', 'Location', 'best');

% Animate Kinova Gen3 3D CAD model along the collision-free MPC path
for k = 1:2:N_steps
    show(gen3RRR, X_mpc(1:3, k), 'Parent', ax3d, 'PreservePlot', false, ...
        'FastUpdate', true, 'Frames', 'off');
    drawnow limitrate;
end

%% ===================== Local Helper Functions =====================

function x_next = armDiscreteStep(x, u, Ts, robot)
    % 2-step semi-implicit Euler integration of nonlinear rigid-body dynamics
    dt = Ts / 2;
    q  = x(1:3);
    dq = x(4:6);
    for s = 1:2
        ddq = forwardDynamics(robot, q, dq, u);
        dq  = dq + dt * ddq;
        q   = q  + dt * dq;
    end
    x_next = [q; dq];
end

function chain = buildFastRRRChain(robot, eeName)
    % Extracts static transforms between the 3 active Z-axis revolute joints
    chain.T_pre = cell(1, 3);
    T_accum = eye(4);
    jIdx = 0;
    for i = 1:robot.NumBodies
        body = robot.Bodies{i};
        jnt  = body.Joint;
        T_accum = T_accum * jnt.JointToParentTransform;
        if strcmp(jnt.Type, 'revolute')
            jIdx = jIdx + 1;
            chain.T_pre{jIdx} = T_accum;
            T_accum = inv(jnt.ChildToJointTransform);
        else
            T_accum = T_accum / jnt.ChildToJointTransform;
        end
        if strcmp(body.Name, eeName)
            break;
        end
    end
    chain.T_ee = T_accum;
end

function [p_elbow, p_forearm, p_ee] = fastKinematics3D(q, chain)
    % Microsecond 3D forward kinematics for Kinova Gen3 active RRR joints
    R1 = eye(4); R1(1:2, 1:2) = [cos(q(1)) -sin(q(1)); sin(q(1)) cos(q(1))];
    R2 = eye(4); R2(1:2, 1:2) = [cos(q(2)) -sin(q(2)); sin(q(2)) cos(q(2))];
    R3 = eye(4); R3(1:2, 1:2) = [cos(q(3)) -sin(q(3)); sin(q(3)) cos(q(3))];
    
    T1  = chain.T_pre{1} * R1;
    T2  = T1 * chain.T_pre{2} * R2;
    T3  = T2 * chain.T_pre{3} * R3;
    Tee = T3 * chain.T_ee;
    
    p_elbow   = T3(1:3, 4);
    p_ee      = Tee(1:3, 4);
    p_forearm = 0.5 * (p_elbow + p_ee);
end

function cineq = obstacleIneqCon3D(X, ~, e, ~, chain, obsCenter, minAllowedDist)
    % Enforces 3D spherical clearance at elbow, forearm midpoint, and end-effector
    p = size(X, 1) - 1;
    cineq = zeros(3 * p, 1);
    for k = 2:(p + 1)
        [p_el, p_fm, p_ee] = fastKinematics3D(X(k, 1:3)', chain);
        idx = (k - 2) * 3;
        cineq(idx + 1) = minAllowedDist - norm(p_el - obsCenter) - e;
        cineq(idx + 2) = minAllowedDist - norm(p_fm - obsCenter) - e;
        cineq(idx + 3) = minAllowedDist - norm(p_ee - obsCenter) - e;
    end
end

function minDist = minArmSphereDist3D(q, chain, obsCenter)
    [p_el, ~, p_ee] = fastKinematics3D(q, chain);
    alphas = linspace(0, 1, 20);
    pts = p_el + (p_ee - p_el) .* alphas;
    minDist = min(vecnorm(pts - obsCenter, 2, 1));
end

function setSimscapeTransform(blk, offsetVec)
    dp = get_param(blk, 'DialogParameters');
    if isfield(dp, 'TranslationMethod')
        set_param(blk, 'TranslationMethod', 'Cartesian');
    end
    if isfield(dp, 'TranslationCartesianOffset')
        set_param(blk, 'TranslationCartesianOffset', mat2str(offsetVec(:)'));
    elseif isfield(dp, 'TranslationStandardOffset')
        set_param(blk, 'TranslationStandardOffset', mat2str(offsetVec(:)'));
    end
end

function setSimscapeSphere(blk, rad, rgba)
    dp = get_param(blk, 'DialogParameters');
    if isfield(dp, 'SphereRadius')
        set_param(blk, 'SphereRadius', num2str(rad));
    elseif isfield(dp, 'Radius')
        set_param(blk, 'Radius', num2str(rad));
    end
    if isfield(dp, 'GraphicDiffuseColor')
        set_param(blk, 'GraphicDiffuseColor', mat2str(rgba(1:3)));
    end
    if isfield(dp, 'GraphicOpacity') && numel(rgba) >= 4
        set_param(blk, 'GraphicOpacity', num2str(rgba(4)));
    end
end

function out = ternary(cond, trueVal, falseVal)
    if cond, out = trueVal; else, out = falseVal; end
end

function configureSimscapeRevoluteMotion(jBlk)
    % Handles both older (RzTorqueActuationMode) and newer (TorqueActuationMode) Simscape releases
    dp = get_param(jBlk, 'DialogParameters');
    if isfield(dp, 'TorqueActuationMode')
        set_param(jBlk, 'TorqueActuationMode', 'ComputedTorque', ...
                        'MotionActuationMode', 'InputMotion');
    elseif isfield(dp, 'RzTorqueActuationMode')
        set_param(jBlk, 'RzTorqueActuationMode', 'ComputedTorque', ...
                        'RzMotionActuationMode', 'InputMotion');
    end
end