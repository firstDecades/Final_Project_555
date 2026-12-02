%% MAIN_COMPARE  PID + CBF  vs  MPC on a spatial 3-DOF arm (yaw, shoulder, elbow)
%
% The tip moves along a shared min-jerk straight line from A to B while the
% base swivels about 110 degrees. A sphere blocks that line, so each
% controller has to pick a way over, under or around it in 3D.
%
% Compared on: computational speed, path efficiency, positional accuracy,
% plus safety (clearance to the sphere).
%
% Requires: Optimization Toolbox (quadprog). R2020a+ for boxchart/xline.
% Simscape Multibody is only needed for simscape_playback.m (optional).
% Run this from the arm3d_compare folder.

clear; clc; close all;

if ~license('test', 'Optimization_Toolbox') || isempty(which('quadprog'))
    error('quadprog not found: this comparison needs the Optimization Toolbox.');
end

% ---- Pick a scenario: 1 = front sweep, 2 = swing to the back, 3 = low sweep ----
scenario = 1;
P = arm3d_params(scenario);
fprintf('Scenario %d: %s\n', P.scenario, P.scenario_name);

% First two = the comparison. Last two = baselines that explain the results.
controllers = {'PID+CBF', 'MPC', 'PID (no CBF)', 'MPC (no dist. est.)'};

quadprog(eye(2), [1;1], [], [], [], [], [], [], [], P.qp_opts);   % warm-up

logs = cell(numel(controllers), 1);
M = struct([]);
for c = 1:numel(controllers)
    fprintf('Simulating %-22s ... ', controllers{c});
    tRun = tic;
    logs{c} = simulate_arm(controllers{c}, P);
    mc = compute_metrics(logs{c}, P);
    if isempty(M)
        M = mc;
    else
        M(c) = mc;
    end
    fprintf('done (%.1f s)\n', toc(tRun));
end

T = struct2table(M);
T.Properties.RowNames = controllers;
T = T(:, {'ct_mean','ct_median','ct_p95','ct_max','overrun_pct', ...
          'path_len','path_ratio','effort', ...
          'rms_track','final_err','ss_err','settle', ...
          'min_clear','violated','max_slack','qp_fail'});
fprintf('\nUnits: compute [ms], path [m], effort [N^2 m^2 s], errors [mm], settle [s], clearance [mm]\n');
fprintf('Required clearance: %.0f mm.  Straight-line A->B: %.3f m\n\n', ...
    1000*P.obs.margin, norm(P.xB - P.xA));
disp(T);
csvName = sprintf('comparison_results_3d_scenario%d.csv', P.scenario);
writetable(T, csvName, 'WriteRowNames', true);
fprintf('Saved %s\n', csvName);

plot_results(logs, P);

%% Animations (uncomment what you want)
% animate_arm3d(logs(1:2), P, 0.5);                        % MATLAB 3D, side by side
% animate_arm3d(logs(1:2), P, 0.5, 'pid_vs_mpc_3d.mp4');   % ... and save a video
% simscape_playback(logs{1}, P);                           % PID+CBF in Simscape Mechanics Explorer
% simscape_playback(logs{2}, P);                           % MPC in Simscape Mechanics Explorer
