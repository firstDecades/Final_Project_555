%% MAIN_COMPARE  PID + CBF  vs  MPC on a 3-DOF planar arm
%
% Task: move the end effector along a shared min-jerk straight-line
% reference from A to B. A circular obstacle blocks that line, so each
% controller has to leave the reference to stay safe.
%
% Compared on:
%   1) computational speed   (time per controller call)
%   2) path efficiency       (EE path length / straight-line distance, effort)
%   3) positional accuracy   (tracking RMS, final / steady-state error, settling)
%   plus safety              (minimum clearance to the obstacle)
%
% Requires: Optimization Toolbox (quadprog). R2020a+ for boxchart/xline.
% Run this file from the folder that contains all the .m files.

clear; clc; close all;

if ~license('test', 'Optimization_Toolbox') || isempty(which('quadprog'))
    error('quadprog not found: this comparison needs the Optimization Toolbox.');
end

P = arm_params();

% The first two are the comparison. The last two are optional baselines
% that explain WHY the results look the way they do:
%   'PID (no CBF)'        -> what the PID does without the safety filter
%   'MPC (no dist. est.)' -> textbook MPC without offset-free correction
controllers = {'PID+CBF', 'MPC', 'PID (no CBF)', 'MPC (no dist. est.)'};

% Warm-up so MATLAB's one-time JIT/solver startup cost does not get
% charged to whichever controller happens to run first.
quadprog(eye(2), [1;1], [], [], [], [], [], [], [], P.qp_opts);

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

%% Results table
T = struct2table(M);
T.Properties.RowNames = controllers;
T = T(:, {'ct_mean','ct_median','ct_p95','ct_max','overrun_pct', ...
          'path_len','path_ratio','effort', ...
          'rms_track','final_err','ss_err','settle', ...
          'min_clear','violated','max_slack','qp_fail'});
fprintf('\n');
fprintf('Units: compute [ms], path [m], effort [N^2 m^2 s], errors [mm], settle [s], clearance [mm]\n');
fprintf('Required clearance: %.0f mm.  Straight-line A->B: %.3f m\n\n', ...
    1000*P.obs.margin, norm(P.xB - P.xA));
disp(T);
writetable(T, 'comparison_results.csv', 'WriteRowNames', true);
fprintf('Saved comparison_results.csv\n');

%% Figures
plot_results(logs, P);

% Uncomment to watch the arms move side by side:
% animate_arms(logs(1:2), P, 0.5);
