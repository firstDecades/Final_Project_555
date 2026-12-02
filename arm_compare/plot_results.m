function plot_results(logs, P)
%PLOT_RESULTS  Workspace paths, accuracy, safety and compute-time figures.

nC = numel(logs);
cols = lines(nC);
th = linspace(0, 2*pi, 200);

%% 1) Workspace: paths around the obstacle
figure('Name', 'Workspace paths', 'Color', 'w');
hold on; axis equal; grid on; box on;
fill(P.obs.c(1) + P.obs.r*cos(th), P.obs.c(2) + P.obs.r*sin(th), [0.6 0.6 0.6], ...
    'EdgeColor', 'k', 'DisplayName', 'obstacle');
plot(P.obs.c(1) + P.obs.R*cos(th), P.obs.c(2) + P.obs.R*sin(th), 'k--', ...
    'DisplayName', 'required clearance');
plot([P.xA(1) P.xB(1)], [P.xA(2) P.xB(2)], ':', 'Color', [0.4 0.4 0.4], ...
    'LineWidth', 1.2, 'DisplayName', 'reference (straight line)');
for c = 1:nC
    plot(logs{c}.ee(:,1), logs{c}.ee(:,2), 'LineWidth', 2, 'Color', cols(c,:), ...
        'DisplayName', logs{c}.name);
end
draw_arm(P.qA, P.L, [0.2 0.2 0.2]);
draw_arm(P.qB, P.L, [0.2 0.2 0.2]);
plot(P.xA(1), P.xA(2), 'go', 'MarkerFaceColor', 'g', 'HandleVisibility', 'off');
plot(P.xB(1), P.xB(2), 'rp', 'MarkerFaceColor', 'r', 'MarkerSize', 12, 'HandleVisibility', 'off');
xlabel('x [m]'); ylabel('y [m]');
title('End-effector paths (arm drawn at start and goal)');
legend('Location', 'southwest');

%% 2) Accuracy over time
figure('Name', 'Accuracy', 'Color', 'w');
subplot(2,1,1); hold on; grid on; box on;
for c = 1:nC
    track = sqrt(sum((logs{c}.ee - logs{c}.ref).^2, 2));
    plot(logs{c}.t, 1000*track, 'LineWidth', 1.5, 'Color', cols(c,:), 'DisplayName', logs{c}.name);
end
xline(P.T_traj, 'k:', 'HandleVisibility', 'off');
ylabel('tracking error [mm]'); title('Distance from the moving reference');
legend('Location', 'northeast');
subplot(2,1,2); hold on; grid on; box on;
for c = 1:nC
    err = sqrt(sum((logs{c}.ee - P.xB.').^2, 2));
    semilogy(logs{c}.t, 1000*err, 'LineWidth', 1.5, 'Color', cols(c,:));
end
set(gca, 'YScale', 'log');
yline(2, 'k--', '2 mm');
xlabel('time [s]'); ylabel('distance to goal [mm]'); title('Convergence to goal (log scale)');

%% 3) Safety
figure('Name', 'Safety', 'Color', 'w'); hold on; grid on; box on;
for c = 1:nC
    plot(logs{c}.t, 1000*logs{c}.clear, 'LineWidth', 1.5, 'Color', cols(c,:), 'DisplayName', logs{c}.name);
end
yline(1000*P.obs.margin, 'k--', 'required margin', 'HandleVisibility', 'off');
yline(0, 'r-', 'contact', 'HandleVisibility', 'off');
xlabel('time [s]'); ylabel('closest link to obstacle surface [mm]');
title('Obstacle clearance'); legend('Location', 'northeast');

%% 4) Computation time
figure('Name', 'Compute time', 'Color', 'w');
subplot(1,2,1); hold on; grid on; box on;
for c = 1:nC
    plot(logs{c}.t(2:end-1), 1000*logs{c}.ct(2:end), '.', 'Color', cols(c,:), 'DisplayName', logs{c}.name);
end
set(gca, 'YScale', 'log');
yline(1000*P.dt, 'k--', 'control period', 'HandleVisibility', 'off');
xlabel('time [s]'); ylabel('controller call [ms]'); title('Compute time per call');
legend('Location', 'best');
subplot(1,2,2); hold on; grid on; box on;
data = [];
grp = [];
for c = 1:nC
    v = 1000*logs{c}.ct(2:end);
    data = [data; v]; %#ok<AGROW>
    grp = [grp; c*ones(size(v))]; %#ok<AGROW>
end
names = cellfun(@(l) l.name, logs, 'UniformOutput', false);
boxchart(grp, data);
set(gca, 'XTick', 1:nC, 'XTickLabel', names, 'YScale', 'log');
yline(1000*P.dt, 'k--');
ylabel('controller call [ms]'); title('Distribution');
end

function draw_arm(q, L, col)
Pj = arm_joints(q, L);
plot(Pj(1,:), Pj(2,:), '-o', 'Color', col, 'LineWidth', 1, 'MarkerSize', 4, ...
    'MarkerFaceColor', col, 'HandleVisibility', 'off');
end
