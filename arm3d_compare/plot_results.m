function plot_results(logs, P)
%PLOT_RESULTS  3D tip paths, accuracy, safety and compute-time figures.

nC = numel(logs);
cols = lines(nC);

%% 1) Workspace: 3D tip paths around the sphere
figure('Name', 'Workspace paths (3D)', 'Color', 'w');
hold on; axis equal; grid on; box on;
[sx, sy, sz] = sphere(40);
surf(P.obs.c(1) + P.obs.r*sx, P.obs.c(2) + P.obs.r*sy, P.obs.c(3) + P.obs.r*sz, ...
    'FaceColor', [0.5 0.5 0.5], 'EdgeColor', 'none', 'DisplayName', 'obstacle');
surf(P.obs.c(1) + P.obs.R*sx, P.obs.c(2) + P.obs.R*sy, P.obs.c(3) + P.obs.R*sz, ...
    'FaceColor', [1 0.6 0], 'FaceAlpha', 0.12, 'EdgeColor', 'none', ...
    'DisplayName', 'required clearance');
plot3([P.xA(1) P.xB(1)], [P.xA(2) P.xB(2)], [P.xA(3) P.xB(3)], ':', ...
    'Color', [0.3 0.3 0.3], 'LineWidth', 1.5, 'DisplayName', 'reference (straight line)');
for c = 1:nC
    plot3(logs{c}.ee(:,1), logs{c}.ee(:,2), logs{c}.ee(:,3), 'LineWidth', 2, ...
        'Color', cols(c,:), 'DisplayName', logs{c}.name);
end
draw_arm(P.qA, P);
draw_arm(P.qB, P);
plot3(P.xA(1), P.xA(2), P.xA(3), 'go', 'MarkerFaceColor', 'g', 'HandleVisibility', 'off');
plot3(P.xB(1), P.xB(2), P.xB(3), 'rp', 'MarkerFaceColor', 'r', 'MarkerSize', 12, 'HandleVisibility', 'off');
xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
title(sprintf('Scenario %d (%s): tip paths, arm at start and goal. Drag to rotate.', P.scenario, P.scenario_name));
legend('Location', 'northeastoutside');
view(35, 25);
camlight headlight; lighting gouraud;

% Top view and side view make the over/around choice easy to read
figure('Name', 'Tip paths: top and side views', 'Color', 'w');
views = {[0 90], 'Top view (looking down)'; [0 0], 'Side view (looking along +Y)'};
for v = 1:2
    subplot(1,2,v); hold on; axis equal; grid on; box on;
    surf(P.obs.c(1) + P.obs.r*sx, P.obs.c(2) + P.obs.r*sy, P.obs.c(3) + P.obs.r*sz, ...
        'FaceColor', [0.5 0.5 0.5], 'EdgeColor', 'none');
    surf(P.obs.c(1) + P.obs.R*sx, P.obs.c(2) + P.obs.R*sy, P.obs.c(3) + P.obs.R*sz, ...
        'FaceColor', [1 0.6 0], 'FaceAlpha', 0.12, 'EdgeColor', 'none');
    plot3([P.xA(1) P.xB(1)], [P.xA(2) P.xB(2)], [P.xA(3) P.xB(3)], 'k:', 'LineWidth', 1.5);
    for c = 1:nC
        plot3(logs{c}.ee(:,1), logs{c}.ee(:,2), logs{c}.ee(:,3), 'LineWidth', 2, 'Color', cols(c,:));
    end
    view(views{v,1}); title(views{v,2});
    xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
end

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

function draw_arm(q, P)
Pj = arm3d_joints(q, P);
plot3(Pj(1,:), Pj(2,:), Pj(3,:), '-o', 'Color', [0.2 0.2 0.2], 'LineWidth', 1.5, ...
    'MarkerSize', 4, 'MarkerFaceColor', [0.2 0.2 0.2], 'HandleVisibility', 'off');
end
