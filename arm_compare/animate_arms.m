function animate_arms(logs, P, speed)
%ANIMATE_ARMS  Side-by-side animation of each controller's arm.
%   animate_arms(logs, P)        real time
%   animate_arms(logs, P, 0.5)   half speed
if nargin < 3
    speed = 1;
end
nC = numel(logs);
th = linspace(0, 2*pi, 100);
figure('Name', 'Animation', 'Color', 'w');
hArm = gobjects(nC,1);
hTr  = gobjects(nC,1);
for c = 1:nC
    subplot(1, nC, c); hold on; axis equal; grid on; box on;
    axis([-0.5 1.25 -0.3 1.3]);
    fill(P.obs.c(1) + P.obs.r*cos(th), P.obs.c(2) + P.obs.r*sin(th), [0.6 0.6 0.6]);
    plot(P.obs.c(1) + P.obs.R*cos(th), P.obs.c(2) + P.obs.R*sin(th), 'k--');
    plot([P.xA(1) P.xB(1)], [P.xA(2) P.xB(2)], 'k:');
    hTr(c)  = plot(nan, nan, 'b-', 'LineWidth', 1.5);
    hArm(c) = plot(nan, nan, '-o', 'Color', [0.85 0.33 0.1], 'LineWidth', 3, ...
        'MarkerFaceColor', 'k', 'MarkerSize', 5);
    title(logs{c}.name);
end
nT = numel(logs{1}.t);
stride = 2;
for n = 1:stride:nT
    for c = 1:nC
        Pj = arm_joints(logs{c}.q(n,:).', P.L);
        set(hArm(c), 'XData', Pj(1,:), 'YData', Pj(2,:));
        set(hTr(c), 'XData', logs{c}.ee(1:n,1), 'YData', logs{c}.ee(1:n,2));
    end
    drawnow;
    pause(stride*P.dt/speed);
end
end
