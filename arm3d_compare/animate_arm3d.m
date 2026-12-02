function animate_arm3d(logs, P, speed, videoFile)
%ANIMATE_ARM3D  3D animation of the yaw-shoulder-elbow arm (base MATLAB only).
%   animate_arm3d(logs(1:2), P, 0.5)                   side by side, half speed
%   animate_arm3d(logs(1:2), P, 0.5, 'arm3d.mp4')      also save a video
%
% The links are nested hgtransforms, which is the same chain of frames the
% kinematics uses:
%   turret    T1 = Rz(q1)                          (swivels about Z)
%   upper arm T2 = T1 * Trans(0,0,h0) * Ry(-q2)    (shoulder pitch)
%   forearm   T3 = T2 * Trans(L2,0,0) * Ry(-q3)    (elbow pitch)
% Each child is drawn in its own frame with the link along local +x, so
% setting the three matrices is all it takes to pose the whole arm.
% Ry(-a) is used because a positive rotation about +Y tips +x DOWN,
% and our convention is that positive q2, q3 raise the arm.

if nargin < 3 || isempty(speed)
    speed = 1;
end
if nargin < 4
    videoFile = '';
end
recording = ~isempty(videoFile);

nC = numel(logs);
fig = figure('Name', '3D arm animation', 'Color', 'w', ...
    'Position', [60 60 min(620*nC, 1800) 600]);

red   = [0.85 0.10 0.10];
green = [0.10 0.70 0.20];
blue  = [0.15 0.25 0.85];
dark  = [0.20 0.20 0.22];
[sx, sy, sz] = sphere(32);

hAx = gobjects(nC,1);
hT  = gobjects(nC,3);
hTr = gobjects(nC,1);
for c = 1:nC
    hAx(c) = subplot(1, nC, c);
    ax = hAx(c);
    hold(ax, 'on');

    % floor and fixed base plate
    patch('XData', [-0.7 1.0 1.0 -0.7], 'YData', [-0.7 -0.7 1.0 1.0], ...
        'ZData', zeros(1,4), 'FaceColor', [0.93 0.93 0.96], 'EdgeColor', 'none', 'Parent', ax);
    cyl_z(ax, 0, 0.04, 0.16, [0.1 0.1 0.1]);

    % obstacle sphere and clearance zone
    surf(P.obs.c(1) + P.obs.r*sx, P.obs.c(2) + P.obs.r*sy, P.obs.c(3) + P.obs.r*sz, ...
        'FaceColor', [0.5 0.5 0.5], 'EdgeColor', 'none', 'Parent', ax);
    surf(P.obs.c(1) + P.obs.R*sx, P.obs.c(2) + P.obs.R*sy, P.obs.c(3) + P.obs.R*sz, ...
        'FaceColor', [1 0.6 0], 'FaceAlpha', 0.15, 'EdgeColor', 'none', 'Parent', ax);

    % reference line and traced tip path
    plot3([P.xA(1) P.xB(1)], [P.xA(2) P.xB(2)], [P.xA(3) P.xB(3)], 'k:', ...
        'LineWidth', 1.2, 'Parent', ax);
    hTr(c) = plot3(nan, nan, nan, 'm-', 'LineWidth', 2, 'Parent', ax);

    % link 1: turret column + shoulder housing
    hT(c,1) = hgtransform('Parent', ax);
    cyl_z(hT(c,1), 0.04, P.h0, 0.06, red);
    cyl_y(hT(c,1), [0 P.h0], 0.055, 0.12, dark);

    % link 2: upper arm + elbow housing
    hT(c,2) = hgtransform('Parent', hT(c,1));
    box_x(hT(c,2), P.L2, 0.07, 0.06, green);
    cyl_y(hT(c,2), [P.L2 0], 0.045, 0.10, dark);

    % link 3: forearm + tool tip
    hT(c,3) = hgtransform('Parent', hT(c,2));
    box_x(hT(c,3), P.L3, 0.055, 0.05, blue);
    surf(P.L3 + 0.025*sx, 0.025*sy, 0.025*sz, 'FaceColor', [1 0.3 0.8], ...
        'EdgeColor', 'none', 'Parent', hT(c,3));

    axis(ax, 'equal');
    axis(ax, [-0.7 1.0 -0.7 1.0 0 1.15]);
    view(ax, 40, 22);
    grid(ax, 'on');
    xlabel(ax, 'X [m]'); ylabel(ax, 'Y [m]'); zlabel(ax, 'Z [m]');
    camlight(ax, 'headlight');
    lighting(ax, 'gouraud');
end

stride = max(1, round(0.04*speed/P.dt));
if recording
    vw = VideoWriter(videoFile, 'MPEG-4');
    vw.FrameRate = 25;
    open(vw);
end

nT = numel(logs{1}.t);
for n = 1:stride:nT
    if ~isvalid(fig)
        break
    end
    for c = 1:nC
        q = logs{c}.q(n,:);
        set(hT(c,1), 'Matrix', makehgtform('zrotate', q(1)));
        set(hT(c,2), 'Matrix', makehgtform('translate', [0 0 P.h0]) * makehgtform('yrotate', -q(2)));
        set(hT(c,3), 'Matrix', makehgtform('translate', [P.L2 0 0]) * makehgtform('yrotate', -q(3)));
        set(hTr(c), 'XData', logs{c}.ee(1:n,1), 'YData', logs{c}.ee(1:n,2), ...
            'ZData', logs{c}.ee(1:n,3));
        title(hAx(c), sprintf('%s    t = %.2f s', logs{c}.name, logs{c}.t(n)));
    end
    drawnow;
    if recording
        writeVideo(vw, getframe(fig));
    else
        pause(stride*P.dt/speed);
    end
end
if recording
    close(vw);
    fprintf('Saved %s\n', videoFile);
end
end

% ---------------------------------------------------------------------
function box_x(parent, L, w, h, col)
% Box from x = 0 to L, centered on the local x axis.
V = [0 -w/2 -h/2;  L -w/2 -h/2;  L w/2 -h/2;  0 w/2 -h/2;
     0 -w/2  h/2;  L -w/2  h/2;  L w/2  h/2;  0 w/2  h/2];
F = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
patch('Vertices', V, 'Faces', F, 'FaceColor', col, 'EdgeColor', 'none', ...
    'FaceLighting', 'flat', 'Parent', parent);
end

function cyl_z(parent, z0, z1, r, col)
% Vertical cylinder on the Z axis from z0 to z1, with a top cap.
[a, b, hh] = cylinder(r, 32);
surf(a, b, z0 + hh*(z1 - z0), 'FaceColor', col, 'EdgeColor', 'none', 'Parent', parent);
ang = linspace(0, 2*pi, 33);
patch('XData', r*cos(ang), 'YData', r*sin(ang), 'ZData', z1*ones(size(ang)), ...
    'FaceColor', col, 'EdgeColor', 'none', 'Parent', parent);
end

function cyl_y(parent, xz, r, len, col)
% Joint housing: cylinder along local Y centered at (x, z) = xz, with caps.
[a, b, hh] = cylinder(r, 32);
surf(a + xz(1), (hh - 0.5)*len, b + xz(2), 'FaceColor', col, 'EdgeColor', 'none', 'Parent', parent);
ang = linspace(0, 2*pi, 33);
for yy = [-len/2, len/2]
    patch('XData', xz(1) + r*cos(ang), 'YData', yy*ones(size(ang)), ...
        'ZData', xz(2) + r*sin(ang), 'FaceColor', col, 'EdgeColor', 'none', 'Parent', parent);
end
end
