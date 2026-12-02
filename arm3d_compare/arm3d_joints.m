function Pj = arm3d_joints(q, P)
%ARM3D_JOINTS  Base, shoulder, elbow and tip positions as columns [3x4].
Pj = [[0; 0; 0], [0; 0; P.h0], arm3d_point(q, [], 2, 1, P), arm3d_point(q, [], 3, 1, P)];
end
