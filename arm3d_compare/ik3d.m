function q = ik3d(x, P, elbow)
%IK3D  Inverse kinematics of the yaw-shoulder-elbow arm.
%   x     : desired tip position [3x1]
%   elbow : -1 elbow-up, +1 elbow-down
%
% Step 1: yaw points the arm's vertical plane at the target:
%         q1 = atan2(y, x)
% Step 2: inside that plane the problem is a 2-link planar arm whose
%         shoulder is at height h0. Horizontal reach r = sqrt(x^2 + y^2),
%         height above the shoulder z = x(3) - h0.
% Step 3: law of cosines for the elbow, then the shoulder angle.

q1 = atan2(x(2), x(1));
r  = hypot(x(1), x(2));
z  = x(3) - P.h0;
c3 = (r^2 + z^2 - P.L2^2 - P.L3^2) / (2*P.L2*P.L3);
c3 = min(max(c3, -1), 1);
q3 = elbow*acos(c3);
q2 = atan2(z, r) - atan2(P.L3*sin(q3), P.L2 + P.L3*cos(q3));
q  = [q1; q2; q3];
end
