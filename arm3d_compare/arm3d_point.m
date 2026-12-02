function [p, J, Jdqd] = arm3d_point(q, qd, link, s, P)
%ARM3D_POINT  Kinematics of a point a fraction s (0..1) along a link.
%   link 1 = turret column (base to shoulder), 2 = upper arm, 3 = forearm.
%   link 3 with s = 1 is the tool tip.
%
%   p    : position [3x1]
%   J    : Jacobian [3x3], p_dot = J qd
%   Jdqd : (dJ/dt) qd [3x1], so p_ddot = J qdd + Jdqd
%
% Every point on the arm lives in the vertical plane picked by the yaw
% angle q1. Inside that plane it has horizontal reach r and height z above
% the shoulder, both functions of q2 and q3 only:
%   upper arm, distance l from the shoulder:  r = l cos q2,  z = l sin q2
%   forearm,   distance l from the elbow:     r = L2 cos q2 + l cos(q2+q3)
%                                             z = L2 sin q2 + l sin(q2+q3)
% The plane is then rotated by q1 about Z:
%   p = [r cos q1;  r sin q1;  h0 + z]
% Differentiating:
%   dp/dq1 = [-r sin q1;  r cos q1;  0]          (swinging around the base)
%   dp/dqj = [cos q1 dr/dqj;  sin q1 dr/dqj;  dz/dqj],  j = 2,3
%
% dJ/dt = sum_k (dJ/dq_k) qd_k is the derivative of J along the direction
% qd, so Jdqd is computed as a central difference of J along qd. It is
% exact to about 1e-10 here and avoids pages of second derivatives.

[p, J] = point_and_jacobian(q, link, s, P);
if nargout > 2
    if isempty(qd)
        qd = zeros(3,1);
    end
    e = 1e-6;
    [~, Jp] = point_and_jacobian(q + e*qd, link, s, P);
    [~, Jm] = point_and_jacobian(q - e*qd, link, s, P);
    Jdqd = (Jp - Jm)/(2*e) * qd;
end
end

function [p, J] = point_and_jacobian(q, link, s, P)
c1 = cos(q(1));
s1 = sin(q(1));
if link == 1
    p = [0; 0; s*P.h0];
    J = zeros(3);
    return
elseif link == 2
    l  = s*P.L2;
    r  = l*cos(q(2));
    z  = l*sin(q(2));
    dr = [-l*sin(q(2)), 0];             % [dr/dq2, dr/dq3]
    dz = [ l*cos(q(2)), 0];
else
    l  = s*P.L3;
    a  = q(2) + q(3);                   % forearm absolute pitch
    r  = P.L2*cos(q(2)) + l*cos(a);
    z  = P.L2*sin(q(2)) + l*sin(a);
    dr = [-P.L2*sin(q(2)) - l*sin(a), -l*sin(a)];
    dz = [ P.L2*cos(q(2)) + l*cos(a),  l*cos(a)];
end
p = [c1*r; s1*r; P.h0 + z];
J = [-s1*r, c1*dr;
      c1*r, s1*dr;
      0,    dz];
end
