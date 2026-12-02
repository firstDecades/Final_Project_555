function [p, J, Jdqd] = arm_point(q, qd, link, s, L)
%ARM_POINT  Kinematics of any point on the arm.
%   The point sits a fraction s (0..1) of the way along link number `link`.
%   s = 1 on link 3 is the end effector. s = 0.5 is a link's center of mass.
%
%   p    : position [2x1]
%   J    : Jacobian [2x3], so that  p_dot = J * qd
%   Jdqd : the product (dJ/dt)*qd [2x1], so that  p_ddot = J*qdd + Jdqd
%
% Math: with absolute link angles th_k = q1 + ... + qk,
%   p     = sum_k  len_k [cos th_k ; sin th_k]
%   p_dot = sum_k  len_k * th_dot_k * [-sin th_k ; cos th_k]
% and th_dot_k depends on joints 1..k, so link k's term lands in columns 1..k of J.
% Differentiating again, the part not multiplying qdd is
%   Jdqd = - sum_k len_k * th_dot_k^2 * [cos th_k ; sin th_k]   (centripetal terms)

if isempty(qd)
    qd = zeros(3,1);
end
th  = cumsum(q(:));        % absolute angle of each link
thd = cumsum(qd(:));       % absolute angular velocity of each link

len = zeros(3,1);
len(1:link-1) = L(1:link-1);
len(link) = s*L(link);

p = zeros(2,1);
J = zeros(2,3);
Jdqd = zeros(2,1);
for k = 1:link
    u_k  = [cos(th(k)); sin(th(k))];     % unit vector along link k
    up_k = [-sin(th(k)); cos(th(k))];    % unit vector perpendicular to link k
    p = p + len(k)*u_k;
    J(:,1:k) = J(:,1:k) + repmat(len(k)*up_k, 1, k);
    Jdqd = Jdqd - len(k)*thd(k)^2*u_k;
end
end
