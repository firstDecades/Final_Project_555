function [M, h] = arm3d_dynamics(q, qd, P, m)
%ARM3D_DYNAMICS  M(q) qdd + h(q,qd) = tau  for the yaw-shoulder-elbow arm.
%   h = C(q,qd) qd + G(q). Friction is added by the plant, not here.
%   m : [3x1] masses (pass P.m_nom for the controller model, P.m_plant for the plant)
%
% Kinetic energy = translation of each link's center of mass + rotation:
%   M = sum_i  m_i Jc_i' Jc_i  +  Jw_i' I_i Jw_i
%
% Angular velocities (world frame). The yaw axis is z = [0;0;1], and both
% pitch joints rotate about the horizontal axis n = [sin q1; -cos q1; 0],
% which is perpendicular to the arm's vertical plane:
%   turret    w1 = qd1 z
%   upper arm w2 = qd1 z + qd2 n
%   forearm   w3 = qd1 z + (qd2 + qd3) n
% so  Jw2 = [z n 0],  Jw3 = [z n n].
%
% Link inertia in world axes, modeling each link as a rod of length L
% and radius r_link pointing along unit vector e:
%   I = m L^2/12 (Id - e e')   (tumbling end over end)
%     + m r^2/2  e e'          (spinning about its own axis)
% The turret only spins about z: its inertia is m r_col^2 / 2.
%
% Gravity:  G = sum_i m_i g (row 3 of Jc_i)'
% Coriolis: C qd = Mdot qd - 1/2 d/dq (qd' M qd), with dM/dq by central
%           differences, exactly as in the planar version.

M = mass_matrix(q, P, m);

G = zeros(3,1);
for i = 2:3
    [~, Jc] = arm3d_point(q, [], i, 0.5, P);
    G = G + m(i)*P.g*Jc(3,:).';
end

epsq = 1e-6;
Mdot = zeros(3);
dKE = zeros(3,1);
for k = 1:3
    e = zeros(3,1);
    e(k) = epsq;
    dMk = (mass_matrix(q + e, P, m) - mass_matrix(q - e, P, m)) / (2*epsq);
    Mdot = Mdot + dMk*qd(k);
    dKE(k) = qd.'*dMk*qd;
end
h = Mdot*qd - 0.5*dKE + G;
end

function M = mass_matrix(q, P, m)
c1 = cos(q(1));
s1 = sin(q(1));
zax = [0; 0; 1];
nax = [s1; -c1; 0];

M = zeros(3);
M(1,1) = m(1)*P.r_col^2/2;                 % turret spinning about z

lens = [P.L2, P.L3];
pitch = [q(2), q(2) + q(3)];
for k = 1:2
    i = k + 1;                             % link index 2 or 3
    [~, Jc] = arm3d_point(q, [], i, 0.5, P);
    e = [c1*cos(pitch(k)); s1*cos(pitch(k)); sin(pitch(k))];
    Iw = m(i)*lens(k)^2/12*(eye(3) - e*e.') + m(i)*P.r_link^2/2*(e*e.');
    if i == 2
        Jw = [zax, nax, zeros(3,1)];
    else
        Jw = [zax, nax, nax];
    end
    M = M + m(i)*(Jc.'*Jc) + Jw.'*Iw*Jw;
end
end
