function [M, h] = arm_dynamics(q, qd, L, m, g)
%ARM_DYNAMICS  Rigid-body dynamics  M(q) qdd + h(q,qd) = tau.
%   h = C(q,qd)*qd + G(q). Friction is NOT included here (the plant adds it).
%   Links are uniform rods: center of mass at mid-length, I = m L^2 / 12.
%
% Mass matrix from kinetic energy:
%   M = sum_i  m_i Jc_i' Jc_i  +  I_i Jw_i' Jw_i
%   Jc_i = Jacobian of link i's center of mass, Jw_i = [1..1 0..0] (i ones)
% Gravity from potential energy  V = sum_i m_i g y_ci:
%   G = sum_i m_i g (row 2 of Jc_i)'
% Coriolis/centrifugal from the Lagrangian identity
%   C qd = Mdot qd - 1/2 * d/dq (qd' M qd),  with  Mdot = sum_k (dM/dq_k) qd_k
% where dM/dq_k is taken by central finite differences (exact enough here
% and avoids pages of symbolic algebra).

M = mass_matrix(q, L, m);
G = zeros(3,1);
for i = 1:3
    [~, Jc] = arm_point(q, [], i, 0.5, L);
    G = G + m(i)*g*Jc(2,:).';
end

epsq = 1e-6;
Mdot = zeros(3);
dKE  = zeros(3,1);
for k = 1:3
    e = zeros(3,1);
    e(k) = epsq;
    dMk = (mass_matrix(q + e, L, m) - mass_matrix(q - e, L, m)) / (2*epsq);
    Mdot = Mdot + dMk*qd(k);
    dKE(k) = qd.'*dMk*qd;
end
h = Mdot*qd - 0.5*dKE + G;
end

function M = mass_matrix(q, L, m)
M = zeros(3);
for i = 1:3
    [~, Jc] = arm_point(q, [], i, 0.5, L);
    Jw = [ones(1,i), zeros(1,3-i)];
    M = M + m(i)*(Jc.'*Jc) + (m(i)*L(i)^2/12)*(Jw.'*Jw);
end
end
