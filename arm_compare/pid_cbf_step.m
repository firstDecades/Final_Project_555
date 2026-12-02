function [u, st, info] = pid_cbf_step(st, t, q, qd, P)
%PID_CBF_STEP  One 50 Hz update of the task-space PID with a CBF safety filter.
%
% Output u is a joint ACCELERATION command [3x1]. The shared inner loop
% (computed torque, in simulate_arm.m) turns it into motor torques.
%
% Layer 1, nominal controller (PID, knows nothing about the obstacle):
%   e   = r - p                   end-effector position error
%   a   = r_ddot + Kd e_dot + Kp e + Ki integral(e)       desired EE accel
%   u_nom = J# (a - Jdot qd)  +  N (Kpn (q_post - q) - Kdn qd)
%     J# = damped pseudoinverse,  N = I - J# J  (null-space projector:
%     joint motion that does not move the end effector)
%
% Layer 2, safety filter (CBF-QP): find the u closest to u_nom that keeps
%   h_i(q) = ||p_i - c||^2 - R^2 >= 0   for the closest point p_i on each link.
%   h depends on q only, and u is an acceleration, so h has relative degree 2.
%   A plain CBF condition (h_dot >= -a h) would not contain u, so we use the
%   high-order CBF:
%       h_ddot + (a1 + a2) h_dot + a1 a2 h >= 0
%   with h_dot  = 2 (p-c)' J qd
%        h_ddot = 2 ||J qd||^2 + 2 (p-c)' (Jdot qd + J u)
%   which is LINEAR in u, so the filter is a small QP.
%   Velocity limits are also CBFs: h = v_max - qd_j has relative degree 1,
%   giving  -u_j + gam (v_max - qd_j) >= 0  (and the mirror for -v_max).
%   A slack delta >= 0 on the obstacle rows keeps the QP feasible if the
%   acceleration limits make the constraint impossible; it is heavily
%   penalized and reported, so delta > 0 means safety was not guaranteed.
%
% Decision variable z = [u1 u2 u3 sigma], where delta = sigma/sqrt(w_slack).
% (Rescaling the slack this way gives it unit weight in H. The problem is
% identical, but the QP is far better conditioned than with a 1e6 entry.)

pid = P.pid;
[r, rd, rdd] = min_jerk_ref(t, P);
[p, J, Jdqd] = arm_point(q, qd, 3, 1, P.L);

e  = r - p;
ed = rd - J*qd;
st.ei = min(max(st.ei + e*P.dt, -pid.ei_max), pid.ei_max);
a  = rdd + pid.Kd*ed + pid.Kp*e + pid.Ki*st.ei;

Jp = J.' / (J*J.' + pid.lambda*eye(2));     % damped pseudoinverse [3x2]
Nn = eye(3) - Jp*J;                          % null-space projector [3x3]
u_nom = Jp*(a - Jdqd) + Nn*(pid.Kpn*(posture_ref(t, P) - q) - pid.Kdn*qd);

info.slack = 0;
info.exitflag = 1;
if ~pid.use_cbf
    u = min(max(u_nom, -P.u_max), P.u_max);
    return
end

A = zeros(9, 4);
b = zeros(9, 1);
sw = sqrt(pid.w_slack);     % slack scaling: delta = sigma/sw
c = P.obs.c;
R = P.obs.R;
for i = 1:3
    s = closest_on_link(q, i, c, P.L);
    [pi_, Ji, Jdi] = arm_point(q, qd, i, s, P.L);
    dp = pi_ - c;
    h    = dp.'*dp - R^2;
    hd   = 2*dp.'*(Ji*qd);
    rest = 2*(Ji*qd).'*(Ji*qd) + 2*dp.'*Jdi + (pid.a1 + pid.a2)*hd + pid.a1*pid.a2*h;
    % 2 dp' Ji u + rest >= -delta   ->   -2 dp' Ji u - delta <= rest
    A(i,:) = [-2*dp.'*Ji, -1/sw];
    b(i)   = rest;
end
for j = 1:3
    row = zeros(1,4);
    row(j) = 1;
    A(3+2*j-1,:) = row;
    b(3+2*j-1)   = pid.gam*(P.v_max - qd(j));
    A(3+2*j,:)   = -row;
    b(3+2*j)     = pid.gam*(P.v_max + qd(j));
end

H  = eye(4);                       % ||u - u_nom||^2 + w delta^2
f  = [-u_nom; pid.f_slack/sw];     % + f delta
lb = [-P.u_max*ones(3,1); 0];
ub = [ P.u_max*ones(3,1); Inf];
[z, ~, exitflag] = quadprog(H, f, A, b, [], [], lb, ub, [], P.qp_opts);

if exitflag > 0
    u = z(1:3);
    info.slack = z(4)/sw;
else
    % Solver failure: fall back to the saturated nominal and log it.
    u = min(max(u_nom, -P.u_max), P.u_max);
    info.slack = NaN;
end
info.exitflag = exitflag;
end
