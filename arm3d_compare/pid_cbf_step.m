function [u, st, info] = pid_cbf_step(st, t, q, qd, P)
%PID_CBF_STEP  50 Hz task-space PID with a high-order CBF safety filter (3D).
%
% Output u: joint acceleration command [3x1] for the shared inner loop.
%
% Nominal PID (doesn't know about the obstacle):
%   e = r - p (3D tip error)
%   a = r_ddot + Kd e_dot + Kp e + Ki integral(e)       desired tip acceleration
%   u_nom = J'(J J' + lambda I)^-1 (a - Jdot qd)        damped least-squares inverse
% With 3 joints and a 3D task there is no leftover (null-space) freedom,
% so unlike the planar version there is no posture term. The small lambda
% only matters near singular poses (arm fully stretched or tip over the base).
%
% Safety filter, one barrier per moving link (upper arm and forearm):
%   h = ||p - c||^2 - R^2 >= 0, with p = the link's point closest to the sphere center
%   h_dot  = 2 (p - c)' J qd
%   h_ddot = 2 ||J qd||^2 + 2 (p - c)' (Jdot qd + J u)
%   high-order CBF:  h_ddot + (a1 + a2) h_dot + a1 a2 h >= 0   (linear in u)
% Velocity limits:   -u_j + gam (v_max - qd_j) >= 0, and the mirror for -v_max.
%
% QP over z = [u; sigma], with slack delta = sigma/sqrt(w_slack):
%   min 1/2 ||u - u_nom||^2 + 1/2 w delta^2 + f delta

pid = P.pid;
[r, rd, rdd] = min_jerk_ref(t, P);
[p, J, Jdqd] = arm3d_point(q, qd, 3, 1, P);

e  = r - p;
ed = rd - J*qd;
st.ei = min(max(st.ei + e*P.dt, -pid.ei_max), pid.ei_max);
a  = rdd + pid.Kd*ed + pid.Kp*e + pid.Ki*st.ei;
u_nom = J.' * ((J*J.' + pid.lambda*eye(3)) \ (a - Jdqd));

info.slack = 0;
info.exitflag = 1;
if ~pid.use_cbf
    u = min(max(u_nom, -P.u_max), P.u_max);
    return
end

links = P.obs.links;
nL = numel(links);
A = zeros(nL + 6, 4);
b = zeros(nL + 6, 1);
sw = sqrt(pid.w_slack);
c = P.obs.c;
R = P.obs.R;
for k = 1:nL
    i = links(k);
    s = closest_on_link3d(q, i, c, P);
    [pi_, Ji, Jdi] = arm3d_point(q, qd, i, s, P);
    dp = pi_ - c;
    h    = dp.'*dp - R^2;
    hd   = 2*dp.'*(Ji*qd);
    rest = 2*(Ji*qd).'*(Ji*qd) + 2*dp.'*Jdi + (pid.a1 + pid.a2)*hd + pid.a1*pid.a2*h;
    A(k,:) = [-2*dp.'*Ji, -1/sw];
    b(k)   = rest;
end
for j = 1:3
    row = zeros(1,4);
    row(j) = 1;
    A(nL+2*j-1,:) = row;
    b(nL+2*j-1)   = pid.gam*(P.v_max - qd(j));
    A(nL+2*j,:)   = -row;
    b(nL+2*j)     = pid.gam*(P.v_max + qd(j));
end

H  = eye(4);
f  = [-u_nom; pid.f_slack/sw];
lb = [-P.u_max*ones(3,1); 0];
ub = [ P.u_max*ones(3,1); Inf];
[z, ~, exitflag] = quadprog(H, f, A, b, [], [], lb, ub, [], P.qp_opts);

if exitflag > 0
    u = z(1:3);
    info.slack = z(4)/sw;
else
    u = min(max(u_nom, -P.u_max), P.u_max);
    info.slack = NaN;
end
info.exitflag = exitflag;
end
