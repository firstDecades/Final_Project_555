function [u, mpc, info] = mpc_step(mpc, t, q, qd, P)
%MPC_STEP  50 Hz linear time-varying MPC for the 3D arm.
%
% Output u: joint acceleration command [3x1], same interface as PID+CBF.
%
% Over the next N = 20 steps (0.8 s) it solves
%   min  sum_k  Qy ||y_k - r_k||^2 + Qv ||qd_k||^2 + Rr ||u_k||^2  (+ slack penalty)
%   s.t. |u| <= u_max,  |qd_k| <= v_max,
%        distance from each moving link to the sphere >= R - delta at every step
% y_k is the 3D tip position. Tip position and link-to-sphere distance are
% nonlinear in q, so both are linearized around q_bar_k, the previous plan
% shifted forward one step:
%   y_k ~ fk(q_bar_k) + J(q_bar_k)(q_k - q_bar_k)
%   d_k ~ d(q_bar_k) + grad_d (q_k - q_bar_k),   grad_d = (p - c)' J_point / ||p - c||
% Offset-free: d_hat (unmodeled joint acceleration from payload and friction)
% is estimated each step and added to the prediction.
% There is no posture term here: with a 3D task and 3 joints, the tip
% position fixes the whole arm (for a given elbow-up/down choice).

N  = P.mpc.N;
nU = 3*N;
x0 = [q; qd];
links = P.obs.links;
nL = numel(links);

if P.mpc.offset_free && ~isempty(mpc.qd_prev)
    d_meas = (qd - mpc.qd_prev)/P.dt - mpc.u_prev;
    mpc.d_hat = (1 - P.mpc.beta)*mpc.d_hat + P.mpc.beta*d_meas;
end
Dv = repmat(mpc.d_hat, N, 1);

U_sh   = [mpc.U_prev(4:end); zeros(3,1)];
q_free = mpc.Sxq*x0 + mpc.Suq*Dv;
Qbar   = reshape(q_free + mpc.Suq*U_sh, 3, N);

Cb   = zeros(3*N, 3*N);
cvec = zeros(3*N, 1);
rvec = zeros(3*N, 1);
Aob  = zeros(nL*N, nU + 1);
bob  = zeros(nL*N, 1);
c = P.obs.c;
R = P.obs.R;
sw = sqrt(P.mpc.w_slack);
for k = 1:N
    r3 = 3*(k-1) + (1:3);
    qk = Qbar(:,k);
    [p, J] = arm3d_point(qk, [], 3, 1, P);
    Cb(r3, r3) = J;
    cvec(r3)   = p - J*qk;
    rvec(r3)   = min_jerk_ref(t + k*P.mpc.dtp, P);
    for m = 1:nL
        i = links(m);
        s = closest_on_link3d(qk, i, c, P);
        [pi_, Ji] = arm3d_point(qk, [], i, s, P);
        dp = pi_ - c;
        nd = norm(dp);
        gr = (dp.'*Ji)/nd;
        row = nL*(k-1) + m;
        Aob(row, 1:nU) = -gr*mpc.Suq(r3,:);
        Aob(row, nU+1) = -1/sw;
        bob(row)       = nd - R + gr*(q_free(r3) - qk);
    end
end

wy = P.mpc.Qy*ones(3*N, 1);
wy(end-2:end) = wy(end-2:end)*P.mpc.Pterm;
G  = Cb*mpc.Suq;
y0 = Cb*q_free + cvec - rvec;
v_free = mpc.Sxv*x0 + mpc.Suv*Dv;

H = G.'*(wy.*G) + P.mpc.Qv*(mpc.Suv.'*mpc.Suv) + P.mpc.Rr*eye(nU);
f = G.'*(wy.*y0) + P.mpc.Qv*mpc.Suv.'*v_free;

A = [Aob; mpc.Suv, zeros(nU,1); -mpc.Suv, zeros(nU,1)];
b = [bob; P.v_max - v_free; P.v_max + v_free];

HH = blkdiag(H, 1);
HH = 0.5*(HH + HH.');
ff = [f; P.mpc.f_slack/sw];
lb = [-P.u_max*ones(nU,1); 0];
ub = [ P.u_max*ones(nU,1); Inf];
[z, ~, exitflag] = quadprog(HH, ff, A, b, [], [], lb, ub, [], P.qp_opts);

if exitflag > 0
    mpc.U_prev = z(1:nU);
    info.slack = z(nU+1)/sw;
else
    mpc.U_prev = U_sh;
    info.slack = NaN;
end
u = mpc.U_prev(1:3);
info.exitflag = exitflag;
mpc.qd_prev = qd;
mpc.u_prev  = u;
end
