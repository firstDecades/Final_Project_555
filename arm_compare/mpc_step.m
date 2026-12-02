function [u, mpc, info] = mpc_step(mpc, t, q, qd, P)
%MPC_STEP  One 50 Hz update of the linear time-varying (LTV) MPC.
%
% Output u is a joint ACCELERATION command [3x1], same interface as PID+CBF.
%
% Each call solves, over the next N steps (0.8 s):
%   min  sum_k  Qy ||y_k - r_k||^2 + Qv ||qd_k||^2 + Qp ||q_k - q_post,k||^2 + Rr ||u_k||^2
%        + w delta^2 + f delta
%   s.t. |u| <= u_max, |qd_k| <= v_max,
%        obstacle distance of every link at every step >= -delta, delta >= 0
%
% Two things are nonlinear in q: the end-effector position y = fk(q) and
% the obstacle distance d(q). Both are linearized around q_bar_k, the
% trajectory predicted by last step's plan shifted one step forward:
%   y_k ~ fk(q_bar_k) + J(q_bar_k) (q_k - q_bar_k)
%   d_k ~ d(q_bar_k) + grad_d(q_bar_k) (q_k - q_bar_k),
%   grad_d = (p - c)' J_point / ||p - c||
% This makes the problem a QP (quadratic cost, linear constraints) that is
% re-linearized every control step. This is the standard "successive
% linearization" or LTV-MPC approach.
%
% Offset-free option: the inner loop uses the nominal model, so the real
% joint acceleration is u + d, where d comes from the payload and friction
% the model does not know about. Each step we measure
%   d_meas = (qd - qd_prev)/dt - u_prev
% low-pass it into d_hat, and add d_hat to every predicted input. Without
% this, MPC has no integral action and settles with a constant offset.

N  = P.mpc.N;
nU = 3*N;
x0 = [q; qd];

% ----- disturbance estimate -----
if P.mpc.offset_free && ~isempty(mpc.qd_prev)
    d_meas = (qd - mpc.qd_prev)/P.dt - mpc.u_prev;
    mpc.d_hat = (1 - P.mpc.beta)*mpc.d_hat + P.mpc.beta*d_meas;
end
Dv = repmat(mpc.d_hat, N, 1);

% ----- linearization trajectory from the shifted previous plan -----
U_sh   = [mpc.U_prev(4:end); zeros(3,1)];
q_free = mpc.Sxq*x0 + mpc.Suq*Dv;              % predicted q if U = 0
Qbar   = reshape(q_free + mpc.Suq*U_sh, 3, N); % column k = q_bar_k

Cb   = zeros(2*N, 3*N);     % block-diagonal stack of J(q_bar_k)
cvec = zeros(2*N, 1);       % fk(q_bar_k) - J q_bar_k
rvec = zeros(2*N, 1);       % reference positions
qpv  = zeros(3*N, 1);       % posture reference
Aob  = zeros(3*N, nU + 1);  % obstacle rows (3 links per step)
bob  = zeros(3*N, 1);
c = P.obs.c;
R = P.obs.R;
sw = sqrt(P.mpc.w_slack);   % slack scaling: delta = sigma/sw (better QP conditioning)
for k = 1:N
    r2 = 2*(k-1) + (1:2);
    r3 = 3*(k-1) + (1:3);
    qk = Qbar(:,k);
    tk = t + k*P.mpc.dtp;

    [p, J] = arm_point(qk, [], 3, 1, P.L);
    Cb(r2, r3) = J;
    cvec(r2)   = p - J*qk;
    rvec(r2)   = min_jerk_ref(tk, P);
    qpv(r3)    = posture_ref(tk, P);

    for i = 1:3
        s = closest_on_link(qk, i, c, P.L);
        [pi_, Ji] = arm_point(qk, [], i, s, P.L);
        dp = pi_ - c;
        nd = norm(dp);
        gr = (dp.'*Ji)/nd;                     % gradient of distance wrt q [1x3]
        row = 3*(k-1) + i;
        % nd - R + gr (q_k - qk) >= -delta,  q_k = q_free_k + Suq_k U
        Aob(row, 1:nU) = -gr*mpc.Suq(r3,:);
        Aob(row, nU+1) = -1/sw;
        bob(row)       = nd - R + gr*(q_free(r3) - qk);
    end
end

% ----- cost:  0.5 U'HU + f'U  -----
wy = P.mpc.Qy*ones(2*N, 1);
wy(end-1:end) = wy(end-1:end)*P.mpc.Pterm;
G  = Cb*mpc.Suq;                         % y = G U + y0
y0 = Cb*q_free + cvec - rvec;
v_free = mpc.Sxv*x0 + mpc.Suv*Dv;

H = G.'*(wy.*G) + P.mpc.Qv*(mpc.Suv.'*mpc.Suv) + P.mpc.Qp*(mpc.Suq.'*mpc.Suq) ...
    + P.mpc.Rr*eye(nU);
f = G.'*(wy.*y0) + P.mpc.Qv*mpc.Suv.'*v_free + P.mpc.Qp*mpc.Suq.'*(q_free - qpv);

% ----- constraints -----
Av = [mpc.Suv, zeros(nU,1); -mpc.Suv, zeros(nU,1)];
bv = [P.v_max - v_free; P.v_max + v_free];
A  = [Aob; Av];
b  = [bob; bv];

HH = blkdiag(H, 1);                      % slack variable sigma has unit weight
HH = 0.5*(HH + HH.');                    % enforce exact symmetry for quadprog
ff = [f; P.mpc.f_slack/sw];
lb = [-P.u_max*ones(nU,1); 0];
ub = [ P.u_max*ones(nU,1); Inf];

[z, ~, exitflag] = quadprog(HH, ff, A, b, [], [], lb, ub, [], P.qp_opts);

if exitflag > 0
    mpc.U_prev = z(1:nU);
    info.slack = z(nU+1)/sw;
else
    % Solver failure: keep executing the previous plan, shifted.
    mpc.U_prev = U_sh;
    info.slack = NaN;
end
u = mpc.U_prev(1:3);
info.exitflag = exitflag;

mpc.qd_prev = qd;
mpc.u_prev  = u;
end
