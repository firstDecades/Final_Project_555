function log = simulate_arm(name, P)
%SIMULATE_ARM  Closed-loop simulation of one controller.
%
% Hierarchy (identical for every controller, only the top layer changes):
%   High level  (50 Hz):  controller -> joint acceleration command u
%   Low level  (500 Hz):  computed torque  tau = M_nom(q) u + h_nom(q,qd)
%   Plant (RK4, 2 ms):    M_true qdd + h_true + b qd = sat(tau)
%
% The computed-torque layer uses the NOMINAL model, the plant uses the
% TRUE one, so the mismatch reaches the high-level controllers as an
% unknown acceleration disturbance.
%
% name: 'PID+CBF' | 'MPC' | 'PID (no CBF)' | 'MPC (no dist. est.)'

Pc = P;      % per-run copy so variants can flip flags
switch name
    case 'PID+CBF'
        kind = 'pid';
    case 'PID (no CBF)'
        kind = 'pid';
        Pc.pid.use_cbf = false;
    case 'MPC'
        kind = 'mpc';
    case 'MPC (no dist. est.)'
        kind = 'mpc';
        Pc.mpc.offset_free = false;
    otherwise
        error('Unknown controller "%s"', name);
end

nSteps = round(Pc.T_sim/Pc.dt);
h = Pc.dt/Pc.n_sub;

log.name  = name;
log.t     = (0:nSteps).' * Pc.dt;
log.q     = zeros(nSteps+1, 3);
log.qd    = zeros(nSteps+1, 3);
log.ee    = zeros(nSteps+1, 2);
log.ref   = zeros(nSteps+1, 2);
log.u     = zeros(nSteps, 3);
log.tau   = zeros(nSteps*Pc.n_sub, 3);
log.ct    = zeros(nSteps, 1);     % controller compute time per call [s]
log.slack = zeros(nSteps, 1);
log.fail  = 0;                    % QP solver failures
log.clear = zeros(nSteps+1, 1);   % min distance from any link to obstacle SURFACE [m]

x = [Pc.qA; zeros(3,1)];
if strcmp(kind, 'pid')
    st.ei = zeros(2,1);
else
    st = mpc_setup(Pc);
end

log = record(log, 1, x, 0, Pc);
for n = 1:nSteps
    t = (n-1)*Pc.dt;
    q = x(1:3);
    qd = x(4:6);

    tic;
    if strcmp(kind, 'pid')
        [u, st, info] = pid_cbf_step(st, t, q, qd, Pc);
    else
        [u, st, info] = mpc_step(st, t, q, qd, Pc);
    end
    log.ct(n) = toc;
    log.u(n,:) = u.';
    log.slack(n) = info.slack;
    if info.exitflag <= 0
        log.fail = log.fail + 1;
    end

    % inner loop + plant, u held constant over the control period
    for j = 1:Pc.n_sub
        [Mn, hn] = arm_dynamics(x(1:3), x(4:6), Pc.L, Pc.m_nom, Pc.g);
        tau = Mn*u + hn;
        tau = min(max(tau, -Pc.tau_max), Pc.tau_max);
        log.tau((n-1)*Pc.n_sub + j, :) = tau.';
        k1 = plant(x, tau, Pc);
        k2 = plant(x + h/2*k1, tau, Pc);
        k3 = plant(x + h/2*k2, tau, Pc);
        k4 = plant(x + h*k3, tau, Pc);
        x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
    end
    log = record(log, n+1, x, n*Pc.dt, Pc);
end
end

function xdot = plant(x, tau, P)
q = x(1:3);
qd = x(4:6);
[M, hh] = arm_dynamics(q, qd, P.L, P.m_plant, P.g);
qdd = M \ (tau - hh - P.b_fric*qd);
xdot = [qd; qdd];
end

function log = record(log, idx, x, t, P)
q = x(1:3);
Pj = arm_joints(q, P.L);
log.q(idx,:)  = q.';
log.qd(idx,:) = x(4:6).';
log.ee(idx,:) = Pj(:,4).';
log.ref(idx,:) = min_jerk_ref(t, P).';
dmin = inf;
for i = 1:3
    s = closest_on_link(q, i, P.obs.c, P.L);
    p = arm_point(q, [], i, s, P.L);
    dmin = min(dmin, norm(p - P.obs.c) - P.obs.r);
end
log.clear(idx) = dmin;
end
