function m = compute_metrics(log, P)
%COMPUTE_METRICS  The three comparison axes plus safety.
%
% COMPUTATIONAL SPEED
%   ct_mean/median/p95/max : wall-clock time of one controller call [ms]
%   overrun_pct            : % of calls slower than the 20 ms control period
%                            (on a real robot these would be missed deadlines)
%   The first call is dropped because it includes MATLAB's one-time warm-up.
%
% PATH EFFICIENCY
%   path_len   : length of the end-effector path actually traveled [m]
%   path_ratio : path_len / straight-line distance A->B  (1.00 = perfect,
%                but the obstacle blocks the straight line, so >1 is required)
%   effort     : integral of ||tau||^2 dt  [N^2 m^2 s]  (energy-like)
%
% POSITIONAL ACCURACY
%   rms_track  : RMS distance from the moving reference during the motion [mm]
%   final_err  : distance to goal at the end [mm]
%   ss_err     : mean distance to goal over the last 0.5 s [mm]
%   settle     : last time the error exceeded 2 mm [s]
%
% SAFETY
%   min_clear  : closest any link got to the obstacle SURFACE [mm]
%   violated   : true if min_clear < required margin (40 mm)

ee = log.ee;
seg = diff(ee, 1, 1);
m.path_len   = sum(sqrt(sum(seg.^2, 2)));
m.path_ratio = m.path_len / norm(P.xB - P.xA);

err   = sqrt(sum((ee - P.xB.').^2, 2));
track = sqrt(sum((ee - log.ref).^2, 2));
inMotion = log.t <= P.T_traj;
m.rms_track = 1000*sqrt(mean(track(inMotion).^2));
m.final_err = 1000*err(end);
nLast = round(0.5/P.dt);
m.ss_err = 1000*mean(err(end-nLast+1:end));
idx = find(err > 0.002, 1, 'last');
if isempty(idx)
    m.settle = 0;
else
    m.settle = log.t(idx);
end

m.min_clear = 1000*min(log.clear);
m.violated  = min(log.clear) < P.obs.margin - 1e-4;
m.max_slack = max(log.slack);
m.qp_fail   = log.fail;

dtau = P.dt/P.n_sub;
m.effort = sum(sum(log.tau.^2, 2))*dtau;

ct = sort(1000*log.ct(2:end));
m.ct_mean   = mean(ct);
m.ct_median = ct(ceil(0.50*numel(ct)));
m.ct_p95    = ct(ceil(0.95*numel(ct)));
m.ct_max    = ct(end);
m.overrun_pct = 100*mean(ct > 1000*P.dt);
end
