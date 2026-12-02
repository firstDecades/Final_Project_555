function [r, rd, rdd] = min_jerk_ref(t, P)
%MIN_JERK_REF  Shared high-level reference: straight line A->B in Cartesian
%   space with a minimum-jerk timing law. Both controllers track this exact
%   reference, so differences in the result come from the controllers.
%
%   tau = t/T clamped to [0,1]
%   s(tau) = 10 tau^3 - 15 tau^4 + 6 tau^5   (zero vel and accel at both ends)
%   r = xA + s (xB - xA)

T = P.T_traj;
d = P.xB - P.xA;
tau = min(max(t/T, 0), 1);
s = 10*tau^3 - 15*tau^4 + 6*tau^5;
if t < T
    sd  = (30*tau^2 - 60*tau^3 + 30*tau^4) / T;
    sdd = (60*tau - 180*tau^2 + 120*tau^3) / T^2;
else
    sd  = 0;
    sdd = 0;
end
r   = P.xA + s*d;
rd  = sd*d;
rdd = sdd*d;
end
