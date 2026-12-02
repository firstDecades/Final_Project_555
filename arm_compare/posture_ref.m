function qp = posture_ref(t, P)
%POSTURE_REF  Joint "posture" the arm should prefer, blended from qA to qB
%   with the same min-jerk timing as the Cartesian reference.
%   The end-effector task uses 2 of the 3 joints' worth of freedom; this
%   reference decides what the leftover (redundant) freedom does.
tau = min(max(t/P.T_traj, 0), 1);
s = 10*tau^3 - 15*tau^4 + 6*tau^5;
qp = P.qA + s*(P.qB - P.qA);
end
