function q = ik_planar3(x, phi, L, elbow)
%IK_PLANAR3  Inverse kinematics for a planar RRR arm.
%   x     : desired end-effector position [2x1]
%   phi   : desired tool angle q1+q2+q3 [rad]
%   elbow : +1 or -1, picks which of the two elbow solutions
%
% Step 1: back off from the tip along the tool direction to get the wrist.
% Step 2: solve the 2-link problem (law of cosines) for the wrist.
% Step 3: q3 makes the angles add up to phi.

w  = x - L(3)*[cos(phi); sin(phi)];                    % wrist position
c2 = (w.'*w - L(1)^2 - L(2)^2) / (2*L(1)*L(2));        % cos(q2), law of cosines
c2 = min(max(c2, -1), 1);
q2 = elbow*acos(c2);
q1 = atan2(w(2), w(1)) - atan2(L(2)*sin(q2), L(1) + L(2)*cos(q2));
q3 = phi - q1 - q2;
q  = [q1; q2; q3];
end
