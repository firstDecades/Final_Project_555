function Pj = arm_joints(q, L)
%ARM_JOINTS  Positions of base, joint 2, joint 3 and end effector [2x4].
th = cumsum(q(:));
Pj = zeros(2,4);
for k = 1:3
    Pj(:,k+1) = Pj(:,k) + L(k)*[cos(th(k)); sin(th(k))];
end
end
