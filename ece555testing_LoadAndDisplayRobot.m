%load and display robot
clear 
clc

[robot, robotData]=loadrobot('kinovaGen3');
URDFSource = robotData.Source;
endEffectorName = 'EndEffector_Link';
gen3Axes = show(robot);
gen3Axes.CameraPositionMode = 'auto';

q = homeConfiguration(robot);
%q struct
disp(struct2table(q))
T = getTransform(robot, q, endEffectorName);
T
pos = tform2trvec(T);
quat = tform2quat(T);
pos
quat

%inverse kinematics
%sample target
%T_target = [0.707 0 0.707 0;
%            0 1 0 -0.5;
%            -0.707 0 0.707 1.1854;
%            0 0 0 1];
T_target = [1 0 0 0;
            0 1 0 0.5;
            0 0 1 1;
            0 0 0 1];
q_prev = q;
ik = inverseKinematics('RigidBodyTree', robot);
weights = [0.1 0.1 0.1 1 1 1]; %3D orientation weights + 3D position weights
sol_info = ik(endEffectorName, T_target, weights, q_prev);
disp(struct2table(sol_info))