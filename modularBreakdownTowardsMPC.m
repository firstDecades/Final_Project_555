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
disp(struct2table(q));
T = getTransform(robot, q, endEffectorName);
disp("T:");
disp(T);
pos = tform2trvec(T);
quat = tform2quat(T);
disp("pos");
disp(pos);
disp("quat");
disp(quat);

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
disp(struct2table(sol_info));

%3-axis restriction + gravity
robot.DataFormat = 'column';
robot.Gravity = [0 0 -9.81];
body1 = rigidBody('shoulder_yaw');
body2 = rigidBody('shoulder_pitch');
body3 = rigidBody('elbow_pitch');
j1 = rigidBodyJoint('joint1', 'revolute');
j2 = rigidBodyJoint('joint2', 'revolute');
j3 = rigidBodyJoint('joint3', 'revolute');
jointTransforms = zeros(3, 8);

%loop through joints to see transform positions
for i = 1:numel(robot.Bodies)
    body = robot.Bodies{i};
    fprintf("Body %d: %-20s | Joint: %-12s (%s)\n", ...
        i, body.Name, body.Joint.Name, body.Joint.Type);
    disp(body.Joint.JointToParentTransform(1:3, 4));
    %added line below to store the joint transform position vector
    jointTransforms(:,i) = body.Joint.JointToParentTransform(1:3,4);
end
