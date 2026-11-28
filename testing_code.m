clear; clc; close all;
mpcverbosity('off');

%% 1. Load Kinova Gen3 & Build 3-DOF RRR Spatial Model
[gen3Full, robotData] = loadrobot('kinovaGen3', 'DataFormat', 'row', 'Gravity', [0 0 -9.81]);
fprintf('Loaded Kinova Gen3 reference (%s)\n\n', robotData.Source);

currentRobotJConfig = homeConfiguration(gen3Full);
numJoints = numel(currentRobotJConfig);
endEffector = "EndEffector_Link";
timeStep = 0.01; %s
toolSpeed = 0.1; %m/s

jointInit = currentRobotJConfig;
taskInit = getTransform(gen3Full, jointInit, endEffector);

taskFinal = trvec2tform([1/sqrt(2), 0, -1/sqrt(2)]) * axang2tform([0 1 0 pi]);

%task space trajectory
distance = norm(tform2trvec(taskInit) - tform2trvec(taskFinal));

initTime = 0;
finalTime = (distance/toolSpeed) - initTime;
trajTimes = initTime:timeStep:finalTime;
timeInterval = [trajTimes(1); trajTimes(end)];
[taskWaypoints,taskVelocities] = transformtraj(taskInit,taskFinal,timeInterval,trajTimes); 


%lock joints
activeIdx = [1,2,4];
revCount = 0;

pid1_d = ss(c2d(pid(55, 18, 14, 0.02), timeStep));
pid2_d = ss(c2d(pid(65, 22, 16, 0.02), timeStep));
pid3_d = ss(c2d(pid(40, 14, 10, 0.02), timeStep));

iviz = interactiveRigidBodyTree(gen3Full);
ax = gca;
hold(ax, 'on');

x = squeeze(taskWaypoints(1,4,:));
y = squeeze(taskWaypoints(2,4,:));
z = squeeze(taskWaypoints(3,4,:));

plot3(ax, x,y,z)
%exampleHelperSetupWorkspace(ax);

%open_system('modelWithSimplifiedSystemDynamics.slx');

%
%for i=1:gen3Full.NumBodies
%    joint = gen3Full.Bodies{i}.Joint;
%    if strcmp(joint.Type, 'revolute')
%        revCount = revCount + 1;
%        if ~ismember(revCount, activeIdx)
%           fixedJoint = rigidBodyJoint([joint.Name '_fixed'], 'fixed');
%            setFixedTransform(fixedJoint, joint.JointToParentTransform / joint.ChildToJointTransform);
%            replaceJoint(gen3Full, gen3Full.Bodies{i}.Name, fixedJoint);
%       end
%    end
%end
%for i=1:gen3Full.NumBodies
%    fprintf('Joint %u: %s\n\n', i, gen3Full.Bodies{i}.Joint.Name);
%end