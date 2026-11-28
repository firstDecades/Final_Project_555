%load and display robot
clear 
clc

[gen3Model, robotData]=loadrobot('kinovaGen3');
URDFSource = robotData.Source;
gen3Axes = show(gen3Model);
gen3Axes.CameraPositionMode = 'auto';