function mdl = simscape_playback(lg, P, mdl)
%SIMSCAPE_PLAYBACK  Replay a simulated run in Simscape Multibody's Mechanics Explorer.
%   simscape_playback(logs{1}, P)    % PID+CBF
%   simscape_playback(logs{2}, P)    % MPC
%
% What it does:
%   1. Writes arm3d.urdf (write_arm3d_urdf.m) and imports it with smimport,
%      which builds a Simscape Multibody model with the right bodies,
%      frames, colors and revolute joints.
%   2. Switches each revolute joint to "motion provided by input", so the
%      joint angle is driven by a signal instead of by physics.
%   3. Feeds each joint the angle history q(t) from the MATLAB simulation
%      through From Workspace -> Simulink-PS Converter blocks. The converter
%      also needs the angle's 1st and 2nd derivatives, so it is set to
%      produce them with a 2nd-order filter (time constant 5 ms).
%   4. Runs the model. Mechanics Explorer opens and shows the arm; after
%      the run use its playback controls to replay, slow down, change the
%      camera, or record a video (the record button in its toolbar).
%
% The physics (and the comparison numbers) come from the MATLAB simulation.
% Simscape is used here as the 3D viewer only.

if nargin < 3
    mdl = 'arm3d_playback';
end
if isempty(ver('sm')) && isempty(which('smimport'))
    error('Simscape Multibody (smimport) was not found.');
end
jointNames = {'yaw', 'shoulder', 'elbow'};

% ---------- 1. build the model from URDF (rebuilt each time) ----------
if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
if exist([mdl '.slx'], 'file')
    delete([mdl '.slx']);
end
urdf = fullfile(pwd, 'arm3d.urdf');
write_arm3d_urdf(P, urdf);
smimport(urdf, 'ModelName', mdl);
fprintf('Imported %s into model "%s".\n', urdf, mdl);

% ---------- 2-3. drive each joint from the logged angles ----------
allBlocks = find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Type', 'Block');
for j = 1:3
    jb = find_joint_block(allBlocks, jointNames{j});
    sys = get_param(jb, 'Parent');

    ph0 = get_param(jb, 'PortHandles');
    try
        set_param(jb, 'TorqueActuationMode', 'ComputedTorque');
    catch
        % some releases set this automatically once motion is an input
    end
    set_param(jb, 'MotionActuationMode', 'InputMotion');
    ph1 = get_param(jb, 'PortHandles');
    newPort = setdiff([ph1.LConn, ph1.RConn], [ph0.LConn, ph0.RConn]);
    if numel(newPort) ~= 1
        error('Could not find the new motion input port on joint "%s".', jointNames{j});
    end

    % angle history as a [time, value] matrix in the base workspace
    varName = sprintf('arm3d_q%d', j);
    assignin('base', varName, [lg.t, lg.q(:,j)]);

    jpos = get_param(jb, 'Position');
    fw = add_block('simulink/Sources/From Workspace', [sys '/' varName '_src'], ...
        'MakeNameUnique', 'on', 'VariableName', varName, ...
        'OutputAfterFinalValue', 'Holding final value', ...
        'Position', jpos + [-260 -60 -200 -40]);
    cv = add_block('nesl_utility/Simulink-PS Converter', [sys '/' varName '_ps'], ...
        'MakeNameUnique', 'on', 'Position', jpos + [-150 -60 -120 -40]);
    configure_converter(cv);

    fwp = get_param(fw, 'PortHandles');
    cvp = get_param(cv, 'PortHandles');
    add_line(sys, fwp.Outport(1), cvp.Inport(1), 'autorouting', 'on');
    add_line(sys, cvp.RConn(1), newPort, 'autorouting', 'on');
    fprintf('  joint %-8s <- %s\n', jointNames{j}, varName);
end

% ---------- 4. run ----------
set_param(mdl, 'StopTime', num2str(lg.t(end)));
fprintf('Running %s for %s ... Mechanics Explorer will open.\n', mdl, lg.name);
sim(mdl);
end

% ---------------------------------------------------------------------
function jb = find_joint_block(allBlocks, jname)
% A revolute joint block is any block that has a MotionActuationMode
% parameter; pick the one whose name matches the URDF joint name.
jb = '';
for k = 1:numel(allBlocks)
    b = allBlocks{k};
    nm = lower(get_param(b, 'Name'));
    if ~contains(nm, jname)
        continue
    end
    prm = get_param(b, 'ObjectParameters');
    if isfield(prm, 'MotionActuationMode')
        if strcmp(nm, jname) || isempty(jb)
            jb = b;
        end
    end
end
if isempty(jb)
    error(['No revolute joint block named like "%s" was found in the imported model. ', ...
        'Open the model, check the joint block names, and edit jointNames in simscape_playback.m.'], jname);
end
end

function configure_converter(cv)
% Units and input filtering. Parameter names have changed between
% releases, so try the known variants.
set_first(cv, {'Unit'}, 'rad');
set_first(cv, {'FilteringAndDerivatives', 'PsFilteringAndDerivatives'}, 'filter');
set_first(cv, {'SimscapeFilterOrder', 'FilterOrder'}, '2');
set_first(cv, {'InputFilterTimeConstant'}, '0.005');
end

function set_first(blk, names, value)
for k = 1:numel(names)
    try
        set_param(blk, names{k}, value);
        return
    catch
    end
end
warning(['Could not set "%s" on %s. Open the Simulink-PS Converter and set it by hand ', ...
    '(Input Handling tab: "Filter input, derivatives calculated", 2nd order; Units: rad).'], ...
    names{1}, getfullname(blk));
end
