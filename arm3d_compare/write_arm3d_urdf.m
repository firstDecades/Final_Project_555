function write_arm3d_urdf(P, filename)
%WRITE_ARM3D_URDF  Describe the arm (and the obstacle) as a URDF file.
%   URDF is the standard XML robot description used by ROS. Simscape
%   Multibody's smimport turns it into a multibody model automatically,
%   which is far more reliable than placing every block by hand.
%
%   Frames follow the same chain as the kinematics:
%     base_link -> yaw (about +Z) -> turret
%     turret    -> shoulder (at height h0, about -Y) -> upper_arm
%     upper_arm -> elbow (at x = L2, about -Y) -> forearm
%   The pitch axes are -Y so that a positive angle raises the link,
%   matching q2, q3 in arm3d_point.m. With all joints at 0, the upper arm
%   and forearm point straight out along +X.

if nargin < 2
    filename = 'arm3d.urdf';
end
fid = fopen(filename, 'w');
if fid < 0
    error('Could not open %s for writing.', filename);
end
cleaner = onCleanup(@() fclose(fid));

h0 = P.h0; L2 = P.L2; L3 = P.L3;
m = P.m_nom;

w = @(varargin) fprintf(fid, varargin{:});
w('<?xml version="1.0"?>\n<robot name="arm3d">\n');
w('  <material name="black"><color rgba="0.1 0.1 0.1 1"/></material>\n');
w('  <material name="red"><color rgba="0.85 0.1 0.1 1"/></material>\n');
w('  <material name="green"><color rgba="0.1 0.7 0.2 1"/></material>\n');
w('  <material name="blue"><color rgba="0.15 0.25 0.85 1"/></material>\n');
w('  <material name="dark"><color rgba="0.2 0.2 0.22 1"/></material>\n');
w('  <material name="pink"><color rgba="1 0.3 0.8 1"/></material>\n');
w('  <material name="gray"><color rgba="0.5 0.5 0.5 1"/></material>\n');
w('  <material name="orange"><color rgba="1 0.6 0 0.25"/></material>\n');

% base plate (fixed to the world)
w('  <link name="base_link">\n');
w('    <visual><origin xyz="0 0 0.02"/><geometry><cylinder radius="0.16" length="0.04"/></geometry><material name="black"/></visual>\n');
inertial(w, 5.0, [0 0 0.02], [0.03 0.03 0.06]);
w('  </link>\n');

% turret: column + shoulder housing
w('  <link name="turret">\n');
w('    <visual><origin xyz="0 0 %g"/><geometry><cylinder radius="0.06" length="%g"/></geometry><material name="red"/></visual>\n', (0.04 + h0)/2, h0 - 0.04);
w('    <visual><origin xyz="0 0 %g" rpy="1.5708 0 0"/><geometry><cylinder radius="0.055" length="0.12"/></geometry><material name="dark"/></visual>\n', h0);
inertial(w, m(1), [0 0 h0/2], [m(1)*h0^2/12, m(1)*h0^2/12, m(1)*P.r_col^2/2]);
w('  </link>\n');

% upper arm: box + elbow housing
w('  <link name="upper_arm">\n');
w('    <visual><origin xyz="%g 0 0"/><geometry><box size="%g 0.07 0.06"/></geometry><material name="green"/></visual>\n', L2/2, L2);
w('    <visual><origin xyz="%g 0 0" rpy="1.5708 0 0"/><geometry><cylinder radius="0.045" length="0.10"/></geometry><material name="dark"/></visual>\n', L2);
inertial(w, m(2), [L2/2 0 0], [m(2)*P.r_link^2/2, m(2)*L2^2/12, m(2)*L2^2/12]);
w('  </link>\n');

% forearm: box + tool tip
w('  <link name="forearm">\n');
w('    <visual><origin xyz="%g 0 0"/><geometry><box size="%g 0.055 0.05"/></geometry><material name="blue"/></visual>\n', L3/2, L3);
w('    <visual><origin xyz="%g 0 0"/><geometry><sphere radius="0.025"/></geometry><material name="pink"/></visual>\n', L3);
inertial(w, m(3), [L3/2 0 0], [m(3)*P.r_link^2/2, m(3)*L3^2/12, m(3)*L3^2/12]);
w('  </link>\n');

% obstacle and its clearance zone (fixed to the base)
w('  <link name="obstacle">\n');
w('    <visual><geometry><sphere radius="%g"/></geometry><material name="gray"/></visual>\n', P.obs.r);
w('    <visual><geometry><sphere radius="%g"/></geometry><material name="orange"/></visual>\n', P.obs.R);
inertial(w, 0.1, [0 0 0], [1e-4 1e-4 1e-4]);
w('  </link>\n');

% joints
w('  <joint name="yaw" type="revolute"><parent link="base_link"/><child link="turret"/>\n');
w('    <origin xyz="0 0 0"/><axis xyz="0 0 1"/><limit lower="-3.1416" upper="3.1416" effort="100" velocity="5"/></joint>\n');
w('  <joint name="shoulder" type="revolute"><parent link="turret"/><child link="upper_arm"/>\n');
w('    <origin xyz="0 0 %g"/><axis xyz="0 -1 0"/><limit lower="-3.1416" upper="3.1416" effort="100" velocity="5"/></joint>\n', h0);
w('  <joint name="elbow" type="revolute"><parent link="upper_arm"/><child link="forearm"/>\n');
w('    <origin xyz="%g 0 0"/><axis xyz="0 -1 0"/><limit lower="-3.1416" upper="3.1416" effort="100" velocity="5"/></joint>\n', L2);
w('  <joint name="obstacle_mount" type="fixed"><parent link="base_link"/><child link="obstacle"/>\n');
w('    <origin xyz="%g %g %g"/></joint>\n', P.obs.c(1), P.obs.c(2), P.obs.c(3));
w('</robot>\n');
end

function inertial(w, mass, com, Idiag)
w('    <inertial><origin xyz="%g %g %g"/><mass value="%g"/>', com(1), com(2), com(3), mass);
w('<inertia ixx="%g" ixy="0" ixz="0" iyy="%g" iyz="0" izz="%g"/></inertial>\n', Idiag(1), Idiag(2), Idiag(3));
end
