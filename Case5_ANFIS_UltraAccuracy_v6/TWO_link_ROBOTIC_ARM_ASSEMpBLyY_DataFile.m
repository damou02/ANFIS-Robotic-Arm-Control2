% Simscape(TM) Multibody(TM) version: 5.2

% This is a model data file derived from a Simscape Multibody Import XML file using the smimport function.
% The data in this file sets the block parameter values in an imported Simscape Multibody model.
% For more information on this file, see the smimport function help page in the Simscape Multibody documentation.
% You can modify numerical values, but avoid any other changes to this file.
% Do not add code to this file. Do not edit the physical units shown in comments.

%%%VariableName:smiData


%============= RigidTransform =============%

%Initialize the RigidTransform structure array by filling in null values.
smiData.RigidTransform(5).translation = [0.0 0.0 0.0];
smiData.RigidTransform(5).angle = 0.0;
smiData.RigidTransform(5).axis = [0.0 0.0 0.0];
smiData.RigidTransform(5).ID = '';

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(1).translation = [3.3464566929133834 0 0.29527559055118136];  % in
smiData.RigidTransform(1).angle = 0;  % rad
smiData.RigidTransform(1).axis = [0 0 0];
smiData.RigidTransform(1).ID = 'B[Part_1_Arm__1-1:-:Part_2_Arm__2-1]';

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(2).translation = [-3.3464566929139696 -4.4671905063964346e-13 -0.2952755905511748];  % in
smiData.RigidTransform(2).angle = 1.3531002267001994e-15;  % rad
smiData.RigidTransform(2).axis = [0.95701758334182241 -0.29002990393160849 -1.8778576471070418e-16];
smiData.RigidTransform(2).ID = 'F[Part_1_Arm__1-1:-:Part_2_Arm__2-1]';

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(3).translation = [0 3.9370078740157473 -0.19685039370078813];  % in
smiData.RigidTransform(3).angle = 3.1415926535897931;  % rad
smiData.RigidTransform(3).axis = [1 0 -1.3877787807814457e-16];
smiData.RigidTransform(3).ID = 'B[Part_0_LINK__0-1:-:Part_1_Arm__1-1]';

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(4).translation = [-3.3464566929133208 -3.907985046680551e-14 -0.29527559055117947];  % in
smiData.RigidTransform(4).angle = 1.1443916996305596e-15;  % rad
smiData.RigidTransform(4).axis = [0.25499462852972204 0.96694246955079444 1.4108354743262134e-16];
smiData.RigidTransform(4).ID = 'F[Part_0_LINK__0-1:-:Part_1_Arm__1-1]';

%Translation Method - Cartesian
%Rotation Method - Arbitrary Axis
smiData.RigidTransform(5).translation = [-0.49707226174177638 0 6.4129075918205345];  % in
smiData.RigidTransform(5).angle = 2.5071504938966473;  % rad
smiData.RigidTransform(5).axis = [-0 -1 -0];
smiData.RigidTransform(5).ID = 'RootGround[Part_0_LINK__0-1]';


%============= Solid =============%
%Center of Mass (CoM) %Moments of Inertia (MoI) %Product of Inertia (PoI)

%Initialize the Solid structure array by filling in null values.
smiData.Solid(3).mass = 0.0;
smiData.Solid(3).CoM = [0.0 0.0 0.0];
smiData.Solid(3).MoI = [0.0 0.0 0.0];
smiData.Solid(3).PoI = [0.0 0.0 0.0];
smiData.Solid(3).color = [0.0 0.0 0.0];
smiData.Solid(3).opacity = 0.0;
smiData.Solid(3).ID = '';

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(1).mass = 0.39323601049344659;  % kg
smiData.Solid(1).CoM = [-0.48772364435744031 15.265182358959381 0.025774014338779596];  % mm
smiData.Solid(1).MoI = [623.9332196394007 990.04239202450333 632.71205360603449];  % kg*mm^2
smiData.Solid(1).PoI = [-0.8587495045332455 -0.0049442974859181654 7.496835071287463];  % kg*mm^2
smiData.Solid(1).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiData.Solid(1).opacity = 1;
smiData.Solid(1).ID = 'Part_0_LINK__0*:*Default';

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(2).mass = 0.11549757185565818;  % kg
smiData.Solid(2).CoM = [-11.750082126574055 -3.4035015878095916 0.38380739989607676];  % mm
smiData.Solid(2).MoI = [16.462757965257136 372.23085464315329 383.37283222137796];  % kg*mm^2
smiData.Solid(2).PoI = [-0.1508616832813629 3.5808818089591368 3.8810859601685839];  % kg*mm^2
smiData.Solid(2).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiData.Solid(2).opacity = 1;
smiData.Solid(2).ID = 'Part_1_Arm__1*:*Default';

%Inertia Type - Custom
%Visual Properties - Simple
smiData.Solid(3).mass = 0.097873999921116006;  % kg
smiData.Solid(3).CoM = [-17.516277345354261 -3.1669355908471291 0.47297799734419288];  % mm
smiData.Solid(3).MoI = [12.003727494901325 333.39875948798505 338.92397180073482];  % kg*mm^2
smiData.Solid(3).PoI = [-0.14659131120317731 3.1239936305499296 3.4758202155368574];  % kg*mm^2
smiData.Solid(3).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiData.Solid(3).opacity = 1;
smiData.Solid(3).ID = 'Part_2_Arm__2*:*Default';


%============= Joint =============%
%X Revolute Primitive (Rx) %Y Revolute Primitive (Ry) %Z Revolute Primitive (Rz)
%X Prismatic Primitive (Px) %Y Prismatic Primitive (Py) %Z Prismatic Primitive (Pz) %Spherical Primitive (S)
%Constant Velocity Primitive (CV) %Lead Screw Primitive (LS)
%Position Target (Pos)

%Initialize the RevoluteJoint structure array by filling in null values.
smiData.RevoluteJoint(2).Rz.Pos = 0.0;
smiData.RevoluteJoint(2).ID = '';

smiData.RevoluteJoint(1).Rz.Pos = -74.457983868431199;  % deg
smiData.RevoluteJoint(1).ID = '[Part_1_Arm__1-1:-:Part_2_Arm__2-1]';

smiData.RevoluteJoint(2).Rz.Pos = -104.78615791135346;  % deg
smiData.RevoluteJoint(2).ID = '[Part_0_LINK__0-1:-:Part_1_Arm__1-1]';

