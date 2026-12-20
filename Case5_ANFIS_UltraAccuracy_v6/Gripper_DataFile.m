%GRIPPER_DATAFILE  Mass properties of the gripper Part_3_Gripper (read by the model).
%
%   The model runs this file each time you press Run (InitFcn callback).
%   To try another design, change the material below, save, and Run again.
%   The geometry (and so the position of the grasp point) does not change:
%   the forward and inverse kinematics (FKM, IKM) of the robot stay the same.
%
%   Values computed from the CAD part Part_3_Gripper.STEP (frame of Arm 2:
%   x along the arm, joint 2 at x = -85 mm, tip of the arm at x = +85 mm,
%   z = axis of the joints). Grasp point (TCP): [85 0 51.5] mm.
%
%   Prepared by Dr. Djeffal Selman - National Polytechnic School of
%   Constantine - Department of Mechanical Engineering.

gripper_material = 'aluminium';     % 'PLA', 'aluminium', 'steel' or 'custom'

if strcmpi(gripper_material, 'custom')
    % Your own design (final question of the task): paste here the values given by
    % SolidWorks (Evaluate > Mass Properties, units g and mm, output coordinate system
    % = origin of Arm 2), and export your part as Part_3_Gripper.STL in this folder.
    gripData.mass  = 0.050;                 % kg
    gripData.CoM   = [85 0 27];             % mm
    gripData.MoI   = [12 13 6];             % kg*mm^2 (Lxx Lyy Lzz, about the CoM)
    gripData.PoI   = [0 0 0];               % kg*mm^2
    gripData.color = [0.95 0.55 0.10];
    gripData.TCP   = [85 0 51.5];
    fprintf('Gripper: custom design, mass %.1f g\n', 1000*gripData.mass);
    return
end
switch lower(gripper_material)
    case 'pla',       rho = 1240;   % kg/m^3 (3-D printed)
    case 'aluminium', rho = 2700;   % kg/m^3
    case 'steel',     rho = 7850;   % kg/m^3
    otherwise,        error('gripper_material must be ''PLA'', ''aluminium'', ''steel'' or ''custom''');
end

V_mm3 = 26847.0;                                   % volume of the gripper (mm^3)
gripData.mass  = rho*V_mm3*1e-9;                   % kg
gripData.CoM   = [85.0000 0.0000 26.8316];        % mm, frame of Arm 2
gripData.MoI   = rho*[6.013815e-03 6.388951e-03 3.017205e-03];   % kg*mm^2 about the CoM
gripData.PoI   = [0 0 0];                          % kg*mm^2 [Iyz Izx Ixy] (symmetric part)
gripData.color = [0.95 0.55 0.10];
gripData.TCP   = [85 0 51.5];                      % grasp point (mm), same x, y as the tip of Arm 2
fprintf('Gripper: %s, mass %.1f g\n', gripper_material, 1000*gripData.mass);
