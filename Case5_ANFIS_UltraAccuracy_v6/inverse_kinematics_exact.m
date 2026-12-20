function [theta1d, theta2d] = inverse_kinematics_exact(xd, yd)
%INVERSE_KINEMATICS_EXACT  Original analytic IKM (the reference the ANFIS has learned).
%   Same equations as the block inverse_kinematics of Case1, Case2 and Case3.
    l1 = 1;
    l2 = 1;
    theta2d = acos((xd^2 + yd^2 - l1^2 - l2^2) / (2 * l1 * l2));
    theta1d = atan(yd / xd) - atan((l2 * sin(theta2d)) / (l1 + l2 * cos(theta2d)));
end
