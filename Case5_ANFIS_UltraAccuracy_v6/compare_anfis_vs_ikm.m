%COMPARE_ANFIS_VS_IKM  Error of the ANFIS IKM against the exact IKM on the trajectory of the TP.
%   Run it in this folder (no Simulink needed). It uses
%       inverse_kinematics.m        (ANFIS, same code as the block of the model)
%       inverse_kinematics_exact.m  (original equations)
%       Desired_Trajectory.m
%   Error = ANFIS - IKM. The tip errors use the FKM with L1 = L2 = 0.17 m.

clear; clc; close all
Lmm = 170;                                   % L = 0.17 m, to give the tip errors in mm
t   = (0:0.005:16)';
n   = numel(t);
[xd, yd, a1, a2, b1, b2] = deal(zeros(n, 1));
for i = 1:n
    [xd(i), yd(i)] = Desired_Trajectory(t(i));
    [a1(i), a2(i)] = inverse_kinematics_exact(xd(i), yd(i));   % exact IKM
    [b1(i), b2(i)] = inverse_kinematics(xd(i), yd(i));         % ANFIS
end
xa = cos(a1) + cos(a1 + a2);   ya = sin(a1) + sin(a1 + a2);    % tip with the IKM angles (FKM)
xb = cos(b1) + cos(b1 + b2);   yb = sin(b1) + sin(b1 + b2);    % tip with the ANFIS angles

err = {'theta1 (deg)',                    rad2deg(b1 - a1);
       'theta2 (deg)',                    rad2deg(b2 - a2);
       'x of the tip (mm)',               Lmm*(xb - xa);
       'y of the tip (mm)',               Lmm*(yb - ya);
       'orientation theta1+theta2 (deg)', rad2deg((b1 + b2) - (a1 + a2))};
fprintf('\n%-34s %12s %12s %12s\n', 'Error = ANFIS - IKM', 'RMSE', 'max |e|', 'mean |e|');
for i = 1:size(err, 1)
    e = err{i, 2};
    fprintf('%-34s %12.3e %12.3e %12.3e\n', err{i,1}, sqrt(mean(e.^2)), max(abs(e)), mean(abs(e)));
end

figure('Name', 'ANFIS vs IKM', 'Color', 'w');
subplot(3,1,1);
plot(t, rad2deg(a1), 'b-', t, rad2deg(b1), 'r--', t, rad2deg(a2), 'k-', t, rad2deg(b2), 'g--', 'LineWidth', 1.2);
grid on; ylabel('angle (deg)'); title('Desired angles: IKM (solid) and ANFIS (dashed)');
legend('\theta_1 IKM', '\theta_1 ANFIS', '\theta_2 IKM', '\theta_2 ANFIS', 'Location', 'best');
subplot(3,1,2);
plot(t, rad2deg(b1 - a1), 'r', t, rad2deg(b2 - a2), 'g', 'LineWidth', 1.2);
grid on; ylabel('angle error (deg)'); legend('\theta_1', '\theta_2', 'Location', 'best');
subplot(3,1,3);
plot(t, Lmm*(xb - xa), 'r', t, Lmm*(yb - ya), 'g', 'LineWidth', 1.2);
grid on; xlabel('t (s)'); ylabel('tip error (mm)'); legend('x', 'y', 'Location', 'best');
