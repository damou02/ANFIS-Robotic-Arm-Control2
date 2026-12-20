function robot_animation(mdl, th1, th2)
%ROBOT_ANIMATION  Live animation of the 2-DOF robot, called by the
%                 Forward_Kinematics block of the Simulink model.
%
%   robot_animation(mdl, th1, th2)
%       mdl : name of the model that is running (text)
%       th1 : measured angle of joint 1 (rad)
%       th2 : measured angle of joint 2 (rad)
%
%   If the model contains the block Gripper (TP gripper), the gripper is
%   drawn in orange on the tip of link 2 and its mass is shown.
%
%   The window shows
%     left   : the two links, the desired path (blue) and the tip path (red)
%     right  : desired and actual joint angles versus time (degrees)
%
%   The desired values are computed with Desired_Trajectory.m and
%   inverse_kinematics.m (same code as the two blocks of the model), so
%   these two files must stay in the same folder as the model.
%
%   Prepared by Dr. Djeffal Selman - National Polytechnic School of
%   Constantine - Department of Mechanical Engineering.

persistent S

frameStep = 0.02;        % one picture every 0.02 s of simulated time
speed     = 1;           % 1 = real time, 2 = twice as fast, 0.5 = slow motion
l1 = 1;  l2 = 1;         % link lengths used in Forward_Kinematics

t = get_param(mdl, 'SimulationTime');

newRun = isempty(S) || ~strcmp(S.mdl, mdl) || t < S.tLast - 0.5;
if newRun
    S = createWindow(mdl);
elseif ~isgraphics(S.fig)
    return                                  % window closed by the user
end
S.tLast = max(S.tLast, t);
if t < S.tDraw + frameStep && ~newRun
    return                                  % not yet time for a new picture
end
S.tDraw = t;

% desired values at this time
[xd, yd]   = Desired_Trajectory(t);
[t1d, t2d] = inverse_kinematics(xd, yd);

% robot geometry
ex = l1*cos(th1);            ey = l1*sin(th1);              % elbow
tx = ex + l2*cos(th1 + th2); ty = ey + l2*sin(th1 + th2);   % tip

set(S.links, 'XData', [0 ex tx], 'YData', [0 ey ty]);
% gripper (seen along the joint axis): a block on the tip of link 2
if S.gripM > 0
    u = [cos(th1 + th2) sin(th1 + th2)];  v = [-u(2) u(1)];
    cx = tx + 0.09*[1 1 -1 -1]*u(1) + 0.08*[1 -1 -1 1]*v(1);
    cy = ty + 0.09*[1 1 -1 -1]*u(2) + 0.08*[1 -1 -1 1]*v(2);
    set(S.grip, 'XData', cx, 'YData', cy, 'Visible', 'on');
    set(S.gripTxt, 'Position', [tx - 0.55, ty - 0.12, 0], 'Visible', 'on');
end
set(S.tip,   'XData', tx, 'YData', ty);
set(S.goal,  'XData', xd, 'YData', yd);
% added mass: drawn hanging under the tip once it is applied
if S.loadM > 0 && t >= S.loadT
    set(S.rope, 'XData', [tx tx], 'YData', [ty ty + 0.18]);
    set(S.box,  'XData', tx + [-0.07 0.07 0.07 -0.07], ...
                'YData', ty + [0.18 0.18 0.30 0.30], 'Visible', 'on');
    set(S.boxTxt, 'Position', [tx + 0.10, ty + 0.27, 0], 'Visible', 'on');
else
    set(S.rope, 'XData', NaN, 'YData', NaN);
    set(S.box, 'Visible', 'off'); set(S.boxTxt, 'Visible', 'off');
end
addpoints(S.trace, tx, ty);
addpoints(S.q1d, t, rad2deg(t1d));  addpoints(S.q1, t, rad2deg(th1));
addpoints(S.q2d, t, rad2deg(t2d));  addpoints(S.q2, t, rad2deg(th2));
mNow = S.loadM * (t >= S.loadT);
set(S.info, 'String', sprintf(['t = %5.2f s\n' ...
    'error joint 1 = %6.2f deg\nerror joint 2 = %6.2f deg\nadded mass = %5.3f kg\ngripper    = %5.3f kg'], ...
    t, rad2deg(t1d - th1), rad2deg(t2d - th2), mNow, S.gripM));
drawnow

% keep the animation close to real time
lag = t/speed - toc(S.t0);
if lag > 0
    pause(lag);
end
end

% -------------------------------------------------------------------------
function S = createWindow(mdl)
S.mdl   = mdl;
S.tLast = 0;
S.tDraw = -inf;
S.t0    = tic;

tEnd = str2double(get_param(mdl, 'StopTime'));
if isnan(tEnd), tEnd = 16; end

% added mass: read from the Step block "Added mass m (kg)" if the model has it
S.loadT = inf; S.loadM = 0;
try
    blk = [mdl '/Added mass m (kg)'];
    S.loadT = str2double(get_param(blk, 'Time'));
    S.loadM = str2double(get_param(blk, 'After'));
catch
end

% gripper: present if the model contains a block named Gripper (mass from Gripper_DataFile.m)
S.gripM = 0;
try
    if ~isempty(find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', 'Name', 'Gripper'))
        S.gripM = evalin('base', 'gripData.mass');
    end
catch
end

% controller type and gains, read from the two PID blocks
txt = '';
pid = {[mdl '/PID Controller'], [mdl '/PID Controller1']};
for k = 1:2
    try
        typ = get_param(pid{k}, 'Controller');
        txt = [txt sprintf('Joint %d: %s   P = %s   I = %s   D = %s\n', k, typ, ...
               get_param(pid{k}, 'P'), get_param(pid{k}, 'I'), get_param(pid{k}, 'D'))]; %#ok<AGROW>
    catch
    end
end

S.fig = findobj('Type', 'figure', 'Tag', 'RobotAnimation');
if isempty(S.fig)
    S.fig = figure('Tag', 'RobotAnimation', 'Color', 'w', 'NumberTitle', 'off', ...
                   'Position', [60 80 1150 560]);
else
    S.fig = S.fig(1);
    clf(S.fig);
end
set(S.fig, 'Name', ['Robot animation - ' strrep(mdl, '_', ' ')]);

% ---- left: the robot
ax = subplot(2, 2, [1 3], 'Parent', S.fig);
hold(ax, 'on'); grid(ax, 'on'); axis(ax, 'equal'); box(ax, 'on');
xlim(ax, [-1.0 2.2]); ylim(ax, [-2.2 1.0]);
set(ax, 'YDir', 'reverse');          % y of the model points down: show "up" as up
xlabel(ax, 'x'); ylabel(ax, 'y   (up = negative y)');
title(ax, strrep(mdl, '_', ' '));

tt = linspace(0, tEnd, 800);
xp = zeros(size(tt)); yp = xp;
for i = 1:numel(tt)
    [xp(i), yp(i)] = Desired_Trajectory(tt(i));
end
hDes     = plot(ax, xp, yp, 'b-', 'LineWidth', 2);
S.trace  = animatedline(ax, 'Color', 'r', 'LineWidth', 1.2);
S.links  = plot(ax, [0 0 0], [0 0 0], 'k-o', 'LineWidth', 4, ...
                'MarkerSize', 8, 'MarkerFaceColor', [0.4 0.4 0.4]);
S.goal   = plot(ax, NaN, NaN, 'bo', 'MarkerSize', 10, 'LineWidth', 1.5);
S.tip    = plot(ax, NaN, NaN, 'o', 'MarkerSize', 8, ...
                'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'k');
plot(ax, 0, 0, 'ks', 'MarkerSize', 14, 'MarkerFaceColor', 'k');
S.rope   = plot(ax, NaN, NaN, 'k-', 'LineWidth', 1);
S.box    = patch(ax, NaN(1,4), NaN(1,4), [0.25 0.25 0.25], 'EdgeColor', 'k', 'Visible', 'off');
S.boxTxt = text(ax, 0, 0, sprintf('%g g', 1000*S.loadM), 'FontSize', 8, 'Visible', 'off');
S.grip    = patch(ax, NaN(1,4), NaN(1,4), [0.95 0.55 0.10], 'EdgeColor', 'k', 'Visible', 'off');
S.gripTxt = text(ax, 0, 0, sprintf('gripper %.0f g', 1000*S.gripM), 'FontSize', 8, ...
                 'Color', [0.75 0.35 0], 'Visible', 'off');
S.info   = text(ax, -0.9, -2.05, '', 'VerticalAlignment', 'top', ...
                'FontName', 'Courier', 'FontSize', 9);
text(ax, -0.9, 0.95, txt, 'VerticalAlignment', 'bottom', 'FontSize', 8);
legend(ax, [hDes S.trace S.links S.goal], ...
       {'desired path', 'tip path', 'robot links', 'desired point'}, ...
       'Location', 'southeast');

% ---- right: joint angles versus time
a1 = subplot(2, 2, 2, 'Parent', S.fig); hold(a1, 'on'); grid(a1, 'on'); box(a1, 'on');
S.q1d = animatedline(a1, 'Color', 'b', 'LineWidth', 1.5);
S.q1  = animatedline(a1, 'Color', 'r', 'LineWidth', 1.2);
xlim(a1, [0 tEnd]); ylabel(a1, '\theta_1 (deg)');
title(a1, 'Joint 1: desired (blue) and actual (red)');

a2 = subplot(2, 2, 4, 'Parent', S.fig); hold(a2, 'on'); grid(a2, 'on'); box(a2, 'on');
S.q2d = animatedline(a2, 'Color', 'b', 'LineWidth', 1.5);
S.q2  = animatedline(a2, 'Color', 'r', 'LineWidth', 1.2);
xlim(a2, [0 tEnd]); ylabel(a2, '\theta_2 (deg)'); xlabel(a2, 'time (s)');
title(a2, 'Joint 2: desired (blue) and actual (red)');
end
