function export_simulink_diagrams(mdl)
%EXPORT_SIMULINK_DIAGRAMS  Save real screenshots (PNG) of the Simulink model
%   of this folder: the top level and the subsystem ROBOT MECHANICAL MODEL.
%
%   >> export_simulink_diagrams                 % model of the current folder
%   >> export_simulink_diagrams('Case1_PI_Overshoot')
%
%   The pictures are written in the current folder:
%       <model>_top_level.png
%       <model>_ROBOT_MECHANICAL_MODEL.png
%   They can be inserted in the TP report.
%
%   Prepared by Dr. Djeffal Selman - National Polytechnic School of
%   Constantine - Department of Mechanical Engineering.

if nargin < 1
    f = dir('*.slx');
    if isempty(f), error('No .slx model in the current folder.'); end
    [~, mdl] = fileparts(f(1).name);
end
if exist('TWO_link_ROBOTIC_ARM_ASSEMpBLyY_DataFile', 'file')
    evalin('base', 'TWO_link_ROBOTIC_ARM_ASSEMpBLyY_DataFile');   % smiData
end
load_system(mdl);

systems = {mdl, [mdl '/ROBOT MECHANICAL MODEL']};
files   = {[mdl '_top_level.png'], [mdl '_ROBOT_MECHANICAL_MODEL.png']};
for k = 1:numel(systems)
    try
        print(['-s' systems{k}], '-dpng', '-r200', files{k});
    catch
        saveas(get_param(systems{k}, 'Handle'), files{k}, 'png');
    end
    fprintf('Saved %s\n', fullfile(pwd, files{k}));
end
end
