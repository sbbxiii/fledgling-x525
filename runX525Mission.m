function [out, m] = runX525Mission(varargin)
%RUNX525MISSION  One-command entry point: build, simulate, report, animate.
%
%   runX525Mission                      % best available engine + video
%   runX525Mission('engine', 'simscape')  % Simscape Multibody model
%   runX525Mission('engine', 'simulink')  % Simulink model (no Simscape needed)
%   runX525Mission('engine', 'matlab')    % plain MATLAB (no Simulink needed)
%   runX525Mission('pics', false)         % skip the high-res thesis figures
%   runX525Mission('video', false)        % skip the 9:16 dashboard MP4
%   runX525Mission('cinematic', false)    % skip the 16:9 cinematic MP4
%   runX525Mission('rebuild', true)       % regenerate the .slx from scratch
%   runX525Mission('style', S)            % custom video look, S = x525VideoStyle()
%
%   Outputs go to results/: metrics, results plot, thesis figures, dashboard & cinematic videos.
%   Edit params/x525Params.m to change the frame, gains or the waypoints.
opt = struct('engine', 'auto', 'pics', true, 'video', true, 'cinematic', true, 'rebuild', false, 'style', []);
for k = 1:2:numel(varargin), opt.(varargin{k}) = varargin{k+1}; end

root = fileparts(mfilename('fullpath'));
addpath(root); setupX525;
resDir = fullfile(root, 'results');
if ~exist(resDir, 'dir'), mkdir(resDir); end
evalin('base', 'loadX525Params');
P = x525Params();

if strcmp(opt.engine, 'auto')
    if hasSimscapeMultibody(),  opt.engine = 'simscape';
    elseif license('test', 'Simulink'), opt.engine = 'simulink';
    else, opt.engine = 'matlab';
    end
end
fprintf('\n=== X525 mission  |  engine: %s ===\n', opt.engine);

switch opt.engine
    case 'simscape'
        out = runModel('X525_Quadcopter_Simscape', @buildX525Simscape, opt.rebuild, ...
            'Simscape Multibody', root);
    case 'simulink'
        out = runModel('X525_Quadcopter_Simulink', @buildX525Simulink, opt.rebuild, ...
            'Simulink (Newton-Euler plant)', root);
    case 'matlab'
        out = simulateX525Matlab(P);
    otherwise
        error('Unknown engine "%s"', opt.engine);
end

m = x525Metrics(out, P);
fprintf(['  RMS position error (flight)   %6.1f cm\n' ...
         '  max altitude error (hover)    %6.1f cm\n' ...
         '  landing offset from start     %6.1f cm\n' ...
         '  max roll during lateral moves %6.2f deg\n' ...
         '  max pitch during forward move %6.2f deg\n' ...
         '  max yaw achieved              %6.2f deg\n' ...
         '  max tilt                      %6.1f deg\n' ...
         '  hover rotor speed             %6.0f rad/s (%.0f rpm)\n'], ...
    100*m.rmsPos, 100*m.maxAltErr, 100*m.landOffset, m.maxRollLat, m.maxPitch, m.maxYaw, ...
    m.maxTilt, m.OmegaHover, m.OmegaHover*60/(2*pi));
save(fullfile(resDir, ['mission_' opt.engine '.mat']), 'out', 'm');
plotX525Results(out, P, fullfile(resDir, ['results_' opt.engine '.png']));

% 1. High-resolution thesis CAD pictures (300 DPI)
if opt.pics
    renderX525ThesisFigures(P, out, fullfile(resDir, 'thesis_figures'));
end

% 2. 9:16 Vertical Dashboard Video
nFrames = numel(0:1/30:out.t(end));
if opt.video
    fprintf('\nRendering dashboard video (%d frames)...\n', nFrames);
    makeX525Video(out, P, fullfile(resDir, ['X525_mission_' opt.engine '.mp4']), opt.style);
end

% 3. 16:9 Full HD Cinematic Video
if opt.cinematic
    fprintf('\nRendering 16:9 cinematic video (%d frames)...\n', nFrames);
    makeX525CinematicVideo(out, P, fullfile(resDir, ['X525_cinematic_' opt.engine '.mp4']), opt.style);
end
end

function out = runModel(mdl, builder, rebuild, label, root)
file = fullfile(root, 'model', [mdl '.slx']);
if rebuild || ~isfile(file)
    builder();
end
load_system(file);
so = sim(mdl);
out = x525CollectLogs(so, label);
end

function tf = hasSimscapeMultibody()
v = ver;
% the licence feature of Simscape Multibody is still called 'SimMechanics'
tf = any(strcmp({v.Name}, 'Simscape Multibody')) && ...
     (license('test', 'SimMechanics') || license('test', 'Simscape_Multibody'));
end
