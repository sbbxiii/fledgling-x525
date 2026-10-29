function mdl = buildX525Simulink()
%BUILDX525SIMULINK  Build X525_Quadcopter_Simulink.slx (no Simscape needed).
%   Same Flight Controller subsystem as the Simscape model, closed around a
%   Newton-Euler rigid-body plant with spinning rotors and ground contact
%   (plant/quadRigidBody.m). Used to validate the controller and as a
%   fallback when Simscape Multibody is not installed.
root = fileparts(fileparts(mfilename('fullpath')));
mdl  = 'X525_Quadcopter_Simulink';
if bdIsLoaded(mdl), close_system(mdl, 0); end
slxFile = fullfile(root, 'model', [mdl '.slx']);
if isfile(slxFile), delete(slxFile); end            % rebuilt from scratch below
new_system(mdl);
evalin('base', 'loadX525Params');

set_param(mdl, 'StopTime', 'P.mission.tEnd', 'Solver', 'ode45', ...
    'RelTol', '1e-5', 'AbsTol', '1e-7', 'MaxStep', '1e-3', ...
    'InitFcn', 'loadX525Params', ...
    'PostLoadFcn', 'addpath(fileparts(get_param(bdroot,''FileName''))); x525ModelLoaded(bdroot);', ...
    'ReturnWorkspaceOutputs', 'on', 'SignalLogging', 'off');

x525AddController(mdl, [80 80 260 300]);

% ---- plant: state integrator + derivative MATLAB Function
plant = [mdl '/X525 Plant'];
add_block('simulink/Ports & Subsystems/Subsystem', plant, 'Position', [420 80 600 300], ...
    'BackgroundColor', 'lightBlue');
delete_line(plant, 'In1/1', 'Out1/1');
delete_block([plant '/In1']); delete_block([plant '/Out1']);
add_block('simulink/Sources/In1', [plant '/tau'], 'Position', [20 100 50 114]);
x525AddMatlabFunction([plant '/Newton-Euler + rotors + contact'], strjoin({ ...
    'function xd = fcn(x, tau, Pc)'
    'xd = quadRigidBody(x, tau, Pc);'}, newline), [120 60 300 160], {'Pc'});
add_block('simulink/Continuous/Integrator', [plant '/x'], 'InitialCondition', 'x0', ...
    'Position', [360 95 400 125]);
x525AddMatlabFunction([plant '/Sensors'], strjoin({ ...
    'function [p, v, R, w, Omega, eul, theta] = fcn(x, Pc)'
    'q = x(7:10)/norm(x(7:10));'
    'R = quatToRotm(q);'
    'p = x(1:3) - [0; 0; Pc.h0];'
    'v = x(4:6); w = x(11:13); Omega = x(14:17); theta = x(18:21);'
    'eul = rotmToEulZYX(R).'';'}, newline), [460 40 620 280], {'Pc'});
outs = {'p','v','R','w','Omega','eul','theta'};
for k = 1:numel(outs)
    add_block('simulink/Sinks/Out1', [plant '/' outs{k}], 'Port', num2str(k), ...
        'Position', [700 40+35*k 730 54+35*k]);
    add_line(plant, sprintf('Sensors/%d', k), [outs{k} '/1']);
end
add_line(plant, 'tau/1', 'Newton-Euler + rotors + contact/2', 'autorouting', 'smart');
add_line(plant, 'Newton-Euler + rotors + contact/1', 'x/1');
add_line(plant, 'x/1', 'Newton-Euler + rotors + contact/1', 'autorouting', 'smart');
add_line(plant, 'x/1', 'Sensors/1', 'autorouting', 'smart');

L = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');
L('Flight Controller/1', 'X525 Plant/1');
for k = 1:5
    L(sprintf('X525 Plant/%d', k), sprintf('Flight Controller/%d', k));
end

x525AddLogging(mdl, struct('p', 'X525 Plant/1', 'pRef', 'Flight Controller/2', ...
    'eul', 'X525 Plant/6', 'Omega', 'X525 Plant/5', 'OmegaCmd', 'Flight Controller/3', ...
    'tau', 'Flight Controller/1', 'theta', 'X525 Plant/7', 'v', 'X525 Plant/2'), 700, 60);

add_block('built-in/Note', [mdl '/note'], 'Position', [80 30], 'Text', ...
    'X525 quadcopter - Simulink validation model (same controller as the Simscape model). Parameters: params/x525Params.m');
save_system(mdl, fullfile(root, 'model', [mdl '.slx']));
end
