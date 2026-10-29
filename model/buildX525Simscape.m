function mdl = buildX525Simscape()
%BUILDX525SIMSCAPE  Build X525_Quadcopter_Simscape.slx (Simscape Multibody).
%
%   Plant (all Simscape Multibody):
%     World + gravity, green ground plane
%     Free-flight 6-DOF realised as 3 Prismatic (x,y,z) + 3 Revolute
%       (yaw-pitch-roll) joints, which also provide position/velocity and
%       attitude/rate sensing
%     X525 airframe: 4 File Solids from the STEP model (arms, plates, legs,
%       motors + hardware) carrying the URDF chassis mass/inertia
%     4 rotors: Revolute joint driven by MOTOR TORQUE (spinning propeller
%       bodies with real inertia), speed sensed by the joint; thrust
%       k_F*Omega^2 and aerodynamic drag torque applied to each propeller by
%       External Force and Torque; the motor torque reacts on the airframe
%       (yaw control by reaction torque)
%     Ground contact: spring-damper + friction at the 4 skid ends,
%       applied to the airframe by External Force and Torque
%   Controller: the same Flight Controller subsystem as the Simulink model.
%
%   Run x525SimscapeDiagnostics() if a block parameter is reported missing
%   in your MATLAB release.
root = fileparts(fileparts(mfilename('fullpath')));
mdl  = 'X525_Quadcopter_Simscape';
if bdIsLoaded(mdl), close_system(mdl, 0); end
slxFile = fullfile(root, 'model', [mdl '.slx']);
if isfile(slxFile), delete(slxFile); end            % rebuilt from scratch below
load_system('sm_lib'); load_system('nesl_utility');
new_system(mdl);
evalin('base', 'loadX525Params');
P = evalin('base', 'P');

set_param(mdl, 'StopTime', 'P.mission.tEnd', 'Solver', 'ode23t', ...
    'RelTol', '1e-4', 'MaxStep', '1e-3', ...
    'InitFcn', 'loadX525Params', ...
    'PostLoadFcn', 'addpath(fileparts(get_param(bdroot,''FileName''))); x525ModelLoaded(bdroot);', ...
    'ReturnWorkspaceOutputs', 'on', 'SignalLogging', 'off');

x525AddController(mdl, [80 80 260 300]);

pl = [mdl '/X525 Plant (Simscape Multibody)'];
add_block('simulink/Ports & Subsystems/Subsystem', pl, 'Position', [420 80 620 300], ...
    'BackgroundColor', 'orange');
delete_line(pl, 'In1/1', 'Out1/1');
delete_block([pl '/In1']); delete_block([pl '/Out1']);

%% --------------------------------------------------------- environment
W  = smBlock('sm_lib/Frames and Transforms/World Frame', [pl '/World'], [40 400]);
MC = smBlock('sm_lib/Utilities/Mechanism Configuration', [pl '/Mechanism Configuration'], [40 300], ...
    'UniformGravity', 'Constant', 'GravityVector', '[0 0 -P.g]');
SC = smBlock('nesl_utility/Solver Configuration', [pl '/Solver Configuration'], [40 200]);
conn(pl, W.R(1), MC.R(1)); conn(pl, W.R(1), SC.R(1));

GT = rigidTransform([pl '/Ground Offset'], [140 520], [0 0 -0.005]);
GB = smBlock('sm_lib/Body Elements/Brick Solid', [pl '/Ground'], [240 520]);
setFirst(GB.h, {'BrickDimensions', 'Dimensions'}, '[8 8 0.01]');
setVisual(GB.h, 'P.colors.ground', 1);
conn(pl, W.R(1), GT.L(1)); conn(pl, GT.R(1), GB.R(1));

%% ------------------------------------------- free flight (6 DOF) + sensing
z0 = P.h0 - P.m*P.g/(4*P.contact.k);           % resting on the skids
T0 = rigidTransform([pl '/Start Height'], [140 400], [0 0 z0]);
conn(pl, W.R(1), T0.L(1));
% joint axis is z of its frames: rotate frames so z points along x / y
axes = {'X', [0 1 0],  90;  'Y', [1 0 0], -90;  'Z', [], 0};
prev = T0.R(1); x = 240;
sens = struct();
for k = 1:3
    [prev, sens.(['p' axes{k,1}]), sens.(['v' axes{k,1}])] = ...
        axisJoint(pl, 'sm_lib/Joints/Prismatic Joint', ['Translate ' axes{k,1}], ...
                  prev, axes{k,2}, axes{k,3}, x, 400);
    x = x + 330;
end
rot = {'Yaw', [], 0;  'Pitch', [1 0 0], -90;  'Roll', [0 1 0], 90};
for k = 1:3
    [prev, sens.(['a' rot{k,1}]), sens.(['w' rot{k,1}])] = ...
        axisJoint(pl, 'sm_lib/Joints/Revolute Joint', rot{k,1}, ...
                  prev, rot{k,2}, rot{k,3}, x, 400);
    x = x + 330;
end
BF = prev;                                       % airframe reference frame (STEP origin)
bx = x + 60;

%% ---------------------------------------------------------- X525 airframe
parts = {'x525_arms', 'P.colors.arms';  'x525_plates', 'P.colors.plates';
         'x525_legs', 'P.colors.legs';  'x525_hardware', 'P.colors.hardware'};
for k = 1:4
    S = fileSolid([pl '/Airframe ' strrep(parts{k,1}, 'x525_', '')], [bx 140+90*k], ...
        fullfile(P.geom.dir, [parts{k,1} '.stl']), parts{k,2}, ...
        P.body.m/4, P.body.com, P.body.I/4);
    conn(pl, BF, S.R(1));
end

%% ---------------------------------------------------------------- rotors
add_block('simulink/Sources/In1', [pl '/tau'], 'Position', [bx-200 900 bx-170 914]);
add_block('simulink/Signal Routing/Demux', [pl '/tau demux'], 'Outputs', '4', ...
    'Position', [bx-140 860 bx-135 960]);
add_line(pl, 'tau/1', 'tau demux/1');
x525AddMatlabFunction([pl '/Rotor Aerodynamics'], strjoin({ ...
    'function [f1, f2, f3, f4, q1, q2, q3, q4] = fcn(Omega, Pc)'
    '% Thrust k_F*Omega^2 along +z of each prop, drag torque -k_M*Omega|Omega|'
    'f = Pc.aero.kF*Omega.^2;  q = -Pc.aero.kM*Omega.*abs(Omega);'
    'f1 = [0;0;f(1)]; f2 = [0;0;f(2)]; f3 = [0;0;f(3)]; f4 = [0;0;f(4)];'
    'q1 = [0;0;q(1)]; q2 = [0;0;q(2)]; q3 = [0;0;q(3)]; q4 = [0;0;q(4)];'
    }, newline), [bx-200 1000 bx-60 1240], {'Pc'});
add_block('simulink/Signal Routing/Mux', [pl '/Omega mux'], 'Inputs', '4', ...
    'Position', [bx+1100 900 bx+1105 1000]);
for i = 1:4
    nm = P.rotor.names{i};
    y  = 700 + 330*i;
    H  = rigidTransform([pl '/Hub ' nm], [bx 150+y-700], P.rotor.pos(:,i).');
    conn(pl, BF, H.L(1));
    J  = smBlock('sm_lib/Joints/Revolute Joint', [pl '/Motor ' nm], [bx+150 y]);
    set_param(J.h, 'DampingCoefficient', num2str(P.rotor.bearingDamping));
    tPort = newPort(J.h, @() set_param(J.h, 'TorqueActuationMode', ...
        pickEnum(J.h, 'TorqueActuationMode', 'Input')));
    wPort = newPort(J.h, @() set_param(J.h, 'SenseVelocity', 'on'));
    J  = ports(J.h);                             % port handles after reconfiguration
    conn(pl, H.R(1), J.L(1));
    blade = fileSolid([pl '/Prop ' nm], [bx+330 y-60], ...
        fullfile(P.geom.dir, ['rotor_' nm '_blade.stl']), 'P.colors.blades', ...
        P.rotor.m/2, [0 0 0], P.rotor.I/2);
    hub = fileSolid([pl '/Hub solid ' nm], [bx+330 y+30], ...
        fullfile(P.geom.dir, ['rotor_' nm '_hub.stl']), 'P.colors.hubs', ...
        P.rotor.m/2, [0 0 0], P.rotor.I/2);
    conn(pl, J.R(1), blade.R(1)); conn(pl, J.R(1), hub.R(1));
    % motor torque in
    s2ps(pl, sprintf('tau demux/%d', i), tPort, 'N*m', [bx-60 y+60]);
    % rotor speed out
    ps2s(pl, wPort, sprintf('Omega mux/%d', i), 'rad/s', [bx+520 y+60]);
    % aerodynamic thrust + drag torque on the propeller
    [E, fP, qP] = forceTorque([pl '/Aero ' nm], [bx+520 y-60]);
    conn(pl, J.R(1), E);
    s2ps(pl, sprintf('Rotor Aerodynamics/%d', i),   fP, 'N',   [bx+380 y-150]);
    s2ps(pl, sprintf('Rotor Aerodynamics/%d', i+4), qP, 'N*m', [bx+380 y-110]);
end
add_line(pl, 'Omega mux/1', 'Rotor Aerodynamics/1', 'autorouting', 'smart');

%% ------------------------------------------------------ state reconstruction
add_block('simulink/Signal Routing/Mux', [pl '/joint states'], 'Inputs', '12', ...
    'Position', [bx+1100 100 bx+1105 460]);
order = {'pX','pY','pZ','vX','vY','vZ','aYaw','aPitch','aRoll','wYaw','wPitch','wRoll'};
units = {'m','m','m','m/s','m/s','m/s','rad','rad','rad','rad/s','rad/s','rad/s'};
for k = 1:12
    ps2s(pl, sens.(order{k}), sprintf('joint states/%d', k), units{k}, [bx+900 80+30*k]);
end
x525AddMatlabFunction([pl '/Kinematics'], strjoin({ ...
    'function [p, v, R, w, eul] = fcn(q, z0, Pc)'
    '% Joint coordinates -> position (relative to rest height), velocity,'
    '% rotation matrix R = Rz(yaw) Ry(pitch) Rx(roll) and body rates.'
    'p = q(1:3) + [0; 0; z0 - Pc.h0];  v = q(4:6);'
    'ps = q(7); th = q(8); ph = q(9); dps = q(10); dth = q(11); dph = q(12);'
    'cps = cos(ps); sps = sin(ps); cth = cos(th); sth = sin(th); cph = cos(ph); sph = sin(ph);'
    'Rz = [cps -sps 0; sps cps 0; 0 0 1];'
    'Ry = [cth 0 sth; 0 1 0; -sth 0 cth];'
    'Rx = [1 0 0; 0 cph -sph; 0 sph cph];'
    'R = Rz*Ry*Rx;'
    'w = [dph - dps*sth; dth*cph + dps*cth*sph; -dth*sph + dps*cth*cph];'
    'eul = [ph; th; ps];'
    }, newline), [bx+1200 100 bx+1360 460], {'z0', 'Pc'});
add_line(pl, 'joint states/1', 'Kinematics/1');

%% ----------------------------------------------------------- ground contact
x525AddMatlabFunction([pl '/Ground Contact'], strjoin({ ...
    'function [Fb, Mb] = fcn(p, v, R, w, Pc)'
    '% Skid/ground spring-damper + friction, resultant on the airframe (body axes)'
    '[Fb, Mb] = groundContact(p + [0; 0; Pc.h0], v, R, w, Pc);'
    }, newline), [bx+1450 520 bx+1600 660], {'Pc'});
for k = 1:4
    add_line(pl, sprintf('Kinematics/%d', k), sprintf('Ground Contact/%d', k), 'autorouting', 'smart');
end
[E, fP, qP] = forceTorque([pl '/Ground Reaction'], [bx+60 620]);
conn(pl, BF, E);
s2ps(pl, 'Ground Contact/1', fP, 'N',   [bx+1650 540]);
s2ps(pl, 'Ground Contact/2', qP, 'N*m', [bx+1650 600]);

%% ---------------------------------------------------------------- outputs
outs = {'p','Kinematics/1'; 'v','Kinematics/2'; 'R','Kinematics/3'; 'w','Kinematics/4'; ...
        'Omega','Omega mux/1'; 'eul','Kinematics/5'};
for k = 1:size(outs, 1)
    add_block('simulink/Sinks/Out1', [pl '/' outs{k,1}], 'Port', num2str(k), ...
        'Position', [bx+1750 100+50*k bx+1780 114+50*k]);
    add_line(pl, outs{k,2}, [outs{k,1} '/1'], 'autorouting', 'smart');
end
% z0 for the Kinematics block: mask parameter of the plant subsystem
msk = Simulink.Mask.create(pl);
msk.addParameter('Name', 'z0', 'Prompt', 'Initial body height [m]', 'Value', num2str(z0, 10));

%% -------------------------------------------------------- top-level wiring
L = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');
L('Flight Controller/1', 'X525 Plant (Simscape Multibody)/1');
for k = 1:5
    L(sprintf('X525 Plant (Simscape Multibody)/%d', k), sprintf('Flight Controller/%d', k));
end
x525AddLogging(mdl, struct('p', 'X525 Plant (Simscape Multibody)/1', ...
    'pRef', 'Flight Controller/2', 'eul', 'X525 Plant (Simscape Multibody)/6', ...
    'Omega', 'X525 Plant (Simscape Multibody)/5', 'OmegaCmd', 'Flight Controller/3', ...
    'tau', 'Flight Controller/1', 'v', 'X525 Plant (Simscape Multibody)/2'), 760, 60);
add_block('built-in/Note', [mdl '/note'], 'Position', [80 30], 'Text', ...
    ['X525 quadcopter - Simscape Multibody. Takeoff to 1 m, right 1 m, left 2 m, ' ...
     'center, land (15 s). Parameters: params/x525Params.m']);
save_system(mdl, fullfile(root, 'model', [mdl '.slx']));
fprintf('Built %s\n', fullfile(root, 'model', [mdl '.slx']));
end

%% ======================================================================
%  helpers
%  ======================================================================
function B = smBlock(lib, path, xy, varargin)
% Add a library block; return its handle and connection ports (L/R).
pos = [xy(1) xy(2) xy(1)+50 xy(2)+50];
h = add_block(lib, path, 'Position', pos);
for k = 1:2:numel(varargin)
    set_param(h, varargin{k}, varargin{k+1});
end
B = ports(h);
end

function B = ports(h)
ph = get_param(h, 'PortHandles');
B.h = h; B.L = ph.LConn; B.R = ph.RConn;
end

function conn(sys, a, b)
add_line(sys, a, b, 'autorouting', 'smart');
end

function T = rigidTransform(path, xy, offset, axis, angleDeg)
T = smBlock('sm_lib/Frames and Transforms/Rigid Transform', path, xy);
set_param(T.h, 'TranslationMethod', 'Cartesian', ...
    'TranslationCartesianOffset', mat2str(offset, 10), ...
    'TranslationCartesianOffsetUnits', 'm');
if nargin > 3 && ~isempty(axis)
    set_param(T.h, 'RotationMethod', 'ArbitraryAxis', ...
        'RotationArbitraryAxis', mat2str(axis), ...
        'RotationAngle', num2str(angleDeg), 'RotationAngleUnits', 'deg');
end
end

function [F, qPort, wPort] = axisJoint(sys, lib, name, base, axis, angleDeg, x, y)
% Joint whose motion axis is z of a frame rotated by (axis, angle); the
% frame is rotated back after the joint so the chain stays world-aligned.
if ~isempty(axis)
    A = rigidTransform([sys '/' name ' axis in'], [x y], [0 0 0], axis, angleDeg);
    conn(sys, base, A.L(1)); base = A.R(1); x = x + 80;
end
J = smBlock(lib, [sys '/' name], [x y]);
qPort = newPort(J.h, @() set_param(J.h, 'SensePosition', 'on'));
wPort = newPort(J.h, @() set_param(J.h, 'SenseVelocity', 'on'));
J = ports(J.h);
conn(sys, base, J.L(1));
F = J.R(1);
if ~isempty(axis)
    B = rigidTransform([sys '/' name ' axis out'], [x+90 y], [0 0 0], axis, -angleDeg);
    conn(sys, F, B.L(1)); F = B.R(1);
end
end

function S = fileSolid(path, xy, file, color, m, com, I)
S = smBlock('sm_lib/Body Elements/File Solid', path, xy);
set_param(S.h, 'ExtGeomFileName', file);
if any(strcmp(fieldnames(get_param(S.h, 'DialogParameters')), 'UnitType'))
    trySet(S.h, 'UnitType', pickEnum(S.h, 'UnitType', 'Custom'));
end
trySet(S.h, 'ExtGeomFileUnits', 'm');
set_param(S.h, 'InertiaType', 'Custom', ...
    'Mass', num2str(m, 10), 'MassUnits', 'kg', ...
    'CenterOfMass', mat2str(com, 10), 'CenterOfMassUnits', 'm', ...
    'MomentsOfInertia', mat2str(I, 10), 'MomentsOfInertiaUnits', 'kg*m^2', ...
    'ProductsOfInertia', '[0 0 0]', 'ProductsOfInertiaUnits', 'kg*m^2');
trySet(S.h, 'GraphicType', 'FromGeometry');
setVisual(S.h, color, 1);
S = ports(S.h);
end

function setVisual(h, color, opacity)
trySet(h, 'GraphicVisPropType', 'SimpleVisualProperties');
if ischar(color), trySet(h, 'GraphicDiffuseColor', color);   % workspace expression, e.g. P.colors.arms
else, trySet(h, 'GraphicDiffuseColor', mat2str(color)); end
trySet(h, 'GraphicOpacity', num2str(opacity));
end

function [E, fPort, tPort] = forceTorque(path, xy)
% External Force and Torque with a 3-vector force and a 3-vector torque,
% both resolved in the attached (follower) frame.
B = smBlock('sm_lib/Forces and Torques/External Force and Torque', path, xy);
h = B.h;
names = fieldnames(get_param(h, 'DialogParameters'));
fName = findVectorFlag(h, names, 'force');
tName = findVectorFlag(h, names, 'torque');
fPort = newPort(h, @() set_param(h, fName, 'on'));
tPort = newPort(h, @() set_param(h, tName, 'on'));
B = ports(h);
% the frame port is the one that existed before the inputs were enabled
E = setdiff([B.L B.R], [fPort tPort]);
assert(isscalar(E), 'x525:ports', 'Could not identify the frame port of %s', path);
end

function name = findVectorFlag(h, names, what)
% Find the on/off parameter that enables the VECTOR force (or torque) input
% (port f / t). Robust to naming differences between releases.
direct = ['Enable' upper(what(1)) what(2:end)];   % EnableForce / EnableTorque (R2026b)
if any(strcmp(names, direct))
    name = direct;
    return
end
dp = get_param(h, 'DialogParameters');
cand = {};
for k = 1:numel(names)
    d = dp.(names{k});
    if ~any(strcmpi(d.Type, {'checkbox', 'boolean'})), continue, end
    s = lower([names{k} ' ' d.Prompt]);
    if ~contains(s, what), continue, end
    if contains(s, {'resolution', 'custom', 'log', 'sense'}), continue, end
    cand{end+1} = names{k}; %#ok<AGROW>
end
% prefer the vector input over the x/y/z component inputs
isComp = cellfun(@(n) ~isempty(regexpi(n, '(^|[^a-z])[xyz]$|_[xyz]$|[XYZ]$', 'once')) ...
    && isempty(regexpi(n, 'xyz$', 'once')), cand);
vec = cand(~isComp);
if isempty(vec)
    x525SimscapeDiagnostics(h);
    error('x525:param', ['Could not find the vector %s input switch of the External Force ' ...
        'and Torque block. Candidates: %s. Parameter dump written to model/sm_param_dump.txt'], ...
        what, strjoin(cand, ', '));
end
name = vec{1};
end

function p = newPort(h, enableFcn)
% Enable an option and return the handle of the port it creates.
before = get_param(h, 'PortHandles'); before = [before.LConn before.RConn];
enableFcn();
after = get_param(h, 'PortHandles');  after = [after.LConn after.RConn];
p = setdiff(after, before);
if ~isscalar(p)
    x525SimscapeDiagnostics(h);
    error('x525:ports', 'Expected exactly one new port on %s (got %d).', ...
        getfullname(h), numel(p));
end
end

function s2ps(sys, src, dstPort, unit, xy)
% Simulink signal -> physical signal port
h = add_block('nesl_utility/Simulink-PS Converter', [sys '/S-PS'], 'MakeNameUnique', 'on', ...
    'Position', [xy(1) xy(2) xy(1)+30 xy(2)+20]);
trySet(h, 'Unit', unit);
ph = get_param(h, 'PortHandles');
add_line(sys, src, [get_param(h, 'Name') '/1'], 'autorouting', 'smart');
add_line(sys, ph.RConn(1), dstPort, 'autorouting', 'smart');
end

function ps2s(sys, srcPort, dst, unit, xy)
% physical signal port -> Simulink signal
h = add_block('nesl_utility/PS-Simulink Converter', [sys '/PS-S'], 'MakeNameUnique', 'on', ...
    'Position', [xy(1) xy(2) xy(1)+30 xy(2)+20]);
trySet(h, 'Unit', unit);
ph = get_param(h, 'PortHandles');
add_line(sys, srcPort, ph.LConn(1), 'autorouting', 'smart');
add_line(sys, [get_param(h, 'Name') '/1'], dst, 'autorouting', 'smart');
end

function v = pickEnum(h, param, pattern)
dp = get_param(h, 'DialogParameters');
opts = dp.(param).Enum;
k = find(contains(opts, pattern, 'IgnoreCase', true), 1);
if isempty(k)
    error('x525:param', '%s: no option matching "%s" (have: %s)', param, pattern, strjoin(opts, ', '));
end
v = opts{k};
end

function setFirst(h, names, value)
have = fieldnames(get_param(h, 'DialogParameters'));
k = find(ismember(names, have), 1);
if isempty(k)
    k2 = find(contains(have, 'Dimension'), 1);
    assert(~isempty(k2), 'x525:param', 'No dimension parameter on %s', getfullname(h));
    set_param(h, have{k2}, value);
else
    set_param(h, names{k}, value);
end
end

function trySet(h, name, value)
try
    set_param(h, name, value);
catch err
    warning('x525:param', 'Could not set %s on %s: %s', name, getfullname(h), err.message);
end
end
