function sys = x525AddController(mdl, pos)
%X525ADDCONTROLLER  Add the cascaded flight controller subsystem to a model.
%
%   Inports : 1 p (3, world, relative to rest height)  2 v (3, world)
%             3 R (3x3 body->world)  4 w (3, body)  5 Omega (4, rotor speeds)
%   Outports: 1 tau (4, motor torques)  2 pRef (3)  3 OmegaCmd (4)
%
%   Inside (left to right, sample time Ts):
%     Trajectory -> Position PID -> Attitude SO(3) -> Control Allocation
%     -> Rotor Speed Loops
sys = [mdl '/Flight Controller'];
add_block('simulink/Ports & Subsystems/Subsystem', sys, 'Position', pos);
delete_line(sys, 'In1/1', 'Out1/1');
delete_block([sys '/In1']); delete_block([sys '/Out1']);
set_param(sys, 'TreatAsAtomicUnit', 'on', 'SystemSampleTime', 'Ts', ...
    'BackgroundColor', 'lightBlue');

in  = {'p','v','R','w','Omega'};
for k = 1:numel(in)
    add_block('simulink/Sources/In1', [sys '/' in{k}], 'Port', num2str(k), ...
        'Position', [20 60+70*k 50 74+70*k]);
end
outs = {'tau','pRef','OmegaCmd'};
for k = 1:numel(outs)
    add_block('simulink/Sinks/Out1', [sys '/' outs{k}], 'Port', num2str(k), ...
        'Position', [1180 60+80*k 1210 74+80*k]);
end
add_block('simulink/Sources/Digital Clock', [sys '/Clock'], 'SampleTime', 'Ts', ...
    'Position', [40 20 80 40]);

x525AddMatlabFunction([sys '/Trajectory (quintic)'], strjoin({ ...
    'function [pRef, vRef, aRef, yawRef, arm, intEn] = fcn(t, Pc)'
    '% Mission waypoints -> smooth quintic reference with feed-forward'
    '[pRef, vRef, aRef, yawRef, arm, intEn] = missionReference(t, Pc);'
    }, newline), [150 10 330 120], {'Pc'});

x525AddMatlabFunction([sys '/Position PID'], strjoin({ ...
    'function [T, b3d] = fcn(pRef, vRef, aRef, p, v, R, intEn, Pc)'
    '% Outer loop: position PID -> desired thrust vector'
    'persistent xi'
    'if isempty(xi), xi = zeros(3,1); end'
    '[T, b3d, xi] = positionControl(pRef, vRef, aRef, p, v, R, xi, intEn, Pc);'
    }, newline), [420 40 600 260], {'Pc'});

x525AddMatlabFunction([sys '/Attitude SO(3)'], strjoin({ ...
    'function M = fcn(b3d, yawRef, R, w, Pc)'
    '% Geometric attitude control on SO(3) -> body moments'
    'M = attitudeControlSO3(b3d, yawRef, R, w, Pc);'
    }, newline), [680 120 840 260], {'Pc'});

x525AddMatlabFunction([sys '/Control Allocation'], strjoin({ ...
    'function OmegaCmd = fcn(T, M, arm, Pc)'
    '% [T; M] -> rotor thrusts -> rotor speed commands'
    'OmegaCmd = controlAllocation(T, M, arm, Pc);'
    }, newline), [900 60 1020 180], {'Pc'});

x525AddMatlabFunction([sys '/Rotor Speed Loops'], strjoin({ ...
    'function tau = fcn(OmegaCmd, Omega, Pc)'
    '% Four ESC speed loops -> motor shaft torques'
    'persistent zi'
    'if isempty(zi), zi = zeros(4,1); end'
    '[tau, zi] = rotorSpeedLoop(OmegaCmd, Omega, zi, Pc);'
    }, newline), [1060 80 1140 200], {'Pc'});

L = @(a, b) add_line(sys, a, b, 'autorouting', 'smart');
L('Clock/1', 'Trajectory (quintic)/1');
% Trajectory -> Position PID
L('Trajectory (quintic)/1', 'Position PID/1');
L('Trajectory (quintic)/2', 'Position PID/2');
L('Trajectory (quintic)/3', 'Position PID/3');
L('p/1', 'Position PID/4');
L('v/1', 'Position PID/5');
L('R/1', 'Position PID/6');
L('Trajectory (quintic)/6', 'Position PID/7');
% Position PID -> Attitude
L('Position PID/2', 'Attitude SO(3)/1');
L('Trajectory (quintic)/4', 'Attitude SO(3)/2');
L('R/1', 'Attitude SO(3)/3');
L('w/1', 'Attitude SO(3)/4');
% Allocation
L('Position PID/1', 'Control Allocation/1');
L('Attitude SO(3)/1', 'Control Allocation/2');
L('Trajectory (quintic)/5', 'Control Allocation/3');
% Rotor loops
L('Control Allocation/1', 'Rotor Speed Loops/1');
L('Omega/1', 'Rotor Speed Loops/2');
L('Rotor Speed Loops/1', 'tau/1');
L('Trajectory (quintic)/1', 'pRef/1');
L('Control Allocation/1', 'OmegaCmd/1');
end
