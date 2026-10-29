function P = x525Params()
%X525PARAMS  All parameters of the X525 quadcopter simulation in one struct.
%
%   P = x525Params() returns the airframe, rotor, motor, aerodynamic,
%   ground-contact, controller and mission parameters. Every model in this
%   project (Simscape Multibody and the Simulink validation model) and every
%   analysis script reads ONLY from this struct, so this is the single file
%   to edit when you change the frame, the gains or the flight path.
%
%   Sources: x525_quadcopter.urdf (masses, inertias, rotor layout, spin
%   directions), X525_Quadcopter_Frame.step (rotor hub positions, skid
%   geometry), APC 10x4.5 static-thrust data (k_F, k_M).

%% ------------------------------------------------------------------ frame
P.g = 9.80665;                                   % gravity [m/s^2]

% Chassis (everything that does not spin) - from URDF <link name="base_link">
P.body.m   = 1.012;                              % [kg]
P.body.com = [0 0 -0.015];                       % CoM in body frame [m]
P.body.I   = [0.0142 0.0142 0.0248];             % principal moments about its CoM [kg m^2]

% Rotors (motor bell + adapter + 1045 prop) - from URDF <link name="rotor_*">
P.rotor.m  = 0.0345;                             % [kg] each
P.rotor.I  = [3.0e-5 3.0e-5 6.5e-5];             % [kg m^2] about hub (Izz = spin axis)
P.rotor.names = {'FR','FL','RL','RR'};
% Hub positions in body frame [m], one column per rotor (from STEP, see rotor_hubs.csv)
P.rotor.pos = [ 0.187383 -0.187383 -0.187383  0.187383 ;
                0.187383  0.187383 -0.187383 -0.187383 ;
                0.0311    0.0311    0.0311    0.0311   ];
% Spin direction about +z_B: +1 = CCW (viewed from above), -1 = CW  (URDF <axis>)
P.rotor.dir = [ +1 -1 +1 -1 ];
P.rotor.R   = 0.127;                             % prop radius (10 in) [m]
P.rotor.bearingDamping = 2e-6;                   % [N m s/rad] (URDF value 1e-3 is unphysical for a BLDC)

%% --------------------------------------------- composite mass properties
% Combine chassis + 4 rotors about the aircraft CoM (parallel-axis theorem).
mr = P.rotor.m;
P.m   = P.body.m + 4*mr;
P.com = (P.body.m*P.body.com + mr*sum(P.rotor.pos,2).') / P.m;
J = zeros(3);
J = J + diag(P.body.I) + P.body.m*pax(P.body.com - P.com);
for i = 1:4
    J = J + diag(P.rotor.I) + mr*pax(P.rotor.pos(:,i).' - P.com);
end
P.J    = J;                                      % about CoM, body axes [kg m^2]
P.Jinv = inv(J);
P.L    = norm(P.rotor.pos(1:2,1));               % hub radius from z_B axis [m]

%% ------------------------------------------------ aerodynamics (1045 prop)
% Static thrust and torque: f = k_F*Omega^2, Q = k_M*Omega^2 (C_T~0.10, C_P~0.045)
P.aero.kF = 1.30e-5;                             % [N s^2]
P.aero.kM = 2.35e-7;                             % [N m s^2]
P.OmegaHover = sqrt(P.m*P.g/(4*P.aero.kF));      % [rad/s]  (~466 rad/s, ~4450 rpm)

%% -------------------------------------------------- motor + speed loop
P.motor.OmegaMax = 840;                          % 3S + ~1000 KV under load [rad/s]
P.motor.OmegaMin = 0;                            % [rad/s]
P.motor.tauMax   = 0.30;                         % max shaft torque [N m]
P.motor.wb       = 40;                           % speed-loop bandwidth [rad/s] (tau ~ 25 ms)
P.motor.Ki       = 0.05;                         % speed-loop integral gain [N m/rad]

%% ------------------------------------------------------- ground contact
% Penalty spring-damper with regularised Coulomb friction at the 4 skid ends.
P.contact.pts = [ 0.1415 -0.1415 -0.1415  0.1415 ;
                  0.157   0.157  -0.157  -0.157  ;
                 -0.187  -0.187  -0.187  -0.187  ];  % body frame [m]
P.contact.k   = 2.0e4;                           % normal stiffness per point [N/m]
P.contact.c   = 150;                             % normal damping per point [N s/m]
P.contact.mu  = 0.8;                             % friction coefficient
P.contact.vEps = 0.01;                           % friction regularisation velocity [m/s]
P.h0 = 0.187;                                    % body-origin height when resting on ground [m]

%% ----------------------------------------------------------- controller
P.Ts = 1/500;                                    % flight-controller rate [s]
% Position PID (per unit mass), produces the desired thrust vector
P.ctrl.Kp = diag([3.6 3.6 9.0]);
P.ctrl.Kd = diag([2.9 2.9 5.4]);
P.ctrl.Ki = diag([0.6 0.6 2.0]);
P.ctrl.iMax = [0.3 0.3 0.3];                     % integral clamp [m s]
P.ctrl.maxTilt = deg2rad(30);                    % thrust-vector tilt limit [rad]
% Geometric attitude control on SO(3) (Lee, Leok, McClamroch 2010)
P.ctrl.KR = diag([2.6 2.6 1.4]);                 % [N m]
P.ctrl.KW = diag([0.36 0.36 0.40]);              % [N m s]
% Control allocation:  [T; Mx; My; Mz] = A * [f1; f2; f3; f4]
r = P.rotor.pos; s = P.rotor.dir; c = P.aero.kM/P.aero.kF;
P.alloc.A    = [ ones(1,4) ; r(2,:) ; -r(1,:) ; -s*c ];
P.alloc.Ainv = inv(P.alloc.A);
P.alloc.fMax = P.aero.kF*P.motor.OmegaMax^2;
P.alloc.fMin = P.aero.kF*60^2;                   % idle thrust while armed

%% --------------------------------------------------------------- mission
% Editable waypoint table. Each row: [t  x  y  z  yaw_deg].
% Between consecutive rows the reference follows a rest-to-rest quintic
% (minimum-jerk) profile; identical rows give a hover.
P.mission.wp = [ ...
     0.0   0   0  0    0      % on the ground
     0.5   0   0  0    0      % spin-up complete
     2.5   0   0  1    0      % TAKEOFF to 1 m
     3.0   0   0  1    0      % hover
     5.0   1   0  1    0      % RIGHT (+1 m on x)
     5.5   1   0  1    0      % hover
     7.5   1   1  1    0      % FORWARD (+1 m on y)
     8.0   1   1  1    0      % hover
    10.0   1   1  1   45      % YAW TURN (+45 deg heading)
    10.5   1   1  1   45      % hover
    13.0   0   0  1    0      % RETURN to origin (x=0, y=0, yaw=0)
    13.5   0   0  1    0      % hover
    15.5   0   0  0    0      % LANDING
    17.0   0   0  0    0 ];   % on the ground
P.mission.tEnd     = 17.0;
P.mission.tSpinUp  = 0.5;                        % motors ramp 0 -> armed over [0, tSpinUp]
P.mission.tLanded  = 15.6;                       % thrust ramps down from here ...
P.mission.tCut     = 16.2;                       % ... to zero (motors off) here
% Phase labels for the dashboard: {name, t0, t1, style}
P.mission.phases = { ...
    'SPIN-UP',     0.0,  0.5, 'idle'
    'TAKEOFF',     0.5,  2.5, 'vert'
    'HOVER',       2.5,  3.0, 'idle'
    'RIGHT',       3.0,  5.0, 'lat'
    'HOVER',       5.0,  5.5, 'idle'
    'FORWARD',     5.5,  7.5, 'long'
    'HOVER',       7.5,  8.0, 'idle'
    'YAW 45°',     8.0, 10.0, 'yaw'
    'HOVER',      10.0, 10.5, 'idle'
    'RETURN',     10.5, 13.0, 'return'
    'HOVER',      13.0, 13.5, 'idle'
    'LANDING',    13.5, 15.5, 'vert'
    'LANDED',     15.5, 16.2, 'idle'
    'MOTORS OFF', 16.2, 17.0, 'idle' };

%% ------------------------------------------------------------ geometry
here = fileparts(mfilename('fullpath'));
P.geom.dir = fullfile(fileparts(here), 'geometry');

%% --------------------------------------------------- drone colours (RGB)
% Aligned strictly with the FreeCAD CAD model (X525_Quadcopter_Frame.FCStd).
% Used by Mechanics Explorer (Simscape model) and video/report renders.
P.colors.arms     = [0.851 0.651 0.122];         % FreeCAD gold/yellow anodized arms
P.colors.plates   = [0.161 0.161 0.180];         % FreeCAD dark carbon plates & skids
P.colors.legs     = [0.122 0.349 0.820];         % FreeCAD cobalt blue landing legs
P.colors.hardware = [0.800 0.800 0.830];         % FreeCAD steel fasteners & standoffs
P.colors.blades   = [1.000 0.420 0.051];         % FreeCAD orange propeller blades
P.colors.hubs     = [0.780 0.800 0.831];         % FreeCAD aluminium prop adapters / nuts
P.colors.ground   = [0.12 0.32 0.14];            % deep dark earthy green ground plane
end

function M = pax(d)
% Parallel-axis term for offset d (1x3): (d.d) I - d' d
d = d(:);
M = (d.'*d)*eye(3) - (d*d.');
end
