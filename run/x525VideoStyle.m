function S = x525VideoStyle()
%X525VIDEOSTYLE  Look and layout of the dashboard video - edit this file.
%
%   Panels are stacked top to bottom in a 1080x1920 (9:16 Full HD) frame. Switch any
%   panel off and the 3-D view grows to fill the freed space.
%   Drone part colours live in params/x525Params.m (P.colors) because the
%   Simscape model (Mechanics Explorer) uses the same colours.
%
%   One-off changes without editing this file:
%     S = x525VideoStyle();  S.panels.equations = false;
%     makeX525Video(out, P, 'my.mp4', S)

%% ---- rendering speed ---------------------------------------------------------
S.fastRender = true;            % true: hardware GPU capture; false: software print

%% ---- which panels to show (top to bottom) --------------------------------
S.panels.systemModel = false;    % drone diagram + parameter list
S.panels.equations   = false;   % Newton-Euler equations box (TOGGLED OFF)
S.panels.title       = true;    % title + subtitle
S.panels.telemetry   = true;    % time / phase pill / x / z / tilt / rotor speed
S.panels.plot        = true;    % position-vs-time plot with phase bands

%% ---- texts -------------------------------------------------------------------
S.title    = 'Quadcopter Takeoff, Maneuver & Landing Control';
S.subtitle = 'Newton–Euler Dynamics  ·  Cascaded PID + SO(3) Control  ·  MATLAB Simscape Multibody';

%% ---- colours (RGB 0..1) -------------------------------------------------------
c.background = [1 1 1];
c.text       = [0.10 0.10 0.12];
c.subtle     = [0.42 0.45 0.50];          % subtitle, idle phase pill
c.heading    = [0.70 0.16 0.16];          % panel headings, thrust arrows
c.ground     = [0.12 0.32 0.14];          % ground plane in the 3-D view (deep earthy green)
c.sky        = [1 1 1];                   % 3-D view background
c.zLine        = [0.84 0.20 0.27];          % altitude trace + value (red)
c.xLine        = [0.15 0.39 0.92];          % lateral trace + value (blue)
c.yLine        = [0.18 0.62 0.32];          % longitudinal trace + value (green)
c.yawLine      = [0.65 0.25 0.78];          % yaw heading value (purple)
c.refLine      = [0.30 0.30 0.35];          % dashed references
c.vertical     = [0.85 0.55 0.10];          % TAKEOFF / LANDING pill + label (amber)
c.lateral      = [0.15 0.39 0.92];          % RIGHT / LEFT / CENTER pill + label (blue)
c.longitudinal = [0.18 0.62 0.32];          % FORWARD pill + label (green)
c.yaw          = [0.65 0.25 0.78];          % YAW pill + label (purple)
c.hover        = [0.10 0.55 0.50];          % HOVER pill (teal)
c.bandVert     = [0.99 0.94 0.87];          % plot band behind takeoff/landing
c.bandLat      = [0.90 0.93 0.98];          % plot band behind lateral moves
c.bandLong     = [0.90 0.98 0.92];          % plot band behind forward moves
c.bandYaw      = [0.96 0.92 0.98];          % plot band behind yaw moves
c.bandRet      = [0.93 0.93 0.95];          % plot band behind return home
S.colors = c;

%% ---- 3-D camera --------------------------------------------------------------
S.camera.position  = [0.35 -2.45 1.75];   % [m] world
S.camera.target    = [0 0 0.78];          % [m] point the camera looks at
S.camera.viewAngle = 34;                  % [deg] smaller = zoom in
S.camera.follow    = true;                % true: camera smoothly tracks the drone
S.groundSize       = 5.6;                 % [m] side length of the ground plane

%% ---- video ---------------------------------------------------------------------
S.fps = 30;
end
