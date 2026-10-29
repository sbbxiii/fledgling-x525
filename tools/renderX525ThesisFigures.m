function outFiles = renderX525ThesisFigures(P, out, outDir)
%RENDERX525THESISFIGURES  Generate publication-grade 300 DPI multi-angle CAD renders.
%
%   renderX525ThesisFigures()
%   renderX525ThesisFigures(P, out)
%   renderX525ThesisFigures(P, out, outDir)
%
%   Generates 6 high-resolution figures for reports, presentations, and theses:
%     1. Hero Isometric 3/4 perspective (Full airframe in studio lighting)
%     2. Orthographic Top-Down Plan View (X-frame symmetry, arm radius, props)
%     3. Macro Propulsion Assembly (Front-Left brushless motor mount & hub)
%     4. Macro Avionics Deck (Carbon fiber plates, standoffs & arm clamps)
%     5. Side Elevation View (Landing gear clearance h0 & profile)
%     6. Dynamic In-Flight Banking Shot (Active SO(3) attitude tilt in flight)
%
%   Saved to results/thesis_figures/ at 300 DPI.

here = fileparts(mfilename('fullpath'));
root = fileparts(here);

if nargin < 1 || isempty(P)
    setupX525;
    P = x525Params();
end

if nargin < 2 || isempty(out)
    matFile = fullfile(root, 'results', 'mission_simscape.mat');
    if isfile(matFile)
        S = load(matFile, 'out');
        out = S.out;
    else
        out = [];
    end
end

if nargin < 3 || isempty(outDir)
    outDir = fullfile(root, 'results', 'thesis_figures');
end
if ~exist(outDir, 'dir'), mkdir(outDir); end

fprintf('\n=== Generating High-Resolution Thesis CAD Renders (300 DPI) ===\n');
fprintf('Destination: %s\n', outDir);

% Load high-density CAD meshes (raw STL fidelity)
G = x525LoadMeshes(P, 100000);

W = 1920; H = 1080;
fig = figure('Visible', 'off', 'Color', 'w', 'Units', 'pixels', 'Position', [0 0 W H], ...
    'MenuBar', 'none', 'ToolBar', 'none');
c = onCleanup(@() cleanupFig(fig));

outFiles = {};

%% 1. Hero Isometric 3/4 Perspective
fprintf('  [1/6] Rendering Hero Studio Isometric...\n');
f1 = fullfile(outDir, '01_hero_isometric_300dpi.png');
setupAxes(fig);
ax = gca;
drawDrone(ax, G, P, eye(4), [15 -30 45 -60]);
setupStudioLights(ax);
campos(ax, [1.15 -1.45 0.95]);
camtarget(ax, [0 0 0.04]);
camup(ax, [0 0 1]);
camva(ax, 25);
camproj(ax, 'perspective');
exportgraphics(fig, f1, 'Resolution', 300);
outFiles{end+1} = f1;

%% 2. Orthographic Top-Down Plan View (X-Configuration Symmetry)
fprintf('  [2/6] Rendering Orthographic Top-Down Plan View...\n');
f2 = fullfile(outDir, '02_top_down_plan_view.png');
setupAxes(fig);
ax = gca;
drawDrone(ax, G, P, eye(4), [0 0 0 0]);
setupStudioLights(ax);
campos(ax, [0 0 5]);
camtarget(ax, [0 0 0]);
camup(ax, [0 1 0]);
camproj(ax, 'orthographic');
axis(ax, [-0.42 0.42 -0.42 0.42 -0.2 0.2]);
exportgraphics(fig, f2, 'Resolution', 300);
outFiles{end+1} = f2;

%% 3. Macro Propulsion & Rotor Assembly Close-up (Motor 1)
fprintf('  [3/6] Rendering Macro Propulsion Assembly (Rotor 1)...\n');
f3 = fullfile(outDir, '03_propulsion_rotor_macro.png');
setupAxes(fig);
ax = gca;
drawDrone(ax, G, P, eye(4), [25 0 0 0]);
setupStudioLights(ax);
r1 = P.rotor.pos(:,1).'; % FL motor location
campos(ax, r1 + [0.18 -0.22 0.16]);
camtarget(ax, r1 + [0.01 0.01 0.02]);
camup(ax, [0 0 1]);
camva(ax, 26);
camproj(ax, 'perspective');
exportgraphics(fig, f3, 'Resolution', 300);
outFiles{end+1} = f3;

%% 4. Macro Avionics Deck & Center Sandwich Plates
fprintf('  [4/6] Rendering Macro Central Core & Plates...\n');
f4 = fullfile(outDir, '04_avionics_hub_macro.png');
setupAxes(fig);
ax = gca;
drawDrone(ax, G, P, eye(4), [10 -20 30 -40]);
setupStudioLights(ax);
campos(ax, [0.38 -0.46 0.24]);
camtarget(ax, [0 0 0.02]);
camup(ax, [0 0 1]);
camva(ax, 30);
camproj(ax, 'perspective');
exportgraphics(fig, f4, 'Resolution', 300);
outFiles{end+1} = f4;

%% 5. Side Elevation View (Ground Clearance & Landing Gear)
fprintf('  [5/6] Rendering Side Elevation & Landing Gear Clearance...\n');
f5 = fullfile(outDir, '05_side_elevation_landing.png');
setupAxes(fig);
ax = gca;
% Add ground plane for clearance perspective
gs = 0.8;
patch(ax, [-gs gs gs -gs], [-gs -gs gs gs], [-P.h0 -P.h0 -P.h0 -P.h0], P.colors.ground, ...
    'EdgeColor', 'none', 'FaceLighting', 'none');
drawDrone(ax, G, P, eye(4), [0 0 0 0]);
setupStudioLights(ax);
campos(ax, [0 -2.4 0.02]);
camtarget(ax, [0 0 0.02]);
camup(ax, [0 0 1]);
camva(ax, 20);
camproj(ax, 'perspective');
exportgraphics(fig, f5, 'Resolution', 300);
outFiles{end+1} = f5;

%% 6. Dynamic In-Flight Banking & Action Maneuver
fprintf('  [6/6] Rendering In-Flight Dynamic Banking Maneuver...\n');
f6 = fullfile(outDir, '06_inflight_banking_maneuver.png');
setupAxes(fig);
ax = gca;
% Show realistic ground plane
gs = 2.5;
patch(ax, [-gs gs gs -gs], [-gs -gs gs gs], [0 0 0 0], P.colors.ground, ...
    'EdgeColor', 'none', 'FaceLighting', 'none');
if ~isempty(out) && isfield(out, 't')
    % Capture during forward bank (e.g. t = 6.5s)
    ik = find(out.t >= 6.5, 1);
    if isempty(ik), ik = round(numel(out.t)*0.4); end
    p = out.p(ik, :); e = out.eul(ik, :);
    pw = p + [0 0 P.h0];
    T = [eulToRotm(e), pw.'; 0 0 0 1];
    drawDrone(ax, G, P, T, out.theta(ik, :));
    campos(ax, pw + [0.85 -1.8 0.75]);
    camtarget(ax, pw);
else
    % Fallback: banked at 12 deg roll & pitch at 1m hover
    T = [eulToRotm([deg2rad(8) deg2rad(-9) deg2rad(25)]), [0; 0; 1.0]; 0 0 0 1];
    drawDrone(ax, G, P, T, [20 50 80 110]);
    campos(ax, [0.85 -1.8 1.75]);
    camtarget(ax, [0 0 1.0]);
end
setupStudioLights(ax);
camup(ax, [0 0 1]);
camva(ax, 28);
camproj(ax, 'perspective');
exportgraphics(fig, f6, 'Resolution', 300);
outFiles{end+1} = f6;

fprintf('All 6 thesis figures generated successfully in:\n  %s\n', outDir);
end

%% -----------------------------------------------------------------------
function setupAxes(fig)
clf(fig);
ax = axes(fig, 'Position', [0 0 1 1], 'Visible', 'off');
hold(ax, 'on');
axis(ax, 'equal', 'off');
try, ax.Toolbar.Visible = 'off'; catch, end
end

function setupStudioLights(ax)
lighting(ax, 'gouraud');
% 4-point studio lighting
light(ax, 'Position', [3 -4 5], 'Style', 'infinite', 'Color', [1.0 0.98 0.94]); % Key
light(ax, 'Position', [-4 -3 3], 'Style', 'infinite', 'Color', [0.55 0.58 0.65]); % Fill
light(ax, 'Position', [1 5 3], 'Style', 'infinite', 'Color', [0.75 0.75 0.85]); % Rim/Back
light(ax, 'Position', [0 0 -3], 'Style', 'infinite', 'Color', [0.35 0.35 0.35]); % Bottom bounce
end

function h = drawDrone(ax, G, P, T, theta)
h.body = hgtransform(ax);
for k = 1:numel(G.body)
    m = G.body(k);
    patch(ax, 'Faces', m.F, 'Vertices', m.V, 'FaceColor', m.color, 'EdgeColor', 'none', ...
        'Parent', h.body, 'SpecularStrength', 0.45, 'AmbientStrength', 0.45, 'DiffuseStrength', 0.7);
end
for i = 1:4
    h.rot(i) = hgtransform(h.body);
    for part = {'blade', 'hub'}
        m = G.rotor(i).(part{1});
        patch(ax, 'Faces', m.F, 'Vertices', m.V, 'FaceColor', m.color, 'EdgeColor', 'none', ...
            'Parent', h.rot(i), 'SpecularStrength', 0.5, 'AmbientStrength', 0.45, 'DiffuseStrength', 0.7);
    end
end
setDrone(h, T, theta, P);
end

function setDrone(h, T, theta, P)
set(h.body, 'Matrix', T);
for i = 1:4
    set(h.rot(i), 'Matrix', makehgtform('translate', P.rotor.pos(:, i).', 'zrotate', theta(i)));
end
end

function R = eulToRotm(e)
cf = cos(e(1)); sf = sin(e(1)); ct = cos(e(2)); st = sin(e(2)); cp = cos(e(3)); sp = sin(e(3));
R = [cp -sp 0; sp cp 0; 0 0 1]*[ct 0 st; 0 1 0; -st 0 ct]*[1 0 0; 0 cf -sf; 0 sf cf];
end

function cleanupFig(fig)
try, if ishandle(fig), close(fig); end, catch, end
end
