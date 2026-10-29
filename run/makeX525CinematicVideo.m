function makeX525CinematicVideo(out, P, file, S)
%MAKEX525CINEMATICVIDEO  Render a clean 16:9 widescreen cinematic simulation video.
%
%   makeX525CinematicVideo(out, P, 'cinematic.mp4')
%   makeX525CinematicVideo(out, P, 'preview.png', struct('snapshots', 5.0))
%
%   Features:
%     - 16:9 Widescreen landscape (1920x1080 Full HD)
%     - 100% full-viewport 3D flight view of the quadcopter
%     - Clean title overlay only (no plots, no equations, no telemetry numbers)
%     - Fully aligned CAD parts with FreeCAD colors
%     - Deep earthy green ground plane
%     - Live console progress tracking (frames, real-time FPS, ETA)

if nargin < 4 || isempty(S), S = x525VideoStyle(); end
if ~isfield(S, 'title'),      S.title    = 'Quadcopter Takeoff, Maneuver & Landing Control'; end
if ~isfield(S, 'subtitle'),   S.subtitle = 'MATLAB Simscape Multibody 3D Twin  ·  Newton–Euler Dynamics  ·  SO(3) Attitude Control'; end
if ~isfield(S, 'fps'),        S.fps      = 30; end
if ~isfield(S, 'groundSize'), S.groundSize = 5.6; end
if ~isfield(S, 'camera') || ~isfield(S.camera, 'follow')
    S.camera.follow = true;
end

W = 1920; H = 1080;
G = x525LoadMeshes(P, 8000);

fig = figure('Visible', 'off', 'Color', [1 1 1], 'Units', 'pixels', 'Position', [0 0 W H], ...
    'MenuBar', 'none', 'ToolBar', 'none');
lightTheme(fig);
px = @(x, yy, w, hh) [x/W, 1 - (yy + hh)/H, w/W, hh/H];

% Fullscreen 3D Viewport with headroom for title
ax3 = axes(fig, 'Units', 'normalized', 'Position', [0 0 1 0.92], 'Visible', 'off');
hold(ax3, 'on');

gs = S.groundSize / 2;
cGround = P.colors.ground;
patch(ax3, [-gs gs gs -gs], [-gs -gs gs gs], [0 0 0 0], cGround, ...
    'EdgeColor', 'none', 'FaceLighting', 'none');

hD = drawDrone(ax3, G, P, eye(4), zeros(1, 4));
axis(ax3, 'equal', 'off');
set(ax3, 'XLim', [-gs gs], 'YLim', [-gs gs], 'ZLim', [-0.2 2.2]);
camproj(ax3, 'perspective');

% Wide-angle cinematic framing
campos(ax3, [0.15 -4.2 2.1]);
camtarget(ax3, [0 0 0.85]);
camup(ax3, [0 0 1]);
camva(ax3, 38);
lighting(ax3, 'gouraud');
light(ax3, 'Position', [1 -2 3], 'Style', 'infinite');
light(ax3, 'Position', [-2 1 2], 'Style', 'infinite', 'Color', [0.5 0.5 0.5]);

% Top Title Header
annotation(fig, 'textbox', px(0, 16, W, 36), 'String', S.title, ...
    'FontName', 'Arial', 'FontSize', 22, 'FontWeight', 'bold', ...
    'HorizontalAlignment', 'center', 'EdgeColor', 'none', 'Color', [0.10 0.10 0.12]);
annotation(fig, 'textbox', px(0, 52, W, 24), 'String', S.subtitle, ...
    'FontName', 'Arial', 'FontSize', 12, 'HorizontalAlignment', 'center', ...
    'EdgeColor', 'none', 'Color', [0.42 0.45 0.50]);

% Snapshots mode
if isfield(S, 'snapshots')
    [fdir, fname] = fileparts(file);
    if isempty(fdir), fdir = '.'; end
    for ts = S.snapshots(:).'
        updateFrame(ts);
        img = grab(fig, W, H);
        outPath = fullfile(fdir, sprintf('%s_%05.2fs.png', fname, ts));
        imwrite(img, outPath);
        fprintf('Saved cinematic snapshot: %s\n', outPath);
    end
    close(fig);
    return;
end

% Video render loop
if isfile(file), delete(file); end
vw = VideoWriter(file, 'MPEG-4');
vw.FrameRate = S.fps;
vw.Quality   = 95;
open(vw);
c = onCleanup(@() cleanupCinematic(vw, fig));

tFrames = 0:1/S.fps:out.t(end);
nFrames = numel(tFrames);
fprintf('Rendering cinematic 16:9 video: %s (%d frames, %dx%d @ %d fps)...\n', ...
    file, nFrames, W, H, S.fps);

t0 = tic;
for k = 1:nFrames
    updateFrame(tFrames(k));
    writeVideo(vw, grab(fig, W, H));
    if mod(k, 45) == 0 || k == nFrames
        dt = toc(t0);
        fpsReal = k / max(dt, 1e-3);
        eta = (nFrames - k) / max(fpsReal, 1e-3);
        fprintf('  [Cinematic 16:9] frame %d/%d (%.1f fps | ETA: %.0fs)\n', ...
            k, nFrames, fpsReal, eta);
    end
end
fprintf('Cinematic video written to %s (completed in %.1f s)\n', file, toc(t0));

    function updateFrame(t)
        ik = find(out.t <= t + 1e-9, 1, 'last');
        p  = out.p(ik, :);
        e  = out.eul(ik, :);
        pw = p + [0 0 P.h0];
        setDrone(hD, [eulToRotm(e), pw.'; 0 0 0 1], out.theta(ik, :), P);
        if isfield(S, 'camera') && isfield(S.camera, 'follow') && S.camera.follow
            camtarget(ax3, pw);
            campos(ax3, [0.15 -4.2 2.1] + pw - [0 0 0.85]);
        end
    end
end

function cleanupCinematic(vw, fig)
try, if ~isempty(vw) && isvalid(vw), close(vw); end, catch, end
try, if ishandle(fig), close(fig); end, catch, end
end

function img = grab(fig, W, H)
img = print(fig, '-RGBImage', '-r0');
sz = size(img);
if sz(1) ~= H || sz(2) ~= W
    img = imresize(img, [H, W]);
end
end

function h = drawDrone(ax, G, P, T, theta)
h.body = hgtransform(ax);
for k = 1:numel(G.body)
    m = G.body(k);
    patch(ax, 'Faces', m.F, 'Vertices', m.V, 'FaceColor', m.color, 'EdgeColor', 'none', ...
        'Parent', h.body, 'SpecularStrength', 0.4, 'AmbientStrength', 0.45);
end
for i = 1:4
    h.rot(i) = hgtransform(h.body);
    for part = {'blade', 'hub'}
        m = G.rotor(i).(part{1});
        patch(ax, 'Faces', m.F, 'Vertices', m.V, 'FaceColor', m.color, 'EdgeColor', 'none', ...
            'Parent', h.rot(i), 'SpecularStrength', 0.5, 'AmbientStrength', 0.45);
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
