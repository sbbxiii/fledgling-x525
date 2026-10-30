function makeX525Video(out, P, file, S)
%MAKEX525VIDEO  Render the 9:16 mission dashboard (1080x1920 Full HD) to an MP4.
%
%   makeX525Video(out, P, 'X525_mission.mp4')          % default look
%   makeX525Video(out, P, 'my.mp4', S)                 % S from x525VideoStyle()
%   S.snapshots = [0 4 8 13];
%   makeX525Video(out, P, 'preview.png', S)            % still frames only
%
%   How it works: the logged simulation (out.t, out.p, out.eul, out.Omega,
%   out.theta, ...) is replayed at S.fps. For every video frame the X525
%   meshes are moved to the logged position/attitude, the propellers are
%   rotated by the logged rotor angles, the telemetry and plot are updated,
%   and the frame is captured off-screen and appended with VideoWriter.
%   Look and layout: run/x525VideoStyle.m. Drone colours: P.colors.
if nargin < 4 || isempty(S), S = x525VideoStyle(); end
W = 1080; H = 1920;
G = x525LoadMeshes(P, 12000);
D = buildFigure(P, G, out, S, W, H);
grab = @() frame1080(D.fig, W, H);

if isfield(S, 'snapshots')
    [fdir, fname] = fileparts(file);
    for ts = S.snapshots(:).'
        D.update(ts);
        imwrite(grab(), fullfile(fdir, sprintf('%s_%05.2fs.png', fname, ts)));
    end
    close([D.fig D.fig3]);
    return
end

if isfile(file), delete(file); end
vw = VideoWriter(file, 'MPEG-4');
vw.FrameRate = S.fps; vw.Quality = 95;
open(vw);
c = onCleanup(@() cleanupVideo(vw, D.fig, D.fig3));
tFrames = 0:1/S.fps:out.t(end);
for k = 1:numel(tFrames)
    D.update(tFrames(k));
    writeVideo(vw, grab());
    if mod(k, 90) == 0, fprintf('  frame %d/%d\n', k, numel(tFrames)); end
end
fprintf('Video written to %s\n', file);
end

function cleanupVideo(vw, varargin)
try, if ~isempty(vw) && isvalid(vw), close(vw); end, catch, end
for k = 1:numel(varargin)
    try, if ishandle(varargin{k}), close(varargin{k}); end, catch, end
end
end

function img = frame1080(fig, W, H)
% Capture exactly WxH (1080x1920) regardless of the Windows/Mac display scaling.
img = print(fig, '-RGBImage', '-r0');        % off-screen, any figure size
sz = size(img);
if sz(1) ~= H || sz(2) ~= W
    if exist('imresize', 'file')
        img = imresize(img, [H W], 'bilinear');
    else
        [Xq, Yq] = meshgrid(linspace(1, sz(2), W), linspace(1, sz(1), H));
        src = double(img);
        if sz(2) > W                                  % light blur against aliasing
            k = [1 2 1]/4;
            src = convn(convn(src, k, 'same'), k.', 'same');
        end
        out = zeros(H, W, 3, 'uint8');
        for ch = 1:3
            out(:,:,ch) = uint8(interp2(src(:,:,ch), Xq, Yq, 'linear'));
        end
        img = out;
    end
end
end

%% =====================================================================
function D = buildFigure(P, G, out, S, W, H)
if nargin < 5, W = 1080; H = 1920; end
s = W / 720;
c = S.colors;

% ---- stack the panels; the 3-D view takes whatever height is left
heights = struct('systemModel', 280, 'equations', 280, 'title', 66, 'telemetry', 62, 'plot', 226);
order   = {'systemModel', 'equations', 'title', 'VIEW', 'telemetry', 'plot'};
fixed = 0;
for k = 1:numel(order)
    if ~strcmp(order{k}, 'VIEW') && S.panels.(order{k}), fixed = fixed + heights.(order{k}); end
end
y = 0; top = struct();
for k = 1:numel(order)
    n = order{k};
    if strcmp(n, 'VIEW')
        top.view = y; y = y + (1280 - fixed);
    elseif S.panels.(n)
        top.(n) = y; y = y + heights.(n);
    end
end
H3_base = 1280 - fixed;
H3 = round(H3_base * s);

fig = figure('Visible', 'off', 'Color', c.background, 'Units', 'pixels', 'Position', [0 0 W H]);
lightTheme(fig);
% px(x, y, w, h): base 720x1280 pixels (top-left origin) -> normalized position
px = @(x, yy, w, hh) [x/720, 1 - (yy + hh)/1280, w/720, hh/1280];
tb = @(pos, str, varargin) createTextbox(fig, pos, str, c.text, s, varargin{:});
sep = @(yy, col) annotation(fig, 'line', [0 1], 1 - [yy yy]/1280, 'Color', col, 'LineWidth', max(1, round(1*s)));

%% ---- 3-D view: rendered in its own figure, pasted in as an image ---------
fig3 = figure('Visible', 'off', 'Color', c.sky, 'Units', 'pixels', 'Position', [0 0 W H3]);
lightTheme(fig3);
ax3 = axes(fig3, 'Units', 'normalized', 'Position', [0 0 1 1], 'Visible', 'off');
try, ax3.Toolbar.Visible = 'off'; catch, end
axImg = axes(fig, 'Units', 'normalized', 'Position', px(0, top.view, 720, H3_base), 'Visible', 'off');
hImg = image(axImg, 'CData', 255*ones(H3, W, 3, 'uint8'), 'XData', [1 W], 'YData', [1 H3]);
set(axImg, 'XLim', [0.5 W+0.5], 'YLim', [0.5 H3+0.5], 'YDir', 'reverse', 'Visible', 'off');
hold(ax3, 'on');
gs = S.groundSize/2;
patch(ax3, [-gs gs gs -gs], [-gs -gs gs gs], [0 0 0 0], c.ground, ...
    'EdgeColor', 'none', 'FaceLighting', 'none');
hD = drawDrone(ax3, G, P, eye(4), zeros(1,4));
axis(ax3, 'equal', 'off');
set(ax3, 'XLim', [-gs gs], 'YLim', [-gs gs], 'ZLim', [-0.2 2.2]);
camproj(ax3, 'perspective');
campos(ax3, S.camera.position); camtarget(ax3, S.camera.target); camup(ax3, [0 0 1]);
% keep the horizontal framing when the view is taller than the default 366 px
camva(ax3, 2*atand(tand(S.camera.viewAngle/2)*max(H3_base/366, 1)));
lighting(ax3, 'gouraud');
light(ax3, 'Position', [1 -2 3], 'Style', 'infinite');
light(ax3, 'Position', [-2 1 2], 'Style', 'infinite', 'Color', [0.5 0.5 0.5]);

%% ---- panel: system model ---------------------------------------------
if S.panels.systemModel
    y0 = top.systemModel;
    tb(px(8, y0+2, 300, 30), 'System Model', 'FontName', 'Times New Roman', 'FontSize', 15, 'Color', c.heading);
    tb(px(400, y0+2, 312, 30), 'State Variables & Parameters', 'FontName', 'Times New Roman', ...
        'FontSize', 15, 'Color', c.heading, 'HorizontalAlignment', 'right');
    ax1 = axes(fig, 'Units', 'normalized', 'Position', px(0, y0+24, 395, 256), 'Visible', 'off');
    try, ax1.Toolbar.Visible = 'off'; catch, end
    hold(ax1, 'on'); axis(ax1, 'equal');
    drawDrone(ax1, G, P, eye(4), [0.3 1.2 2.1 0.8]);
    r = P.rotor.pos;
    for i = 1:4
        q = r(:, i).';
        quiver3(ax1, q(1), q(2), q(3)+0.03, 0, 0, 0.13, 0, 'Color', c.heading, 'LineWidth', 1.8*s, 'MaxHeadSize', 1.2);
        text(ax1, q(1)+0.03, q(2), q(3)+0.17, sprintf('$f_%d$', i), 'Interpreter', 'latex', ...
            'FontSize', 15*s, 'Color', c.heading);
        th = linspace(0.2, 1.7*pi, 40) + (P.rotor.dir(i) < 0)*pi;
        plot3(ax1, q(1) + 0.07*cos(th), q(2) + 0.07*sin(th), q(3)+0.035 + 0*th, ...
            'Color', c.xLine, 'LineWidth', 1.3*s);
        text(ax1, q(1)*1.42, q(2)*1.42, q(3), sprintf('$\\Omega_%d$', i), ...
            'Interpreter', 'latex', 'FontSize', 14*s, 'Color', c.xLine, 'HorizontalAlignment', 'center');
    end
    quiver3(ax1, 0, 0, 0.06, 0, 0, 0.2, 0, 'Color', c.text, 'LineWidth', 1.8*s, 'MaxHeadSize', 0.8);
    text(ax1, 0.025, 0, 0.27, '$\mathbf{z}_B$', 'Interpreter', 'latex', 'FontSize', 15*s, 'Color', c.text);
    plot3(ax1, [0 r(1,2)], [0 r(2,2)], [0.035 0.035], 'Color', [0.2 0.55 0.2], 'LineWidth', 1.3*s);
    text(ax1, r(1,2)/2, r(2,2)/2+0.03, 0.07, '$L$', 'Interpreter', 'latex', 'FontSize', 14*s, ...
        'Color', [0.2 0.55 0.2]);
    quiver3(ax1, -0.40, -0.05, 0.15, 0, 0, -0.17, 0, 'Color', c.text, 'LineWidth', 1.4*s, 'MaxHeadSize', 0.8);
    text(ax1, -0.43, -0.05, 0.10, '$g$', 'Interpreter', 'latex', 'FontSize', 15*s, 'Color', c.text);
    view(ax1, -20, 38); camproj(ax1, 'orthographic');
    axis(ax1, [-0.42 0.42 -0.42 0.42 -0.2 0.3]);
    lighting(ax1, 'gouraud'); light(ax1, 'Position', [0.5 -1 2]); light(ax1, 'Position', [-1 1 1], 'Color', [0.4 0.4 0.4]);

    J = P.J*1e3;
    lines = {
        '$\mathbf{p} = [x\ y\ z]^T$ : position (world)'
        '$R \in SO(3)$ : attitude $(\phi,\theta,\psi)$'
        '$\omega$ : body angular rate'
        '$\Omega_i,\ f_i$ : rotor speed and thrust'
        sprintf('$m = %.3f\\,$kg, $\\quad L = %.3f\\,$m', P.m, P.L)
        sprintf('$J = \\mathrm{diag}(%.1f,\\ %.1f,\\ %.1f)\\,$g\\,m$^2$', J(1,1), J(2,2), J(3,3))
        sprintf('$k_T = %s\\,$N\\,s$^2$', texSci(P.aero.kF))
        sprintf('$k_M = %s\\,$N\\,m\\,s$^2$', texSci(P.aero.kM)) };
    for k = 1:numel(lines)
        tb(px(398, y0 + 4 + 31*k, 322, 30), lines{k}, 'Interpreter', 'latex', 'FontSize', 13);
    end
    sep(y0 + 280, c.text);
end

%% ---- panel: equations --------------------------------------------------
if S.panels.equations
    y0 = top.equations;
    small = @(x, yy, s_txt, fs) tb(px(x, y0+yy, 350, 26), s_txt, 'Interpreter', 'latex', 'FontSize', fs);
    tb(px(8, y0+4, 400, 30), 'Newton--Euler Equations of Motion', 'Interpreter', 'latex', ...
        'FontSize', 15, 'Color', c.heading);
    small(8, 28, 'Rotor model', 10);        small(372, 28, 'Kinematics', 10);
    small(8, 44, '$f_i = k_T\,\Omega_i^2, \qquad \tau_i = k_M\,\Omega_i^2$', 13);
    small(372, 44, '$\dot{\mathbf{p}} = \mathbf{v}, \qquad \dot R = R\,\hat{\omega}$', 13);
    small(8, 67, 'Control allocation', 10);
    tb(px(8, y0+82, 360, 84), ['$\left[\begin{array}{c} F \\ M_x \\ M_y \\ M_z \end{array}\right] = ' ...
        '\left[\begin{array}{cccc} 1 & 1 & 1 & 1 \\ a & a & -a & -a \\ -a & a & a & -a \\ ' ...
        '-\kappa & \kappa & -\kappa & \kappa \end{array}\right] ' ...
        '\left[\begin{array}{c} f_1 \\ f_2 \\ f_3 \\ f_4 \end{array}\right]$'], ...
        'Interpreter', 'latex', 'FontSize', 9.5);
    small(372, 92, '$a = L/\sqrt{2}, \qquad \kappa = k_M/k_T$', 12);
    small(372, 120, '$M_z = -\kappa \sum_i s_i\, f_i$', 12);
    annotation(fig, 'rectangle', px(8, y0+170, 704, 62), 'Color', c.heading, 'LineWidth', 1.2*s);
    small(14, 170, 'Equations of motion', 10);
    tb(px(8, y0+178, 704, 54), {'$m\,\dot{\mathbf{v}} = R\,\mathbf{e}_3\,F - m\,g\,\mathbf{e}_3$', ...
        '$J\,\dot{\omega} + \omega\times J\omega = \mathbf{M}$'}, 'Interpreter', 'latex', ...
        'HorizontalAlignment', 'center', 'FontSize', 14);
    small(8, 234, 'Hover equilibrium', 10);   small(372, 234, 'Cascaded control', 10);
    small(8, 252, sprintf('$\\Omega_h = \\sqrt{mg/(4k_T)} = %.0f$ rad/s', P.OmegaHover), 13);
    tb(px(372, y0+252, 348, 26), 'position PID $\rightarrow R_d \rightarrow SO(3)$ att. $\rightarrow$ motor speed loops', ...
        'Interpreter', 'latex', 'FontSize', 10.5);
    sep(y0 + 280, c.text);
end

%% ---- panel: title ---------------------------------------------------------
if S.panels.title
    y0 = top.title;
    tb(px(0, y0+8, 720, 34), S.title, 'HorizontalAlignment', 'center', 'FontName', 'Arial', ...
        'FontSize', 19, 'FontWeight', 'bold');
    tb(px(0, y0+40, 720, 24), S.subtitle, 'HorizontalAlignment', 'center', 'FontName', 'Arial', ...
        'FontSize', 11, 'Color', c.subtle);
end

%% ---- panel: telemetry bar ---------------------------------------------------
tele = S.panels.telemetry;
if tele
    y0 = top.telemetry;
    sep(y0+2, [0.85 0.85 0.87]);
    lab = @(x, s) tb(px(x, y0+8, 82, 16), s, 'FontName', 'Arial', 'FontSize', 9, 'Color', [0.42 0.45 0.50]);
    val = @(x, col) tb(px(x, y0+24, 82, 28), '', 'FontName', 'Arial', 'FontSize', 13.5, 'FontWeight', 'bold', 'Color', col);
    lab(14, 'time');        hT = val(14, c.text);
    lab(204, 'x lateral');  hX = val(204, c.xLine);
    lab(288, 'y forward');  hY = val(288, c.yLine);
    lab(372, 'z altitude'); hZ = val(372, c.zLine);
    lab(456, 'yaw \psi');   hYaw = val(456, c.yawLine);
    lab(538, 'tilt');       hTilt = val(538, c.text);
    lab(620, 'rotor \Omega'); hOm = val(620, c.text);
    hPill = tb(px(86, y0+18, 108, 25), '', 'BackgroundColor', c.subtle, 'Color', 'w', ...
        'FontName', 'Arial', 'FontWeight', 'bold', 'FontSize', 9, 'HorizontalAlignment', 'center', ...
        'VerticalAlignment', 'middle', 'Margin', 0);
    sep(y0+60, [0.85 0.85 0.87]);
end

%% ---- panel: position plot ------------------------------------------------------
plt = S.panels.plot;
if plt
    y0 = top.plot;
    axp = axes(fig, 'Units', 'normalized', 'Position', px(62, y0+32, 640, 150), ...
        'FontName', 'Arial', 'FontSize', 9*s, 'Color', c.background, 'Box', 'off', 'XGrid', 'on', 'YGrid', 'on', ...
        'GridColor', [0.85 0.85 0.85], 'GridAlpha', 1, 'TickDir', 'out', 'Layer', 'top', ...
        'XColor', [0.25 0.25 0.28], 'YColor', [0.25 0.25 0.28], 'LineWidth', max(1, 1*s));
    try, axp.Toolbar.Visible = 'off'; catch, end
    hold(axp, 'on');
    xlim(axp, [0 P.mission.tEnd]); ylim(axp, [-1.3 1.35]);
    xticks(axp, 0:2:P.mission.tEnd); yticks(axp, -1:0.5:1);
    xlabel(axp, 'time [s]'); ylabel(axp, 'position [m]');
    ph = P.mission.phases;
    for k = 1:size(ph, 1)
        switch ph{k,4}
            case 'vert',   bc = c.bandVert; tc = c.vertical;
            case 'lat',    bc = c.bandLat;  tc = c.lateral;
            case 'long',   bc = c.bandLong; tc = c.longitudinal;
            case 'yaw',    bc = c.bandYaw;  tc = c.yaw;
            case 'return', bc = c.bandRet;  tc = c.subtle;
            otherwise,     continue
        end
        patch(axp, [ph{k,2} ph{k,3} ph{k,3} ph{k,2}], [-1.3 -1.3 1.35 1.35], bc, 'EdgeColor', 'none');
        text(axp, (ph{k,2}+ph{k,3})/2, 1.52, ph{k,1}, 'Color', tc, 'FontName', 'Arial', ...
            'FontWeight', 'bold', 'FontSize', 8*s, 'HorizontalAlignment', 'center');
    end
    xline(axp, P.mission.tCut, ':', 'Color', [0.4 0.4 0.4], 'LineWidth', 1*s);
    plot(axp, out.t, out.pRef(:,3), '--', 'Color', 0.55*c.zLine, 'LineWidth', 0.9*s);
    plot(axp, out.t, out.pRef(:,1), '--', 'Color', 0.55*c.xLine, 'LineWidth', 0.9*s);
    plot(axp, out.t, out.pRef(:,2), '--', 'Color', 0.55*c.yLine, 'LineWidth', 0.9*s);
    hZl = plot(axp, nan, nan, '-', 'Color', c.zLine, 'LineWidth', 2*s);
    hXl = plot(axp, nan, nan, '-', 'Color', c.xLine, 'LineWidth', 2*s);
    hYl = plot(axp, nan, nan, '-', 'Color', c.yLine, 'LineWidth', 2*s);
    hRef = plot(axp, nan, nan, '--', 'Color', c.refLine, 'LineWidth', 0.9*s);
    hCur = xline(axp, 0, '-', 'Color', [0.35 0.35 0.35], 'LineWidth', 1*s);
    hZd = plot(axp, 0, 0, 'o', 'MarkerFaceColor', c.zLine, 'MarkerEdgeColor', 'w', 'MarkerSize', round(6*s));
    hXd = plot(axp, 0, 0, 'o', 'MarkerFaceColor', c.xLine, 'MarkerEdgeColor', 'w', 'MarkerSize', round(6*s));
    hYd = plot(axp, 0, 0, 'o', 'MarkerFaceColor', c.yLine, 'MarkerEdgeColor', 'w', 'MarkerSize', round(6*s));
    legend(axp, [hZl hXl hYl hRef], {'z  altitude', 'x  lateral', 'y  forward', 'reference'}, ...
        'Location', 'southwest', 'Box', 'off', 'FontSize', 8*s, 'Color', 'none', 'TextColor', c.text);
end

%% ---- per-frame update --------------------------------------------------------
tilt = acosd(min(cos(out.eul(:,1)).*cos(out.eul(:,2)), 1));
D.fig = fig;
D.fig3 = fig3;
D.update = @update;
    function update(t)
        ik = find(out.t <= t + 1e-9, 1, 'last');
        p = out.p(ik, :); e = out.eul(ik, :);
        pw = p + [0 0 P.h0];
        setDrone(hD, [eulToRotm(e), pw.'; 0 0 0 1], out.theta(ik, :), P);
        if S.camera.follow
            camtarget(ax3, pw); campos(ax3, S.camera.position + pw - S.camera.target);
        end
        set(hImg, 'CData', print(fig3, '-RGBImage', '-r0'));
        if tele
            set(hT, 'String', sprintf('%.2f s', t));
            set(hX, 'String', sprintf('%+.2f m', round(p(1), 2) + 0));
            set(hY, 'String', sprintf('%+.2f m', round(p(2), 2) + 0));
            set(hZ, 'String', sprintf('%+.2f m', round(p(3), 2) + 0));
            set(hYaw, 'String', sprintf('%.1f°', rad2deg(e(3))));
            set(hTilt, 'String', sprintf('%.1f°', tilt(ik)));
            set(hOm, 'String', sprintf('%.0f', mean(abs(out.Omega(ik, :)))));
            [name, col] = phaseAt(P, t, c);
            set(hPill, 'String', name, 'BackgroundColor', col);
        end
        if plt
            idx = 1:ik;
            set(hZl, 'XData', out.t(idx), 'YData', out.p(idx, 3));
            set(hXl, 'XData', out.t(idx), 'YData', out.p(idx, 1));
            set(hYl, 'XData', out.t(idx), 'YData', out.p(idx, 2));
            set(hZd, 'XData', t, 'YData', p(3)); 
            set(hXd, 'XData', t, 'YData', p(1));
            set(hYd, 'XData', t, 'YData', p(2));
            hCur.Value = t;
        end
    end
end

%% ---------------------------------------------------------------------------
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

function [name, col] = phaseAt(P, t, c)
ph = P.mission.phases;
k = find(t >= [ph{:,2}] - 1e-9, 1, 'last');
name = ph{k,1};
switch ph{k,4}
    case 'vert',   col = c.vertical;
    case 'lat',    col = c.lateral;
    case 'long',   col = c.longitudinal;
    case 'yaw',    col = c.yaw;
    case 'return', col = c.subtle;
    otherwise,     col = c.subtle;
end
if strcmp(ph{k,1}, 'HOVER'), col = c.hover; end
end

function R = eulToRotm(e)
cf = cos(e(1)); sf = sin(e(1)); ct = cos(e(2)); st = sin(e(2)); cp = cos(e(3)); sp = sin(e(3));
R = [cp -sp 0; sp cp 0; 0 0 1]*[ct 0 st; 0 1 0; -st 0 ct]*[1 0 0; 0 cf -sf; 0 sf cf];
end

function s = texSci(v)
ex = floor(log10(v)); s = sprintf('%.2f \\times 10^{%d}', v/10^ex, ex);
end

function h = createTextbox(fig, pos, str, col, s, varargin)
args = varargin;
for k = 1:2:numel(args)
    if strcmpi(args{k}, 'FontSize') || strcmpi(args{k}, 'LineWidth')
        args{k+1} = args{k+1} * s;
    end
end
h = annotation(fig, 'textbox', pos, 'String', str, ...
    'EdgeColor', 'none', 'Color', col, 'Margin', 0, args{:});
end
