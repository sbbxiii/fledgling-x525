function fig = plotX525Results(out, P, file)
%PLOTX525RESULTS  Position, attitude, rotor speed and motor torque plots.
%   plotX525Results()                  opens the figure from latest saved results
%   plotX525Results(out, P)            opens the figure for given out
%   plotX525Results(out, P, 'a.png')   also saves it
if nargin < 1 || isempty(out)
    root = fileparts(fileparts(mfilename('fullpath')));
    matFiles = {fullfile(root, 'results', 'mission_simscape.mat'), ...
                fullfile(root, 'results', 'mission_simulink.mat'), ...
                fullfile(root, 'results', 'mission_matlab.mat')};
    loaded = false;
    for k = 1:numel(matFiles)
        if isfile(matFiles{k})
            S = load(matFiles{k}, 'out');
            out = S.out;
            loaded = true;
            break;
        end
    end
    if ~loaded
        error('No simulation results found. Run runX525Mission first or provide "out".');
    end
end
if nargin < 2 || isempty(P), P = x525Params(); end
fig = figure('Color', 'w', 'Position', [60 60 1100 820], 'Name', 'X525 mission results');
lightTheme(fig);
tl = tiledlayout(fig, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('X525 takeoff, maneuver & landing  -  %s', out.source), 'FontWeight', 'bold');
blue = [0.15 0.39 0.92]; red = [0.84 0.20 0.27]; green = [0.20 0.60 0.30];

ax = nexttile(tl); hold(ax, 'on'); shadePhases(ax, P);
plot(ax, out.t, out.p(:,1), 'Color', blue, 'LineWidth', 1.6);
plot(ax, out.t, out.p(:,2), 'Color', green, 'LineWidth', 1.6);
plot(ax, out.t, out.p(:,3), 'Color', red, 'LineWidth', 1.6);
plot(ax, out.t, out.pRef, 'k--', 'LineWidth', 0.8);
ylabel(ax, 'position [m]'); legend(ax, {'x', 'y', 'z', 'reference'}, 'Location', 'southwest');
title(ax, 'Position tracking'); grid(ax, 'on');

ax = nexttile(tl); hold(ax, 'on'); shadePhases(ax, P);
plot(ax, out.t, rad2deg(out.eul), 'LineWidth', 1.4);
if isfield(out, 'yawRef')
    plot(ax, out.t, rad2deg(out.yawRef), 'k--', 'LineWidth', 0.8);
    legend(ax, {'roll \phi', 'pitch \theta', 'yaw \psi', 'reference'}, 'Location', 'southwest');
else
    legend(ax, {'roll \phi', 'pitch \theta', 'yaw \psi'}, 'Location', 'southwest');
end
ylabel(ax, 'angle [deg]');
title(ax, 'Attitude'); grid(ax, 'on');

ax = nexttile(tl); hold(ax, 'on'); shadePhases(ax, P);
plot(ax, out.t, out.Omega, 'LineWidth', 1.2);
yline(ax, P.OmegaHover, ':', '+hover', 'LabelHorizontalAlignment', 'left');
yline(ax, -P.OmegaHover, ':', '-hover', 'LabelHorizontalAlignment', 'left');
yline(ax, 0, 'k-', 'LineWidth', 0.5, 'Alpha', 0.3);
ylabel(ax, '\Omega_i [rad/s]'); xlabel(ax, 'time [s]');
legend(ax, P.rotor.names, 'Location', 'south', 'Orientation', 'horizontal');
title(ax, 'Rotor speeds (CW < 0, CCW > 0)'); grid(ax, 'on');

ax = nexttile(tl); hold(ax, 'on'); shadePhases(ax, P);
plot(ax, out.t, out.tau*1e3, 'LineWidth', 1.2);
ylabel(ax, 'motor torque [mN m]'); xlabel(ax, 'time [s]');
legend(ax, P.rotor.names, 'Location', 'south', 'Orientation', 'horizontal');
title(ax, 'Motor torques (sign = spin direction)'); grid(ax, 'on');

if nargin > 2
    exportgraphics(fig, file, 'Resolution', 150);
end
end

function shadePhases(ax, P)
ph = P.mission.phases;
for k = 1:size(ph, 1)
    switch ph{k,4}
        case 'vert',   c = [0.99 0.94 0.87];  % light amber
        case 'lat',    c = [0.90 0.93 0.98];  % light blue
        case 'long',   c = [0.90 0.98 0.92];  % light green
        case 'yaw',    c = [0.96 0.92 0.98];  % light purple
        case 'return', c = [0.93 0.93 0.95];  % light grey
        otherwise,     continue
    end
    xregion(ax, ph{k,2}, ph{k,3}, 'FaceColor', c, 'FaceAlpha', 1, 'HandleVisibility', 'off');
end
xlim(ax, [0 P.mission.tEnd]);
end
