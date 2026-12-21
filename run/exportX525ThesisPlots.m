function exportX525ThesisPlots(outDir)
%EXPORTX525THESISPLOTS  Export 4 publication-grade 300-DPI individual plots.
%   Leaves plotX525Results.m and the 2x2 quadrant results_simscape.png untouched.
%   Default output directory: <repo>/results/thesis_plots

root = fileparts(fileparts(mfilename('fullpath')));
if nargin < 1 || isempty(outDir)
    outDir = fullfile(root, 'results', 'thesis_plots');
end
if ~isfolder(outDir)
    mkdir(outDir);
end

S = load(fullfile(root, 'results', 'mission_simscape.mat'), 'out');
out = S.out;
P = x525Params();

% Cohesive publication palette (high contrast, print-friendly)
pal = [ ...
    0.00 0.45 0.74;   % Deep Blue   (x / roll  / FR)
    0.13 0.55 0.33;   % Emerald     (y / pitch / FL)
    0.85 0.33 0.10;   % Vermilion   (z / yaw   / RL)
    0.49 0.18 0.56];  % Plum        (RR)
refColor = [0.18 0.18 0.18 0.75];

%% 1. Position tracking
[fig, ax] = makeStyledFigure('Position tracking');
shadePhasesWithLabels(ax, P, [-0.22 1.48]);
plot(ax, out.t, out.p(:,1), 'Color', pal(1,:), 'LineWidth', 2.0);
plot(ax, out.t, out.p(:,2), 'Color', pal(2,:), 'LineWidth', 2.0);
plot(ax, out.t, out.p(:,3), 'Color', pal(3,:), 'LineWidth', 2.0);
% Plot dashed reference curves (avoid duplicate legend entries)
hRef = plot(ax, out.t, out.pRef, '--', 'Color', refColor, 'LineWidth', 1.2);
set(hRef(2:end), 'HandleVisibility', 'off');
yline(ax, 0, ':', 'Color', [0.45 0.45 0.45], 'LineWidth', 0.8, 'HandleVisibility', 'off');
ylabel(ax, 'Position [m]');
xlabel(ax, 'Time [s]');
title(ax, 'Position Tracking', 'FontWeight', 'bold', 'FontSize', 12);
legend(ax, {'x', 'y', 'z', 'Reference'}, 'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off');
exportgraphics(fig, fullfile(outDir, 'results_pos_tracking.png'), 'Resolution', 300, 'BackgroundColor', 'white');
close(fig);

%% 2. Attitude angles
[fig, ax] = makeStyledFigure('Attitude');
shadePhasesWithLabels(ax, P, [-22 65]);
eulDeg = rad2deg(out.eul);
plot(ax, out.t, eulDeg(:,1), 'Color', pal(1,:), 'LineWidth', 2.0);
plot(ax, out.t, eulDeg(:,2), 'Color', pal(2,:), 'LineWidth', 2.0);
plot(ax, out.t, eulDeg(:,3), 'Color', pal(3,:), 'LineWidth', 2.0);
if isfield(out, 'yawRef')
    plot(ax, out.t, rad2deg(out.yawRef), '--', 'Color', refColor, 'LineWidth', 1.2);
    leg = {'Roll \phi', 'Pitch \theta', 'Yaw \psi', 'Yaw Ref'};
else
    leg = {'Roll \phi', 'Pitch \theta', 'Yaw \psi'};
end
yline(ax, 0, ':', 'Color', [0.45 0.45 0.45], 'LineWidth', 0.8, 'HandleVisibility', 'off');
ylabel(ax, 'Attitude Angle [deg]');
xlabel(ax, 'Time [s]');
title(ax, 'Attitude Dynamics', 'FontWeight', 'bold', 'FontSize', 12);
legend(ax, leg, 'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off');
exportgraphics(fig, fullfile(outDir, 'results_attitude_angles.png'), 'Resolution', 300, 'BackgroundColor', 'white');
close(fig);

%% 3. Rotor speeds
[fig, ax] = makeStyledFigure('Rotor speeds');
shadePhasesWithLabels(ax, P, [-660 660]);
for k = 1:4
    plot(ax, out.t, out.Omega(:,k), 'Color', pal(k,:), 'LineWidth', 1.8);
end
yline(ax,  P.OmegaHover, ':', '+hover', 'Color', [0.35 0.35 0.35], 'LineWidth', 1.1, ...
    'LabelHorizontalAlignment', 'right', 'LabelVerticalAlignment', 'bottom', 'FontSize', 9, 'HandleVisibility', 'off');
yline(ax, -P.OmegaHover, ':', '-hover', 'Color', [0.35 0.35 0.35], 'LineWidth', 1.1, ...
    'LabelHorizontalAlignment', 'right', 'LabelVerticalAlignment', 'top', 'FontSize', 9, 'HandleVisibility', 'off');
yline(ax, 0, '-', 'Color', [0.4 0.4 0.4 0.35], 'LineWidth', 0.8, 'HandleVisibility', 'off');
ylabel(ax, 'Rotor Speed \Omega_i [rad/s]');
xlabel(ax, 'Time [s]');
title(ax, 'Rotor Speeds (CW < 0, CCW > 0)', 'FontWeight', 'bold', 'FontSize', 12);
legend(ax, P.rotor.names, 'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off');
exportgraphics(fig, fullfile(outDir, 'results_rotor_speeds.png'), 'Resolution', 300, 'BackgroundColor', 'white');
close(fig);

%% 4. Motor torques
[fig, ax] = makeStyledFigure('Motor torques');
shadePhasesWithLabels(ax, P, [-240 240]);
for k = 1:4
    plot(ax, out.t, out.tau(:,k)*1e3, 'Color', pal(k,:), 'LineWidth', 1.8);
end
yline(ax, 0, ':', 'Color', [0.45 0.45 0.45], 'LineWidth', 0.8, 'HandleVisibility', 'off');
ylabel(ax, 'Motor Torque \tau_i [mN\cdot m]');
xlabel(ax, 'Time [s]');
title(ax, 'Motor Drive Torques (Sign = Spin Direction)', 'FontWeight', 'bold', 'FontSize', 12);
legend(ax, P.rotor.names, 'Location', 'northoutside', 'Orientation', 'horizontal', 'Box', 'off');
exportgraphics(fig, fullfile(outDir, 'results_motor_torques.png'), 'Resolution', 300, 'BackgroundColor', 'white');
close(fig);

fprintf('Exported 4 thesis plots to %s\n', outDir);
end

function [fig, ax] = makeStyledFigure(name)
fig = figure('Color', 'w', 'Position', [100 100 720 440], 'Visible', 'off', 'Name', name);
lightTheme(fig);
ax = axes(fig);
hold(ax, 'on');
set(ax, ...
    'Color', 'w', ...
    'XColor', [0.15 0.15 0.15], ...
    'YColor', [0.15 0.15 0.15], ...
    'GridColor', [0.15 0.15 0.15], ...
    'Box', 'off', ...
    'TickDir', 'out', ...
    'LineWidth', 1.0, ...
    'FontName', 'Helvetica', ...
    'FontSize', 10.5, ...
    'GridAlpha', 0.14, ...
    'GridLineStyle', '-', ...
    'XMinorTick', 'off', ...
    'YMinorTick', 'off', ...
    'Layer', 'top');
grid(ax, 'on');
end

function shadePhasesWithLabels(ax, P, yLims)
ph = P.mission.phases;
shortNames = containers.Map( ...
    {'TAKEOFF','RIGHT','FORWARD','YAW 45°','RETURN','LANDING'}, ...
    {'Takeoff','Right','Fwd','Yaw 45\circ','Return','Land'});
ylim(ax, yLims);
xlim(ax, [0 P.mission.tEnd]);
yTop = yLims(2) - 0.02 * (yLims(2) - yLims(1));

for k = 1:size(ph, 1)
    switch ph{k,4}
        case 'vert',   c = [0.99 0.94 0.87];
        case 'lat',    c = [0.90 0.94 0.99];
        case 'long',   c = [0.90 0.97 0.92];
        case 'yaw',    c = [0.96 0.92 0.98];
        case 'return', c = [0.93 0.94 0.96];
        otherwise,     continue
    end
    xregion(ax, ph{k,2}, ph{k,3}, 'FaceColor', c, 'FaceAlpha', 0.85, 'HandleVisibility', 'off');
    lbl = ph{k,1};
    if isKey(shortNames, lbl)
        lbl = shortNames(lbl);
    end
    text(ax, 0.5*(ph{k,2}+ph{k,3}), yTop, lbl, ...
        'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', ...
        'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.35 0.35 0.38]);
end
end
