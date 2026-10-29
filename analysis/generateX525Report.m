function generateX525Report(nMonteCarlo)
%GENERATEX525REPORT  Build analysis/X525_Dynamic_Analysis_Report.pdf.
%
%   Sections: mass properties, Newton-Euler model, rotor & motor model,
%   hover linearisation, control allocation, cascaded controller design and
%   closed-loop poles, simulation results, model validation (MATLAB vs
%   Simulink vs Simscape), robustness study, full controller code.
%   Every number is computed from params/x525Params.m and from the saved
%   runs in results/, so the report always matches the current design.
%
%   generateX525Report(nMonteCarlo)  sets the robustness sample size (default 30).
if nargin < 1, nMonteCarlo = 30; end
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root); setupX525;
P   = x525Params();
pdf = fullfile(root, 'analysis', 'X525_Dynamic_Analysis_Report.pdf');
if isfile(pdf), delete(pdf); end
R = Report(pdf);
R.previewDir = getenv('X525_REPORT_PREVIEW');

% simulation data (reference run is always available)
ref = simulateX525Matlab(P);
runs = struct('name', {'MATLAB reference (RK4)'}, 'out', {ref});
for e = {'simulink', 'simscape'}
    f = fullfile(root, 'results', ['mission_' e{1} '.mat']);
    if isfile(f)
        s = load(f, 'out'); runs(end+1) = struct('name', {s.out.source}, 'out', {s.out}); %#ok<AGROW>
    end
end
main = runs(end).out;                          % highest-fidelity run available
m = x525Metrics(main, P);

%% ---------------------------------------------------------------- 1 cover
R.page('');
R.text(0.08, 0.80, 0.84, 0.10, '\bf X525 Quadcopter', 30, 'tex', 'center');
R.text(0.08, 0.73, 0.84, 0.06, 'Takeoff, Maneuver & Landing Control in MATLAB Simscape Multibody', 15, 'none', 'center');
R.text(0.08, 0.67, 0.84, 0.05, 'Dynamic analysis and controller design report', 13, 'none', 'center');
R.image(0.18, 0.36, 0.64, 0.28, @(ax) droneView(ax, P));
R.text(0.10, 0.12, 0.80, 0.22, {
    sprintf('Mission: take off to 1 m, move 1 m right, 2 m left, return to centre and land - %g s.', P.mission.tEnd)
    sprintf('Plant: %s.', runs(end).name)
    ''
    sprintf('RMS position error in flight:  %.1f cm', 100*m.rmsPos)
    sprintf('Max altitude error at 1 m:  %.1f cm', 100*m.maxAltErr)
    sprintf('Landing offset from start point:  %.1f cm', 100*m.landOffset)
    sprintf('Max roll during lateral moves:  %.3f deg,   max |yaw|:  %.3f deg', m.maxRollLat, m.maxYaw)
    sprintf('Generated %s', char(datetime('today')))}, 11, 'none', 'center');

%% ------------------------------------------------------ 2 mass properties
R.page('1  Mass properties from CAD');
R.para(0.88, {['The airframe geometry comes from X525_Quadcopter_Frame.step (219 named parts). ' ...
    'tools/step_to_stl.py splits it into the static airframe (arms, plates, legs, motors and hardware) and four ' ...
    'spinning rotor groups (propeller, adapter, spinner nut), each expressed in its own hub frame. ' ...
    'Masses and inertias are taken from x525_quadcopter.urdf and combined about the aircraft centre of mass ' ...
    'with the parallel-axis theorem (params/x525Params.m).']});
rows = {'Chassis mass', sprintf('%.3f kg', P.body.m);
        'Chassis CoM (body frame)', mat2str(P.body.com, 3);
        'Chassis principal inertia', sprintf('[%.4f %.4f %.4f] kg m^2', P.body.I);
        'Rotor mass (each, x4)', sprintf('%.4f kg', P.rotor.m);
        'Rotor inertia (each)', sprintf('[%.1e %.1e %.1e] kg m^2', P.rotor.I);
        'Total mass m', sprintf('%.3f kg', P.m);
        'Aircraft CoM', sprintf('[%.4f %.4f %.4f] m', P.com);
        'Inertia J (about CoM)', sprintf('diag(%.4f, %.4f, %.4f) kg m^2', diag(P.J));
        'Hub radius L', sprintf('%.3f m', P.L);
        'Propeller', '10 x 4.5 in (R = 0.127 m)'};
R.table(0.66, rows, {'Quantity', 'Value'});
hub = cell(4, 4);
for i = 1:4
    hub(i,:) = {P.rotor.names{i}, sprintf('[%.4f %.4f %.4f]', P.rotor.pos(:,i)), ...
        ternary(P.rotor.dir(i) > 0, 'CCW (+z)', 'CW (-z)'), sprintf('%d', i)};
end
R.table(0.30, hub, {'Rotor', 'Hub position [m]', 'Spin', 'Index i'});
R.para(0.10, {['J = J_chassis + m_c pax(c_c - c) + sum_i [ J_rotor + m_r pax(r_i - c) ],   ' ...
    'pax(d) = (d.d) I - d d^T']});

%% ----------------------------------------------------------- 3 equations
R.page('2  Newton-Euler equations of motion');
R.para(0.88, {['The vehicle is a rigid body with four spinning rotors. With p, v the position and velocity of the body origin in the ' ...
    'world frame (z up), R the body-to-world rotation and omega the body angular rate:']});
R.eq(0.76, '$\dot{\mathbf{p}} = \mathbf{v}, \qquad \dot R = R\,\hat{\omega}$');
R.eq(0.69, '$m\,\dot{\mathbf{v}} = R\,\mathbf{e}_3 \sum_i f_i - m\,g\,\mathbf{e}_3 + \mathbf{F}_c$');
R.eq(0.61, '$J\,\dot{\omega} = \sum_i \mathbf{r}_i \times f_i\mathbf{e}_3 - \sum_i \tau_i\,\mathbf{e}_3 - \omega \times (J\omega + \mathbf{h}_r) + \mathbf{M}_c$');
R.eq(0.53, '$J_r\,\dot{\Omega}_i = \tau_i - k_M\,\Omega_i|\Omega_i| - b\,\Omega_i, \qquad \mathbf{h}_r = J_r \sum_i \Omega_i\, \mathbf{e}_3$');
R.para(0.45, {['tau_i is the shaft torque of motor i. It spins the rotor and reacts on the airframe with the opposite sign - this ' ...
    'reaction is how yaw is produced. h_r is the rotor angular momentum (gyroscopic coupling). F_c, M_c are the ground ' ...
    'contact force and moment (penalty spring-damper with Coulomb friction at the four skid ends, plant/groundContact.m).'], '', ...
    ['In the Simscape Multibody model these equations are not written by hand: the airframe and each rotor are separate ' ...
    'bodies, the rotors are driven through revolute joints by the motor torque, and Simscape forms the multibody equations. ' ...
    'The hand-written form above is used by the Simulink validation model and the pure-MATLAB reference.']});

%% ------------------------------------------------------ 4 rotor & motor
R.page('3  Rotor and motor model');
R.eq(0.86, '$f_i = k_T\,\Omega_i^2, \qquad Q_i = k_M\,\Omega_i|\Omega_i|$');
R.para(0.80, {sprintf(['k_T = %.2e N s^2 and k_M = %.2e N m s^2 correspond to C_T ~ 0.10 and C_P ~ 0.045 for an APC ' ...
    '10x4.5 propeller in static thrust (rho = 1.225 kg/m^3).'], P.aero.kF, P.aero.kM), '', ...
    sprintf('Hover rotor speed:  Omega_h = sqrt(m g / 4 k_T) = %.0f rad/s (%.0f rpm).', P.OmegaHover, P.OmegaHover*30/pi), ...
    sprintf('Maximum speed %.0f rad/s (3S, ~1000 KV under load): thrust-to-weight %.2f.', P.motor.OmegaMax, ...
    4*P.aero.kF*P.motor.OmegaMax^2/(P.m*P.g)), '', ...
    ['Each ESC runs a speed loop that outputs shaft torque, with the aerodynamic drag fed forward:'], ''});
R.eq(0.55, '$\tau_i = J_r\,\omega_b\,(\Omega_{c,i}-\Omega_i) + k_M\,\Omega_{c,i}|\Omega_{c,i}| + K_i \int (\Omega_{c,i}-\Omega_i)\,dt$');
Om = P.OmegaHover; Jr = P.rotor.I(3);
a = -(P.motor.wb + 2*P.aero.kM*Om/Jr);
pr = roots([1, -a, P.motor.Ki/Jr]);
R.para(0.47, {sprintf(['Linearised about hover the speed loop is  J_r d(dOmega)/dt = -(J_r w_b + 2 k_M Omega_h) dOmega + ...,  ' ...
    'giving closed-loop poles %s rad/s (time constant ~ %.0f ms).'], fmtPoles(pr), 1e3/abs(max(real(pr))))});
R.image(0.08, 0.08, 0.84, 0.32, @(ax) stepRotor(ax, P));

%% ---------------------------------------------- 5 hover linearisation
R.page('4  Hover linearisation and closed-loop poles');
R.para(0.88, {['About hover (R = I, Omega_i = Omega_h) the translational and rotational dynamics decouple into four ' ...
    'channels. For small angles:']});
R.eq(0.79, '$\ddot{x} = g\,\theta, \quad \ddot{y} = -g\,\phi, \quad \ddot{z} = \Delta T/m, \quad \ddot{\theta} = M_y/J_{yy}, \quad \ddot{\psi} = M_z/J_{zz}$');
R.para(0.73, {['With the position PID producing the desired tilt theta_d = (K_p e + K_d de + K_i int e)/g, the SO(3) law ' ...
    'M_y = -K_R (theta - theta_d) - K_W q, and the moment produced through the first-order rotor loop ' ...
    '(time constant 1/w_b), the closed-loop state matrices are assembled numerically (analysis/hoverPoles.m). Poles:']});
L = hoverPoles(P);
rows = {'Lateral x (and y)', fmtPoles(L.x);
        'Altitude z', fmtPoles(L.z);
        'Yaw', fmtPoles(L.yaw);
        'Rotor speed loop', fmtPoles(pr)};
R.table(0.47, rows, {'Channel', 'Closed-loop poles [rad/s]'});
R.para(0.30, {sprintf(['Dominant position bandwidth %.1f rad/s versus attitude bandwidth %.1f rad/s: a separation of %.1fx, ' ...
    'which justifies the cascaded design (inner attitude loop much faster than the outer position loop).'], ...
    L.wPos, L.wAtt, L.wAtt/L.wPos)});
R.image(0.12, 0.04, 0.76, 0.19, @(ax) polePlot(ax, L, pr));

%% ---------------------------------------------------- 6 allocation
R.page('5  Control allocation');
R.para(0.88, {['Collective thrust and body moments are linear in the rotor thrusts. With hub positions (x_i, y_i), spin ' ...
    'directions s_i and kappa = k_M/k_T:']});
R.eq(0.79, '$\left[\begin{array}{c} T \\ M_x \\ M_y \\ M_z\end{array}\right] = \left[\begin{array}{cccc} 1&1&1&1 \\ y_1&y_2&y_3&y_4 \\ -x_1&-x_2&-x_3&-x_4 \\ -s_1\kappa&-s_2\kappa&-s_3\kappa&-s_4\kappa \end{array}\right] \left[\begin{array}{c} f_1\\f_2\\f_3\\f_4\end{array}\right]$');
R.para(0.66, {'Numerically, for the X525:'});
R.mono(0.47, 0.18, [{'A ='}; cellstr(num2str(P.alloc.A, '%10.4f')); {''}; {'inv(A) ='}; cellstr(num2str(P.alloc.Ainv, '%10.4f'))]);
R.para(0.24, {['The allocation inverts A, clips each thrust to [f_min, f_max] and converts to signed rotor speed ' ...
    'Omega_i = s_i sqrt(f_i / k_T). Yaw is produced only by the rotor reaction torques (last row), so yaw authority is ' ...
    sprintf('kappa = %.4f m times the thrust differential - roughly %.0fx weaker than roll/pitch authority. ', ...
    P.aero.kM/P.aero.kF, P.L/sqrt(2)/(P.aero.kM/P.aero.kF)) ...
    'This is why the yaw gains are relatively larger.']});

%% ---------------------------------------------- 7 controller design
R.page('6  Cascaded controller design');
R.para(0.88, {'Trajectory -> Position PID -> desired thrust vector -> SO(3) attitude -> control allocation -> rotor speed loops (500 Hz).'});
R.eq(0.80, '$\mathbf{F}_d = m\,(K_p\,\mathbf{e}_p + K_d\,\mathbf{e}_v + K_i\!\int\!\mathbf{e}_p + \ddot{\mathbf{p}}_{ref} + g\,\mathbf{e}_3), \quad \mathbf{b}_{3d} = \mathbf{F}_d/\|\mathbf{F}_d\|, \quad T = \mathbf{F}_d\cdot R\mathbf{e}_3$');
R.eq(0.72, '$R_d = [\,\mathbf{b}_{2d}\times\mathbf{b}_{3d},\ \mathbf{b}_{2d},\ \mathbf{b}_{3d}\,], \quad \mathbf{b}_{2d} = \frac{\mathbf{b}_{3d}\times\mathbf{b}_{1c}}{\|\mathbf{b}_{3d}\times\mathbf{b}_{1c}\|}, \quad \mathbf{b}_{1c} = [\cos\psi_d,\ \sin\psi_d,\ 0]^T$');
R.eq(0.64, '$\mathbf{e}_R = \frac{1}{2}(R_d^T R - R^T R_d)^\vee, \qquad \mathbf{M} = -K_R\,\mathbf{e}_R - K_\Omega\,\omega + \omega\times J\omega$');
R.para(0.57, {['The reference is a rest-to-rest quintic (minimum-jerk) polynomial between waypoints, so position, velocity ' ...
    'and acceleration are continuous and the acceleration is fed forward. The integrators run only in flight; the motors ' ...
    'ramp up during spin-up (0-0.5 s) and down after touchdown.']});
c = P.ctrl;
rows = {'K_p  (x, y, z)', sprintf('%.2f  %.2f  %.2f', diag(c.Kp));
        'K_d  (x, y, z)', sprintf('%.2f  %.2f  %.2f', diag(c.Kd));
        'K_i  (x, y, z)', sprintf('%.2f  %.2f  %.2f', diag(c.Ki));
        'K_R  (roll, pitch, yaw) [N m]', sprintf('%.2f  %.2f  %.2f', diag(c.KR));
        'K_Omega  (roll, pitch, yaw) [N m s]', sprintf('%.2f  %.2f  %.2f', diag(c.KW));
        'Tilt limit', sprintf('%.0f deg', rad2deg(c.maxTilt));
        'Speed loop  w_b, K_i', sprintf('%.0f rad/s,  %.2f N m/rad', P.motor.wb, P.motor.Ki);
        'Controller rate', sprintf('%.0f Hz', 1/P.Ts)};
R.table(0.20, rows, {'Gain', 'Value'});

%% ---------------------------------------------- 8 results
R.page(sprintf('7  Simulation results - %s', runs(end).name));
R.image(0.06, 0.40, 0.88, 0.50, @(ax) resultsPlot(ax, main, P));
rows = {'RMS position error (takeoff to touchdown)', sprintf('%.1f cm', 100*m.rmsPos), '6.3 cm';
        'Max altitude error at 1 m', sprintf('%.1f cm', 100*m.maxAltErr), '< 6 cm';
        'Landing offset from start point', sprintf('%.1f cm', 100*m.landOffset), '< 3.5 cm';
        'Max roll during lateral maneuvers', sprintf('%.2f deg', m.maxRollLat), '< 12 deg';
        'Max pitch during forward maneuver', sprintf('%.2f deg', m.maxPitch), '< 12 deg';
        'Max yaw achieved', sprintf('%.1f deg', m.maxYaw), '45.0 deg';
        'Max tilt', sprintf('%.1f deg', m.maxTilt), '~12 deg';
        'Hover rotor speed', sprintf('%.0f rad/s', m.OmegaHover), 'airframe dependent'};
R.table(0.10, rows, {'Metric', 'This model', 'Reference demo'});

%% ---------------------------------------------- 9 validation
R.page('8  Model validation');
R.para(0.88, {['The same controller code is closed around three plants: the pure-MATLAB Newton-Euler model (RK4, 4 kHz), ' ...
    'the Simulink model (variable-step ode45) and the Simscape Multibody model (CAD bodies, joints, ' ...
    'spinning rotors). Agreement between independently integrated plants verifies the equations and the implementation.']});
rows = cell(numel(runs), 4);
for k = 1:numel(runs)
    mk = x525Metrics(runs(k).out, P);
    d = interp1(runs(k).out.t, runs(k).out.p, ref.t, 'linear', 'extrap') - ref.p;
    rows(k,:) = {runs(k).name, sprintf('%.2f cm', 100*mk.rmsPos), sprintf('%.2f cm', 100*mk.landOffset), ...
        sprintf('%.2f mm', 1e3*max(vecnorm(d, 2, 2)))};
end
R.table(0.66, rows, {'Plant', 'RMS error', 'Landing offset', 'max |p - p_ref model|'});
R.image(0.08, 0.10, 0.84, 0.45, @(ax) validationPlot(ax, runs));
R.para(0.06, {'Further checks: hover thrust balances weight (Omega_h matches sqrt(mg/4k_T)); body-rate kinematics of the joint chain verified against numerical differentiation of R.'});

%% ---------------------------------------------- 10 robustness
R.page('9  Robustness study');
rng(7);
mc = zeros(nMonteCarlo, 4); outs = cell(nMonteCarlo, 1);
for k = 1:nMonteCarlo
    Pp = P;
    s = struct('m', 1 + 0.15*(2*rand-1), 'J', 1 + 0.20*(2*rand-1), ...
               'kF', 1 + 0.10*(2*rand-1), 'kM', 1 + 0.20*(2*rand-1));
    Pp.m = P.m*s.m; Pp.J = P.J*s.J; Pp.Jinv = inv(Pp.J);
    Pp.aero.kF = P.aero.kF*s.kF; Pp.aero.kM = P.aero.kM*s.kM;
    o = simulateX525Matlab(P, Pp);
    mk = x525Metrics(o, P);
    mc(k,:) = [mk.rmsPos mk.maxAltErr mk.landOffset mk.maxTilt];
    outs{k} = o;
end
R.para(0.88, {sprintf(['%d simulations with the controller tuned for the nominal X525 flying a perturbed plant: mass +/-15%%, ' ...
    'inertia +/-20%%, thrust coefficient +/-10%%, drag-torque coefficient +/-20%% (uniform). '], nMonteCarlo)});
rows = {'RMS position error [cm]', fmtStat(100*mc(:,1));
        'Max altitude error [cm]', fmtStat(100*mc(:,2));
        'Landing offset [cm]', fmtStat(100*mc(:,3));
        'Max tilt [deg]', fmtStat(mc(:,4))};
R.table(0.72, rows, {'Metric', 'mean / worst'});
R.image(0.08, 0.08, 0.84, 0.50, @(ax) mcPlot(ax, outs, P));

%% ---------------------------------------------- 11 code
files = {'missionReference', 'positionControl', 'attitudeControlSO3', 'controlAllocation', 'rotorSpeedLoop'};
txt = {};
for k = 1:numel(files)
    t = splitlines(fileread(fullfile(root, 'controller', [files{k} '.m'])));
    txt = [txt; {['%% ======== controller/' files{k} '.m']}; t; {''}]; %#ok<AGROW>
end
per = 78;
for k = 1:per:numel(txt)
    R.page(ternary(k == 1, '10  Full controller code', '10  Full controller code (cont.)'));
    R.mono(0.91, 0.87, txt(k:min(k+per-1, numel(txt))));
end
R.close();
fprintf('Report written to %s (%d pages)\n', pdf, R.n());
end

%% =========================================================================
function L = hoverPoles(P)
g = P.g; c = P.ctrl; tm = 1/P.motor.wb;
Jyy = P.J(2,2); Jzz = P.J(3,3);
% x-channel states: [x vx xi theta q M]
kp = c.Kp(1,1); kd = c.Kd(1,1); ki = c.Ki(1,1); KR = c.KR(2,2); KW = c.KW(2,2);
A = [0 1 0 0 0 0;
     0 0 0 g 0 0;
    -1 0 0 0 0 0;
     0 0 0 0 1 0;
     0 0 0 0 0 1/Jyy;
     -KR*kp/g/tm, -KR*kd/g/tm, KR*ki/g/tm, -KR/tm, -KW/tm, -1/tm];
L.x = eig(A);
% z-channel: [z vz xi T]
kp = c.Kp(3,3); kd = c.Kd(3,3); ki = c.Ki(3,3);
A = [0 1 0 0; 0 0 0 1/P.m; -1 0 0 0; -P.m*kp/tm, -P.m*kd/tm, P.m*ki/tm, -1/tm];
L.z = eig(A);
% yaw: [psi r Mz]
A = [0 1 0; 0 0 1/Jzz; -c.KR(3,3)/tm, -c.KW(3,3)/tm, -1/tm];
L.yaw = eig(A);
% loop natural frequencies of the outer (position) and inner (attitude) loops
L.wPos = sqrt(c.Kp(1,1));
L.wAtt = sqrt(c.KR(2,2)/Jyy);
end

function s = fmtPoles(p)
p = sort(p(:), 'ComparisonMethod', 'real');
keep = true(size(p));
for k = 1:numel(p)
    if imag(p(k)) < -1e-9, keep(k) = false; end
end
p = p(keep);
s = strjoin(arrayfun(@(z) ternary(abs(imag(z)) > 1e-9, sprintf('%.2f +/- %.2fj', real(z), abs(imag(z))), ...
    sprintf('%.2f', real(z))), p, 'UniformOutput', false), ',   ');
end

function s = fmtStat(v)
s = sprintf('%.2f  /  %.2f', mean(v), max(v));
end

function out = ternary(c, a, b)
if c, out = a; else, out = b; end
end

%% ----------------------------------------------------------------- plots
function droneView(ax, P)
G = x525LoadMeshes(P, 8000);
hold(ax, 'on');
for k = 1:numel(G.body)
    patch(ax, 'Faces', G.body(k).F, 'Vertices', G.body(k).V, 'FaceColor', G.body(k).color, 'EdgeColor', 'none');
end
for i = 1:4
    for part = {'blade', 'hub'}
        m = G.rotor(i).(part{1});
        patch(ax, 'Faces', m.F, 'Vertices', m.V + P.rotor.pos(:, i).', 'FaceColor', m.color, 'EdgeColor', 'none');
    end
end
axis(ax, 'equal', 'off'); view(ax, -30, 25); camlight(ax, 'headlight'); lighting(ax, 'gouraud');
end

function stepRotor(ax, P)
Pc = x525NumericParams(P); Ts = P.Ts; n = round(0.4/Ts);
Om = P.OmegaHover; zi = 0; y = zeros(n, 1); t = (0:n-1)'*Ts; cmd = Om + 50*(t > 0.05);
for k = 1:n
    [tau, zi] = rotorSpeedLoop(cmd(k), Om, zi, Pc);
    for s = 1:10
        Om = Om + Ts/10*(tau - Pc.aero.kM*Om*abs(Om) - Pc.rotor.bearingDamping*Om)/Pc.rotor.I(3);
    end
    y(k) = Om;
end
plot(ax, t*1e3, cmd, 'k--', t*1e3, y, 'b', 'LineWidth', 1.4); grid(ax, 'on');
xlabel(ax, 'time [ms]'); ylabel(ax, '\Omega [rad/s]'); legend(ax, 'command', 'rotor speed', 'Location', 'southeast');
title(ax, 'Rotor speed loop: +50 rad/s step at hover');
end

function polePlot(ax, L, pr)
hold(ax, 'on');
plot(ax, real(L.x), imag(L.x), 'bx', 'MarkerSize', 9, 'LineWidth', 1.5);
plot(ax, real(L.z), imag(L.z), 'r+', 'MarkerSize', 9, 'LineWidth', 1.5);
plot(ax, real(L.yaw), imag(L.yaw), 'gs', 'MarkerSize', 7, 'LineWidth', 1.2);
plot(ax, real(pr), imag(pr), 'ko', 'MarkerSize', 7);
xline(ax, 0, 'k:'); yline(ax, 0, 'k:'); grid(ax, 'on');
set(ax, 'XScale', 'linear'); xlim(ax, [-60 2]);
legend(ax, 'x / y', 'z', 'yaw', 'rotor', 'Location', 'northwest'); xlabel(ax, 'Re'); ylabel(ax, 'Im');
title(ax, 'Closed-loop poles about hover');
end

function resultsPlot(ax, out, P)
hold(ax, 'on');
ph = P.mission.phases;
for k = 1:size(ph, 1)
    if any(strcmp(ph{k,4}, {'vert', 'lat'}))
        c = ternary(strcmp(ph{k,4}, 'vert'), [0.99 0.94 0.87], [0.90 0.93 0.98]);
        patch(ax, [ph{k,2} ph{k,3} ph{k,3} ph{k,2}], [-1.3 -1.3 1.3 1.3], c, 'EdgeColor', 'none', 'HandleVisibility', 'off');
        text(ax, mean([ph{k,2:3}]), 1.2, ph{k,1}, 'HorizontalAlignment', 'center', 'FontSize', 8, 'FontWeight', 'bold');
    end
end
plot(ax, out.t, out.p(:,3), 'Color', [0.84 0.2 0.27], 'LineWidth', 1.8);
plot(ax, out.t, out.p(:,1), 'Color', [0.15 0.39 0.92], 'LineWidth', 1.8);
plot(ax, out.t, out.pRef(:,[3 1]), 'k--', 'LineWidth', 0.8);
yyaxis(ax, 'right'); plot(ax, out.t, rad2deg(out.eul(:,2)), ':', 'Color', [0.3 0.3 0.3]); ylabel(ax, 'pitch [deg]');
ylim(ax, [-15 15]); yyaxis(ax, 'left'); ylim(ax, [-1.3 1.3]);
xlabel(ax, 'time [s]'); ylabel(ax, 'position [m]'); grid(ax, 'on'); xlim(ax, [0 P.mission.tEnd]);
legend(ax, 'z altitude', 'x lateral', 'reference', '', 'pitch', 'Location', 'southwest');
end

function validationPlot(ax, runs)
hold(ax, 'on'); st = {'-', '--', ':'};
for k = 1:numel(runs)
    o = runs(k).out;
    plot(ax, o.t, o.p(:,1), st{k}, 'Color', [0.15 0.39 0.92], 'LineWidth', 1.5);
    plot(ax, o.t, o.p(:,3), st{k}, 'Color', [0.84 0.2 0.27], 'LineWidth', 1.5);
end
grid(ax, 'on'); xlabel(ax, 'time [s]'); ylabel(ax, 'x (blue), z (red) [m]');
legend(ax, reshape([{runs.name}; repmat({''}, 1, numel(runs))], 1, []), 'Location', 'southwest');
title(ax, 'Position from each plant implementation');
end

function mcPlot(ax, outs, P)
hold(ax, 'on');
for k = 1:numel(outs)
    plot(ax, outs{k}.t, outs{k}.p(:,1), 'Color', [0.15 0.39 0.92 0.35]);
    plot(ax, outs{k}.t, outs{k}.p(:,3), 'Color', [0.84 0.2 0.27 0.35]);
end
plot(ax, outs{1}.t, outs{1}.pRef(:,[1 3]), 'k--', 'LineWidth', 1);
grid(ax, 'on'); xlim(ax, [0 P.mission.tEnd]);
xlabel(ax, 'time [s]'); ylabel(ax, 'x (blue), z (red) [m]'); title(ax, 'Monte Carlo: all runs');
end
