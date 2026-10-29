%LOADX525PARAMS  Load parameters into the base workspace.
%   Called automatically by every model's InitFcn, so edits to x525Params.m
%   take effect on the next run without rebuilding anything.
%     P  - full parameter struct (used by scripts and the dashboard)
%     Pc - numeric-only copy passed to the MATLAB Function blocks
%     Ts - flight-controller sample time
P  = x525Params();
Pc = x525NumericParams(P);
Ts = P.Ts;
% Initial plant state (Simulink validation model): resting on the skids
x0 = [0; 0; P.h0 - P.m*P.g/(4*P.contact.k); zeros(3,1); 1; 0; 0; 0; zeros(11,1)];
