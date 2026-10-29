function videoFromResults(engine, S, file)
%VIDEOFROMRESULTS  Re-render the dashboard video from a saved run (no re-simulation).
%
%   videoFromResults('simscape')                    % default look
%   S = x525VideoStyle(); S.panels.equations = false;
%   videoFromResults('simscape', S, 'no_equations.mp4')
%
%   engine: 'simscape' | 'simulink' | 'matlab' (reads results/mission_<engine>.mat)
if nargin < 2, S = []; end
root = fileparts(fileparts(mfilename('fullpath')));
data = fullfile(root, 'results', ['mission_' engine '.mat']);
assert(isfile(data), 'No saved run %s - run runX525Mission(''engine'',''%s'') first.', data, engine);
s = load(data, 'out');
if nargin < 3
    file = fullfile(root, 'results', ['X525_mission_' engine '.mp4']);
elseif ~contains(file, filesep) && ~contains(file, '/')
    file = fullfile(root, 'results', file);
end
makeX525Video(s.out, x525Params(), file, S);
end
