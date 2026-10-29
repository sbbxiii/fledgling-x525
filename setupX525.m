function setupX525()
%SETUPX525  Put the project folders on the MATLAB path.
root = fileparts(mfilename('fullpath'));
addpath(root, fullfile(root,'params'), fullfile(root,'controller'), ...
        fullfile(root,'plant'), fullfile(root,'model'), fullfile(root,'run'), ...
        fullfile(root,'analysis'), fullfile(root,'geometry'), fullfile(root,'tools'));
end
