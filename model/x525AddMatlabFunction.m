function blk = x525AddMatlabFunction(blk, code, pos, paramNames)
%X525ADDMATLABFUNCTION  Add a MATLAB Function block with the given code.
%   paramNames: names of function arguments that are taken from the
%   workspace (Scope = Parameter) instead of becoming input ports.
if nargin < 4, paramNames = {}; end
add_block('simulink/User-Defined Functions/MATLAB Function', blk, 'Position', pos);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', blk);
ch.Script = code;
for k = 1:numel(paramNames)
    d = ch.find('-isa', 'Stateflow.Data', 'Name', paramNames{k});
    d.Scope = 'Parameter';
end
end
