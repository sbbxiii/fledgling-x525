function x525ModelLoaded(mdl)
%X525MODELLOADED  Make a model work wherever the project folder is.
%   Called from each model's PostLoadFcn. Puts the project on the path,
%   loads the parameters and re-points every File Solid to the geometry
%   folder of THIS copy of the project, so the folder (or zip) can be moved
%   or copied to another computer without breaking the CAD references.
root = fileparts(fileparts(get_param(mdl, 'FileName')));
addpath(root);
setupX525;
evalin('base', 'loadX525Params');
geomDir = fullfile(root, 'geometry');
solids = find_system(mdl, 'LookUnderMasks', 'all', 'FollowLinks', 'on', ...
    'ReferenceBlock', 'sm_lib/Body Elements/File Solid');
changed = false;
for k = 1:numel(solids)
    old = get_param(solids{k}, 'ExtGeomFileName');
    [~, name, ext] = fileparts(old);
    new = fullfile(geomDir, [name ext]);
    if ~strcmp(old, new)
        set_param(solids{k}, 'ExtGeomFileName', new);
        changed = true;
    end
end
if changed
    set_param(mdl, 'Dirty', 'off');      % relinking is not a user edit
end
end
