function x525SimscapeDiagnostics(blk)
%X525SIMSCAPEDIAGNOSTICS  Dump the dialog parameters of the Simscape blocks
%   used by buildX525Simscape to model/sm_param_dump.txt.
%
%   x525SimscapeDiagnostics()     dumps fresh copies of every library block used
%   x525SimscapeDiagnostics(blk)  dumps one block (called on builder errors)
%   Send the text file along with the error message if the build fails in
%   your MATLAB release - it shows the exact parameter names it expects.
root = fileparts(fileparts(mfilename('fullpath')));
file = fullfile(root, 'model', 'sm_param_dump.txt');
fid  = fopen(file, 'a');
c = onCleanup(@() fclose(fid));
fprintf(fid, '==== %s  MATLAB %s\n', datetime('now'), version);
if nargin == 0
    load_system('sm_lib'); load_system('nesl_utility');
    tmp = 'x525_diag_tmp';
    if bdIsLoaded(tmp), close_system(tmp, 0); end
    new_system(tmp);
    libs = {'sm_lib/Joints/Revolute Joint', 'sm_lib/Joints/Prismatic Joint', ...
            'sm_lib/Frames and Transforms/Rigid Transform', ...
            'sm_lib/Body Elements/File Solid', 'sm_lib/Body Elements/Brick Solid', ...
            'sm_lib/Forces and Torques/External Force and Torque', ...
            'sm_lib/Utilities/Mechanism Configuration', ...
            'nesl_utility/Simulink-PS Converter', 'nesl_utility/PS-Simulink Converter'};
    for k = 1:numel(libs)
        h = add_block(libs{k}, sprintf('%s/b%d', tmp, k));
        dumpOne(fid, h, libs{k});
    end
    close_system(tmp, 0);
else
    dumpOne(fid, get_param(blk, 'Handle'), get_param(blk, 'ReferenceBlock'));
end
fprintf('Parameter dump written to %s\n', file);
end

function dumpOne(fid, h, lib)
ph = get_param(h, 'PortHandles');
fprintf(fid, '\n--- %s   (LConn %d, RConn %d)\n', lib, numel(ph.LConn), numel(ph.RConn));
dp = get_param(h, 'DialogParameters');
n  = fieldnames(dp);
for k = 1:numel(n)
    d = dp.(n{k});
    v = get_param(h, n{k});
    if ~ischar(v), v = '<non-char>'; end
    e = '';
    if isfield(d, 'Enum') && ~isempty(d.Enum), e = ['  {' strjoin(d.Enum, ' | ') '}']; end
    fprintf(fid, '%-45s %-10s %-35s = %s%s\n', n{k}, d.Type, d.Prompt, v, e);
end
end
