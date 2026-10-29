function out = x525CollectLogs(so, source)
%X525COLLECTLOGS  Turn the log_* To Workspace data of a model run into the
%   struct used by x525Metrics / plotX525Results / makeX525Video.
get = @(n) so.get(['log_' n]);
s = get('p');
out.t = s.time(:);
f = {'p','pRef','eul','Omega','OmegaCmd','tau','theta','v'};
for k = 1:numel(f)
    try
        s = get(f{k});
    catch
        continue                                  % optional signal not logged
    end
    vals = squeeze(s.signals.values);
    if size(vals, 1) ~= numel(s.time), vals = vals.'; end
    out.(f{k}) = interp1(s.time, vals, out.t, 'previous', 'extrap');
end
if ~isfield(out, 'theta')
    % rotor angles for the animation: integrate the logged speeds
    out.theta = cumtrapz(out.t, out.Omega);
end
if ~isfield(out, 'yawRef')
    P = x525Params();
    Pc = x525NumericParams(P);
    out.yawRef = zeros(numel(out.t), 1);
    for k = 1:numel(out.t)
        [~, ~, ~, yRef] = missionReference(out.t(k), Pc);
        out.yawRef(k) = yRef;
    end
end
out.source = source;
end
