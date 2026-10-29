function x525AddLogging(mdl, src, x0, y0)
%X525ADDLOGGING  To Workspace blocks for every signal the dashboard needs.
%   src: struct mapping log name -> 'Block/port' source.
names = fieldnames(src);
for k = 1:numel(names)
    n = names{k};
    blk = [mdl '/log_' n];
    add_block('simulink/Sinks/To Workspace', blk, 'VariableName', ['log_' n], ...
        'SaveFormat', 'Structure With Time', 'SampleTime', '0.01', ...
        'Position', [x0 y0+45*(k-1) x0+90 y0+45*(k-1)+25]);
    add_line(mdl, src.(n), ['log_' n '/1'], 'autorouting', 'smart');
end
end
