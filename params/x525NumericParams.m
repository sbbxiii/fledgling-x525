function Pc = x525NumericParams(P)
%X525NUMERICPARAMS  Strip non-numeric fields so the struct can be used as a
%   parameter of MATLAB Function blocks (code-generation subset).
Pc = P;
Pc.rotor   = rmfield(Pc.rotor, 'names');
Pc.mission = rmfield(Pc.mission, 'phases');
Pc = rmfield(Pc, 'geom');
end
