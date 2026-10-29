function G = x525LoadMeshes(P, maxTri)
%X525LOADMESHES  Load the X525 STL meshes for MATLAB rendering.
%   G.body(k)  : airframe parts (faces, vertices, color) in body frame
%   G.rotor(i) : propeller blade + hub of rotor i in its hub frame
%   maxTri limits the triangles per part (default 15000) for fast drawing.
if nargin < 2, maxTri = 15000; end
d = P.geom.dir;
c = P.colors;
parts = {'x525_arms', c.arms;  'x525_plates', c.plates;
         'x525_legs', c.legs;  'x525_hardware', c.hardware};
for k = 1:size(parts, 1)
    G.body(k) = loadOne(fullfile(d, [parts{k,1} '.stl']), parts{k,2}, maxTri); %#ok<AGROW>
end
for i = 1:4
    nm = P.rotor.names{i};
    G.rotor(i).blade = loadOne(fullfile(d, ['rotor_' nm '_blade.stl']), c.blades, maxTri);
    G.rotor(i).hub   = loadOne(fullfile(d, ['rotor_' nm '_hub.stl']),   c.hubs, maxTri);
end
end

function m = loadOne(file, color, maxTri)
TR = stlread(file);
F = TR.ConnectivityList; V = TR.Points;
if size(F, 1) > maxTri
    [F, V] = reducepatch(F, V, maxTri/size(F, 1));
end
m.F = F; m.V = V; m.color = color;
end
