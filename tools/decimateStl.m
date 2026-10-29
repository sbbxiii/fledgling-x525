function decimateStl(file, maxTriangles)
%DECIMATESTL  Reduce an STL mesh in place to at most maxTriangles faces.
%   Used after tools/step_to_stl.py on x525_hardware.stl (motor windings and
%   fastener threads are far denser than Mechanics Explorer needs).
TR = stlread(file);
n  = size(TR.ConnectivityList, 1);
if n <= maxTriangles, return, end
[F, V] = reducepatch(TR.ConnectivityList, TR.Points, maxTriangles/n);
stlwrite(triangulation(F, V), file, 'binary');
fprintf('%s: %d -> %d triangles\n', file, n, size(F, 1));
end
