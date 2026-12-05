function writestl(m, file)
%GM.WRITESTL  Write a binary STL (geometry in millimetres).
m = gm.clean(m);
[V, ~, ic] = unique(round(m.V*1e5)/1e5, 'rows', 'stable');   % weld vertices
F = ic(m.F);
if size(F,2) ~= 3, F = reshape(F,[],3); end
TR = triangulation(double(F), double(V));
stlwrite(TR, file, 'binary');
end
