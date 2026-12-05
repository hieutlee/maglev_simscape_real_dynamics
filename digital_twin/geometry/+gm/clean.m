function m = clean(m)
%GM.CLEAN  Remove degenerate triangles.
if isempty(m.F), return; end
V = m.V; F = m.F;
bad = F(:,1)==F(:,2) | F(:,2)==F(:,3) | F(:,1)==F(:,3);
a = cross(V(F(:,2),:)-V(F(:,1),:), V(F(:,3),:)-V(F(:,1),:), 2);
bad = bad | sum(a.^2,2) < 1e-16;
m.F = F(~bad,:);
end
