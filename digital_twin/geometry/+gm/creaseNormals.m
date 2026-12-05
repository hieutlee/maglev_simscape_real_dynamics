function [V2, F2, N2] = creaseNormals(V, F, creaseDeg)
%GM.CREASENORMALS  Per-corner vertex normals with a crease angle.
%   Curved surfaces (cylinders, the ball cup, cables, the winding) get smooth
%   normals for realistic shading; edges sharper than creaseDeg (default 35)
%   stay sharp. Returns an unwelded mesh (3 vertices per face) so every
%   corner can carry its own normal, which is what game-engine renderers expect.
if nargin < 3, creaseDeg = 35; end
[V, ~, ic] = unique(round(V*1e6)/1e6, 'rows', 'stable');
F = ic(F);
if size(F,2) ~= 3, F = reshape(F, [], 3); end
nF = size(F,1);
Nf = cross(V(F(:,2),:) - V(F(:,1),:), V(F(:,3),:) - V(F(:,1),:), 2);   % area weighted
nf = Nf./max(vecnorm(Nf,2,2), eps);
% corners sorted by vertex -> groups of incident faces
cv = F(:);                      % corner vertex (column-major: corner c -> face mod nF)
cf = repmat((1:nF)', 3, 1);     % corner face
[vs, o] = sort(cv); cfs = cf(o);
grpStart = [1; find(diff(vs)) + 1];
grpLen = diff([grpStart; numel(vs)+1]);
g = repelem((1:numel(grpStart))', grpLen);         % group of each sorted corner
d = grpLen(g);                                       % partners per sorted corner
I = repelem((1:numel(vs))', d);
offs = (1:numel(I))' - repelem(cumsum([0; d(1:end-1)]), d) - 1;
J = grpStart(g(I)) + offs;
keep = sum(nf(cfs(I),:).*nf(cfs(J),:), 2) >= cosd(creaseDeg);
acc = [accumarray(I(keep), Nf(cfs(J(keep)),1), [numel(vs) 1]), ...
       accumarray(I(keep), Nf(cfs(J(keep)),2), [numel(vs) 1]), ...
       accumarray(I(keep), Nf(cfs(J(keep)),3), [numel(vs) 1])];
Nc = zeros(numel(cv), 3); Nc(o,:) = acc;            % back to corner order
Nc = Nc./max(vecnorm(Nc,2,2), eps);
V2 = V(cv,:);
F2 = reshape(1:3*nF, nF, 3);
N2 = Nc;
end
