function m = cyl(r, z0, z1, n, ri)
%GM.CYL  Cylinder along +Z from z0 to z1 (tube if inner radius ri > 0).
if nargin < 4, n = 48; end
if nargin < 5 || ri <= 0
    m = gm.revolve([0 z0; r z0; r z1; 0 z1], n);
else
    m = gm.revolve([ri z0; r z0; r z1; ri z1], n);
end
end
