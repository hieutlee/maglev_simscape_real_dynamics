function m = radial(rfun, z0, z1, nth, nz, capBottom, capTop)
%GM.RADIAL  Closed surface r = rfun(theta, z) about +Z. Used for threads,
%   knurling, 3D-print layer lines and the wire texture of the winding.
if nargin < 6, capBottom = true; end
if nargin < 7, capTop = true; end
th = (0:nth-1)*2*pi/nth;
z  = linspace(z0, z1, nz);
[TH, Z] = meshgrid(th, z);          % nz x nth
R = rfun(TH, Z);
V = [R(:).*cos(TH(:)), R(:).*sin(TH(:)), Z(:)];
idx = reshape(1:numel(Z), nz, nth);
[I, J] = ndgrid(1:nz-1, 1:nth);
J2 = mod(J, nth) + 1;
A = idx(sub2ind([nz nth], I, J));   B = idx(sub2ind([nz nth], I+1, J));
C = idx(sub2ind([nz nth], I+1, J2)); D = idx(sub2ind([nz nth], I, J2));
F = [A(:) D(:) C(:); A(:) C(:) B(:)];
m.V = V; m.F = F;
if capBottom
    cb = size(m.V,1)+1; m.V(end+1,:) = [0 0 z0];
    r = idx(1,:); m.F = [m.F; [cb*ones(nth,1) circshift(r,-1)' r']];
end
if capTop
    ct = size(m.V,1)+1; m.V(end+1,:) = [0 0 z1];
    r = idx(end,:); m.F = [m.F; [ct*ones(nth,1) r' circshift(r,-1)']];
end
m = gm.clean(m);
end
