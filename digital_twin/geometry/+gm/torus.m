function m = torus(R, r, n, nr)
%GM.TORUS  Torus about +Z, centreline radius R, tube radius r.
if nargin < 3, n = 48; end
if nargin < 4, nr = 16; end
a = (0:nr-1)'*2*pi/nr;
m = gm.revolve([R + r*cos(a), r*sin(a)], n);
end
