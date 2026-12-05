function p = circ(cx, cy, r, n)
%GM.CIRC  Circle polygon (CCW).
if nargin < 4, n = 32; end
a = (0:n-1)'*2*pi/n;
p = [cx + r*cos(a), cy + r*sin(a)];
end
