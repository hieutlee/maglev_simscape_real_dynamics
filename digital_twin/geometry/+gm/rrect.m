function p = rrect(cx, cy, L, W, r, n)
%GM.RRECT  Rounded rectangle polygon (CCW, N x 2) centred at (cx,cy).
if nargin < 6, n = 8; end
r = max(min(r, min(L,W)/2 - 1e-6), 1e-6);
cs = [ L/2-r  W/2-r; -L/2+r  W/2-r; -L/2+r -W/2+r; L/2-r -W/2+r];
st = [0 90 180 270];
p = zeros(4*(n+1),2);
for k = 1:4
    a = deg2rad(st(k) + linspace(0,90,n+1))';
    p((k-1)*(n+1)+(1:n+1),:) = cs(k,:) + r*[cos(a) sin(a)];
end
p = p + [cx cy];
end
