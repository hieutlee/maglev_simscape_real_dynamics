function m = revolve(rz, n, a0, a1)
%GM.REVOLVE  Surface of revolution about +Z of a closed (r,z) profile.
%   rz : K x 2 closed polygon (first point not repeated), r >= 0.
%   n  : segments for a full turn.  a0,a1 : angle range [rad] (default full).
if nargin < 3, a0 = 0; a1 = 2*pi; end
full = abs((a1-a0) - 2*pi) < 1e-9;
rz = orient_ccw(rz);
K = size(rz,1);
ns = max(3, ceil(n*abs(a1-a0)/(2*pi)));
if full, th = a0 + (0:ns-1)*(a1-a0)/ns; nt = ns; else, th = linspace(a0,a1,ns+1); nt = ns+1; end
V = zeros(K*nt,3);
for j = 1:nt
    V((j-1)*K+(1:K),:) = [rz(:,1)*cos(th(j)), rz(:,1)*sin(th(j)), rz(:,2)];
end
F = zeros(2*K*ns,3); c = 0;
for j = 1:ns
    j2 = j+1; if full && j2 > nt, j2 = 1; end
    for k = 1:K
        k2 = mod(k,K)+1;
        A = (j-1)*K+k; B = (j-1)*K+k2; C = (j2-1)*K+k2; D = (j2-1)*K+k;
        c = c+1; F(c,:) = [A C B];
        c = c+1; F(c,:) = [A D C];
    end
end
m.V = V; m.F = F(1:c,:);
if ~full   % close the two flat ends
    cap = gm.cap2d(rz, true);   % in (r,z) plane, normal +n
    m = gm.merge(m, place(cap, a0, false), place(cap, a1, true));
end
m = gm.clean(m);
end

function c = place(cap, a, flip)
V = [cap.V(:,1)*cos(a), cap.V(:,1)*sin(a), cap.V(:,2)];
F = cap.F;
if flip, F = F(:,[1 3 2]); end
c.V = V; c.F = F;
end

function p = orient_ccw(p)
a = sum(p(:,1).*circshift(p(:,2),-1) - circshift(p(:,1),-1).*p(:,2));
if a < 0, p = flipud(p); end
end
