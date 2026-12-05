function m = sweep(P, rad, nseg, caps)
%GM.SWEEP  Round tube of radius rad along the 3D polyline P (N x 3), using
%   parallel-transport frames (no artificial twist). Used for wires/cables.
if nargin < 3, nseg = 12; end
if nargin < 4, caps = true; end
N = size(P,1);
T = zeros(N,3);
T(1,:) = P(2,:)-P(1,:); T(N,:) = P(N,:)-P(N-1,:);
T(2:N-1,:) = P(3:N,:)-P(1:N-2,:);
T = T./vecnorm(T,2,2);
a = [0 0 1]; if abs(dot(a,T(1,:))) > 0.9, a = [1 0 0]; end
Nv = cross(T(1,:), a); Nv = Nv/norm(Nv);
V = zeros(N*nseg,3); th = (0:nseg-1)'*2*pi/nseg;
for i = 1:N
    if i > 1
        b = cross(T(i-1,:), T(i,:));
        if norm(b) > 1e-12
            b = b/norm(b); ang = acos(max(-1,min(1,dot(T(i-1,:),T(i,:)))));
            Nv = Nv*cos(ang) + cross(b,Nv)*sin(ang) + b*dot(b,Nv)*(1-cos(ang));
        end
        Nv = Nv - dot(Nv,T(i,:))*T(i,:); Nv = Nv/norm(Nv);
    end
    Bv = cross(T(i,:), Nv);
    V((i-1)*nseg+(1:nseg),:) = P(i,:) + rad*(cos(th)*Nv + sin(th)*Bv);
end
[K, I] = ndgrid(1:nseg, 1:N-1);
K2 = mod(K, nseg) + 1;
A = (I-1)*nseg+K; B = (I-1)*nseg+K2; C = I*nseg+K2; D = I*nseg+K;
F = [A(:) B(:) C(:); A(:) C(:) D(:)];
m.V = V; m.F = F;
if caps
    c1 = size(V,1)+1; c2 = c1+1;
    m.V = [m.V; P(1,:); P(N,:)];
    r1 = 1:nseg; rN = (N-1)*nseg + (1:nseg);
    m.F = [m.F; [c1*ones(nseg,1) circshift(r1,-1)' r1']; [c2*ones(nseg,1) rN' circshift(rN,-1)']];
end
m = gm.clean(m);
end
