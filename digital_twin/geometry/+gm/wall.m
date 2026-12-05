function m = wall(p, z0, z1, isHole)
%GM.WALL  Vertical wall along the closed loop p (N x 2) with normals pointing
%   away from the material (outwards for a solid loop, into the void of a hole).
a = sum(p(:,1).*circshift(p(:,2),-1) - circshift(p(:,1),-1).*p(:,2));
ccw = a > 0;
if xor(ccw, ~isHole), p = flipud(p); end   % solid -> CCW, hole -> CW
N = size(p,1);
V = [p z0*ones(N,1); p z1*ones(N,1)];
i = (1:N)'; j = mod(i,N)+1;
F = [i j j+N; i j+N i+N];
m.V = V; m.F = F;
end
