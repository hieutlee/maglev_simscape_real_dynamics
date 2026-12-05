function m = loft(loops, zs, capB, capT)
%GM.LOFT  Side surface through closed CCW loops (cell of N x 2, equal N) at
%   heights zs, with optional flat caps. Used for chamfered plates and nuts.
if nargin < 3, capB = true; end
if nargin < 4, capT = true; end
L = numel(loops); N = size(loops{1},1);
V = zeros(L*N,3);
for k = 1:L, V((k-1)*N+(1:N),:) = [loops{k} zs(k)*ones(N,1)]; end
[I, K] = ndgrid(1:N, 1:L-1);
I2 = mod(I, N) + 1;
A = (K-1)*N+I; B = (K-1)*N+I2; C = K*N+I2; D = K*N+I;
F = [A(:) B(:) C(:); A(:) C(:) D(:)];
m.V = V; m.F = F;
if capB, cb = gm.cap2d(loops{1}, false); cb.V(:,3) = zs(1); m = gm.merge(m, cb); end
if capT, ct = gm.cap2d(loops{end}, true); ct.V(:,3) = zs(end); m = gm.merge(m, ct); end
m = gm.clean(m);
end
