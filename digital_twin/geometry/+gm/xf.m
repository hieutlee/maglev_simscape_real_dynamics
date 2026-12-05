function m = xf(m, R, t)
%GM.XF  Transform a mesh: v' = R*v + t.
if isempty(R), R = eye(3); end
if nargin < 3 || isempty(t), t = [0 0 0]; end
m.V = m.V*R.' + t(:).';
if det(R) < 0, m.F = m.F(:,[1 3 2]); end
end
