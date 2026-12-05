function m = merge(varargin)
%GM.MERGE  Concatenate meshes (structs with fields V and F).
args = varargin;
if nargin == 1 && iscell(args{1}), args = args{1}; end
nV = 0; nF = 0;
for k = 1:numel(args)
    if ~isempty(args{k}) && isfield(args{k},'V'), nV = nV + size(args{k}.V,1); nF = nF + size(args{k}.F,1); end
end
V = zeros(nV,3); F = zeros(nF,3); iv = 0; jf = 0;
for k = 1:numel(args)
    a = args{k};
    if isempty(a) || ~isfield(a,'V') || isempty(a.V), continue; end
    nv = size(a.V,1); nf = size(a.F,1);
    V(iv+(1:nv),:) = a.V; F(jf+(1:nf),:) = a.F + iv;
    iv = iv + nv; jf = jf + nf;
end
m.V = V; m.F = F;
end
