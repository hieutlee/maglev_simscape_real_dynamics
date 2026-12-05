function m = extrude(ps, z0, z1)
%GM.EXTRUDE  Prism from a polyshape (holes allowed) between z0 and z1.
if ~isa(ps,'polyshape'), ps = polyshape(ps(:,1),ps(:,2)); end
top = gm.cap2d(ps,true);  top.V(:,3) = z1;
bot = gm.cap2d(ps,false); bot.V(:,3) = z0;
m = gm.merge(top, bot);
for b = 1:numboundaries(ps)
    [x,y] = boundary(ps,b);
    if numel(x) > 1 && x(1)==x(end) && y(1)==y(end), x(end)=[]; y(end)=[]; end
    m = gm.merge(m, gm.wall([x y], z0, z1, ishole(ps,b)));
end
m = gm.clean(m);
end
