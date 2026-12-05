function m = hexnut(af, h, dHole, nPerSide)
%GM.HEXNUT  Hex nut / bolt head with 30-degree style corner chamfers.
%   af: across flats, h: height, dHole: bore (0 = solid head). Base at z=0.
if nargin < 4, nPerSide = 8; end
ac = af/cosd(30);
t = zeros(6*nPerSide,2); c = 0;
for k = 0:5
    P0 = ac/2*[cosd(60*k) sind(60*k)]; P1 = ac/2*[cosd(60*k+60) sind(60*k+60)];
    for s = (0:nPerSide-1)/nPerSide
        c = c+1; t(c,:) = P0 + s*(P1-P0);
    end
end
rc = af/2*1.03;
ch = t; rr = vecnorm(t,2,2); k = rr > rc; ch(k,:) = t(k,:)./rr(k)*rc;
dh = 0.10*h;
side = gm.loft({ch, t, t, ch}, [0 dh h-dh h], false, false);
if dHole > 0
    in = gm.circ(0,0,dHole/2,40);
    ps = polyshape({ch(:,1), in(:,1)}, {ch(:,2), in(:,2)});
    top = gm.cap2d(ps, true);  top.V(:,3) = h;
    bot = gm.cap2d(ps, false);
    bore = gm.wall(in, 0, h, true);
    m = gm.merge(side, top, bot, bore);
else
    top = gm.cap2d(ch, true); top.V(:,3) = h;
    bot = gm.cap2d(ch, false);
    m = gm.merge(side, top, bot);
end
m = gm.clean(m);
end
