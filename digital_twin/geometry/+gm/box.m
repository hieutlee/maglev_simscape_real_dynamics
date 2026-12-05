function m = box(lo, hi)
%GM.BOX  Axis-aligned box from corner lo to corner hi (1x3 each).
ps = polyshape([lo(1) hi(1) hi(1) lo(1)], [lo(2) lo(2) hi(2) hi(2)]);
m = gm.extrude(ps, lo(3), hi(3));
end
