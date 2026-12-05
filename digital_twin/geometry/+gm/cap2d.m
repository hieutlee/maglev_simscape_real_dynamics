function m = cap2d(poly, up)
%GM.CAP2D  Triangulate a planar polygon at z=0 with normal +z (up) or -z.
%   poly may be a polyshape (holes allowed) or an N x 2 array.
if ~isa(poly,'polyshape')
    poly = polyshape(poly(:,1),poly(:,2),'Simplify',false);
end
T = triangulation(poly);
P = T.Points; F = T.ConnectivityList;
e1 = P(F(:,2),:)-P(F(:,1),:); e2 = P(F(:,3),:)-P(F(:,1),:);
s = e1(:,1).*e2(:,2) - e1(:,2).*e2(:,1);
F(s<0,:) = F(s<0,[1 3 2]);
if ~up, F = F(:,[1 3 2]); end
m.V = [P zeros(size(P,1),1)]; m.F = F;
end
