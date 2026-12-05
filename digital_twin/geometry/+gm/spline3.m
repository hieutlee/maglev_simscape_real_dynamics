function Q = spline3(W, ds)
%GM.SPLINE3  Catmull-Rom curve through waypoints W (N x 3), sampled every ~ds.
W = [2*W(1,:)-W(2,:); W; 2*W(end,:)-W(end-1,:)];
Q = zeros(0,3);
for i = 2:size(W,1)-2
    p0=W(i-1,:); p1=W(i,:); p2=W(i+1,:); p3=W(i+2,:);
    n = max(2, ceil(norm(p2-p1)/ds));
    t = (0:n-1)'/n;
    q = 0.5*((2*p1) + (-p0+p2).*t + (2*p0-5*p1+4*p2-p3).*t.^2 + (-p0+3*p1-3*p2+p3).*t.^3);
    Q = [Q; q]; %#ok<AGROW>
end
Q = [Q; W(end-1,:)];
end
