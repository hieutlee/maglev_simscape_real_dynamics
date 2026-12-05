function [F, T, info] = ball_contact_forces(p, v, w, cup, CP)
%BALL_CONTACT_FORCES  Contact, friction and aerodynamic wrench on the ball.
%   p, v, w : ball centre position, velocity and angular velocity (world, SI)
%   cup     : [z; vz] of the start-support cup frame (world)
%   CP      : parameter struct (see maglev_init)
%   F, T    : force and torque on the ball about its centre (world frame)
%   info    : [pole, tube, cup, pad] normal forces (N), for logging
%
%   Every contact uses a Hunt-Crossley normal law  Fn = k*d^1.5*(1 + chi*d')
%   (Hertzian stiffness from the material pair) with regularised Coulomb
%   friction at the contact point and rolling resistance. Geometries:
%     pole   : flat pole face of the core plus its circular edge (steel)
%     tube   : inner wall of the polycarbonate tube (cylinder)
%     cup    : silicone O-ring seat on the start-support cup (torus, 24 patches)
%     pad    : silicone catch pad on the pedestal floor (plane)
%#codegen
F = zeros(3,1); T = zeros(3,1); info = zeros(4,1);
Rb = CP.Rb;
dx = p(1) - CP.ax(1); dy = p(2) - CP.ax(2);
rr = sqrt(dx*dx + dy*dy);
if rr > 1e-9, er = [dx; dy; 0]/rr; else, er = [1; 0; 0]; end

% ---------------- pole face / core edge
if rr <= CP.Rcore
    d = (p(3) + Rb) - CP.zPole;
    n = [0; 0; -1];
else
    q = [CP.ax(1) + CP.Rcore*er(1); CP.ax(2) + CP.Rcore*er(2); CP.zPole];
    dv = p - q; dist = norm(dv);
    d = Rb - dist; n = dv/max(dist,1e-12);
end
[Fc, Tc, fn] = one(d, n, zeros(3,1), CP.kPole, CP.chiPole, CP.muPole, v, w, CP);
F = F + Fc; T = T + Tc; info(1) = fn;

% ---------------- tube wall
d = rr + Rb - CP.Rtube;
[Fc, Tc, fn] = one(d, -er, zeros(3,1), CP.kTube, CP.chiTube, CP.muTube, v, w, CP);
F = F + Fc; T = T + Tc; info(2) = fn;

% ---------------- silicone O-ring on the support cup (torus)
% The ring is discretised into NR contact patches around its centreline so a
% centred ball is supported on the whole circle (no single-point chatter).
NR = 24; fn = 0;
for kk = 1:NR
    th = 2*pi*(kk-1)/NR;
    c0 = [CP.ax(1) + CP.ringR*cos(th); CP.ax(2) + CP.ringR*sin(th); cup(1) + CP.cupZoff];
    dv = p - c0; dist = norm(dv);
    d = (Rb + CP.ringr) - dist;
    if d > 0
        n = dv/max(dist,1e-12);
        [Fc, Tc, f1] = one(d, n, [0; 0; cup(2)], CP.kRing, CP.chiSil, CP.muSil, v, w, CP);
        F = F + Fc; T = T + Tc; fn = fn + f1;
    end
end
info(3) = fn;

% ---------------- catch pad on the pedestal floor
d = CP.zPad - (p(3) - Rb);
[Fc, Tc, fn] = one(d, [0; 0; 1], zeros(3,1), CP.kSil, CP.chiSil, CP.muSil, v, w, CP);
F = F + Fc; T = T + Tc; info(4) = fn;

% ---------------- air: quadratic drag + Stokes, viscous spin torque
sp = norm(v);
F = F - 0.5*CP.rhoAir*CP.Cd*pi*Rb^2*sp*v - 6*pi*CP.muAir*Rb*v;
T = T - 8*pi*CP.muAir*Rb^3*w;

end

function [Fo, To, Fn] = one(dd, nn, vs, k, chi, mu, v, w, CP)
Rb = CP.Rb;
    Fo = zeros(3,1); To = zeros(3,1); Fn = 0;
    if dd <= 0, return; end
    rc = -Rb*nn;                          % centre -> contact point
    vcp = v + cross(w, rc) - vs;          % slip velocity at contact
    vn = dot(vcp, nn);
    Fn = k*dd^1.5*(1 - chi*vn);           % d' = -vn
    if Fn < 0, Fn = 0; end
    vt = vcp - vn*nn;
    Ft = -mu*Fn*vt/sqrt(dot(vt,vt) + CP.vEps^2);
    wt = w - dot(w,nn)*nn;
    Tr = -CP.muRoll*Fn*Rb*wt/sqrt(dot(wt,wt) + CP.wEps^2);
    Fo = Fn*nn + Ft;
    To = cross(rc, Ft) + Tr;
    end
