function [frac, Iph] = shadow_sensor(p, OP)
%SHADOW_SENSOR  Optical shadow position sensor (hardware list E06).
%   An IR LED on the -X side illuminates a w x h slit window; a photodiode on
%   the +X side behind a matching slit collects the light. The ball casts a
%   shadow. The beam has a Gaussian intensity profile and diverges from the
%   LED, so the shadow is magnified when the ball moves towards the LED
%   (cross-coupling from x), and lateral (y) motion changes how much of
%   the window the shadow covers (cross-coupling from y).
%
%   frac : transmitted fraction of the clear-window flux (0..1)
%   Iph  : photocurrent [A] (signal only, without ambient/dark current)
%#codegen
R  = OP.Rb;
% magnification relative to the nominal (on-axis) ball position
m  = (OP.xd - OP.xe)/max(p(1) - OP.xe, 1e-3) / OP.M0;
yc = (p(2) - OP.ay)*m;               % shadow centre, across the window
zc = OP.zc + (p(3) - OP.zc)*m;       % shadow centre, vertical
Rs = R*m;                            % shadow radius
hw = OP.w/2; hh = OP.h/2; s = OP.sig;
nz = OP.nz;
dz = OP.h/nz;
tot = 0; blk = 0;
k = s*sqrt(pi/2);
full = k*(erf(hw/(s*sqrt(2))) - erf(-hw/(s*sqrt(2))));
for j = 1:nz
    z = OP.zc - hh + (j-0.5)*dz;
    wz = exp(-((z - OP.zc)^2)/(2*s^2))*dz;
    tot = tot + wz*full;
    t = z - zc;
    if abs(t) < Rs
        c = sqrt(Rs^2 - t^2);
        a = max(-hw, yc - c); b = min(hw, yc + c);
        if b > a
            blk = blk + wz*k*(erf(b/(s*sqrt(2))) - erf(a/(s*sqrt(2))));
        end
    end
end
frac = 1 - blk/tot;
Iph = OP.Iph*OP.Tpc*frac;
end
