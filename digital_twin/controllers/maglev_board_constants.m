function C = maglev_board_constants(P, OP)
%MAGLEV_BOARD_CONSTANTS  Constants of the NUCLEO-G474RE "firmware" around the
%   student's control law (maglev_controller): control period, ADC scaling,
%   safety limits, and the optical sensor calibration table that converts
%   ADC counts to the air gap.

C.Ts = P.mcu.Ts;
C.tEnable = P.exp.tEnable;

% ---- ADC scaling and limits
C.Vref = P.mcu.Vref; C.nmax = 2^P.mcu.nbits - 1; C.vbusDiv = P.mcu.vbusDiv;
C.ntc = P.ntc; C.Tmax = P.coil.Tmax;
C.gapLost = P.ui.gapRange(2)*1e-3 + 2.5e-3;

% ---- optical sensor calibration table (counts -> gap), static, on axis
gaps = linspace(-0.5e-3, 20e-3, 600);
cnt = zeros(size(gaps));
for k = 1:numel(gaps)
    pz = P.zPole - gaps(k) - P.ball.R;
    [~, Iph] = shadow_sensor([P.axisXY(1); P.axisXY(2); pz], OP);
    V = min(OP.Vsat, OP.Rf*(Iph + OP.Iamb + OP.Idark));
    cnt(k) = V/C.Vref*C.nmax;
end
% Usable range: the shadow stops changing once the ball sits wholly inside
% the slit, so cut the table where the slope falls below 30 counts/mm.
dcdg = gradient(cnt, gaps*1e3);                 % counts per mm (negative)
iEnd = find(gaps > 8e-3 & dcdg > -30, 1);
if isempty(iEnd), iEnd = numel(gaps); end
use = gaps <= gaps(iEnd);
[cs, ix] = sort(cnt(use));
gu = gaps(use); gs = gu(ix);
keep = [true diff(cs) > 1e-3];
C.lutCounts = cs(keep); C.lutGap = gs(keep);
C.gapLost = min(C.gapLost, gaps(iEnd) - 0.2e-3);   % 'ball lost' must be detectable
% A ball that has fallen out of the slit leaves a clear window, which reads
% almost like a ball touching the pole (the table would say gap = -0.5 mm).
% Counts above the midpoint between 'ball at the pole' and 'clear window'
% mean no ball in front of the sensor.
Vclear = min(OP.Vsat, OP.Rf*(OP.Iph*OP.Tpc + OP.Iamb + OP.Idark));
cnt0 = interp1(gaps, cnt, 0);
C.cntNoBall = (cnt0 + Vclear/C.Vref*C.nmax)/2;
end
