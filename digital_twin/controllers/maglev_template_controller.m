function [duty, en, dbg] = maglev_template_controller(adc, refGap, t, C)
%MAGLEV_TEMPLATE_CONTROLLER  Reference controller for the Nucleo-G474RE.
%   Runs once per control period (C.Ts) exactly like a TIM1-triggered ADC
%   interrupt on the board. Written in plain MATLAB that maps line-by-line
%   to C (no toolbox calls in the loop) so it can be ported to firmware.
%
%   adc    : [position; IPROPI; NTC; VM sense] raw 12-bit counts
%   refGap : requested air gap [m]
%   t      : time since the student pressed Start [s] (negative before)
%   duty   : signed PWM duty for the DRV8874 (PH/EN), -1..1
%   en     : nSLEEP GPIO (1 = driver awake)
%   dbg    : [gap_est; gapdot_est; i_est; i_ipropi; T_winding; mode; d_est]
%
%   Structure: sensor calibration (LUT) -> Kalman estimator of
%   [gap, velocity, current, last command, disturbance acceleration] ->
%   LQR + integral action with static current/voltage feed-forward and
%   disturbance cancellation -> supply-voltage compensation.
%   Gain scheduled: designs at several gaps (C.sched) are blended by the
%   filtered set-point, so the whole knob range (2.5-8.0 mm) is stable.
%   A small supervisor handles start-up and faults (ball lost, ball stuck
%   to the pole, over-temperature, bus over-voltage).
%#codegen
persistent xa xi mode tBad tStuck rf
if isempty(xa)
    xa = zeros(5,1); xi = 0; mode = 0; tBad = 0; tStuck = 0; rf = C.gap0;
end
Ts = C.Ts; S = C.sched;

% ---------------- measurements
% clamp to the calibrated range: never extrapolate (a ball beyond the sensor
% window must read as 'far', so the controller pulls, not as garbage)
cPos = min(max(adc(1), C.lutCounts(1)), C.lutCounts(end));
gapM = interp1(C.lutCounts, C.lutGap, cPos, 'linear');
vb = adc(4)*C.Vref/C.nmax/C.vbusDiv;
vb = max(vb, 5);
vp = adc(2)*C.Vref/C.nmax;
vn = min(max(adc(3)*C.Vref/C.nmax, 1e-3), C.Vref - 1e-3);
Rntc = C.ntc.Rdiv*vn/(C.Vref - vn);
Tw = 1/(1/298.15 + log(Rntc/C.ntc.R25)/C.ntc.B);
dutyPrev = xa(4)/vb;
if abs(dutyPrev) > 0.15
    iProp = min(vp/(C.ipropiGain*abs(dutyPrev)), 3);   % only valid while driving
else
    iProp = NaN;                                         % IPROPI blind (brake phase)
end

% ---------------- supervisor
duty = 0; en = 0;
if t < 0                    % rig disarmed (before Start, or after a STOP): reset
    mode = 0; tBad = 0; tStuck = 0;
end
if mode == 0
    if t >= C.tEnable
        mode = 1;
        xa = [gapM; 0; 0; 0; 0]; xi = 0; rf = gapM;
    end
end
if mode == 1
    if gapM > C.gapLost, tBad = tBad + Ts; else, tBad = 0; end
    if gapM < C.gapStuck, tStuck = tStuck + Ts; else, tStuck = 0; end
    if tBad > 0.03 || tStuck > 0.25 || Tw > C.Tmax || vb > C.VbusMax
        mode = 2;
    end
end

if mode == 1
    % ---------- reference pre-filter, then blend the two nearest designs
    rf = rf + (min(max(refGap, S.gap(1)), S.gap(end)) - rf)*Ts/C.tauRef;
    r = rf;
    j = 1;
    while j < numel(S.gap) - 1 && r > S.gap(j+1), j = j + 1; end
    w = min(max((r - S.gap(j))/(S.gap(j+1) - S.gap(j)), 0), 1);
    K  = (1-w)*S.K(j,:)    + w*S.K(j+1,:);
    L  = (1-w)*S.L(:,j)    + w*S.L(:,j+1);
    Ao = (1-w)*S.Ao(:,:,j) + w*S.Ao(:,:,j+1);
    Bo = (1-w)*S.Bo(:,j)   + w*S.Bo(:,j+1);
    g0 = (1-w)*S.gap(j)    + w*S.gap(j+1);
    i0 = (1-w)*S.i0(j)     + w*S.i0(j+1);
    v0 = (1-w)*S.v0(j)     + w*S.v0(j+1);
    b  = (1-w)*S.b(j)      + w*S.b(j+1);
    % ---------- Kalman correction (absolute states)
    xa = xa + L*(gapM - xa(1));
    % ---------- feed-forward: equilibrium current at r, plus disturbance cancellation
    ir = C.isat*acosh(exp(C.m*C.g*(r + C.z0)^2/C.Km/C.isat^2)) + xa(5)/b;
    uff = C.R*ir;
    % ---------- LQR + integral
    e = [xa(1) - r; xa(2); xa(3) - ir; xa(4) - uff; xi];
    u = uff - K*e;
    duty = u/vb;
    sat = abs(duty) >= 0.98;
    duty = min(max(duty, -0.98), 0.98);
    u = duty*vb;
    if ~sat || sign(xa(1) - r) ~= sign(xi)
        xi = min(max(xi + Ts*(gapM - r), -C.xiMax), C.xiMax);
    end
    % ---------- prediction with the applied command (linearised at g0)
    op = [g0; 0; i0; v0; 0];
    xa = op + Ao*(xa - op) + Bo*(u - v0);
    en = 1;
end

dbg = [xa(1); xa(2); xa(3); iProp; Tw - 273.15; mode; xa(5)];
end
