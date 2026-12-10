function [duty, en, dbg] = maglev_controller(adc, refGap, t, C)
%MAGLEV_CONTROLLER  The NUCLEO firmware around the student's control law.
%   Called by the model's "Control algorithm" block every C.Ts (100 us):
%     1. reads the optical sensor and converts it to the air gap y [m]
%        (calibration table, clamped to the sensor's range)
%     2. calls the control law u = g(t, y) handed in by Twin_Simulator,
%        through twin_controller_call (or u = g(t, y, r) with the set-point
%        r = refGap, if the handle takes three inputs); its clock restarts
%        at t = 0 every time the controller is switched on
%     3. limits u to the supply and converts it to a PWM duty for the H-bridge
%     4. switches the driver off if the ball is lost for 30 ms (below the
%        sensor's range, or no ball in front of it at all) or the coil overheats
%   Without a control law the driver stays off. Pressing Run in Simulink uses
%   the last controller run with Twin_Simulator (see twin_controller_call).
%#codegen
coder.extrinsic('twin_controller_call');
persistent mode tBad
if isempty(mode), mode = 0; tBad = 0; end
duty = 0; en = 0; u = 0;

% ---------------- 1. measurements
cPos = min(max(adc(1), C.lutCounts(1)), C.lutCounts(end));
y = interp1(C.lutCounts, C.lutGap, cPos, 'linear');          % air gap [m]
lostNow = y > C.gapLost || adc(1) > C.cntNoBall;            % ball not seen by the sensor
vb = max(adc(4)*C.Vref/C.nmax/C.vbusDiv, 5);                 % supply [V]
vn = min(max(adc(3)*C.Vref/C.nmax, 1e-3), C.Vref - 1e-3);
Tw = 1/(1/298.15 + log(C.ntc.Rdiv*vn/(C.Vref - vn)/C.ntc.R25)/C.ntc.B);

% ---------------- start / faults
if t < 0
    mode = 0; tBad = 0;                     % rig not started: stay off
elseif mode == 0
    mode = 1; tBad = 0;
    twin_controller_call('reset');          % every run starts the control law at t = 0
end
if mode == 1
    if lostNow, tBad = tBad + C.Ts; else, tBad = 0; end
    if tBad > 0.03 || Tw > C.Tmax, mode = 2; end
end

% ---------------- 2-3. student's control law, supply limit
if mode == 1
    u = twin_controller_call('call', y, refGap);
    if isnan(u)                             % no controller handed in: driver off
        u = 0;
    else
        uMax = 0.98*vb;
        u = min(max(u, -uMax), uMax);
        duty = u/vb;
        en = 1;
    end
end
dbg = [y; u; vb; double(lostNow); Tw - 273.15; mode; 0];
end
