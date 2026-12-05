function [duty, en, dbg] = student_controller(adc, refGap, t, C)
%STUDENT_CONTROLLER  >>> Write your levitation controller here. <<<
%
%   Select it with  CTRL_SEL = 2  (run_maglev('controller','student')).
%   This function is called once every C.Ts seconds (10 kHz), exactly like
%   the ADC-complete interrupt on the NUCLEO-G474RE. Keep it in plain MATLAB
%   (persistent variables, arithmetic, if/for) so it ports directly to C.
%
%   INPUTS  (what the microcontroller really sees)
%     adc(1)  optical position sensor, 12-bit counts (more light = higher
%             count = ball higher = smaller gap). Use C.lutCounts/C.lutGap
%             or your own calibration from tools/fit_optical_sensor.m.
%     adc(2)  DRV8874 IPROPI, counts. 1.12 V/A, but ONLY while the bridge
%             drives in the PH direction (scaled by the duty!).
%     adc(3)  winding NTC divider, counts (10 k NTC, B = 3950, 10 k pull-up)
%     adc(4)  VM bus divider, counts (VM = V_adc / C.vbusDiv)
%     refGap  requested air gap [m]
%     t       time since the student pressed Start [s] (negative before;
%             your controller should stay off, en = 0, until t >= 0.
%             t goes negative again when the rig is re-armed after a
%             STOP: reset your controller's state when t < 0)
%     C       constants: C.Ts, C.gap0, C.i0, C.v0, C.R, C.A, C.B, ...
%             C.student = gains your notebook saved to
%             controllers/student_gains.mat (layout: controller_gains_template;
%             C.student.valid is false until the file exists). Follow
%             notebooks/Solutions_up_to_LQI.mlx and
%             controllers/solution_lqi_ekf_controller.m as the worked example.
%
%   OUTPUTS
%     duty    signed PWM duty, -1..1 (PH = sign, EN = |duty|)
%     en      nSLEEP pin, 1 = driver on, 0 = outputs off
%     dbg     7x1 vector, logged as "ctrl_dbg" (use it for your own signals)
%
%   SAFETY: the hardware stop (E11) removes power from the bridge whatever
%   you output. The ball starts resting on the support cup at a 5 mm gap;
%   the cup retracts at t = 0.6 s.
%#codegen
persistent ePrev
if isempty(ePrev), ePrev = 0; end

duty = 0; en = 0;

% ---- example: read the gap (delete or replace) -------------------------
cPos = min(max(adc(1), C.lutCounts(1)), C.lutCounts(end));   % stay inside the calibration
gap = interp1(C.lutCounts, C.lutGap, cPos, 'linear');
e = gap - refGap;

% ---- YOUR CONTROLLER HERE ----------------------------------------------
% e.g. a lead/PID on the gap, a cascaded current loop using adc(2), a
% state-feedback design using C.A/C.B, sliding mode, MPC, ...
if t > 0.1
    en = 1;
    duty = 0;           % <- replace
end
ePrev = e;

dbg = [gap; e; 0; 0; 0; 0; 0];
end
