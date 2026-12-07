function [duty, en, dbg] = maglev_controller(adc, refGap, t, sel, C) %#ok<INUSD>
%MAGLEV_CONTROLLER  Called by the model's "Control algorithm" block every
%   C.Ts. Runs the control law handed in by Twin_Simulator (handle_controller).
%   Without one (e.g. pressing Run in Simulink) the driver stays off.
%#codegen
[duty, en, dbg] = handle_controller(adc, refGap, t, C);
end
