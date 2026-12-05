function [duty, en, dbg] = runaway_test_controller(adc, refGap, t, C) %#ok<INUSL>
%RUNAWAY_TEST_CONTROLLER  Deliberately unsafe firmware for the E-stop test.
%   Keeps nSLEEP high and commands 100 % duty forever, ignoring every sensor
%   and the stop button. Used by tools/test_estop.m to prove that the
%   hardware stop (E11) de-energises the coil without software cooperation.
%   Never use it as a controller.
%#codegen
duty = 0; en = 0;
if t >= C.tEnable
    duty = 1; en = 1;
end
dbg = zeros(7,1);
end
