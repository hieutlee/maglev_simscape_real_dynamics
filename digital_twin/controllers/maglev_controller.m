function [duty, en, dbg] = maglev_controller(adc, refGap, t, sel, C)
%MAGLEV_CONTROLLER  Dispatcher used by the "Control algorithm" block.
%   sel = 1 : reference template (maglev_template_controller)
%   sel = 2 : student controller (student_controller)
%   sel = 3 : runaway firmware for the hardware-stop test (runaway_test_controller)
%   sel = 4 : LQI + EKF from notebooks/Solutions_up_to_LQI.mlx (solution_lqi_ekf_controller)
%   sel = 5 : a student's control law handle u = g(t, y) (handle_controller, via Twin_Simulator)
%#codegen
if sel == 2
    [duty, en, dbg] = student_controller(adc, refGap, t, C);
elseif sel == 3
    [duty, en, dbg] = runaway_test_controller(adc, refGap, t, C);
elseif sel == 4
    [duty, en, dbg] = solution_lqi_ekf_controller(adc, refGap, t, C);
elseif sel == 5
    [duty, en, dbg] = handle_controller(adc, refGap, t, C);
else
    [duty, en, dbg] = maglev_template_controller(adc, refGap, t, C);
end
end
