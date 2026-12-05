function R = test_live_panel(script, Tmax)
%TEST_LIVE_PANEL  Drive the control panel during a live run, like a student.
%   Starts the model exactly as the Simulink Run button does (live mode),
%   then "clicks" the panel by writing the same block parameters the
%   dashboard widgets write, at given SIMULATION times.
%
%   script: cell array {tSim, 'start'|'finish'|'flick'|'stop'|'run'|'sp', value}
%   R: struct with time histories of phase, gap, set-point, piston, flicks
%
%   R = test_live_panel()   default story: start, flick, set-point 7 mm,
%                            finish
mdl = 'maglev_digital_twin';
if nargin < 1
    script = {0.5, 'sp', 6; 1.0, 'start', []; 2.5, 'flick', []; 3.0, 'sp', 7; 4.5, 'finish', []};
end
if nargin < 2, Tmax = 12; end
startup_maglev();
if ~bdIsLoaded(mdl), load_system(mdl); end
set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', 'off');
maglev_init(); maglev_vis_init();
evalin('base', 'clear MAGLEV_VIEW_SET');                 % live mode, like the Run button
EXP = evalin('base', 'EXP'); EXP.TsimLive = Tmax; assignin('base', 'EXP', EXP);
ui = @(n, v) set_param([mdl '/UI ' n], 'Value', num2str(v));
ui('start', 0); ui('finish', 0); ui('flick', 0); ui('stop', 0);
set_param(mdl, 'SimulationCommand', 'start');
k = 1;
while ~strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
    t = get_param(mdl, 'SimulationTime');
    while k <= size(script, 1) && t >= script{k,1}
        act = script{k,2};
        fprintf('  t = %.3f s: %s %s\n', t, act, num2str(script{k,3}));
        switch act
            case 'sp',   ui('setpoint [mm]', script{k,3});
            case 'stop', ui('stop', 1);
            case 'run',  ui('stop', 0);
            case 'end',  set_param(mdl, 'SimulationCommand', 'stop');   % stop the simulation (like the Stop button)
            otherwise    % latching buttons: every click toggles the value
                v = str2double(get_param([mdl '/UI ' act], 'Value'));
                ui(act, 1 - v);
        end
        k = k + 1;
    end
    pause(0.05);
end
ui('start', 0); ui('finish', 0); ui('flick', 0); ui('stop', 0);
ui('setpoint [mm]', 5);
% leave the model exactly as it was (3D-window setting from startup_maglev, and
% not 'modified', so Simulink writes no autosave copy)
maglev_apply_view(mdl);
set_param(mdl, 'Dirty', 'off');
out = evalin('base', 'out');
L = out.logsout;
st = L.getElement('status').Values; S = squeeze(st.Data); if size(S,1) ~= numel(st.Time), S = S.'; end
g = L.getElement('gap_true').Values;
R.t = st.Time; R.phase = S(:,1); R.sp = S(:,3); R.flicks = S(:,5); R.piston = S(:,6);
R.tg = g.Time; R.gap = squeeze(g.Data)*1e3; R.tEnd = g.Time(end);
ph = unique(R.phase, 'stable');
fprintf('  phases visited: %s | flicks registered: %d | run ended at %.2f s\n', mat2str(ph'), max(R.flicks), R.tEnd);
end
