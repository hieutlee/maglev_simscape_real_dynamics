function maglev_initfcn(mdl)
%MAGLEV_INITFCN  Model InitFcn of maglev_digital_twin.
%   * loads parameters if needed
%   * Run button in Simulink  -> LIVE mode: the dashboard drives the run
%     (set-point knob, stop toggle, flick and finish buttons), the run lasts
%     up to EXP.TsimLive and ends with the piston catching the ball
%   * run_maglev / test scripts (they set MAGLEV_VIEW_SET) -> SCRIPTED mode
%   * places the ball (and the support piston) at the starting set-point
if ~evalin('base', 'exist(''CTRL'',''var'')'), evalin('base', 'maglev_init'); end
if ~evalin('base', 'exist(''visTs'',''var'')'), evalin('base', 'maglev_vis_init'); end
scripted = evalin('base', 'exist(''MAGLEV_VIEW_SET'',''var'')');
EXP = evalin('base', 'EXP'); INIT = evalin('base', 'INIT'); P = evalin('base', 'P');
if ~scripted
    EXP.interactive = true;
    EXP.catchAtEnd = true;
    EXP.Tsim = EXP.TsimLive;
    maglev_apply_view(mdl, 'init');
end
if EXP.interactive
    try
        g0 = double(evalin('base', get_param([mdl '/UI setpoint [mm]'], 'Value')))*1e-3;
    catch
        g0 = P.gap0;
    end
    g0 = min(max(g0, P.ui.gapRange(1)*1e-3), P.ui.gapRange(2)*1e-3);
else
    g0 = EXP.refGap(1);
end
INIT.ball(3) = P.zPole - g0 - P.ball.R;
assignin('base', 'EXP', EXP); assignin('base', 'INIT', INIT);
if evalin('base', 'exist(''visFlip'',''var'')')
    assignin('base', 'visBall0', INIT.ball.*evalin('base', 'visFlip'));
end
end
