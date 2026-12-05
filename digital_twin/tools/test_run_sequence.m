function results = test_run_sequence()
%TEST_RUN_SEQUENCE  Verify the run supervisor (model/mf_supervisor.m):
%   the piston carries the ball to the set-point, releases it when the
%   controller starts, the controller levitates at the set-point, and at
%   Finish the piston rises to the ball, takes its weight, the controller
%   lets go, and the piston lowers the ball to its bottom stop.
%
%   Scenarios
%     A  scripted run (run_maglev timeline, catch in the last 2.5 s)
%     B  live mode, Start pressed, knob at the lower limit, auto catch
%     C  live mode, Start pressed, knob at the upper limit, auto catch
%     D  live mode, mid set-point (Finish clicks are tested in test_live_panel)
startup_maglev();
mdl = 'maglev_digital_twin';
if ~bdIsLoaded(mdl), load_system(mdl); end
set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', 'off');
P = maglev_params();
sc = struct('name', {'A scripted', 'B live, lowest set-point', 'C live, highest set-point', 'D live, mid set-point'}, ...
    'live', {false, true, true, true}, 'sp', {5, P.ui.gapRange(1), P.ui.gapRange(2), 6.5}, ...
    'finish', {0, 0, 0, 0}, 'T', {9.5, 6, 6, 6});
results = struct('scenario',{},'check',{},'value',{},'limit',{},'pass',{});
for s = 1:numel(sc)
    maglev_init(); maglev_vis_init();
    EXP = evalin('base', 'EXP'); SG = evalin('base', 'SG');
    if sc(s).live
        evalin('base', 'clear MAGLEV_VIEW_SET');
        EXP.TsimLive = sc(s).T;
        EXP.autoStart = 0.05;                        % press Start right away
    else
        assignin('base', 'MAGLEV_VIEW_SET', true);
        EXP.Tsim = sc(s).T;
    end
    assignin('base', 'EXP', EXP);
    set_param([mdl '/UI setpoint [mm]'], 'Value', num2str(sc(s).sp));
    set_param([mdl '/UI finish'], 'Value', num2str(sc(s).finish));
    set_param([mdl '/UI start'], 'Value', '0');
    fprintf('\nScenario %s ...\n', sc(s).name);
    out = sim(mdl);
    L = out.logsout;
    g = L.getElement('gap_true').Values; tg = g.Time; G = squeeze(g.Data)*1e3;
    st = L.getElement('status').Values; ts = st.Time; ST = squeeze(st.Data); if size(ST,1) ~= numel(ts), ST = ST.'; end
    bs = L.getElement('ball_state').Values; tb = bs.Time; BS = squeeze(bs.Data); if size(BS,1) ~= numel(tb), BS = BS.'; end
    phase = ST(:,1); cupZ = ST(:,6);
    tRel = ts(find(phase >= 1, 1)); tRun = ts(find(phase >= 2, 1));
    tCatch = ts(find(phase >= 3 & phase <= 8, 1)); tOff = ts(find(phase == 6, 1));
    tLow = ts(find(phase == 7, 1)); tDone = ts(find(phase == 8, 1));
    if isempty(tCatch), tCatch = tg(end); end
    gHold = interp1(tg, G, tRel - 0.01);
    gRun = mean(G(tg > tRun + 0.4 & tg < tCatch));
    if isempty(tOff), dropHand = NaN;
    else, dropHand = interp1(tg, G, tOff + SG.tHandover - 0.02) - interp1(tg, G, tOff); end
    if isempty(tLow) || isempty(tDone), sep = NaN;
    else
        k = tb >= tLow & tb <= tDone;
        cupAt = interp1(ts, cupZ, tb(k), 'previous', 'extrap');
        sep = 1e3*max(BS(k,3) - (cupAt + SG.seatOff));       % ball lifting off the cup [mm]
    end
    gBottom = 1e3*(SG.zPole - SG.Rb - (SG.cupLow + SG.seatOff));
    gEnd = G(end); tEnd = tg(end);
    chk = { ...
        sprintf('held at set-point before release [mm] (sp %.1f)', sc(s).sp), gHold, sc(s).sp, abs(gHold - sc(s).sp) < 0.3;
        'levitating at set-point, mean gap [mm]', gRun, sc(s).sp, abs(gRun - sc(s).sp) < 0.15;
        'catch completed (hand-over, lowering, done)', double(~isempty(tDone)), 1, ~isempty(tDone);
        'ball settling when controller hands over [mm]', dropHand, 1.0, abs(dropHand) < 1.0;   % silicone seat compression
        'ball lift-off from the cup while lowering [mm]', sep, 0.3, sep < 0.3;
        'ball resting at the bottom stop at the end, gap [mm]', gEnd, gBottom, abs(gEnd - gBottom) < 1.0};
    if sc(s).live
        chk(end+1,:) = {'live run ended itself before the time limit [s]', tEnd, sc(s).T, tEnd < sc(s).T - 0.01}; %#ok<AGROW>
    end
    for k = 1:size(chk,1)
        results(end+1) = struct('scenario', sc(s).name, 'check', chk{k,1}, 'value', chk{k,2}, ...
            'limit', chk{k,3}, 'pass', logical(chk{k,4})); %#ok<AGROW>
        fprintf('  [%s] %-52s %8.3g  (target %g)\n', pf(chk{k,4}), chk{k,1}, chk{k,2}, chk{k,3});
    end
end
set_param([mdl '/UI setpoint [mm]'], 'Value', num2str(P.ui.setpoint0));
set_param([mdl '/UI finish'], 'Value', '0');
evalin('base', 'clear MAGLEV_VIEW_SET');
% leave the model exactly as it was (3D-window setting from startup_maglev, and
% not 'modified', so Simulink writes no autosave copy)
maglev_apply_view(mdl);
set_param(mdl, 'Dirty', 'off');
fprintf('\nRun-sequence verification: %d of %d checks passed.\n', nnz([results.pass]), numel(results));
end

function s = pf(b)
if b, s = 'PASS'; else, s = 'FAIL'; end
end
