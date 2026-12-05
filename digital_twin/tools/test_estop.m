function results = test_estop()
%TEST_ESTOP  Verify the hardware stop (E11) in the digital twin.
%
%   Two scenarios, each with pass/fail checks printed as a table:
%     A  reference controller levitating, stop pressed at 2.0 s
%     B  runaway firmware (en = 1, duty = 100 % regardless of anything),
%        stop pressed at 1.0 s: proves the stop does not rely on software
%
%   Checks (limits from the DRV8874 datasheet and the hardware list):
%     1  bridge outputs off (nSLEEP low) within 1 ms of the press
%     2  coil current below 10 mA within 20 ms (fast decay into VM)
%     3  VM stays below the DRV8874 absolute maximum (40 V)
%     4  fuse E12 intact (the stop must not rely on the fuse)
%     5  ball released (gap > 10 mm) within 0.5 s
%     6  stop latched: bridge stays off until the end of the run
%   results = test_estop() returns a struct array of all checks.
startup_maglev();
sc = struct('name', {'A: levitating, template controller', 'B: runaway firmware ignores the stop'}, ...
            'ctrl', {1, 3}, 'tStop', {2.0, 1.0}, 'Tsim', {2.8, 1.8});
results = struct('scenario',{},'check',{},'value',{},'limit',{},'pass',{});
for s = 1:numel(sc)
    maglev_init();
    assignin('base','CTRL_SEL', sc(s).ctrl);
    EXP = evalin('base','EXP'); EXP.Tsim = sc(s).Tsim; EXP.tStop = sc(s).tStop; EXP.tap.t = inf;
    EXP.catchAtEnd = false;                         % this test is about the stop, not the landing
    assignin('base','MAGLEV_VIEW_SET',true);        % scripted run (no dashboard)
    assignin('base','EXP',EXP);
    mdl = 'maglev_digital_twin';
    if ~bdIsLoaded(mdl), load_system(mdl); end
    set_param(mdl,'SimMechanicsOpenEditorOnUpdate','off');
    fprintf('\nScenario %s ...\n', sc(s).name);
    out = sim(mdl);
    L = out.logsout; ts = sc(s).tStop;
    el = L.getElement('electrical').Values; E = squeeze(el.Data); if size(E,1) ~= numel(el.Time), E = E.'; end
    iv = L.getElement('coil_current').Values; I = squeeze(iv.Data);
    vv = L.getElement('VM').Values; V = squeeze(vv.Data);
    gv = L.getElement('gap_true').Values; Gp = squeeze(gv.Data);
    active = E(:,2); te = el.Time;
    tOff = te(find(te >= ts & active < 0.5, 1)) - ts;
    tI = iv.Time(find(iv.Time >= ts & abs(I) < 0.01, 1)) - ts;
    tRel = gv.Time(find(gv.Time >= ts & Gp > 10e-3, 1)) - ts;
    if isempty(tOff), tOff = inf; end
    if isempty(tI), tI = inf; end
    if isempty(tRel), tRel = inf; end
    preI = max(abs(I(iv.Time < ts & iv.Time > ts - 0.05)));
    chk = { ...
        'bridge off after press [ms]',          1e3*tOff,  1,    1e3*tOff <= 1;
        sprintf('coil current < 10 mA after [ms] (from %.2f A)', preI), 1e3*tI, 20, 1e3*tI <= 20;
        'peak VM [V]',                          max(V),    40,   max(V) < 40;
        'fuse blown flag',                      max(E(:,3)), 0,  max(E(:,3)) < 0.5;
        'ball released after [ms]',             1e3*tRel,  500,  1e3*tRel <= 500;
        'bridge stays off (latched) [max ACTIVE after press]', max(active(te > ts + 0.002)), 0, max(active(te > ts + 0.002)) < 0.5};
    for k = 1:size(chk,1)
        results(end+1) = struct('scenario', sc(s).name, 'check', chk{k,1}, 'value', chk{k,2}, ...
                                'limit', chk{k,3}, 'pass', chk{k,4}); %#ok<AGROW>
        fprintf('  [%s] %-58s %10.3g  (limit %g)\n', passStr(chk{k,4}), chk{k,1}, chk{k,2}, chk{k,3});
    end
end
evalin('base','clear MAGLEV_VIEW_SET');            % back to live mode for the Run button
% leave the model exactly as it was (3D-window setting from startup_maglev, and
% not 'modified', so Simulink writes no autosave copy)
maglev_apply_view(mdl);
set_param(mdl, 'Dirty', 'off');
fprintf('\nE-stop verification: %d of %d checks passed.\n', nnz([results.pass]), numel(results));
end

function s = passStr(b)
if b, s = 'PASS'; else, s = 'FAIL'; end
end
