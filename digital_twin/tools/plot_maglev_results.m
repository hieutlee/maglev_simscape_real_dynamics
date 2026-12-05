function R = plot_maglev_results(out, pngFile)
%PLOT_MAGLEV_RESULTS  Dashboard of a digital-twin run and key metrics.
%   R = plot_maglev_results(out)            figure on screen
%   R = plot_maglev_results(out, 'x.png')   also save a PNG to captures/ (see maglev_output)
%   R is a struct of extracted time series and performance metrics.
if nargin < 2, pngFile = ''; end
L = out.logsout;
g = @(n) L.getElement(n).Values;
ts = @(n) squeezeTS(g(n));
[t1, gap]  = ts('gap_true');
[t2, ref]  = ts('ref_gap');
[t3, I]    = ts('coil_current');
[t4, VM]   = ts('VM');
[t5, Tw]   = ts('T_winding');
[t6, bs]   = ts('ball_state');
[t7, el]   = ts('electrical');
[t8, dbg]  = ts('ctrl_dbg');
[t9, duty] = ts('duty');

R = struct('t',t1,'gap',gap,'tRef',t2,'ref',ref,'tI',t3,'I',I,'tVM',t4,'VM',VM, ...
    'tT',t5,'Tw',Tw,'tBall',t6,'ball',bs,'tEl',t7,'el',el,'tDbg',t8,'dbg',dbg,'tDuty',t9,'duty',duty);

% ---- metrics (after the support has retracted)
P = evalin('base','P');
tA = P.support.tRetract + P.support.Tmove + 0.3;
refAtT = interp1(t2, ref, t1, 'previous', 'extrap');
mask = t1 > tA & t1 < min(P.exp.ref.t(2), t1(end));
R.rmsErrHold_um = 1e6*sqrt(mean((gap(mask) - refAtT(mask)).^2));
R.maxVM = max(VM); R.maxI = max(I); R.TwEnd_C = Tw(end) - 273.15;
R.levitating = gap(end) > 0.3e-3 && gap(end) < 10e-3;     % ball held near the pole (levitating or landed in the raised cup)
R.landedInCup = false;
try
    stv = L.getElement('status').Values; ph = squeeze(stv.Data); if size(ph,1) ~= numel(stv.Time), ph = ph.'; end
    R.landedInCup = ph(end,1) == 8;          % supervisor phase 8 = caught and lowered (mf_supervisor)
catch
end
r = hypot(bs(:,1) - P.axisXY(1), bs(:,2) - P.axisXY(2));
R.maxLateral_mm = 1e3*max(r(t6 > tA));
R.tubeContacts = any(bs(:,14) > 0 & t6 > tA);

f = figure('Color','w','Position',[60 60 1500 950],'Visible',onoff(isempty(pngFile)));
try, theme(f,'light'); catch, end
tl = tiledlayout(f, 3, 2, 'TileSpacing','compact','Padding','compact');
title(tl, sprintf('Maglev digital twin  |  hold RMS error %.1f \\mum  |  peak VM %.1f V  |  peak I %.2f A', ...
    R.rmsErrHold_um, R.maxVM, R.maxI));
nexttile; plot(t1, gap*1e3, 'LineWidth',1.3); hold on;
stairs(t2, ref*1e3, '--', 'LineWidth',1.1); plot(t8, dbg(:,1)*1e3, ':', 'LineWidth',1.1);
ylabel('air gap [mm]'); legend('true','reference','estimate (controller)','Location','best'); grid on;
set(gca,'YDir','reverse'); title('Ball position (gap below pole face)');
nexttile; plot(t8, dbg(:,4), '.', 'MarkerSize',2, 'Color',[0.85 0.55 0.2]); hold on; plot(t3, I, 'LineWidth',1.3, 'Color',[0 0.35 0.75]); plot(t8, dbg(:,3), '--', 'Color',[0.1 0.6 0.2]); ylim([0 max(2, 1.2*max(I))]);
ylabel('coil current [A]'); legend('from IPROPI (driving phase only)','true','Kalman estimate','Location','best'); grid on; title('Coil current');
nexttile; plot(t9, duty, 'LineWidth',1.0); ylabel('duty [-]'); grid on; yyaxis right; plot(t4, VM); ylabel('VM [V]');
title('PWM duty and supply rail');
nexttile; plot(t6, 1e3*(bs(:,1)-P.axisXY(1)), t6, 1e3*(bs(:,2)-P.axisXY(2))); ylabel('lateral offset [mm]');
legend('x','y'); grid on; title('Lateral sway of the ball (6-DOF)');
nexttile; plot(t6, bs(:,10:12)); ylabel('magnetic force [N]'); legend('F_x','F_y','F_z'); grid on;
hold on; yline(P.ball.m*P.g,'k:','m g'); legend('F_x','F_y','F_z','weight'); title('Magnetic force on the ball');
nexttile; plot(t8, dbg(:,5), '.', 'MarkerSize',2,'Color',[0.9 0.5 0.2]); hold on; plot(t5, Tw - 273.15, 'LineWidth',2,'Color',[0 0.3 0.7]);
ylabel('winding temperature [\circC]'); legend('NTC reading (ADC)','true'); grid on; title('Thermal');
for a = findall(f,'Type','axes')', xlabel(a,'time [s]'); end
if ~isempty(pngFile), pngFile = maglev_output(pngFile); exportgraphics(f, pngFile, 'Resolution', 100); close(f); end
fprintf('hold RMS error %.1f um | peak VM %.1f V | peak I %.2f A | max lateral %.2f mm | caught by the piston at the end: %d\n', ...
    R.rmsErrHold_um, R.maxVM, R.maxI, R.maxLateral_mm, R.landedInCup);
end

function [t, y] = squeezeTS(v)
t = v.Time; y = squeeze(v.Data);
if size(y,1) ~= numel(t), y = y.'; end
end

function s = onoff(b)
if b, s = 'on'; else, s = 'off'; end
end
