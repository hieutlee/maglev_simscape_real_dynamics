function fit = fit_optical_sensor(gap, counts)
%FIT_OPTICAL_SENSOR  Fit the optical shadow-sensor model to bench data.
%
%   fit = fit_optical_sensor(gap, counts)
%     gap    [m]  air gap set with feeler gauges / the support screw
%     counts      averaged 12-bit ADC reading of the position channel
%
%   Adjusts the window centre offset, beam width, full-scale photocurrent
%   and ambient light of the twin's sensor model (model/shadow_sensor.m)
%   so the simulated static characteristic matches the measured one, and
%   prints the values for params/maglev_params.m (E06 section).
%   It also returns a calibration table fit.lutCounts / fit.lutGap that you
%   can use directly in your controller.
%
%   fit = fit_optical_sensor()   self-test with synthetic data.
P = maglev_params();
if nargin == 0
    gap = (0.5:0.5:10)'*1e-3;
    O = P.opt; O.zc = O.zc + 0.4e-3; O.Iph = 0.9*O.Iph;     % "true" sensor
    counts = arrayfun(@(g) simCounts(P, O, g), gap) + 2*randn(size(gap));
    fprintf('Self-test: true window offset +0.40 mm, Iph x0.90\n');
end
gap = gap(:); counts = counts(:);
cost = @(q) sum((arrayfun(@(g) simCounts(P, apply(P.opt, q), g), gap) - counts).^2);
q = fminsearch(cost, [0 0 0 0], optimset('MaxFunEvals', 3000, 'Display', 'off'));
O = apply(P.opt, q);
fit.opt = O;
fit.rmsCounts = sqrt(cost(q)/numel(gap));
fprintf('\nFitted optical sensor (RMS residual %.1f counts):\n', fit.rmsCounts);
fprintf('O.zc      = P.zBall0 - B.R + %.3ge-3;  %% window centre [m]\n', (O.zc - (P.zBall0 - P.ball.R))*1e3);
fprintf('O.sigBeam = %.4g;  %% [m]\n', O.sigBeam);
fprintf('O.Iph     = %.4g;  %% [A]\n', O.Iph);
fprintf('O.Iamb    = %.4g;  %% [A]\n', O.Iamb);
[gs, o] = sort(gap); cs = counts(o);
fit.lutGap = gs.'; fit.lutCounts = cs.';
g2 = linspace(min(gap), max(gap), 200);
figure('Color','w'); try, theme(gcf,'light'); catch, end
plot(gap*1e3, counts, 'o'); hold on;
plot(g2*1e3, arrayfun(@(g) simCounts(P, O, g), g2), '-');
xlabel('gap [mm]'); ylabel('ADC counts'); grid on; legend('measured','fitted model');
title('Optical shadow sensor static characteristic');
end

function O = apply(O0, q)
O = O0;
O.zc = O0.zc + q(1)*1e-3;
O.sigBeam = O0.sigBeam*exp(q(2));
O.Iph = O0.Iph*exp(q(3));
O.Iamb = max(0, O0.Iamb + q(4)*1e-6);
end

function c = simCounts(P, O, gap)
OP = struct('Rb',P.ball.R,'ay',P.axisXY(2),'xe',P.axisXY(1)-44e-3,'xd',P.axisXY(1)+34e-3, ...
    'zc',O.zc,'w',O.w,'h',O.h,'sig',O.sigBeam,'nz',O.nz,'Iph',O.Iph,'Tpc',O.Tpc);
OP.M0 = (OP.xd - OP.xe)/(P.axisXY(1) - OP.xe);
pz = P.zPole - gap - P.ball.R;
[~, Iph] = shadow_sensor([P.axisXY(1); P.axisXY(2); pz], OP);
V = min(O.Vsat, O.Rf*(Iph + O.Iamb + O.Idark));
c = V/P.mcu.Vref*(2^P.mcu.nbits - 1);
end
