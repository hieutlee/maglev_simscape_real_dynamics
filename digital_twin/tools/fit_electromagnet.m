function fit = fit_electromagnet(gap, current, force, opts)
%FIT_ELECTROMAGNET  Fit the electromagnet model constants to bench data.
%
%   fit = fit_electromagnet(gap, current, force)
%     gap     [m]  air gap between pole face and top of the ball
%     current [A]  steady coil current
%     force   [N]  measured lift force on the ball (e.g. scale under the
%                  ball holder: force = (m_reading_0 - m_reading)*g)
%
%   Fits  F = Km*phi(i)/(gap + z0)^2,  phi(i) = isat^2*log(cosh(i/isat))
%   (the same law as +maglev/Electromagnet.ssc) by least squares on the
%   relative force error, using fminsearch (no extra toolboxes needed).
%   Prints the lines to paste into params/maglev_params.m (E02 section).
%
%   fit = fit_electromagnet()   runs a self-test on synthetic data.
%
%   Recommended measurement: gaps 2..12 mm in 1 mm steps, currents
%   0.2..2.0 A, ball held on a non-magnetic stand on a 0.01 g balance (S06).
if nargin < 4, opts = struct('plot', true); end
if nargin == 0
    P = maglev_params(); c = P.coil;
    [G, I] = meshgrid((2:1:12)*1e-3, 0.2:0.2:2.0);
    F = c.Km*c.isat^2*log(cosh(I/c.isat))./(G + c.z0).^2;
    F = F.*(1 + 0.02*randn(size(F)));          % 2 % measurement scatter
    gap = G(:); current = I(:); force = F(:);
    fprintf('Self-test with synthetic data (true Km=%.3g, z0=%.3g, isat=%.3g)\n', c.Km, c.z0, c.isat);
end
gap = gap(:); current = current(:); force = force(:);
model = @(p, z, i) exp(p(1))*exp(p(3))^2*log(cosh(i/exp(p(3))))./(z + exp(p(2))).^2;
cost = @(p) sum(((model(p, gap, current) - force)./max(force, 1e-4)).^2);
p0 = log([2e-5, 3e-3, 2]);
p = fminsearch(cost, p0, optimset('MaxFunEvals', 2e4, 'MaxIter', 2e4, 'TolX', 1e-10, 'TolFun', 1e-12));
fit.Km = exp(p(1)); fit.z0 = exp(p(2)); fit.isat = exp(p(3));
res = (model(p, gap, current) - force)./force;
fit.rmsRelErr = sqrt(mean(res.^2));
fprintf('\nFitted electromagnet constants (relative RMS error %.1f %%):\n', 100*fit.rmsRelErr);
fprintf('C.Km      = %.4g;   %% [H m]\n', fit.Km);
fprintf('C.z0      = %.4g;   %% [m]\n', fit.z0);
fprintf('C.isat    = %.4g;   %% [A]\n', fit.isat);
P = maglev_params();
ih = fit.isat*acosh(exp(P.ball.m*P.g*(P.gap0 + fit.z0)^2/fit.Km/fit.isat^2));
fprintf('-> hold current at %.1f mm gap: %.3f A\n', P.gap0*1e3, ih);
if opts.plot
    figure('Color','w'); try, theme(gcf,'light'); catch, end
    ug = unique(round(gap*1e4)/1e4);
    hold on; cols = lines(numel(ug));
    for k = 1:numel(ug)
        m = abs(gap - ug(k)) < 5e-5;
        [ii, o] = sort(current(m)); ff = force(m);
        plot(ii, ff(o)*1e3, 'o', 'Color', cols(k,:));
        iq = linspace(0, max(current), 100);
        plot(iq, model(p, ug(k), iq)*1e3, '-', 'Color', cols(k,:), 'DisplayName', sprintf('%.0f mm', ug(k)*1e3));
    end
    yline(P.ball.m*P.g*1e3, 'k:', 'ball weight');
    xlabel('coil current [A]'); ylabel('force [mN]'); grid on; title('Electromagnet force fit');
end
end
