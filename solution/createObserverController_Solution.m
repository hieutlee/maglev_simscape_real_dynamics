function controller_handle = createObserverController_Solution(Ad, Bd, Cd, Dd, L, K, x_hat0, x_bar, u_bar)
%createObserverController_Solution SOLUTION - do not hand out to students.
%   Output-feedback controller: discrete observer + state feedback, with
%   optional integral action (LQI).
%
%   Controller = createObserverController_Solution(Ad, Bd, Cd, Dd, L, K, x_hat0, x_bar, u_bar)
%
%   K = Kd       (1x3)  LQR:  delta u(k) = -Kd x_hat(k)
%   K = [Kd Ki]  (1x4)  LQI:  delta u(k) = -Kd x_hat(k) - Ki q(k)
%                             q(k+1)     = q(k) + (r - y(k)),  r = x_bar(1)
%
%   Returns a handle u = Controller(t, y) for System_Simulator and
%   Twin_Simulator. The observer works on deviations from the equilibrium
%   (delta x = x - x_bar, delta u = u - u_bar, delta y = y - y_bar):
%
%       x_hat(k+1) = Ad x_hat(k) + Bd delta u(k) + L (delta y(k) - Cd x_hat(k) - Dd delta u(k))
%
%   u is limited to the +-23.5 V supply; the observer is fed the limited u,
%   and the integrator stops while u is limited (anti-windup). x_hat and q
%   are reset when the handle is called with t = 0 (start of a simulation).

    x_bar = x_bar(:);           % Ensure column
    y_bar = Cd*x_bar;           % Equilibrium output (the air gap) = reference r
    Kd = K(1:3);                % State feedback gain
    if numel(K) > 3
        Ki = K(4);              % Integral gain (LQI)
    else
        Ki = 0;                 % LQR only
    end
    u_max = 0.98*24;            % the H-bridge cannot give more than the 24 V supply
    x_hat = x_hat0(:);          % Observer state (kept inside this handle)
    q = 0;                      % Integral of the gap error (kept inside this handle)

    controller_handle = @updateAndControl;   % Return handle to nested function

    function u_new = updateAndControl(t_sample, y_measured)
        if t_sample == 0
            x_hat = x_hat0(:);  % New simulation: reset the estimate
            q = 0;              % ... and the integrator
        end
        % 1. Control from the current estimate and integrator, limited to the supply
        u_free = u_bar - Kd*x_hat - Ki*q;
        u_new = min(max(u_free, -u_max), u_max);
        delta_u = u_new - u_bar;            % what is really applied (for the observer)

        % 2. Integrator (anti-windup: hold it while the supply is saturated)
        if u_new == u_free
            q = q + (y_bar - y_measured);
        end

        % 3. Observer update for the next sample (predictor form)
        delta_y = y_measured - y_bar;
        x_hat = Ad*x_hat + Bd*delta_u + L*(delta_y - Cd*x_hat - Dd*delta_u);
    end
end
