function controller_handle = createObserverController(Ad, Bd, Cd, Dd, L, K, x_hat0, x_bar, u_bar)
%createObserverController Output-feedback controller: discrete observer + state feedback.
%
%   Controller = createObserverController(Ad, Bd, Cd, Dd, L, K, x_hat0, x_bar, u_bar)
%
%   Returns a handle u = Controller(t, y) for System_Simulator and
%   Twin_Simulator. The observer works on deviations from the equilibrium
%   (delta x = x - x_bar, delta u = u - u_bar, delta y = y - y_bar):
%
%       delta u(k)     = -K x_hat(k)            (u limited to the +-23.5 V supply)
%       x_hat(k+1)     = Ad x_hat(k) + Bd delta u(k) + L (delta y(k) - Cd x_hat(k) - Dd delta u(k))
%
%   x_hat0 is the initial estimate of delta x. The estimate is reset to
%   x_hat0 whenever the handle is called with t = 0 (start of a simulation).
%
%   Most of your work will be on modifying this function! (e.g. integral
%   action, an extended Kalman filter, reference tracking)

    x_bar = x_bar(:);           % Ensure column
    y_bar = Cd*x_bar;           % Equilibrium output (the air gap)
    x_hat = x_hat0(:);          % Observer state (kept inside this handle)
    u_max = 0.98*24;            % the H-bridge cannot give more than the 24 V supply

    controller_handle = @updateAndControl;   % Return handle to nested function

    function u_new = updateAndControl(t_sample, y_measured)
        if t_sample == 0
            x_hat = x_hat0(:);  % New simulation: reset the estimate
        end
        % 1. Control from the current estimate, limited to the supply
        u_new = u_bar - K*x_hat;
        u_new = min(max(u_new, -u_max), u_max);
        delta_u = u_new - u_bar;            % what is really applied (for the observer)

        % 2. Observer update for the next sample (predictor form)
        delta_y = y_measured - y_bar;
        x_hat = Ad*x_hat + Bd*delta_u + L*(delta_y - Cd*x_hat - Dd*delta_u);
    end
end
