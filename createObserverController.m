function controller_handle = createObserverController(Ad, Bd, Cd, Dd, L, K, x_hat0, x_bar, u_bar)
%createObserverController Builds YOUR controller: u = Controller(t, y).
%
%   Controller = createObserverController(Ad, Bd, Cd, Dd, L, K, x_hat0, x_bar, u_bar)
%
%   The handle it returns is what System_Simulator (Tier 1) and
%   Twin_Simulator (Tier 2) call once per sample:
%
%       u = Controller(t, y)
%           t : time [s] (0, Ts, 2 Ts, ...; t = 0 at the start of every simulation)
%           y : measured air gap [m] (only the gap is measured, with noise)
%           u : coil voltage [V] (the H-bridge limits it to +-23.5 V)
%
%   TEMPLATE: as given, it returns u = 0, so the ball is NOT held. Your job
%   is to fill in updateAndControl below, for example:
%       1. estimate the full state from y with an observer (gain L)
%       2. compute the control from the estimate (gain K), around u_bar
%       3. update the observer for the next sample with the u you applied
%   and then improve it (integral action, a Kalman filter, ...).
%
%   Variables you create here (like x_hat below) are kept between calls of
%   the handle, so they can hold the observer state. Reset them when
%   t == 0, so every simulation starts fresh.

    x_bar = x_bar(:);           % Equilibrium state (column)
    y_bar = Cd*x_bar;           % Equilibrium output (the air gap)
    x_hat = x_hat0(:);          % Observer state, kept inside this handle

    controller_handle = @updateAndControl;   % Return handle to nested function

    function u_new = updateAndControl(t_sample, y_measured)
        if t_sample == 0
            x_hat = x_hat0(:);  % New simulation: reset the estimate
        end

        % ------------------------------------------------------------------
        % TODO: your controller here.
        % ------------------------------------------------------------------
        u_new = 0;
    end
end
