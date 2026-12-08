function controller_handle = createObserverController_Solution(Ad, Bd, Cd, Dd, L, K, x_hat0, x_bar, u_bar, f_notch, equilibrium)
%createObserverController_Solution SOLUTION - do not hand out to students.
%   Output-feedback controller: discrete observer + state feedback, with
%   optional integral action (LQI) and an optional notch filter on the sensor.
%
%   Controller = createObserverController_Solution(Ad, Bd, Cd, Dd, L, K, x_hat0, x_bar, u_bar)
%   Controller = createObserverController_Solution(..., f_notch)
%   Controller = createObserverController_Solution(..., f_notch, equilibrium)
%
%   K = Kd       (1x3)  LQR:  delta u(k) = -Kd x_hat(k)
%   K = [Kd Ki]  (1x4)  LQI:  delta u(k) = -Kd x_hat(k) - Ki q(k)
%                             q(k+1)     = q(k) + (r - y(k)),  r = x_bar(1)
%
%   f_notch [Hz] (optional): removes one frequency from the measured gap
%   before the observer and the integrator see it. Use 100 for the room-light
%   flicker (50 Hz mains) that leaks into the optical sensor: it is not ball
%   motion, so the controller should not react to it.
%
%       F(z) = s (1 - 2c z^-1 + z^-2) / (1 - 2rc z^-1 + r^2 z^-2),
%       c = cos(2 pi f_notch Ts), r = 0.995 (about 16 Hz wide), s: gain 1 at DC
%
%   equilibrium (optional): @(r) [x_bar; u_bar], the equilibrium of the design
%   model at the gap r. With it the handle also accepts a set-point,
%   u = Controller(t, y, r): the twin passes the set-point knob (pressing Run
%   in Simulink) or 'refGap' (Twin_Simulator), and the controller then holds
%   the ball at r instead of x_bar(1), with the same gains. Without r it
%   regulates to x_bar(1) as before.
%
%   Returns a handle u = Controller(t, y) for System_Simulator and
%   Twin_Simulator. The observer works on deviations from the equilibrium
%   (delta x = x - x_bar, delta u = u - u_bar, delta y = y - y_bar):
%
%       x_hat(k+1) = Ad x_hat(k) + Bd delta u(k) + L (delta y(k) - Cd x_hat(k) - Dd delta u(k))
%
%   u is limited to the +-23.5 V supply; the observer is fed the limited u,
%   and the integrator stops while u is limited (anti-windup). x_hat, q and
%   the filter are reset when the handle is called with t = 0.

    Ts = 1e-4;                  % controller sample time [s]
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

    % Notch filter coefficients (bN = 1, aN = 1 means no filter)
    if nargin < 11, equilibrium = []; end
    if nargin < 10 || isempty(f_notch)
        bN = [1 0 0]; aN = [1 0 0];
    else
        c = cos(2*pi*f_notch*Ts); r = 0.995;
        aN = [1, -2*r*c, r^2];
        bN = [1, -2*c, 1] * sum(aN)/(2 - 2*c);   % gain 1 at DC
    end
    e_old = [0 0];              % last two filter inputs  (delta y)
    f_old = [0 0];              % last two filter outputs (filtered delta y)

    controller_handle = @updateAndControl;   % Return handle to nested function

    function u_new = updateAndControl(t_sample, y_measured, r)
        if t_sample == 0
            x_hat = x_hat0(:);  % New simulation: reset the estimate,
            q = 0;              % the integrator
            e_old = [0 0];      % and the filter
            f_old = [0 0];
        end
        % 0. Operating point: x_bar(1), or the set-point r if one is given
        if nargin >= 3 && ~isempty(equilibrium)
            xu = equilibrium(r);
            y_op = r; u_op = xu(4);
        else
            y_op = y_bar; u_op = u_bar;
        end

        % 1. Filter the measured gap (deviation from the set-point)
        e = y_measured - y_op;
        delta_y = bN(1)*e + bN(2)*e_old(1) + bN(3)*e_old(2) - aN(2)*f_old(1) - aN(3)*f_old(2);
        e_old = [e e_old(1)];
        f_old = [delta_y f_old(1)];

        % 2. Control from the current estimate and integrator, limited to the supply
        u_free = u_op - Kd*x_hat - Ki*q;
        u_new = min(max(u_free, -u_max), u_max);
        delta_u = u_new - u_op;            % what is really applied (for the observer)

        % 3. Integrator (anti-windup: hold it while the supply is saturated)
        if u_new == u_free
            q = q - delta_y;
        end

        % 4. Observer update for the next sample (predictor form)
        x_hat = Ad*x_hat + Bd*delta_u + L*(delta_y - Cd*x_hat - Dd*delta_u);
    end
end
