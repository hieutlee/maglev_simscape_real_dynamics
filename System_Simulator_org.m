function [T, Y, U_zoh] = System_Simulator(system_dynamics_handle, ...
    initial_state, t_span, control_law_handle, sample_time, student_ID, output_function_handle)
%System_Simulator Simulates a continuous-time system under discrete, ZOH control.
%
%   [T, Y, U_zoh] = System_Simulator(system_dynamics_handle, ...
%       initial_state, t_span, control_law_handle, sample_time, student_ID, output_function_handle)
%
%   Inputs:
%       system_dynamics_handle: Function handle for the continuous system dynamics.
%                               Expected signature: dxdt = f(t, x, u, student_ID)
%                               where u is the control input.
%       initial_state:          Column vector of initial state values x(0).
%       t_span:                 Time interval for simulation, e.g., [t_start, t_end]
%                               or a time vector (its first and last values are used).
%       control_law_handle:     Function handle for the discrete control law.
%                               Expected signature: u = g(t, y)
%                               where y is the system output at sample time t.
%                               A constant (double) is also accepted.
%       sample_time:            Sampling period (Ts) for the discrete controller.
%       student_ID:             Student ID for personalising the dynamics.
%                               It is used to define disturbances, noise, etc.
%       output_function_handle: (Optional) Function handle to compute system output y from state x.
%                               Expected signature: y = h(t, x)
%                               Defaults to y = x, except for Maglev_Dynamics, where
%                               the default output is the air gap measured by the
%                               optical sensor (x1 plus noise). Pass @(t,x)x to give
%                               the controller the full state.
%
%   Outputs:
%       T:      Column vector of the sample times.
%       Y:      Matrix of system outputs at each time in T (each row is y(t)').
%       U_zoh:  Matrix of the piecewise constant ZOH control input applied
%               from each time in T to the next (each row is u(t)').
%
%   The control law is called exactly once per sample, at t = t_start + k*Ts,
%   with the output measured at that instant; its result is held (ZOH) until
%   the next sample. Between samples the plant is integrated with a fixed-step
%   4th-order Runge-Kutta (4 sub-steps per Ts).
%
%   Same interface as the EGH445 MSD_RealDynamic System_Simulator.

    % --- Input Validation & Defaults
    if nargin < 5
        error('Not enough input arguments.');
    end
    if ~isa(system_dynamics_handle, 'function_handle')
        error('system_dynamics_handle must be a function handle.');
    end
    switch class(control_law_handle)
        case 'function_handle'
        case 'double'
            control_law_handle = @(t, y) control_law_handle;
        otherwise
            error('control_law_handle must be a function handle or a constant.');
    end
    if ~isscalar(sample_time) || sample_time <= 0
        error('sample_time (Ts) must be a positive scalar.');
    end
    if nargin < 6 || isempty(student_ID)
        student_ID = 0;
    end
    if ~isscalar(student_ID) || floor(student_ID) ~= student_ID
        error('student_ID must be an integer.');
    end
    if nargin < 7 || isempty(output_function_handle)
        output_function_handle = @(t, x) x;
        if strcmp(func2str(system_dynamics_handle), 'Maglev_Dynamics')
            % Optical gap sensor: about 14 um rms noise, repeatable per student
            V = Maglev_Variation(student_ID);
            rng(V.noiseSeed);
            output_function_handle = @(t, x) x(1) + 14e-6*randn;
        end
    elseif ~isa(output_function_handle, 'function_handle')
        error('output_function_handle must be a function handle.');
    end

    % --- Sample times
    initial_state = initial_state(:);
    t_start = t_span(1);
    t_end   = t_span(end);
    T = (t_start:sample_time:t_end)';
    N = numel(T);

    % --- First sample (sizes of y and u)
    x = initial_state;
    y = output_function_handle(T(1), x);
    u = control_law_handle(T(1), y);
    Y = zeros(N, numel(y));
    U_zoh = zeros(N, numel(u));
    nsub = 4;

    % --- Simulation loop: measure, control, hold, integrate
    for k = 1:N
        if k > 1
            y = output_function_handle(T(k), x);
            u = control_law_handle(T(k), y);
        end
        Y(k, :) = y(:)';
        U_zoh(k, :) = u(:)';
        if k == N, break; end

        h = (T(k+1) - T(k))/nsub;
        tk = T(k);
        for s = 1:nsub
            k1 = system_dynamics_handle(tk,       x,          u, student_ID);
            k2 = system_dynamics_handle(tk + h/2, x + h/2*k1, u, student_ID);
            k3 = system_dynamics_handle(tk + h/2, x + h/2*k2, u, student_ID);
            k4 = system_dynamics_handle(tk + h,   x + h*k3,   u, student_ID);
            x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
            tk = tk + h;
        end
        if any(~isfinite(x))
            warning('System_Simulator: the state became non-finite at t = %.4f s.', T(k+1));
            Y(k+1:end, :) = NaN; U_zoh(k+1:end, :) = NaN;
            break
        end
    end
end
