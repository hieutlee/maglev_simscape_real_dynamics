clear all; close all;

%% You MUST define those variables such that the protected model works
student_ID = 0;             % TODO: your student ID (0 = nominal plant)

%% Parameters (simplified design model)
% The "real" plant (Maglev_Dynamics, Twin_Simulator) is more detailed than
% this model and is personalised by your student ID: your controller must
% cope with the difference.
m  = 8.42e-3;   % ball mass [kg]
g  = 9.81;      % gravity [m/s^2]
b  = 2.2e-6;    % air damping [N s/m]
k  = 9.5e-6;    % magnet force constant [N m^2/A^2]
R  = 8.42;      % coil resistance [Ohm]
L0 = 0.23;      % coil inductance, ball far away [H]
L1 = 1.9e-5;    % inductance added by the ball [H m]
z0 = 3e-3;      % pole face to the magnet's effective centre [m]

%% Equilibrium Points
% x1 = air gap [m] (positive downwards), x2 = velocity [m/s], x3 = coil current [A], u = coil voltage [V]
x1_bar = 5e-3;  % chosen air gap [m]

syms x1 x2 x3 u real
x_dot_1 = x2;
x_dot_2 = g - b/m*x2 - k/m*x3^2/(x1 + z0)^2;
x_dot_3 = (-R*x3 + u)/(L0 + L1/(x1 + z0));

eq = subs([x_dot_1; x_dot_2; x_dot_3], x1, x1_bar);
sol = solve(eq == 0, [x2, x3, u]);
i_pos = find(double(sol.x3) > 0, 1);              % the current must pull the ball up
x_bar = double([x1_bar; sol.x2(i_pos); sol.x3(i_pos)]);
u_bar = double(sol.u(i_pos));

%% Linearisation
A = jacobian([x_dot_1; x_dot_2; x_dot_3], [x1; x2; x3]);
Ae = double(subs(A, [x1; x2; x3; u], [x_bar; u_bar]));
Be = double(subs(jacobian([x_dot_1; x_dot_2; x_dot_3], u), [x1; x2; x3; u], [x_bar; u_bar]));
Ce = [1 0 0];
De = 0;

Maglev_Linearised = ss(Ae, Be, Ce, De);
eig(Ae)     % one positive pole: the open loop is unstable

%% Open-loop simulation - Initial Conditions
Ts = 1e-4; % Sampling Time [s] (the NUCLEO-G474RE runs the loop at 10 kHz; the twin calls your controller at this rate)
t = 0:Ts:0.08;
ut = zeros(size(t));
x0 = [0.1e-3; 0; 0] + x_bar;    % ball released 0.1 mm below the equilibrium
delta_x0 = x0 - x_bar;

% Linearised System
ylin = lsim(Maglev_Linearised, ut, t, delta_x0) + x_bar(1); % + x_bar(1) to recover the absolute gap

% Nonlinear System ("real" plant, personalised by your student ID)
F_input = @(t, x) u_bar;
[t, x] = ode45(@(t, x) Maglev_Dynamics(t, x, F_input, student_ID), t, x0);
y = x(:,1);
f1 = figure(1);clf;
plot(t, 1e3*y, 'b', t, 1e3*ylin, 'c') % plotting linearised system for comparison
xlabel('Time (seconds)')
ylabel('Air gap (mm)')
title('Nonlinear vs linearised Simulation Results')
legend('Nonlinear', 'Linear')

%% Control Design
% Discretisation
sysD = c2d(Maglev_Linearised, Ts, 'zoh');
G = sysD.A; H = sysD.B; C = sysD.C; D = sysD.D;

% Controllability Check
Ctrb = ctrb(G,H);
rank(Ctrb)

% TODO: design the state-feedback gain Kd (1x3), e.g. with dlqr or place.
Kd = zeros(1, 3);

%% Observer Design
% Observability Check
Obsv = obsv(G,C);
rank(Obsv)

% TODO: design the observer gain Ld (3x1), e.g. with place or a Kalman filter.
Ld = zeros(3, 1);

%% Combine Controller + Observer (Tier 1: System_Simulator)
t = 0:Ts:0.3;
x0 = [1e-3; 0; 0] + x_bar;      % ball released 1 mm below the equilibrium
x_hat0 = [0; 0; 0];             % initial estimate of delta x
Controller = createObserverController(G, H, C, D, Ld, Kd, x_hat0, x_bar, u_bar); % Most of your work will be on modifying this function!
[t_sim, y_sim, u_sim] = System_Simulator(@Maglev_Dynamics, x0, t, Controller, Ts, student_ID);

f2 = figure(2);clf;
subplot(211)
plot(t_sim, 1e3*y_sim, 'b'); hold on
yline(1e3*x_bar(1), 'k--'); hold off
ylabel('Air gap (mm)')
title('Tier 1: your controller on System\_Simulator')
legend(["Measured gap", "Equilibrium x\_bar(1)"])
subplot(212)
stairs(t_sim, u_sim, 'r')
xlabel('Time (seconds)'); ylabel('Coil voltage (V)')

%% Digital Twin (Tier 2: the full rig)
% The same controller handle on the Simulink / Simscape digital twin. The
% piston holds the ball at x_bar(1) when the controller starts and drops away
% at t = 0.6 s. The 3D window shows what the ball does.
Controller = createObserverController(G, H, C, D, Ld, Kd, x_hat0, x_bar, u_bar);
[t_twin, y_twin, u_twin] = Twin_Simulator(Controller, student_ID, 'refGap', x_bar(1));
% Psst... once your ball floats, the twin has a twin. Add
% 'model', 'maglev_digital_twin_easter_egg' to the call above, then zoom out.

f3 = figure(3);clf;
subplot(211)
plot(t_twin, 1e3*y_twin, 'b'); hold on
yline(1e3*x_bar(1), 'k--'); xline(0.6, 'k:', 'piston drops away'); hold off
ylabel('Air gap (mm)')
title('Tier 2: your controller on the digital twin')
legend(["Measured gap", "Equilibrium x\_bar(1)"])
subplot(212)
stairs(t_twin, u_twin, 'r')
xlabel('Time (seconds)'); ylabel('Coil voltage (V)')
