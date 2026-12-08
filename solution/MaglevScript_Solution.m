%% SOLUTION - do not hand out to students
% Worked solution of MaglevScript.m: LQR, then LQI (integral action) with a
% Luenberger observer,
% tested on System_Simulator (Tier 1) and Twin_Simulator (Tier 2).
clear all; close all;
addpath(fileparts(fileparts(mfilename('fullpath'))));   % simulators in the folder above

%% You MUST define those variables such that the protected model works
student_ID = 10383786;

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

% The same equilibrium at any gap r (lets the controller follow a set-point,
% e.g. the set-point knob when you press Run in Simulink): [x_bar; u_bar]
equilibrium = @(r) [r; 0; sqrt(m*g/k)*(r + z0); R*sqrt(m*g/k)*(r + z0)];

%% Linearisation
A = jacobian([x_dot_1; x_dot_2; x_dot_3], [x1; x2; x3]);
Ae = double(subs(A, [x1; x2; x3; u], [x_bar; u_bar]));
Be = double(subs(jacobian([x_dot_1; x_dot_2; x_dot_3], u), [x1; x2; x3; u], [x_bar; u_bar]));
Ce = [1 0 0];
De = 0;

Maglev_Linearised = ss(Ae, Be, Ce, De);
eig(Ae)     % one positive pole: the open loop is unstable

%% Open-loop simulation - Initial Conditions
Ts = 1e-4; % Sampling Time [s] (the NUCLEO-G474RE runs the loop at 10 kHz)
t = 0:Ts:0.08;
ut = zeros(size(t));
x0 = [0.1e-3; 0; 0] + x_bar;    % ball released 0.1 mm below the equilibrium
delta_x0 = x0 - x_bar;

% Linearised System
ylin = lsim(Maglev_Linearised, ut, t, delta_x0) + x_bar(1); % + x_bar(1) to recover the absolute gap
f1 = figure(1);clf;
plot(t, 1e3*ylin, 'r')
legend('Linear')
xlabel('Time (seconds)')
ylabel('Air gap (mm)')

% Nonlinear System ("real" plant, personalised by your student ID)
F_input = @(t, x) u_bar;
[t, x] = ode45(@(t, x) Maglev_Dynamics(t, x, F_input, student_ID), t, x0);
y = x(:,1);
f2 = figure(2);clf;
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

% LQR (Bryson's rule: 0.25 mm, 0.08 m/s, 1.5 A, 6 V are "equally bad")
Q = diag([1/(0.25e-3)^2, 1/0.08^2, 1/1.5^2]);
Rw = 1/6^2;
Kd = dlqr(G, H, Q, Rw);

% Linearised Closed-loop System
t = 0:Ts:0.3;
ut = zeros(size(t));
x0 = [1e-3; 0; 0] + x_bar;      % ball released 1 mm below the equilibrium
delta_x0 = x0 - x_bar;
Maglev_Linearised_ClosedLoop = ss(G-H*Kd, 0*H, eye(3), zeros(3,1), Ts); % 0*H to retain size of H
xlinCL = lsim(Maglev_Linearised_ClosedLoop, ut, t, delta_x0);
ylinCL = C*xlinCL' + x_bar(1);
ulinCL = -Kd*xlinCL' + u_bar;

f3 = figure(3);clf;
subplot(211); plot(t, 1e3*ylinCL, 'c'); ylabel('Air gap (mm)')
title('Linearised Model Simulation (state-feedback control)')
subplot(212); stairs(t, ulinCL, 'm'); ylabel('Coil voltage (V)'); xlabel('Time (seconds)')

% Nonlinear Closed-loop System
Controller = @(t, x) -Kd*(x-x_bar) + u_bar;
[t_cl, x_cl, u_cl] = System_Simulator(@Maglev_Dynamics, x0, t, Controller, Ts, student_ID, @(t,x)x);
% By adding @(t,x)x as the last parameter, you allow the controller to
% access x directly, the Simulator also outputs x instead of y

y_cl = x_cl(:,1);
f4 = figure(4);clf;
subplot(211)
plot(t_cl, 1e3*y_cl, 'b'); hold on
plot(t, 1e3*ylinCL, 'c--'); hold off
ylabel('Air gap (mm)')
title('Nonlinear Simulation (state-feedback control)')
legend(["NL Position", "L Position"])
subplot(212)
stairs(t_cl, u_cl, 'r'); hold on
stairs(t, ulinCL, 'm--'); hold off
xlabel('Time (seconds)'); ylabel('Coil voltage (V)')
legend(["NL Control", "L Control"])

%% Output-feedback Control
[t_cl, y_cl, u_cl] = System_Simulator(@Maglev_Dynamics, x0, t, Controller, Ts, student_ID);
% Without @(t,x)x the Simulator only gives the controller the measured
% output y (the noisy air gap). The full-state controller u = -Kd*(x - x_bar)
% then uses the wrong signal and the ball is lost: an observer is needed.

f5 = figure(5);clf;
subplot(211)
plot(t_cl, 1e3*y_cl, 'b', t, 1e3*ylinCL, 'c') % plotting linearised system for comparison
xlabel('Time (seconds)')
ylabel('Air gap (mm)')
title('Output feedback with the state-feedback law (fails)')
legend('Nonlinear', 'Linear')
subplot(212)
stairs(t_cl, u_cl, 'r'); hold on
stairs(t, ulinCL, 'm')
legend(["NL Control", "L Control"])
hold off

%% Observer Design
% Observability Check
Obsv = obsv(G,C);
rank(Obsv)
% Observer poles: 2x faster than the state-feedback closed loop. Faster
% observers trust the noisy sensor more and make the coil voltage chatter.
p_cl = log(eig(G - H*Kd))/Ts;           % closed-loop poles in continuous time
Ld = place(G', C', exp(2*p_cl*Ts))';

%% Combine Controller + Observer (LQR)
x_hat0 = [0; 0; 0];                     % initial estimate of delta x (the ball is not seen yet)
delta_x_hat0 = x_hat0;
Controller = createObserverController_Solution(G, H, C, D, Ld, Kd, x_hat0, x_bar, u_bar);
[t_sim, y_sim, u_sim] = System_Simulator(@Maglev_Dynamics, x0, t, Controller, Ts, student_ID);
y_sim_lqr = y_sim;                      % kept for the LQR vs LQI comparison

% Simulate Linearised Model with Observer
LinControllerObserverDynMatrix = [G-H*Kd H*Kd; zeros(3,3) G - Ld*C];
Maglev_Linearised_ClosedLoop_Obsv = ss(LinControllerObserverDynMatrix, zeros(6,1), eye(6), zeros(6,1), Ts);
xlinCLobsv = lsim(Maglev_Linearised_ClosedLoop_Obsv, ut, t, [delta_x0; delta_x0-delta_x_hat0]);
ylinCLobsv = C*xlinCLobsv(:,1:3)' + x_bar(1);
ulinCLobsv = -Kd*(xlinCLobsv(:,1:3) - xlinCLobsv(:,4:6))' + u_bar;

f6 = figure(6);clf;
subplot(211)
plot(t_sim, 1e3*y_sim, 'b'); hold on
plot(t, 1e3*ylinCLobsv, 'c'); hold off
ylabel('Air gap (mm)')
title('Observer-based output feedback')
legend(["NL Position (measured)", "L Position"])

subplot(212)
stairs(t_sim, u_sim, 'r'); hold on
stairs(t, ulinCLobsv, 'm')
xlabel('Time (seconds)'); ylabel('Coil voltage (V)')
legend({"NL Control", "L Control"})
hold off

%% Optimal Controller and Integral Action (LQI)
% The real plant differs from the design model (core saturation, back-EMF,
% and the student-ID variations: mass, coil resistance, a disturbance force),
% so u_bar is not exactly the voltage that holds the ball and the LQR above
% settles a little away from x_bar(1). Integrating the gap error removes it.
%
% Augmented state z = [delta x; q], with q(k+1) = q(k) + (r - y(k)):
Gz = [G zeros(3,1);
      -C 1];
Hz = [H; 0];
Qz = diag([1/(0.25e-3)^2, 1/0.08^2, 1/1.5^2, (Ts/(0.25e-3*0.15))^2]);  % penalize state + integral error
Kz = dlqr(Gz, Hz, Qz, Rw);      % full gain: Kz = [Kd Ki]
Kd_lqi = Kz(1:3);
Ki = Kz(4);
max(abs(eig(Gz - Hz*Kz)))       % < 1: stable

%% Combine Controller + Observer (LQI), and compare with LQR
% Longer run, so the steady-state error and the slow disturbance are visible.
t = 0:Ts:1.0;
Controller = createObserverController_Solution(G, H, C, D, Ld, Kz, x_hat0, x_bar, u_bar);
[t_lqi, y_lqi, u_lqi] = System_Simulator(@Maglev_Dynamics, x0, t, Controller, Ts, student_ID);
Controller = createObserverController_Solution(G, H, C, D, Ld, Kd, x_hat0, x_bar, u_bar);
[t_lqr, y_lqr, u_lqr] = System_Simulator(@Maglev_Dynamics, x0, t, Controller, Ts, student_ID);

f7 = figure(7);clf;
subplot(211)
plot(t_lqr, 1e3*y_lqr, 'Color', [0.6 0.6 0.6]); hold on
plot(t_lqi, 1e3*y_lqi, 'b');
yline(1e3*x_bar(1), 'k--'); hold off
ylim(1e3*x_bar(1) + [-1 1.5])
ylabel('Air gap (mm)')
title('LQR vs LQI with observer (System\_Simulator)')
legend(["LQR + observer", "LQI + observer", "Set-point x\_bar(1)"])
subplot(212)
stairs(t_lqi, u_lqi, 'r')
xlabel('Time (seconds)'); ylabel('Coil voltage (V)')
legend("LQI Control")

w = t_lqi > 0.6;                % after the start-up transient
fprintf('Tier 1 steady state (0.6-1 s): LQR %.1f um off, LQI %.1f um off the set-point\n', ...
    1e6*(mean(y_lqr(w)) - x_bar(1)), 1e6*(mean(y_lqi(w)) - x_bar(1)));

%% Digital Twin (the full rig)
% The same LQI controller handle on the Simulink / Simscape digital twin. The
% piston holds the ball at x_bar(1) when the controller starts and drops away
% at t = 0.6 s; the 3D window shows the ball.
Controller = createObserverController_Solution(G, H, C, D, Ld, Kz, [0; 0; 0], x_bar, u_bar);
[t_twin, y_twin, u_twin, out_twin] = Twin_Simulator(Controller, student_ID, 'refGap', x_bar(1));

%% Notch Filter for the Room-Light Flicker
% On the twin the coil voltage above buzzes at exactly 100 Hz. The optical
% sensor also sees the room lights, which flicker at 100 Hz (50 Hz mains):
% the measured gap wobbles, the ball does not (it is far too heavy to follow
% 100 Hz). The controller chases a wobble that is not there.
[Yf, fr] = periodogram(y_twin(t_twin > 1.5) - mean(y_twin(t_twin > 1.5)), [], [], 1/Ts);
[~, iPk] = max(Yf(fr > 50 & fr < 500)); fr5 = fr(fr > 50 & fr < 500);
fprintf('Largest peak in the measured gap (50-500 Hz): %.1f Hz\n', fr5(iPk));
%
% A notch filter on y removes that one frequency and keeps the slow ball
% motion the controller needs. It is narrow (r = 0.995, about 16 Hz wide), so
% the phase lost near the 24 Hz loop crossover is small (about 2 degrees).
% A low-pass filter would also remove it but add far more lag; a high-pass
% filter would remove the ball motion itself. An internal model at 100 Hz
% would be wrong here: it would shake the ball to cancel a sensor error.
f_notch = 100;                          % [Hz]
Controller = createObserverController_Solution(G, H, C, D, Ld, Kz, [0; 0; 0], x_bar, u_bar, f_notch, equilibrium);
[t_tn, y_tn, u_tn, out_tn] = Twin_Simulator(Controller, student_ID, 'refGap', x_bar(1));

% True gap (what the ball really did), from the twin's logs
gt = out_tn.logsout.getElement('gap_true').Values;
y_true = squeeze(gt.Data);

f8 = figure(8);clf;
subplot(211)
plot(t_twin, 1e3*y_twin, 'Color', [0.6 0.6 0.6]); hold on
plot(t_tn, 1e3*y_tn, 'b');
yline(1e3*x_bar(1), 'k--'); xline(0.6, 'k:', 'piston drops away'); hold off
ylim(1e3*x_bar(1) + [-1 1])
ylabel('Measured air gap (mm)')
title('Digital twin: LQI + observer, without and with the 100 Hz notch')
legend(["Without notch", "With notch", "Set-point x\_bar(1)"])
subplot(212)
stairs(t_twin, u_twin, 'Color', [1 0.6 0.6]); hold on
stairs(t_tn, u_tn, 'r'); hold off
xlabel('Time (seconds)'); ylabel('Coil voltage (V)')
legend(["Without notch", "With notch"])

w0 = t_twin > 1.5; w1 = t_tn > 1.5;
fprintf('Twin steady state (1.5-4 s):\n');
fprintf('  without notch: %.1f um off, measured gap %.1f um rms, u ripple %.2f V rms\n', ...
    1e6*(mean(y_twin(w0)) - x_bar(1)), 1e6*std(y_twin(w0)), std(u_twin(w0)));
fprintf('  with notch:    %.1f um off, measured gap %.1f um rms, u ripple %.2f V rms\n', ...
    1e6*(mean(y_tn(w1)) - x_bar(1)), 1e6*std(y_tn(w1)), std(u_tn(w1)));
wt = gt.Time > gt.Time(end) - 2.5;
fprintf('  true gap with notch: %.1f um rms (the ball itself)\n', 1e6*std(y_true(wt)));

%% Run Button in Simulink (optional, for demonstrations)
% Twin_Simulator hands the controller to the twin only for its own run. To
% press Run in Simulink instead, hand it over once more:
twin_controller_call('set', {Controller, Ts});
% then open digital_twin/maglev_digital_twin.slx, press Run, and press Start
% levitation on the control panel. This Controller takes the set-point as a
% third input, so the knob moves the ball (2 to 9.5 mm), before and during
% levitation; Finish & catch ends the run.
