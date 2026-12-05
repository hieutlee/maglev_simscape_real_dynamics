function [duty, en, dbg] = solution_lqi_ekf_controller(adc, refGap, t, C)
%SOLUTION_LQI_EKF_CONTROLLER  LQI + Extended Kalman Filter from the solution
%   notebook (notebooks/Solutions_up_to_LQI.mlx), running on the digital
%   twin exactly as it would on the NUCLEO-G474RE: called every C.Ts with raw
%   ADC counts, returns the PWM duty and the driver enable.
%
%   Gains and model constants come from controllers/solution_gains.mat
%   (saved by the notebook) via C.solution. Select it with
%   run_maglev('controller','lqi').
%
%   Per sample:
%     1. read the gap from the optical sensor (calibration table, clamped)
%     2. EKF correction with the measured gap
%     3. LQI law  u = -Kd (x_hat - x_bar(r)) - Ki q + u_bar(r)
%        re-centred on the equilibrium of the current set-point r
%     4. integrator q <- q + (r - y), frozen while the supply saturates
%     5. EKF prediction with the nonlinear model and the voltage that is
%        actually applied during this sample (one-sample computation delay)
%#codegen
persistent x_hat P q u_prev mode tBad
if isempty(x_hat)
    x_hat = zeros(3,1); P = eye(3); q = 0; u_prev = 0; mode = 0; tBad = 0;
end
G = C.solution; p = G.p; Ts = C.Ts;
duty = 0; en = 0;

% ---------------- measurements
cPos = min(max(adc(1), C.lutCounts(1)), C.lutCounts(end));
y = interp1(C.lutCounts, C.lutGap, cPos, 'linear');           % gap [m]
vb = max(adc(4)*C.Vref/C.nmax/C.vbusDiv, 5);                  % supply [V]
vn = min(max(adc(3)*C.Vref/C.nmax, 1e-3), C.Vref - 1e-3);
Tw = 1/(1/298.15 + log(C.ntc.Rdiv*vn/(C.Vref - vn)/C.ntc.R25)/C.ntc.B);

% ---------------- start / reset / faults
if t < 0 || ~G.valid
    mode = 0; tBad = 0;                       % rig not started (or no gains): stay off
elseif mode == 0 && t >= C.tEnable
    mode = 1; x_hat = [y; 0; 0]; P = G.P0; q = 0; u_prev = 0; tBad = 0;
end
if mode == 1
    if y > C.gapLost, tBad = tBad + Ts; else, tBad = 0; end
    if tBad > 0.03 || Tw > C.Tmax, mode = 2; end          % ball lost / overheating: off
end

if mode == 1
    % ---------- 2. EKF correction (measurement y = x1 + noise)
    S = P(1,1) + G.Rk;
    Kf = P(:,1)/S;
    x_hat = x_hat + Kf*(y - x_hat(1));
    P = (eye(3) - Kf*[1 0 0])*P;
    % ---------- 3. LQI about the equilibrium of the current set-point
    r = refGap;
    x3_r = (r + p.z0)*sqrt(p.m*p.g/p.k);      % magnet force = weight at gap r
    x_r = [r; 0; x3_r];
    u_r = p.R*x3_r;
    u = -G.Kd*(x_hat - x_r) - G.Ki*q + u_r;
    % ---------- 4. supply limit and integrator (anti-windup)
    uMax = 0.98*vb;
    sat = abs(u) >= uMax;
    u = min(max(u, -uMax), uMax);
    if ~sat
        q = q + (r - y);
    end
    duty = u/vb;
    en = 1;
    % ---------- 5. EKF prediction with the applied voltage (one-sample delay)
    F = eye(3) + Ts*Maglev_Jacobian(x_hat, u_prev, p);
    x_hat = rk4(x_hat, u_prev, Ts, p);
    P = F*P*F' + G.Qk;
    u_prev = u;
end
dbg = [x_hat; NaN; Tw - 273.15; mode; q];
end

function x_dot = Maglev_Dynamics(x, u, p)
% Simplified model of the notebook: x = [x1 gap; x2 velocity; x3 current]
x1 = x(1); x2 = x(2); x3 = x(3);
L = p.L0 + p.L1/(x1 + p.z0);
x_dot = [x2;
         p.g - p.b/p.m*x2 - p.k/p.m*x3^2/(x1 + p.z0)^2;
         (-p.R*x3 + u)/L];
end

function x = rk4(x, u, Ts, p)
dx1 = Maglev_Dynamics(x, u, p);
dx2 = Maglev_Dynamics(x + Ts/2*dx1, u, p);
dx3 = Maglev_Dynamics(x + Ts/2*dx2, u, p);
dx4 = Maglev_Dynamics(x + Ts*dx3, u, p);
x = x + Ts/6*(dx1 + 2*dx2 + 2*dx3 + dx4);
end

function A = Maglev_Jacobian(x, u, p)
% The notebook's A matrix evaluated at the estimate (EKF prediction)
x1 = x(1); x3 = x(3);
L = p.L0 + p.L1/(x1 + p.z0);
A = [ 0,                                           1,          0;
      2*p.k*x3^2/(p.m*(x1 + p.z0)^3),             -p.b/p.m,   -2*p.k*x3/(p.m*(x1 + p.z0)^2);
      p.L1*(-p.R*x3 + u)/((x1 + p.z0)^2*L^2),      0,         -p.R/L];
end
