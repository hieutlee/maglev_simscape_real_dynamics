function dxdt = Maglev_Dynamics(t, x, F_input, student_ID)
%Maglev_Dynamics Defines the "real" nonlinear dynamics of the maglev rig.
%
%   dxdt = Maglev_Dynamics(t, x, F_input, student_ID)
%
%   State Vector:
%       x = [x1; x2; x3]
%           x1 : air gap, pole face to the top of the ball [m] (positive downwards)
%           x2 : ball velocity [m/s] (positive downwards)
%           x3 : coil current [A]
%
%   Input:
%       u  : coil voltage [V], limited by the 24 V H-bridge to +-23.5 V
%
%   This is the plant the controller is tested on. It is more detailed than
%   the simplified model used for design (k x3^2/(x1+z0)^2, L0 + L1/(x1+z0)):
%       * the iron core saturates softly (the force grows slower than x3^2)
%       * the moving ball induces a back-EMF in the coil
%       * the inductance drops as the core saturates
%       * the ball stops against the pole face and the bottom pad
%   plus the personalisation from the student ID (see Maglev_Variation):
%   ball mass and coil resistance a few percent off, and a disturbance force.
%
%   Inputs:
%       t          : Current time (scalar).
%       x          : Current state vector [x1; x2; x3] (3x1).
%       F_input    : Coil voltage. Can be a scalar value or a function handle
%                    expecting inputs (t, x), e.g., F_input = @(t, x) 6.3.
%       student_ID : Student ID for personalising the dynamics (0 = nominal).
%
%   Output:
%       dxdt       : State derivative vector [x1_dot; x2_dot; x3_dot] (3x1).
%
%   Same structure as MSD_Dynamics (EGH445 MSD_RealDynamic example).

% --- Parameters of the rig (same as the digital twin, params/maglev_params.m)
m    = 8.42e-3;     % ball mass [kg]
g    = 9.80665;     % gravity [m/s^2]
b    = 2.2e-6;      % air damping [N s/m]
Km   = 1.9e-5;      % magnetic coupling constant [H m]  (k = Km/2 for small currents)
z0   = 3e-3;        % pole face to the magnet's effective centre [m]
isat = 2.0;         % soft saturation current of the core [A]
Linf = 0.23;        % coil inductance, ball far away [H]
R    = 8.42;        % coil resistance, warm coil [Ohm]
Vmax = 0.98*24;     % H-bridge output limit [V]
gapMax = 35e-3;     % ball resting on the bottom pad [m]

% --- Input Validation (Basic)
if ~isvector(x) || numel(x) ~= 3
    error('State vector x must be a 3-element vector [x1; x2; x3].');
end
x = x(:);
if nargin < 4
    student_ID = 0;
end

% --- Evaluate the input voltage
if isa(F_input, 'function_handle')
    u = F_input(t, x);
else
    u = F_input;
end
u = min(max(u, -Vmax), Vmax);               % the driver cannot exceed the supply

% --- Personalisation
V = Maglev_Variation(student_ID);
m_actual = m*V.massFactor;
R_actual = R*V.RFactor;
d_force  = V.dOffset + V.dAmp*sin(V.dFreq*t);   % disturbance force [N], positive = downwards

% --- Extract States
x1 = x(1); x2 = x(2); x3 = x(3);
gap = max(x1, 0);                            % force law is evaluated at the contact

% --- Magnet with soft core saturation (phi ~ x3^2/2 for small currents)
phi = isat^2*log(cosh(x3/isat));
psi = isat*tanh(x3/isat);
L   = Linf + Km*sech(x3/isat)^2/(gap + z0);
F_magnet = Km*phi/(gap + z0)^2;              % upwards [N]

% --- Stops: pole face (x1 = 0) and bottom pad (x1 = gapMax)
F_stop = 0;
if x1 < 0,      F_stop = -2e5*x1 - 20*x2; end
if x1 > gapMax, F_stop = -2e5*(x1 - gapMax) - 20*x2; end

% --- State Derivatives
x1_dot = x2;
x2_dot = g - b/m_actual*x2 - F_magnet/m_actual + (d_force + F_stop)/m_actual;
x3_dot = (u - R_actual*x3 + Km*psi*x2/(gap + z0)^2)/L;

dxdt = [x1_dot; x2_dot; x3_dot];
end
