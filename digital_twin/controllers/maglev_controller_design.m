function C = maglev_controller_design(P, OP)
%MAGLEV_CONTROLLER_DESIGN  Linearise the plant physics at the nominal gap and
%   design the reference (template) controller: a discrete LQR with integral
%   action plus a steady-state Kalman filter, running at the Nucleo control
%   rate with one sample of computation delay. Also produces the optical
%   sensor calibration table used to convert ADC counts to gap.
%
%   The same physics equations as the Simscape Electromagnet component are
%   used, so students can inspect A, B, C to understand the open-loop plant.

c = P.coil; m = P.ball.m; g = P.g; Ts = P.mcu.Ts;
is = c.isat; Km = c.Km; z0 = c.z0;
phi   = @(i) is^2*log(cosh(i/is));
force = @(i,z) Km*phi(i)./(z+z0).^2;
ieq   = @(z) is*acosh(exp(m*g*(z+z0).^2/Km/is^2));   % inverse of force = m g

z = P.gap0; zg = z + z0;
i0 = ieq(z);
dphi = is*tanh(i0/is); ddphi = 1/cosh(i0/is)^2;
G0 = Km/zg;
Lt = c.Linf + G0*ddphi;
Rw = c.R20*(1 + c.alphaCu*(P.Tamb + 10 - c.Tref));       % expect a warm coil
a  = 2*g/zg;                 % unstable stiffness term   [1/s^2]
b  = Km*dphi/zg^2/m;         % force per amp / mass      [m/s^2/A]
cc = G0*dphi/zg/Lt;          % back-EMF coupling         [A/m]
A = [0 1 0; a 0 -b; 0 cc -Rw/Lt];
B = [0; 0; 1/Lt];
Cm = [1 0 0];
% discretise with the voltage input and an acceleration-disturbance input
sd = c2d(ss(A, [B [0;1;0]], Cm, 0), Ts, 'zoh');
Ad = sd.A; Bd = sd.B(:,1); Ga = sd.B(:,2);

% LQR on [x(3); u_prev; xi]   (u computed at k is applied at k+1)
Aa = [Ad Bd zeros(3,1); zeros(1,5); Ts*Cm 0 1];
Ba = [0;0;0;1;0];
Q = diag([1/(0.25e-3)^2, 1/(0.08)^2, 1/(1.5)^2, 0, 1/(0.25e-3*0.15)^2]);
Rr = 1/(6)^2;
K = dlqr(Aa, Ba, Q, Rr);

% Kalman filter on [x(3); u_prev; d], d = unknown acceleration (model
% mismatch, temperature drift of R, sensor calibration error ...).
% Process noise: acceleration and voltage white noise per sample, and a
% random walk on d.  Measurement: gap from the calibrated optical sensor.
Ao = [Ad Bd Ga; zeros(1,5); zeros(1,4) 1];
Bo = [0;0;0;1;0];
Co = [Cm 0 0];
Gw = [Ga Bd zeros(3,1); 0 0 0; 0 0 Ts];
Qn = diag([1.0, 0.5, 50].^2);          % [m/s^2, V, m/s^2/sqrt(s)]
Rn = (14e-6)^2;                        % gap measurement noise [m^2] (17 mm sensor window)
Lk = dlqe(Ao, Gw, Co, Qn, Rn);

C.Ts = Ts; C.gap0 = z; C.i0 = i0; C.v0 = Rw*i0; C.R = Rw; C.Lt = Lt;
C.A = A; C.B = B; C.Cm = Cm; C.Ad = Ad; C.Bd = Bd;
C.Ao = Ao; C.Bo = Bo; C.Co = Co; C.L = Lk; C.Ga = Ga;
C.b = b; C.tauRef = 0.04;   % reference pre-filter time constant [s]
C.K = K;
C.Km = Km; C.z0 = z0; C.isat = is; C.m = m; C.g = g;
C.openLoopPoles = eig(A);
C.closedLoopPolesZ = eig(Aa - Ba*K);
C.tEnable = P.exp.tEnable;
C.xiMax = 2e-4;  % integrator clamp [m s]

% ---- gain schedule over the set-point range (knob limits)
% The plant changes a lot with the gap: at 8.5 mm the force per amp is
% about 3x lower than at 2.5 mm. The same LQR/Kalman design is repeated at
% several operating gaps; the controller blends the nearest two designs
% according to its (filtered) set-point.
gs = linspace(P.ui.gapRange(1)*1e-3 - 0.5e-3, P.ui.gapRange(2)*1e-3 + 0.5e-3, 15);
N = numel(gs);
Sch.gap = gs; Sch.i0 = zeros(1,N); Sch.v0 = zeros(1,N); Sch.b = zeros(1,N);
Sch.K = zeros(N,5); Sch.L = zeros(5,N); Sch.Ao = zeros(5,5,N); Sch.Bo = zeros(5,N);
for k = 1:N
    zk = gs(k); zgk = zk + z0;
    ik = ieq(zk); dk = is*tanh(ik/is); ddk = 1/cosh(ik/is)^2;
    Gk = Km/zgk; Ltk = c.Linf + Gk*ddk;
    ak = 2*g/zgk; bk = Km*dk/zgk^2/m; cck = Gk*dk/zgk/Ltk;
    Ak = [0 1 0; ak 0 -bk; 0 cck -Rw/Ltk]; Bk = [0; 0; 1/Ltk];
    sdk = c2d(ss(Ak, [Bk [0;1;0]], Cm, 0), Ts, 'zoh');
    Adk = sdk.A; Bdk = sdk.B(:,1); Gak = sdk.B(:,2);
    Aak = [Adk Bdk zeros(3,1); zeros(1,5); Ts*Cm 0 1];
    Sch.K(k,:) = dlqr(Aak, Ba, Q, Rr);
    Aok = [Adk Bdk Gak; zeros(1,5); zeros(1,4) 1];
    Gwk = [Gak Bdk zeros(3,1); 0 0 0; 0 0 Ts];
    Sch.L(:,k) = dlqe(Aok, Gwk, Co, Qn, Rn);
    Sch.Ao(:,:,k) = Aok; Sch.Bo(:,k) = Bo;
    Sch.i0(k) = ik; Sch.v0(k) = Rw*ik; Sch.b(k) = bk;
end
C.sched = Sch;

% ---- ADC scaling and limits
C.Vref = P.mcu.Vref; C.nmax = 2^P.mcu.nbits - 1; C.vbusDiv = P.mcu.vbusDiv;
C.ipropiGain = P.drv.Aipropi*P.drv.Ripropi;
C.ntc = P.ntc; C.Tmax = c.Tmax;
C.gapLost = P.ui.gapRange(2)*1e-3 + 2.5e-3; C.gapStuck = 0.25e-3; C.VbusMax = 36;

% ---- optical sensor calibration table (counts -> gap), static, on axis
gaps = linspace(-0.5e-3, 20e-3, 600);
cnt = zeros(size(gaps));
for k = 1:numel(gaps)
    pz = P.zPole - gaps(k) - P.ball.R;
    [~, Iph] = shadow_sensor([P.axisXY(1); P.axisXY(2); pz], OP);
    V = min(OP.Vsat, OP.Rf*(Iph + OP.Iamb + OP.Idark));
    cnt(k) = V/C.Vref*C.nmax;
end
% Usable range: the shadow stops changing once the ball sits wholly inside
% the slit (slope collapses), so cut the table where the slope falls below
% 30 counts/mm. Beyond that the sensor cannot tell gaps apart.
dcdg = gradient(cnt, gaps*1e3);                 % counts per mm (negative)
iEnd = find(gaps > 8e-3 & dcdg > -30, 1);
if isempty(iEnd), iEnd = numel(gaps); end
C.lutGapMax = gaps(iEnd);
use = gaps <= C.lutGapMax;
[cs, ix] = sort(cnt(use));
gu = gaps(use); gs = gu(ix);
keep = [true diff(cs) > 1e-3];
C.lutCounts = cs(keep); C.lutGap = gs(keep);
C.gapLost = min(C.gapLost, C.lutGapMax - 0.2e-3);   % 'ball lost' must be detectable
C.lutCountsRaw = cnt; C.lutGapRaw = gaps;
C.sensorSlope_counts_per_mm = -interp1(gaps, gradient(cnt, gaps), z)*1e-3;

fprintf('Template controller: i0 = %.3f A, v0 = %.2f V, open-loop poles: %s\n', ...
    i0, C.v0, mat2str(C.openLoopPoles.', 4));
fprintf('  max |closed-loop pole| = %.5f,  sensor slope %.0f counts/mm\n', ...
    max(abs(C.closedLoopPolesZ)), C.sensorSlope_counts_per_mm);
end
