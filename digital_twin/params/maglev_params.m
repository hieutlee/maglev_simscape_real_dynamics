function P = maglev_params()
%MAGLEV_PARAMS  Physical, electrical, optical and geometric parameters of the
%   Maglev Teaching Demonstrator digital twin (Revision 2 hardware list).
%
%   All values are SI unless the field name ends in _mm. Items that the
%   hardware list marks "Provisional" or "Selection pending" are flagged with
%   [PROVISIONAL] and must be replaced with measured data once the part is
%   chosen (fitting tools: tools/fit_electromagnet.m and tools/fit_optical_sensor.m in the maglev_simscape repo).
%
%   World frame: origin at the centre of the top face of the base plate,
%   +Z up, +Y towards the back of the rig, +X to the right (student view).

P = struct();

%% ------------------------------------------------------------------ general
P.g      = 9.80665;          % gravity [m/s^2]
P.Tamb   = 273.15 + 25;      % lab ambient temperature [K]
P.rhoAir = 1.18;             % air density [kg/m^3]
P.muAir  = 1.85e-5;          % air dynamic viscosity [Pa s]

%% --------------------------------------------------------- layout (mm, world)
G.axisX = 0;   G.axisY = -35;           % levitation (tube/coil) axis
G.plate = [300 250 6];                  % M01 base plate L x W x t
G.vslotX = [-90 90]; G.vslotY = 20;     % M02 vertical extrusion centres
G.vslotLen = 250;                       % M02 length
G.crossLen = 200; G.crossZ = 250;       % M03 sits on top of the verticals
G.bracketZ = [270 276];                 % M04 aluminium hanger plate
G.spacerZ  = [266 270];                 % steel thermal spacer under hanger
G.bobTopFl = [263.5 266];               % bobbin top flange
G.windZ    = [213.5 263.5];             % winding length 50 mm
G.bobBotFl = [211 213.5];               % bobbin bottom flange
G.poleZ    = 207;                       % pole face (core protrudes 4 mm)
G.coreR    = 9.5;                       % core radius (19 mm soft iron)
G.windRi   = 11.0;  G.windRo = 30.5;    % winding radii
G.flangeR  = 32;                        % bobbin flange radius
G.tubeZ    = [59 209];                  % M05 polycarbonate tube (150 mm)
G.tubeRi   = 50.8/2; G.tubeRo = 57/2;   % 3.1 mm wall
G.pedZ     = [0 67];                    % 3D printed pedestal
G.pedFloor = 59;                        % tube seat floor (recess 8 mm)
G.plateLoZ = [95 101];                  % M06 lower retaining plate
G.plateHiZ = [150 156];                 % M06 upper retaining plate
G.enclosure = [-145 5 40 122 0 48];     % M11 [x0 x1 y0 y1 z0 z1]
G.benchZ   = -18;                       % bench top under the rubber feet
G.wallY    = 372;                       % lab wall face behind the bench
G.gpoXZ    = [0 160];                   % double switched outlet (AS/NZS 3112) centre
G.gpo1XZ   = [185 160];                 % spare single outlet
G.estopPos = [104 -86 61];              % stop mushroom rest position (moving body frame)
G.estopTravel = 5;                      % mushroom stroke when latched down [mm]
G.rulerAng = -60;  G.rulerR = 39;       % gap ruler: bearing [deg] and radius from the axis
G.rulerZ   = [156 211];
P.geom = G;

%% ------------------------------------------------------------- steel ball E03
B.R    = 12.7e-3/2;          % radius [m]
B.m    = 8.42e-3;            % mass from hardware list [kg] (re-weigh on S06)
B.I    = 2/5*B.m*B.R^2;      % solid sphere inertia [kg m^2]
B.E    = 210e9;  B.nu = 0.30;% AISI 52100
B.Cd   = 0.47;               % drag coefficient (sphere, Re ~ 1e3)
P.ball = B;

%% ------------------------------------------------------- operating point
P.gap0 = 5e-3;                               % nominal air gap [m]
P.zPole = G.poleZ*1e-3;                      % pole face height [m]
P.zBall0 = P.zPole - P.gap0 - B.R;           % ball centre at nominal gap [m]
P.ball0_xy = [0.15e-3, -0.10e-3];            % initial lateral offset from the axis [m]
P.axisXY = [G.axisX G.axisY]*1e-3;           % levitation axis in world [m]

%% ------------------------------------------- electromagnet E02 [PROVISIONAL]
% Design-intent coil "EM-1400": 1400 turns of 0.71 mm (AWG 21.5) grade-2
% enamelled copper on a 19 mm low-carbon-steel core, 50 mm winding length.
% The magnetic constants below are design estimates. Replace them with
% values fitted to measured force-gap-current data (tools/fit_electromagnet.m in the maglev_simscape repo).
C.N       = 1400;
C.dWire   = 0.71e-3;
C.rMean   = (G.windRi + G.windRo)/2*1e-3;
C.lenWire = C.N*2*pi*C.rMean;                      % [m]
C.Acu     = pi/4*C.dWire^2;
C.rhoCu20 = 1.724e-8;                              % [Ohm m] at 20 degC
C.R20     = C.rhoCu20*C.lenWire/C.Acu;             % ~7.6 Ohm
C.alphaCu = 3.93e-3;                               % [1/K]
C.Tref    = 273.15 + 20;
C.mCu     = 8960*C.lenWire*C.Acu;                  % copper mass [kg]
C.Linf    = 0.23;      % [H]   inductance with the ball far away [PROVISIONAL]
C.Km      = 1.90e-5;   % [H m] gap coupling constant            [PROVISIONAL]
C.z0      = 3.0e-3;    % [m]   effective pole offset            [PROVISIONAL]
C.isat    = 2.0;       % [A]   soft saturation current          [PROVISIONAL]
C.sigR    = 8.0e-3;    % [m]   radial field decay length        [PROVISIONAL]
C.Tmax    = 273.15 + 120;   % winding limit used by the safety logic (class 155 wire)
P.coil = C;

%% -------------------------------------------- coil thermal network
Th.Cw   = C.mCu*385 + 0.02*1500;      % winding + nylon bobbin [J/K]
Th.Ccore= 7850*pi*(G.coreR*1e-3)^2*0.063*490;  % core [J/K]
Th.Cfr  = 0.35*900;                   % hanger + cross member share [J/K]
Th.Rwc  = 1.5;                        % winding -> core through bobbin [K/W]
Th.Rcf  = 2.5;                        % core -> hanger contact [K/W]
Th.Aw   = 2*pi*G.windRo*1e-3*0.050 + 2*pi*((G.flangeR*1e-3)^2-(11e-3)^2);
Th.hw   = 12;                         % natural convection + radiation [W/m^2K]
Th.Afr  = 0.06;  Th.hfr = 8;
Th.Ccore = max(Th.Ccore, 30);
P.therm = Th;

%% ------------------------------------------------ winding NTC E10
N.R25 = 10e3;  N.B = 3950;  N.Rdiv = 10e3;  N.tau = 4.0;  % bead thermal lag [s]
P.ntc = N;

%% ------------------------------------------- DRV8874 driver carrier E04
D.Rds    = 0.20;        % HS + LS on-resistance [Ohm]
D.Vf     = 0.80;        % body-diode forward voltage [V]
D.Itrip  = 2.1;         % current regulation threshold (VREF / (A_IPROPI R_IPROPI)) [A]
D.dItrip = 0.05;
D.Aipropi= 450e-6;      % IPROPI current mirror gain [A/A]
D.Ripropi= 2490;        % carrier IPROPI resistor [Ohm] -> 1.12 V/A
D.Iq     = 3e-3;        % quiescent current [A]
D.Vuvlo  = 4.3;         % undervoltage lockout [V]
D.Vabsmax= 40;          % absolute maximum VM [V]
D.fpwm   = 20e3;        % PWM frequency [Hz]
D.Cbulk  = 470e-6; D.ESR = 0.08;   % bulk capacitor on the interface board
P.drv = D;

%% ------------------------------------------------ supply E07 + fuse E12
S.Vset = 24;  S.Rout = 0.05;  S.Ilim = 2.7;  S.Rcc = 50;  S.Rsink = 1e5;
S.Cout = 1000e-6;  S.ESR = 0.05;
S.Rcable = 0.06;                    % supply lead resistance [Ohm]
P.psu = S;
F.Rcold = 0.035;  F.Irated = 3.15;  F.I2t = 25;  % T3.15A 5x20 mm slow-blow
F.tau = F.I2t/(1.35*F.Irated)^2;                  % thermal memory [s]
P.fuse = F;
P.harness.Rcoil = 0.045;            % coil cable + locking connector [Ohm]

%% ------------------------------------------- optical shadow sensor E06
% IR LED (940 nm) and silicon PIN photodiode on opposite sides of the tube.
% A slit window w x h shapes the beam; the ball shadows part of it.
O.w      = 8e-3;               % window width (horizontal, across the beam) [m]
O.h      = 17e-3;              % window height [m]: covers ball-bottom positions for 0-15 mm gaps
O.zc     = P.zPole - 7.5e-3 - 2*B.R; % window centre: ball bottom at a 7.5 mm gap (mid-range) [m]
O.sigBeam= 9e-3;               % Gaussian beam radius on the window [m]
O.Tpc    = (1-((1.586-1)/(1.586+1))^2)^4;   % Fresnel loss, 4 PC surfaces
O.Iph    = 32e-6;              % photocurrent with clear window [A]
O.Idark  = 2e-9;
O.Iamb   = 0.6e-6;             % ambient leak through the hood [A]
O.Iflick = 0.04e-6;            % 100 Hz mains flicker leaking past the hood [A]
O.Rf     = 100e3;              % transimpedance gain [Ohm]
O.fTIA   = 15e3;               % TIA closed-loop bandwidth [Hz]
O.fAA    = 8e3;                % RC anti-alias filter [Hz]
O.vnoise = 1.2e-3;             % output noise, rms [V]
O.Vsat   = 3.25;               % rail-to-rail op-amp on 3.3 V
O.nz     = 48;                 % integration points across the window
P.opt = O;

%% ------------------------------------------- NUCLEO-G474RE controller E01
M.Ts     = 1/10e3;          % control period (ADC trigger from TIM1) [s]
M.Vref   = 3.3;  M.nbits = 12;
M.adcNoiseLSB = 1.2;        % rms
M.pwmCounts = 170e6/(2*20e3); % centre-aligned TIM1 at 20 kHz -> 4250
M.vbusDiv = 10e3/(10e3+100e3);  % VM sense divider into an ADC pin
P.mcu = M;

%% ------------------------------------------- contact mechanics
% Hunt-Crossley contacts: F = k*d^1.5*(1 + chi*ddot), Coulomb friction.
Estar = @(E1,n1,E2,n2) 1/((1-n1^2)/E1 + (1-n2^2)/E2);
k = @(Es,R) 4/3*Es*sqrt(R);
Ct.kPole = k(Estar(B.E,B.nu,200e9,0.29), B.R);      % steel ball on steel core
Ct.kTube = k(Estar(B.E,B.nu,2.4e9,0.37), B.R);      % on polycarbonate
Ct.kSil  = k(Estar(B.E,B.nu,4e6,0.48),  B.R);       % on silicone catch pad
Ct.kRing = k(Estar(B.E,B.nu,4e6,0.48),  1/(1/B.R + 1/0.8e-3));  % per O-ring patch
Ct.chiPole = 0.25; Ct.chiTube = 0.6; Ct.chiSil = 3.0;   % [s/m]
Ct.muPole = 0.40; Ct.muTube = 0.30; Ct.muSil = 0.90;
Ct.muRoll = 2e-3;  Ct.vEps = 5e-3;  Ct.wEps = 2;
P.contact = Ct;

%% ------------------------------------------- start support M09 (moving body)
SP.ringR  = 4.8e-3;    % silicone O-ring centreline radius on the cup
SP.ringr  = 0.8e-3;    % O-ring cross-section radius
SP.cupZoff= -0.8e-3;   % ring centre below the cup frame
SP.z0 = P.zBall0 - (sqrt((B.R+SP.ringr)^2 - SP.ringR^2) + SP.cupZoff);  % cup frame height when holding the ball
SP.stroke = 25e-3;     % retraction stroke [m]
SP.tRetract = 0.6;     % start of retraction [s]
SP.Tmove = 0.4;        % duration of retraction [s]
P.support = SP;

%% ------------------------------------------- experiment defaults
E.tEnable = 0.10;      % controller enable
E.tStop   = inf;       % hardware stop press time (inf = never)
E.tap.t   = 3.5;  E.tap.F = [0.02 0 -0.08]; E.tap.dur = 10e-3;  % flick: mostly down + a little sideways [N] (~1 mm dip, little sway)
E.ref.t   = [0   1.6   2.4   3.0   4.2  5.0];
E.ref.gap = [5.0 4.0   6.0   5.0   5.0  5.0]*1e-3;
E.ref.sineAmp = 0.5e-3; E.ref.sineFreq = 2; E.ref.sineT = [4.2 5.2];
E.Tsim = 9.5;          % scripted run length (the piston catches and lowers the ball in the last 4 s)
E.Tcatch = 4.0;        % catch sequence starts this long before the end of a run (needs ~2.6 s)
E.TsimLive = 600;      % maximum length of a live (dashboard) run [s]
P.ui.gapRange = [2.0 9.5];   % set-point knob limits [mm]: optical sensor usable to ~11.8 mm; 2.3 mm margin for flicks/sway
P.ui.setpoint0 = 5;          % knob start value [mm]
P.exp = E;
end
