function maglev_init(varargin)
%MAGLEV_INIT  Load all digital-twin parameters into the base workspace.
%   Called automatically by the model's InitFcn. Optional name/value pairs
%   override experiment settings, e.g. maglev_init('controller','student').
%
%   Workspace variables created:
%     P        raw parameter struct (params/maglev_params.m)
%     CP       contact-model constants        OP  optical sensor constants
%     CTRL     controller constants/gains     CTRL_SEL  1 template, 2 student
%     EXP      experiment timeline (reference, support, stop, tap)

P = maglev_params();
opts = struct('controller','template','student_ID',0);
for k = 1:2:numel(varargin), opts.(varargin{k}) = varargin{k+1}; end

% ---------------- personalisation from the student ID (see Maglev_Variation)
if exist('Maglev_Variation', 'file')
    V = Maglev_Variation(opts.student_ID);
else
    V = struct('massFactor', 1, 'RFactor', 1, 'dOffset', 0, 'dAmp', 0, 'dFreq', 0, 'noiseSeed', 0);
end
P.ball.m = P.ball.m*V.massFactor;  P.ball.I = 2/5*P.ball.m*P.ball.R^2;
P.coil.R20 = P.coil.R20*V.RFactor;
assignin('base', 'MAGLEV_SEED', mod(V.noiseSeed, 1e6) + [21 11 12 13 14]);   % sensor, ADC noise seeds

% ---------------- contact constants (SI)
Ct = P.contact;
CP = struct();
CP.Rb = P.ball.R; CP.ax = P.axisXY(:); CP.zPole = P.zPole; CP.Rcore = P.geom.coreR*1e-3;
CP.Rtube = P.geom.tubeRi*1e-3;
CP.ringR = P.support.ringR; CP.ringr = P.support.ringr; CP.cupZoff = P.support.cupZoff;
CP.zPad = (P.geom.pedFloor + 2.5)*1e-3;
CP.kPole = Ct.kPole; CP.chiPole = Ct.chiPole; CP.muPole = Ct.muPole;
CP.kTube = Ct.kTube; CP.chiTube = Ct.chiTube; CP.muTube = Ct.muTube;
CP.kSil = Ct.kSil;   CP.chiSil = Ct.chiSil;   CP.muSil = Ct.muSil;  CP.kRing = Ct.kRing;
CP.muRoll = Ct.muRoll; CP.vEps = Ct.vEps; CP.wEps = Ct.wEps;
CP.rhoAir = P.rhoAir; CP.muAir = P.muAir; CP.Cd = P.ball.Cd;

% ---------------- optical sensor constants (SI)
O = P.opt;
OP = struct();
OP.Rb = P.ball.R; OP.ay = P.axisXY(2);
OP.xe = P.axisXY(1) - 44e-3;           % LED emitting point
OP.xd = P.axisXY(1) + 34e-3;           % photodiode plane
OP.M0 = (OP.xd - OP.xe)/(P.axisXY(1) - OP.xe);
OP.zc = O.zc; OP.w = O.w; OP.h = O.h; OP.sig = O.sigBeam; OP.nz = O.nz;
OP.Iph = O.Iph; OP.Tpc = O.Tpc; OP.Idark = O.Idark; OP.Iamb = O.Iamb;
OP.Iflick = O.Iflick; OP.Rf = O.Rf; OP.Vsat = O.Vsat;
OP.wTIA = 2*pi*O.fTIA; OP.wAA = 2*pi*O.fAA; OP.vnoise = O.vnoise;

% ---------------- controller
CTRL = maglev_controller_design(P, OP);
% gains handed over from design notebooks (see controller_gains_template.m)
CTRL.solution = loadGains(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'controllers', 'solution_gains.mat'));
CTRL.student  = loadGains(fullfile(fileparts(fileparts(mfilename('fullpath'))), 'controllers', 'student_gains.mat'));
switch lower(opts.controller)
    case 'student', CTRL_SEL = 2;
    case {'lqi', 'solution'}, CTRL_SEL = 4;       % Solutions_up_to_LQI.mlx design (LQI + EKF)
    case 'handle',  CTRL_SEL = 5;                 % student's handle u = g(t, y) (Twin_Simulator)
    otherwise,      CTRL_SEL = 1;
end

% ---------------- experiment timeline
E = P.exp;
EXP = struct();
tt = [];  gg = [];
for k = 1:numel(E.ref.t)
    tt = [tt E.ref.t(k)]; gg = [gg E.ref.gap(k)]; %#ok<AGROW>
    if k < numel(E.ref.t), tt = [tt E.ref.t(k+1)-1e-6]; gg = [gg E.ref.gap(k)]; end %#ok<AGROW>
end
tt = [tt max(E.Tsim, tt(end))+1]; gg = [gg gg(end)];
EXP.refT = tt; EXP.refGap = gg;
EXP.sineAmp = E.ref.sineAmp; EXP.sineFreq = E.ref.sineFreq; EXP.sineT = E.ref.sineT;
EXP.tRetract = P.support.tRetract; EXP.Tmove = P.support.Tmove; EXP.stroke = P.support.stroke;
EXP.cupZ0 = P.support.z0;
EXP.tStop = E.tStop; EXP.tap = E.tap; EXP.Tsim = E.Tsim;
EXP.interactive = false;          % true when run from the Simulink Run button (dashboard)
EXP.autoStart = inf;              % live mode: press Start automatically at this time (test scripts only)
EXP.catchAtEnd = true;            % piston catches the ball at the end of the run
EXP.dist = [V.dOffset V.dAmp V.dFreq];   % disturbance force on the ball [N, N, rad/s], positive = downwards
EXP.Tcatch = E.Tcatch; EXP.TsimLive = E.TsimLive;

% ---------------- run supervisor (support piston kinematics, see mf_supervisor.m)
SPp = P.support;
SG = struct();
SG.Ts = 1e-3;
SG.zPole = P.zPole; SG.Rb = P.ball.R;
SG.seatOff = sqrt((P.ball.R + SPp.ringr)^2 - SPp.ringR^2) + SPp.cupZoff;  % ball centre above cup frame
SG.cupLow = SPp.z0 - SPp.stroke;                 % piston bottom stop
SG.gapMin = P.ui.gapRange(1)*1e-3; SG.gapMax = P.ui.gapRange(2)*1e-3;
SG.vFast = 0.05;                                 % piston positioning speed [m/s]
SG.vRelease = SPp.stroke/SPp.Tmove;              % release speed [m/s]
SG.vSlow = 0.003;                                % final approach when catching [m/s]
SG.Fdetect = 0.02;                               % contact force that counts as 'touching' [N]
SG.tSettle = 0.5;                                % wait after landing before the run ends [s]
SG.tMinRun = 0.8;                                % minimum levitation before a Finish is honoured [s]
SG.aMax = 2.0;                                   % piston acceleration limit [m/s^2] (< g/4: ball stays seated)
SG.liftExtra = 1.0e-3;                           % max extra lift after touching, until the piston carries the ball [m]
SG.Fcarry = 0.8*P.ball.m*P.g;                    % piston contact force that counts as 'carrying' [N]
SG.spRate = 8e-3;                                % set-point slew limit [m/s] (smooth knob changes)
SG.tHandover = 0.3;                              % controller off, ball settles on the piston [s]
SG.mg = P.ball.m*P.g;                            % ball weight [N]
SG.vLower = 0.04;                                % lowering speed with the ball in the cup [m/s]
assignin('base','SG',SG);

% ---------------- initial conditions / misc
INIT.ball = [P.axisXY(1) + P.ball0_xy(1), P.axisXY(2) + P.ball0_xy(2), P.zBall0];
INIT.Tamb = P.Tamb;

assignin('base','P',P); assignin('base','CP',CP); assignin('base','OP',OP);
assignin('base','CTRL',CTRL); assignin('base','CTRL_SEL',CTRL_SEL);
assignin('base','EXP',EXP); assignin('base','INIT',INIT);
end

function G = loadGains(f)
% Load a notebook gains file into the fixed layout of controller_gains_template.
G = controller_gains_template();
if exist(f, 'file')
    S = load(f);
    if isfield(S, 'gains'), S = S.gains; end
    fn = fieldnames(G);
    for k = 1:numel(fn)
        if ~isfield(S, fn{k}), continue; end
        if strcmp(fn{k}, 'p')                   % model constants: keep the template's fields
            pn = fieldnames(G.p);
            if ~all(isfield(S.p, pn))
                warning('maglev:gains', '%s has old model constants: rerun its notebook.', f);
                return
            end
            for j = 1:numel(pn), G.p.(pn{j}) = S.p.(pn{j}); end
        else
            G.(fn{k}) = S.(fn{k});
        end
    end
    G.valid = true;
end
end
