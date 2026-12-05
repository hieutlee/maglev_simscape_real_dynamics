function [refGap, cupZ, cupVz, stopPressed, tapF, runEn, stopSim, status, tStart] = fcn(t, ui, ball, EXP, SG)
%#codegen
% Run supervisor (sampled every SG.Ts). Sequences one run of the rig:
%
%  -1 IDLE      Run pressed in Simulink, waiting for the student's Start.
%               Controller off; the piston carries the ball and follows the
%               set-point knob, so the ball sits at the chosen gap.
%   0 HOLD      Start pressed: the controller starts (its clock t = 0 here)
%               while the piston still holds the ball at the set-point.
%   1 RELEASE   piston lowers to its bottom stop, letting go of the ball.
%   2 RUN       levitation; reference = knob (live) or the scripted profile.
%   3 APPROACH  Finish: piston rises to 1 mm below the levitating ball.
%   4 TOUCH     piston creeps up until it touches the ball.
%   5 LIFT      piston keeps lifting (up to 1 mm) until it carries 80 % of the
%               ball's weight.
%   6 HANDOVER  controller released (driver off); ball rests on the piston.
%   7 LOWER     piston lowers the ball to the bottom stop.
%   8 DONE      run over; live runs stop the simulation after SG.tSettle.
%   9 NO CATCH  Finish requested but the ball was not levitating.
%  10 STOPPED   hardware stop pressed: driver off, piston holds still.
%  11 RECOVER   stop released and the ball lies in the cup: the piston
%               carries it back to the set-point, then IDLE (press Start
%               again; the controller clock restarts so it resets).
%  12 BALL LOST stop released but the ball is not in the cup (it bounced
%               out onto the pad): press Finish to end the run.
%
% Buttons are latching on the panel; every CHANGE of a button value is one
% click. That way a quick click can never be missed by the (slower than
% real time) simulation.
%
% ui   = [setpoint_mm; stop; flick; finish; start]   from the control panel
% ball = [ball centre z (m); cup contact force (N)]  (one sample old)
% tStart = simulation time when Start was pressed (1e9 before that)
% status = [phase; levitating; setpoint_mm; finish requested; flick count; piston z]
persistent phase cup v sp tPh flickPrev flickT nFlick finishReq finishPrev startPrev t0 zLift stopPrev
if isempty(phase)
    flickPrev = ui(3); flickT = -1; nFlick = 0; finishReq = false; finishPrev = ui(4); startPrev = ui(5); stopPrev = ui(2);
    sp = setpointNow(0, ui, EXP, SG);
    cup = cupFor(sp, SG); v = 0; tPh = 0; zLift = cup;
    if EXP.interactive, phase = -1; t0 = 1e9; else, phase = 0; t0 = 0; end
end
Ts = SG.Ts;
cupPrev = cup;
tr = t - t0;                                   % run time since Start

% ---------------- operator inputs
if EXP.interactive
    stopPressed = double(ui(2) > 0.5);
    flickClick  = ui(3) ~= flickPrev;  flickPrev  = ui(3);
    finishClick = ui(4) ~= finishPrev; finishPrev = ui(4);
    startNow    = ui(5) ~= startPrev || (phase == -1 && t >= EXP.autoStart);   % autoStart: test scripts only
    startPrev   = ui(5);
    if flickClick && phase >= 0 && phase <= 2, flickT = t; nFlick = nFlick + 1; end
    if finishClick && phase >= 0, finishReq = true; end
    if finishClick && (phase == -1 || phase == 12), phase = 8; tPh = t - SG.tSettle; end   % nothing running: just end
else
    stopPressed = double(t >= EXP.tStop);
    if t >= EXP.tap.t && flickT < 0, flickT = EXP.tap.t; nFlick = 1; end
    startNow = false;
    finishClick = false; %#ok<NASGU>
end
tapF = zeros(3,1);
if flickT >= 0 && t >= flickT && t < flickT + EXP.tap.dur
    tapF = EXP.tap.F(:);
end
% student disturbance (Maglev_Variation): positive = downwards, world z is up
tapF(3) = tapF(3) - (EXP.dist(1) + EXP.dist(2)*sin(EXP.dist(3)*t));
if EXP.catchAtEnd && t >= EXP.Tsim - EXP.Tcatch && phase >= 0
    finishReq = true;
end

% ---------------- ball state
gapTrue = SG.zPole - ball(1) - SG.Rb;
inGap = gapTrue > 0.3e-3 && gapTrue < SG.gapMax + 3e-3;           % ball up near the pole
levitating = inGap && ball(1) > cup + SG.seatOff + 1.5e-3;         % ...and clear of the piston

% ---------------- hardware stop and recovery
if EXP.interactive
    if stopPressed > 0.5 && phase >= 0 && phase <= 9
        phase = 10; tPh = t;
    end
    if stopPressed < 0.5 && stopPrev > 0.5 && phase == 10
        seatedNow = ball(2) > 0.5*SG.mg && abs(ball(1) - (cup + SG.seatOff)) < 1.5e-3;
        if seatedNow, phase = 11; else, phase = 12; end
        tPh = t; finishReq = false;
    end
    stopPrev = stopPressed;
end

% ---------------- sequence
runEn = 1; stopSim = 0;
if phase <= 2                      % set-point frozen once the catch starts
    spCmd = setpointNow(tr, ui, EXP, SG);
    if phase == -1
        sp = spCmd;                                            % piston follows the knob directly
    else
        sp = sp + min(max(spCmd - sp, -SG.spRate*Ts), SG.spRate*Ts);   % slew-limited set-point
    end
end
switch phase
    case -1     % IDLE: piston follows the knob, carrying the ball
        [cup, v] = mover(cup, v, cupFor(sp, SG), SG.vFast, SG.aMax, Ts);
        if startNow, phase = 0; tPh = t; t0 = t; end
    case 0      % HOLD at the set-point while the controller starts
        [cup, v] = mover(cup, v, cupFor(sp, SG), SG.vFast, SG.aMax, Ts);
        if tr >= EXP.tRetract, phase = 1; tPh = t; end
    case 1      % RELEASE: lower to the bottom stop
        [cup, v] = mover(cup, v, SG.cupLow, SG.vRelease, SG.aMax, Ts);
        if abs(cup - SG.cupLow) < 1e-7 && v == 0, phase = 2; tPh = t; end
    case 2      % RUN
        [cup, v] = mover(cup, v, SG.cupLow, SG.vFast, SG.aMax, Ts);
        if finishReq && t - tPh >= SG.tMinRun
            if levitating, phase = 3; else, phase = 9; end
            tPh = t;
        end
    case 3      % APPROACH: up to 1 mm below the ball (tracking it)
        [cup, v] = mover(cup, v, ball(1) - SG.seatOff - 1e-3, SG.vFast, SG.aMax, Ts);
        if abs(cup - (ball(1) - SG.seatOff - 1e-3)) < 0.1e-3, phase = 4; tPh = t; end
        if ~inGap && t - tPh > 0.05, phase = 9; tPh = t; end
    case 4      % TOUCH: creep until contact
        [cup, v] = mover(cup, v, cup + SG.vSlow*Ts*5, SG.vSlow, SG.aMax, Ts);
        if ball(2) > SG.Fdetect || cup > ball(1) - SG.seatOff + 0.6e-3
            phase = 5; tPh = t; zLift = cup + SG.liftExtra;
        end
    case 5      % LIFT: keep lifting gently until the piston carries the ball's weight
        [cup, v] = mover(cup, v, zLift, SG.vSlow, SG.aMax, Ts);
        if ball(2) > SG.Fcarry || t - tPh > SG.liftExtra/SG.vSlow + 0.5
            phase = 6; tPh = t;
        end
    case 6      % HANDOVER: controller released, ball rests on the piston
        runEn = 0;
        [cup, v] = mover(cup, v, cup, SG.vSlow, SG.aMax, Ts);
        if t - tPh > SG.tHandover, phase = 7; tPh = t; end
    case 7      % LOWER the ball to the bottom stop
        runEn = 0;
        [cup, v] = mover(cup, v, SG.cupLow, SG.vLower, SG.aMax, Ts);
        if abs(cup - SG.cupLow) < 1e-7 && v == 0, phase = 8; tPh = t; end
    case 8      % DONE
        runEn = 0;
        if EXP.interactive && t - tPh > SG.tSettle, stopSim = 1; end
    case 9      % nothing to catch (ball already down)
        [cup, v] = mover(cup, v, SG.cupLow, SG.vFast, SG.aMax, Ts);
        if EXP.interactive && t - tPh > SG.tSettle, stopSim = 1; end
    case 10     % STOPPED: driver off by the hardware stop, piston holds still
        [cup, v] = mover(cup, v, cup, SG.vFast, SG.aMax, Ts);
    case 11     % RECOVER: carry the ball back to the set-point, then wait for Start
        runEn = 0;
        sp = setpointNow(0, ui, EXP, SG);
        [cup, v] = mover(cup, v, cupFor(sp, SG), SG.vFast, SG.aMax, Ts);
        if abs(cup - cupFor(sp, SG)) < 1e-7 && v == 0
            phase = -1; tPh = t; t0 = 1e9;      % controller clock negative again -> it resets
        end
    otherwise   % 12 BALL LOST: piston down; Finish ends the run
        runEn = 0;
        [cup, v] = mover(cup, v, SG.cupLow, SG.vFast, SG.aMax, Ts);
end
refGap = sp;
cupZ = cup;
cupVz = (cup - cupPrev)/Ts;
tStart = t0;
status = [phase; double(levitating); sp*1e3; double(finishReq); nFlick; cup];
end

function sp = setpointNow(tr, ui, EXP, SG)
if EXP.interactive
    sp = min(max(ui(1)*1e-3, SG.gapMin), SG.gapMax);
else
    sp = interp1(EXP.refT, EXP.refGap, tr, 'previous', EXP.refGap(end));
    if tr >= EXP.sineT(1) && tr < EXP.sineT(2)
        sp = sp + EXP.sineAmp*sin(2*pi*EXP.sineFreq*(tr - EXP.sineT(1)));
    end
end
end

function z = cupFor(gap, SG)
% piston (cup frame) height that seats the ball with the given air gap
z = SG.zPole - gap - SG.Rb - SG.seatOff;
end

function [z, v] = mover(z, v, target, vmax, amax, Ts)
% Smooth point-to-point motion with speed and acceleration limits
% (trapezoidal profile), like a stepper driver with acceleration ramps.
% amax < g keeps a ball resting in the cup from leaving it on the way down.
e = target - z;
vStop = sqrt(2*amax*abs(e));                 % fastest speed that can still stop on target
vDes = sign(e)*min([vmax, vStop, abs(e)/Ts]);
dv = min(max(vDes - v, -amax*Ts), amax*Ts);
v = v + dv;
z = z + v*Ts;
if abs(target - z) < 1e-7 && abs(v) <= amax*Ts
    z = target; v = 0;
end
end
