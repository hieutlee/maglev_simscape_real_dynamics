function mdl = build_maglev_model(mdl)
%BUILD_MAGLEV_MODEL  Create the Maglev Teaching Demonstrator digital twin.
%   Builds maglev_digital_twin.slx from the parameter set, the custom
%   Simscape library (+maglev -> maglev_lib.slx) and the generated CAD
%   (geometry/stl). Re-run after changing geometry or block structure;
%   parameter-only changes need just maglev_init.
%
%   Top level:
%     Experiment          reference gap, support retraction, stop button, tap
%     NUCLEO-G474RE       ADC sampling/quantisation, control algorithm,
%                         PWM quantisation, 1-sample computation delay
%     Hardware Stop (E11) latching stop removes nSLEEP regardless of software
%     Rig (Simscape)      3D multibody rig + magnetics + drive electronics +
%                         thermal network + sensors (analog front ends)

if nargin < 1, mdl = 'maglev_digital_twin'; end
root = fileparts(fileparts(mfilename('fullpath')));
if bdIsLoaded(mdl), close_system(mdl, 0); end
if ~exist(fullfile(root,'maglev_lib.slx'),'file')
    cd(root); ssc_build('maglev');
end
load_system('sm_lib'); load_system('fl_lib'); load_system('nesl_utility'); load_system('maglev_lib');
evalin('base','maglev_init');
S = load(fullfile(root,'geometry','stl','parts_manifest.mat'));

new_system(mdl);
set_param(mdl, 'Solver','daessc', 'StopTime','EXP.Tsim', 'MaxStep','1e-4', ...
    'RelTol','1e-4', 'AbsTol','auto', 'SignalLogging','on', 'SignalLoggingName','logsout', ...
    'ReturnWorkspaceOutputs','on', ...
    'InitFcn', 'maglev_initfcn(bdroot);', ...
    'PreLoadFcn', 'startup_maglev; if ~exist(''CTRL'',''var''), maglev_init; end');

LIB = libpaths();

%% ===================================================================== top
ex  = mksub(mdl, 'Experiment',            [40 60 220 260]);
mcu = mksub(mdl, 'NUCLEO-G474RE (E01)',   [330 60 560 300]);
hs  = mksub(mdl, 'Hardware Stop (E11)',   [640 60 800 160]);
rig = mksub(mdl, 'Rig (Simscape)',        [900 40 1180 360]);

%% ============================================================ Experiment
% Run supervisor: support piston, reference, stop, flick, finish & catch
ab(ex, 'built-in/Inport', 'ui', [20 120 50 134]);
ab(ex, 'built-in/Inport', 'ball', [20 180 50 194]);
ab(ex, 'simulink/Sources/Digital Clock', 'Clock', [30 60 60 90]); set_param([ex '/Clock'], 'SampleTime', 'SG.Ts');
ab(ex, 'simulink/Discrete/Unit Delay', 'ball sample', [80 175 120 200]); set_param([ex '/ball sample'], 'SampleTime', 'SG.Ts');
ab(ex, 'simulink/User-Defined Functions/MATLAB Function', 'Run supervisor', [160 40 340 260]);
setMF([ex '/Run supervisor'], fileread(fullfile(root,'model','mf_supervisor.m')), {'EXP','SG'});
setParamData([ex '/Run supervisor'], {'EXP','EXP'; 'SG','SG'});
add_line(ex, 'Clock/1', 'Run supervisor/1'); add_line(ex, 'ui/1', 'Run supervisor/2');
add_line(ex, 'ball/1', 'ball sample/1'); add_line(ex, 'ball sample/1', 'Run supervisor/3');
outs = {'ref_gap','cup_z','cup_vz','stop_pressed','tap_force','run_enable','stop_sim','status','start_time'};
for k = 1:numel(outs)
    ab(ex, 'built-in/Outport', outs{k}, [420 20+k*35 450 34+k*35]);
    h = add_line(ex, sprintf('Run supervisor/%d',k), [outs{k} '/1']);
    set_param(h,'Name',outs{k});
end
ab(ex, 'simulink/Sinks/Stop Simulation', 'End of run', [420 330 450 360]);
add_line(ex, 'Run supervisor/7', 'End of run/1');

%% ============================================================ NUCLEO
ab(mcu,'built-in/Inport','analog_V',[20 60 50 74]);
ab(mcu,'built-in/Inport','ref_gap',[20 200 50 214]);
ab(mcu,'simulink/Discrete/Zero-Order Hold','ADC S&H',[100 55 140 80]); set_param([mcu '/ADC S&H'],'SampleTime','CTRL.Ts');
ab(mcu,'simulink/Discrete/Zero-Order Hold','Ref S&H',[100 195 140 220]); set_param([mcu '/Ref S&H'],'SampleTime','CTRL.Ts');
ab(mcu,'simulink/Sources/Random Number','ADC noise',[100 110 140 140]);
set_param([mcu '/ADC noise'],'Mean','zeros(4,1)','Variance','P.mcu.adcNoiseLSB^2*ones(4,1)','Seed','MAGLEV_SEED(2:5)','SampleTime','CTRL.Ts');
ab(mcu,'simulink/User-Defined Functions/MATLAB Function','ADC 12-bit',[200 50 330 150]);
setMF([mcu '/ADC 12-bit'], sprintf(['function adc = fcn(v, n, Vref, nmax)\n%%#codegen\n' ...
    '%% STM32G4 12-bit SAR ADC: quantisation, noise (LSB), clipping\n' ...
    'adc = min(max(round(v/Vref*nmax + n), 0), nmax);\n']), {'Vref','nmax'});
setParamData([mcu '/ADC 12-bit'], {'Vref','CTRL.Vref'; 'nmax','CTRL.nmax'});
ab(mcu,'simulink/Sources/Digital Clock','Timer',[200 240 240 260]); set_param([mcu '/Timer'],'SampleTime','CTRL.Ts');
ab(mcu,'built-in/Inport','start_time',[20 300 50 314]);
ab(mcu,'simulink/Discrete/Zero-Order Hold','Start S&H',[100 295 140 320]); set_param([mcu '/Start S&H'],'SampleTime','CTRL.Ts');
ab(mcu,'simulink/Math Operations/Sum','Run clock',[280 245 300 265]); set_param([mcu '/Run clock'],'Inputs','+-');
ab(mcu,'simulink/User-Defined Functions/MATLAB Function','Control algorithm',[400 80 600 260]);
setMF([mcu '/Control algorithm'], sprintf(['function [duty, en, dbg] = fcn(adc, refGap, t, ctrlSel, C)\n%%#codegen\n' ...
    '%% Calls the template (sel = 1) or the student controller (sel = 2).\n' ...
    '[duty, en, dbg] = maglev_controller(adc, refGap, t, ctrlSel, C);\n']), {'ctrlSel','C'});
setParamData([mcu '/Control algorithm'], {'ctrlSel','CTRL_SEL'; 'C','CTRL'});
ab(mcu,'simulink/User-Defined Functions/MATLAB Function','PWM TIM1',[660 90 780 150]);
setMF([mcu '/PWM TIM1'], sprintf(['function d = fcn(duty, n)\n%%#codegen\n' ...
    '%% Centre-aligned TIM1 compare register quantisation\n' ...
    'd = round(min(max(duty,-1),1)*n)/n;\n']), {'n'});
setParamData([mcu '/PWM TIM1'], {'n','P.mcu.pwmCounts'});
ab(mcu,'simulink/Discrete/Unit Delay','Compute delay',[830 100 870 140]); set_param([mcu '/Compute delay'],'SampleTime','CTRL.Ts');
ab(mcu,'simulink/Discrete/Unit Delay','GPIO delay',[830 180 870 220]); set_param([mcu '/GPIO delay'],'SampleTime','CTRL.Ts');
ab(mcu,'built-in/Outport','duty',[930 113 960 127]);
ab(mcu,'built-in/Outport','enable',[930 193 960 207]);
ab(mcu,'built-in/Outport','ctrl_dbg',[930 253 960 267]);
ab(mcu,'built-in/Outport','adc_counts',[930 23 960 37]);
add_line(mcu,'analog_V/1','ADC S&H/1'); add_line(mcu,'ADC S&H/1','ADC 12-bit/1'); add_line(mcu,'ADC noise/1','ADC 12-bit/2');
named(mcu,'ADC 12-bit/1','Control algorithm/1','adc_counts');
add_line(mcu,'ADC 12-bit/1','adc_counts/1');
add_line(mcu,'ref_gap/1','Ref S&H/1'); add_line(mcu,'Ref S&H/1','Control algorithm/2');
add_line(mcu,'Timer/1','Run clock/1'); add_line(mcu,'start_time/1','Start S&H/1'); add_line(mcu,'Start S&H/1','Run clock/2');
named(mcu,'Run clock/1','Control algorithm/3','t_since_start');   % controller time starts at the Start button
named(mcu,'Control algorithm/1','PWM TIM1/1','duty_cmd');
add_line(mcu,'PWM TIM1/1','Compute delay/1'); add_line(mcu,'Compute delay/1','duty/1');
add_line(mcu,'Control algorithm/2','GPIO delay/1'); add_line(mcu,'GPIO delay/1','enable/1');
named(mcu,'Control algorithm/3','ctrl_dbg/1','ctrl_dbg');
% (kept virtual: the unit delays decouple the controller from the plant)

%% ============================================================ Hardware stop
ab(hs,'built-in/Inport','enable_gpio',[20 40 50 54]);
ab(hs,'built-in/Inport','stop_pressed',[20 100 50 114]);
ab(hs,'simulink/Logic and Bit Operations/Logical Operator','NOT',[100 95 130 120]); set_param([hs '/NOT'],'Operator','NOT');
ab(hs,'simulink/Logic and Bit Operations/Compare To Constant','GPIO high',[100 35 150 60]); set_param([hs '/GPIO high'],'relop','>','const','0.5');
ab(hs,'built-in/Inport','run_enable',[20 160 50 174]);
ab(hs,'simulink/Logic and Bit Operations/Compare To Constant','run on',[100 155 150 180]); set_param([hs '/run on'],'relop','>','const','0.5');
ab(hs,'simulink/Logic and Bit Operations/Logical Operator','AND',[200 50 230 170]); set_param([hs '/AND'],'Inputs','3');
ab(hs,'simulink/Signal Attributes/Data Type Conversion','to double',[260 65 300 95]); set_param([hs '/to double'],'OutDataTypeStr','double');
ab(hs,'built-in/Outport','nSLEEP',[340 73 370 87]);
add_line(hs,'enable_gpio/1','GPIO high/1'); add_line(hs,'stop_pressed/1','NOT/1');
add_line(hs,'GPIO high/1','AND/1'); add_line(hs,'NOT/1','AND/2');
add_line(hs,'run_enable/1','run on/1'); add_line(hs,'run on/1','AND/3'); add_line(hs,'AND/1','to double/1'); add_line(hs,'to double/1','nSLEEP/1');

%% ============================================================ Rig (Simscape)
buildRig(rig, root, S.parts, LIB);

%% ============================================================ top wiring
named(mdl,'Experiment/1','NUCLEO-G474RE (E01)/2','ref_gap');
add_line(mdl,'NUCLEO-G474RE (E01)/2','Hardware Stop (E11)/1');
named(mdl,'Experiment/4','Hardware Stop (E11)/2','stop_pressed');
named(mdl,'NUCLEO-G474RE (E01)/1','Rig (Simscape)/1','duty');
named(mdl,'Hardware Stop (E11)/1','Rig (Simscape)/2','nSLEEP');
add_line(mdl,'Experiment/2','Rig (Simscape)/3');
add_line(mdl,'Experiment/3','Rig (Simscape)/4');
add_line(mdl,'Experiment/5','Rig (Simscape)/5');
add_line(mdl,'Experiment/4','Rig (Simscape)/6');   % animates the stop mushroom
named(mdl,'Experiment/6','Hardware Stop (E11)/3','run_enable');
named(mdl,'Experiment/9','NUCLEO-G474RE (E01)/3','start_time');
% ball height and cup contact force back to the run supervisor (catching)
add_block('simulink/Signal Routing/Selector', [mdl '/ball z, cup force'], 'Position', [1240 450 1280 480], ...
    'InputPortWidth', '16', 'Indices', '[3 15]');
add_line(mdl, 'Rig (Simscape)/6', 'ball z, cup force/1', 'autorouting', 'on');
tagOut(mdl, 'ball z, cup force/1', 'BALL', [1300 455 1360 475]);
tagIn(mdl, 'Experiment/2', 'BALL', [-60 245 -5 265]);
buildDashboard(mdl);
% optional photoreal view (Simulink 3D Animation / Unreal Engine): rendering
% only, driven by the Simscape states. Commented out unless run_maglev('unreal',true).
if license('test','Virtual_Reality_Toolbox') && exist('sim3dlib','file')
    evalin('base','maglev_vis_init');
    ue = build_unreal_view(mdl, 'Unreal 3D view (S3DA)', [900 470 1180 590]);
    add_block('simulink/Signal Routing/Selector', [mdl '/ball xyz'], 'Position', [820 480 860 510], ...
        'InputPortWidth', '16', 'Indices', '1:3');
    add_line(mdl, 'Rig (Simscape)/6', 'ball xyz/1');
    add_line(mdl, 'ball xyz/1', 'Unreal 3D view (S3DA)/1');
    add_line(mdl, 'Experiment/2', 'Unreal 3D view (S3DA)/2');
    add_line(mdl, 'Experiment/4', 'Unreal 3D view (S3DA)/3');
    set_param(ue, 'Commented', 'on');
end
named(mdl,'Rig (Simscape)/1','NUCLEO-G474RE (E01)/1','analog_V');
% scopes
sc1 = ab(mdl,'simulink/Sinks/Scope','Gap scope',[1320 40 1360 100]); set_param(sc1,'NumInputPorts','3');
ab(mdl,'simulink/Signal Routing/Selector','dbg gap',[1220 400 1260 430]);
set_param([mdl '/dbg gap'],'InputPortWidth','7','Indices','1');
add_line(mdl,'NUCLEO-G474RE (E01)/3','dbg gap/1');
add_line(mdl,'Rig (Simscape)/2','Gap scope/1');      % true gap
add_line(mdl,'dbg gap/1','Gap scope/2');             % estimated gap
add_line(mdl,'Experiment/1','Gap scope/3');          % reference
sc2 = ab(mdl,'simulink/Sinks/Scope','Coil scope',[1320 140 1360 200]); set_param(sc2,'NumInputPorts','3');
add_line(mdl,'Rig (Simscape)/3','Coil scope/1');     % coil current
add_line(mdl,'NUCLEO-G474RE (E01)/1','Coil scope/2');% duty
add_line(mdl,'Rig (Simscape)/4','Coil scope/3');     % VM
sc3 = ab(mdl,'simulink/Sinks/Scope','Thermal scope',[1320 240 1360 280]);
add_line(mdl,'Rig (Simscape)/5','Thermal scope/1');
ab(mdl,'simulink/Sinks/Terminator','T6',[1240 300 1260 320]); add_line(mdl,'Rig (Simscape)/6','T6/1');
ab(mdl,'simulink/Sinks/Terminator','T7',[1240 330 1260 350]); add_line(mdl,'Rig (Simscape)/7','T7/1');
ab(mdl,'simulink/Sinks/Terminator','T8',[640 260 660 280]); add_line(mdl,'NUCLEO-G474RE (E01)/4','T8/1');
nameOutLines([mdl '/Rig (Simscape)']); nameOutLines([mdl '/NUCLEO-G474RE (E01)']); nameOutLines([mdl '/Experiment']);
logPort([mdl '/Rig (Simscape)'], 1:7);
logPort([mdl '/NUCLEO-G474RE (E01)'], [1 3 4]);
logPort([mdl '/Experiment'], [1 2 4 5 6 8]);

annot(mdl, [40 420], sprintf(['Maglev Teaching Demonstrator - high-fidelity digital twin\n' ...
    'Edit controllers/student_controller.m and run  run_maglev(''controller'',''student'')\n' ...
    'Parameters: params/maglev_params.m   |   Guide: README.md']));
Simulink.BlockDiagram.arrangeSystem(ex);
save_system(mdl, fullfile(root, [mdl '.slx']));
add_lab_scene(mdl);          % lab room + camera frames for Multibody Explorer (commented out by default)
fprintf('Saved %s.slx\n', mdl);
end

%% ======================================================================
function buildRig(rig, root, parts, LIB)
% Inports / outports of the rig
ins = {'duty','nSLEEP','cup_z','cup_vz','tap_force','stop_pressed'};
for k = 1:numel(ins), ab(rig,'built-in/Inport',ins{k},[20 40+k*60 50 54+k*60]); end
outs = {'analog_V','gap_true','coil_current','VM','T_winding','ball_state','electrical'};
for k = 1:numel(outs), ab(rig,'built-in/Outport',outs{k},[2400 40+k*60 2430 54+k*60]); end

% ---------------- mechanics core
W  = ab(rig, LIB.world, 'World', [300 700 340 740]);
MC = ab(rig, LIB.mc, 'Mechanism Configuration', [200 780 260 820]);
set_param(MC,'GravityVector','[0 0 -P.g]');
SCm = ab(rig, LIB.solver, 'Solver Configuration', [200 860 260 900]);
pc(rig, W,'R',1, MC,'R',1); pc(rig, W,'R',1, SCm,'R',1);

% static CAD
cad = mksub(rig, 'Rig CAD (static parts)', [420 560 560 640]);
cp = ab(cad, LIB.cport, 'W', [20 100 50 120]); set_param(cp,'Side','Left');
y = 40; n = 0;
for k = 1:numel(parts)
    if ~strcmp(parts(k).body,'world'), continue; end
    n = n + 1;
    col = floor((n-1)/20); row = mod(n-1,20);
    h = ab(cad, LIB.fs, parts(k).name, [200+col*260 30+row*70 260+col*260 70+row*70]);
    setSolid(h, parts(k));
    pc(cad, cp,'R',1, h,'R',1);
end
pc(rig, W,'R',1, cad,'L',1);

% ---------------- steel ball (E03): 6-DOF
J6 = ab(rig, LIB.j6, 'Ball 6-DOF', [500 720 560 780]);
set_param(J6, 'PxPositionTargetSpecify','on','PxPositionTargetValue','INIT.ball(1)', ...
    'PyPositionTargetSpecify','on','PyPositionTargetValue','INIT.ball(2)', ...
    'PzPositionTargetSpecify','on','PzPositionTargetValue','INIT.ball(3)', ...
    'PxVelocityTargetSpecify','on','PyVelocityTargetSpecify','on','PzVelocityTargetSpecify','on', ...
    'SphVelocityTargetSpecify','on','SphVelocityTargetValue','[0 0 0]');
ball = ab(rig, LIB.sph, 'Steel Ball 12.7 mm (E03)', [640 720 700 780]);
set_param(ball,'SphereRadius','P.ball.R','InertiaType','Custom','Mass','P.ball.m', ...
    'CenterOfMass','[0 0 0]','MomentsOfInertia','P.ball.I*[1 1 1]','ProductsOfInertia','[0 0 0]', ...
    'GraphicVisPropType','AdvancedVisualProperties','GraphicDiffuseColor','[0.78 0.79 0.81 1]', ...
    'GraphicSpecularColor','[1 1 1 1]','GraphicAmbientColor','[0.25 0.25 0.26 1]','GraphicShininess','128');
pc(rig, W,'R',1, J6,'L',1); pc(rig, J6,'R',1, ball,'R',1);
TS = ab(rig, LIB.ts, 'Ball Sensor', [640 860 700 940]);
set_param(TS,'SenseXYZ','on','SenseXYZDot','on','SenseOmega','on');
pc(rig, W,'R',1, TS,'L',1); pc(rig, TS,'R',1, ball,'R',1);
EF = ab(rig, LIB.ef, 'Ball Wrench', [800 720 860 780]);
set_param(EF,'EnableForce','on','EnableTorque','on','ForceResolutionFrame','World','TorqueResolutionFrame','World');
pc(rig, EF,'R',1, ball,'R',1);

% ---------------- start support (M09) on a prismatic joint
RT = ab(rig, LIB.rt, 'Support axis', [400 1000 440 1040]);
set_param(RT,'TranslationMethod','Cartesian','TranslationCartesianOffset','[P.axisXY 0]');
PJ = ab(rig, LIB.pj, 'Support slide', [500 1000 560 1060]);
set_param(PJ,'MotionActuationMode','InputMotion','TorqueActuationMode','ComputedTorque');
pc(rig, W,'R',1, RT,'L',1); pc(rig, RT,'R',1, PJ,'L',1);
sup = mksub(rig, 'Support CAD (moving)', [640 1000 760 1060]);
cp2 = ab(sup, LIB.cport, 'F', [20 100 50 120]); set_param(cp2,'Side','Left');
n = 0;
for k = 1:numel(parts)
    if ~strcmp(parts(k).body,'support'), continue; end
    n = n + 1;
    h = ab(sup, LIB.fs, parts(k).name, [200 30+n*70 260 70+n*70]);
    setSolid(h, parts(k)); set_param(h,'Mass','0.012');
    pc(sup, cp2,'R',1, h,'R',1);
end
pc(rig, PJ,'R',1, sup,'L',1);
spz = ab(rig, LIB.s2ps, 'cup z PS', [400 1100 440 1130]);
set_param(spz,'Unit','m','FilteringAndDerivatives','filter','SimscapeFilterOrder','2','InputFilterTimeConstant','2e-3');
add_line(rig,'cup_z/1','cup z PS/1'); pc(rig, spz,'R',1, PJ,'L',2);

% ---------------- stop button mushroom (E11): latches down when pressed
RT2 = ab(rig, LIB.rt, 'Stop button axis', [400 1180 440 1220]);
set_param(RT2,'TranslationMethod','Cartesian','TranslationCartesianOffset','P.geom.estopPos*1e-3');
PJ2 = ab(rig, LIB.pj, 'Stop plunger', [500 1180 560 1240]);
set_param(PJ2,'MotionActuationMode','InputMotion','TorqueActuationMode','ComputedTorque');
pc(rig, W,'R',1, RT2,'L',1); pc(rig, RT2,'R',1, PJ2,'L',1);
est = mksub(rig, 'Stop button CAD (moving)', [640 1180 760 1240]);
cp3 = ab(est, LIB.cport, 'F', [20 100 50 120]); set_param(cp3,'Side','Left');
n = 0;
for k = 1:numel(parts)
    if ~strcmp(parts(k).body,'estop'), continue; end
    n = n + 1;
    h = ab(est, LIB.fs, parts(k).name, [200 30+n*70 260 70+n*70]);
    setSolid(h, parts(k)); set_param(h,'Mass','0.01');
    pc(est, cp3,'R',1, h,'R',1);
end
pc(rig, PJ2,'R',1, est,'L',1);
ab(rig,'simulink/Math Operations/Gain','stroke',[300 1260 340 1290]); set_param([rig '/stroke'],'Gain','-P.geom.estopTravel*1e-3');
sps = ab(rig, LIB.s2ps, 'stop z PS', [400 1260 440 1290]);
set_param(sps,'Unit','m','FilteringAndDerivatives','filter','SimscapeFilterOrder','2','InputFilterTimeConstant','8e-3');
add_line(rig,'stop_pressed/1','stroke/1'); add_line(rig,'stroke/1','stop z PS/1'); pc(rig, sps,'R',1, PJ2,'L',2);

% ---------------- electromagnet (E02) coupling
EMh = ab(rig, LIB.em, 'Electromagnet (E02)', [1000 820 1100 940]);
set_param(EMh,'R20','P.coil.R20','alpha','P.coil.alphaCu','Tref','P.coil.Tref','Linf','P.coil.Linf', ...
    'Km','P.coil.Km','z0','P.coil.z0','isat','P.coil.isat','sigR','P.coil.sigR','zPole','P.zPole', ...
    'xAxis','P.axisXY(1)','yAxis','P.axisXY(2)','Rb','P.ball.R');
pc(rig, TS,'R',3, EMh,'L',3);   % position
pc(rig, TS,'R',4, EMh,'L',4);   % velocity
pc(rig, EMh,'R',2, EF,'L',1);      % total force = magnetic + contact + tap

% ---------------- contact / air (Simulink MATLAB Function)
cv = {'pos','vel','omega'}; tsIdx = [3 4 2]; units = {'m','m/s','rad/s'};
for k = 1:3
    h = ab(rig, LIB.ps2s, ['ball ' cv{k}], [800 980+k*50 840 1000+k*50]);
    set_param(h,'Unit',units{k});
    pc(rig, TS,'R',tsIdx(k), h,'L',1);
end
ab(rig,'simulink/Signal Routing/Mux','cup mux',[860 1220 865 1260]); set_param([rig '/cup mux'],'Inputs','2');
add_line(rig,'cup_z/1','cup mux/1'); add_line(rig,'cup_vz/1','cup mux/2');
ab(rig,'simulink/User-Defined Functions/MATLAB Function','Contact & air forces',[940 1020 1120 1200]);
setMF([rig '/Contact & air forces'], sprintf(['function [F, T, info] = fcn(p, v, w, cup, tap, CP)\n%%#codegen\n' ...
    '%% Hunt-Crossley contacts (pole face/edge, tube wall, cup O-ring, catch pad),\n' ...
    '%% Coulomb friction, rolling resistance and air drag. See ball_contact_forces.m\n' ...
    '[F, T, info] = ball_contact_forces(p, v, w, cup, CP);\nF = F + tap;\n']), {'CP'});
setParamData([rig '/Contact & air forces'], {'CP','CP'});
for k = 1:3, add_line(rig, sprintf('ball %s/1', cv{k}), sprintf('Contact & air forces/%d',k)); end
add_line(rig,'cup mux/1','Contact & air forces/4'); add_line(rig,'tap_force/1','Contact & air forces/5');
fps = ab(rig, LIB.s2ps, 'contact F PS', [1180 1030 1220 1060]); set_param(fps,'Unit','N','FilteringAndDerivatives','zero');
tps = ab(rig, LIB.s2ps, 'contact T PS', [1180 1090 1220 1120]); set_param(tps,'Unit','N*m','FilteringAndDerivatives','zero');
add_line(rig,'Contact & air forces/1','contact F PS/1'); add_line(rig,'Contact & air forces/2','contact T PS/1');
pc(rig, fps,'R',1, EMh,'L',5); pc(rig, tps,'R',1, EF,'L',2);

% ---------------- drive electronics (E07 supply, E12 fuse, E04 bridge)
x0 = 1300; y0 = 300;
PSU = ab(rig, LIB.psu, 'Supply 24 V (E07)', [x0 y0 x0+60 y0+60]);
set_param(PSU,'Vset','P.psu.Vset','Rout','P.psu.Rout','Ilim','P.psu.Ilim','Rcc','P.psu.Rcc','Rsink','P.psu.Rsink');
Cout = ab(rig, LIB.cap, 'Adapter output cap', [x0+100 y0+80 x0+130 y0+120]); setCap(Cout,'P.psu.Cout','P.psu.ESR');
Rc = ab(rig, LIB.res, 'Supply lead', [x0+150 y0 x0+190 y0+20]); set_param(Rc,'R','P.psu.Rcable');
FU = ab(rig, LIB.fuse, 'Fuse T3.15A (E12)', [x0+230 y0-10 x0+290 y0+40]);
set_param(FU,'Rcold','P.fuse.Rcold','I2t','P.fuse.I2t','tau','P.fuse.tau');
Cb = ab(rig, LIB.cap, 'Bulk cap 470uF (E14)', [x0+330 y0+80 x0+360 y0+120]); setCap(Cb,'P.drv.Cbulk','P.drv.ESR');
HB = ab(rig, LIB.hb, 'DRV8874 (E04)', [x0+420 y0-20 x0+520 y0+120]);
set_param(HB,'Rds','P.drv.Rds','Vf','P.drv.Vf','Itrip','P.drv.Itrip','dItrip','P.drv.dItrip', ...
    'Aprop','P.drv.Aipropi','Rprop','P.drv.Ripropi','Iq','P.drv.Iq','Vuvlo','P.drv.Vuvlo');
GND = ab(rig, LIB.eref, 'GND', [x0+20 y0+200 x0+50 y0+230]);
Rh = ab(rig, LIB.res, 'Coil cable + connector (E13)', [x0+580 y0 x0+620 y0+20]); set_param(Rh,'R','P.harness.Rcoil');
Isns = ab(rig, LIB.isens, 'Coil current', [x0+660 y0-10 x0+700 y0+30]);
Vsns = ab(rig, LIB.vsens, 'VM sense', [x0+380 y0+150 x0+420 y0+190]);
B1 = ab(rig, LIB.res, 'Bleed 1', [x0+560 y0+150 x0+600 y0+170]); set_param(B1,'R','1e6');
B2 = ab(rig, LIB.res, 'Bleed 2', [x0+640 y0+150 x0+680 y0+170]); set_param(B2,'R','1e6');
% supply: p -> lead -> fuse -> VM ; n -> GND
pc(rig, PSU,'R',1, Rc,'L',1); pc(rig, PSU,'R',1, Cout,'L',1);
pc(rig, PSU,'R',2, GND,'L',1); pc(rig, Cout,'R',1, GND,'L',1);
pc(rig, Rc,'R',1, FU,'L',1);
pc(rig, FU,'R',1, HB,'L',1); pc(rig, FU,'R',1, Cb,'L',1); pc(rig, FU,'R',1, Vsns,'L',1);
pc(rig, HB,'L',2, GND,'L',1); pc(rig, Cb,'R',1, GND,'L',1); pc(rig, Vsns,'R',2, GND,'L',1);
% bridge -> harness -> current sensor -> coil + ; coil - -> OUT2
pc(rig, HB,'R',1, Rh,'L',1); pc(rig, Rh,'R',1, Isns,'L',1);
pc(rig, Isns,'R',2, EMh,'L',1); pc(rig, EMh,'L',2, HB,'R',2);
pc(rig, HB,'R',1, B1,'L',1); pc(rig, B1,'R',1, GND,'L',1);
pc(rig, HB,'R',2, B2,'L',1); pc(rig, B2,'R',1, GND,'L',1);
dps = ab(rig, LIB.s2ps, 'duty PS', [x0+300 y0-100 x0+340 y0-70]); set_param(dps,'Unit','1','FilteringAndDerivatives','zero');
eps_ = ab(rig, LIB.s2ps, 'nSLEEP PS', [x0+300 y0-50 x0+340 y0-20]); set_param(eps_,'Unit','1','FilteringAndDerivatives','zero');
add_line(rig,'duty/1','duty PS/1'); add_line(rig,'nSLEEP/1','nSLEEP PS/1');
pc(rig, dps,'R',1, HB,'L',3); pc(rig, eps_,'R',1, HB,'L',4);

% ---------------- thermal network of the coil
tx = 1300; ty = 800;
Cw = ab(rig, LIB.tmass, 'Winding + bobbin', [tx ty tx+50 ty+50]); setTM(Cw,'P.therm.Cw');
Cc = ab(rig, LIB.tmass, 'Core', [tx+200 ty tx+250 ty+50]);        setTM(Cc,'P.therm.Ccore');
Cf = ab(rig, LIB.tmass, 'Hanger + frame', [tx+400 ty tx+450 ty+50]); setTM(Cf,'P.therm.Cfr');
R1 = ab(rig, LIB.tres, 'Bobbin wall', [tx+80 ty+80 tx+120 ty+100]); set_param(R1,'resistance','P.therm.Rwc');
R2 = ab(rig, LIB.tres, 'Core-hanger contact', [tx+280 ty+80 tx+320 ty+100]); set_param(R2,'resistance','P.therm.Rcf');
H1 = ab(rig, LIB.conv, 'Winding convection', [tx ty+160 tx+40 ty+180]); set_param(H1,'area','P.therm.Aw','heat_tr_coeff','P.therm.hw');
H2 = ab(rig, LIB.conv, 'Frame convection', [tx+400 ty+160 tx+440 ty+180]); set_param(H2,'area','P.therm.Afr','heat_tr_coeff','P.therm.hfr');
Ta = ab(rig, LIB.tsrc, 'Lab ambient', [tx+200 ty+240 tx+240 ty+280]); set_param(Ta,'temperature','INIT.Tamb');
Tsn = ab(rig, LIB.tsens, 'Winding temperature', [tx-120 ty tx-80 ty+40]);
pc(rig, EMh,'R',1, Cw,'L',1);
pc(rig, Cw,'L',1, R1,'L',1); pc(rig, R1,'R',1, Cc,'L',1);
pc(rig, Cc,'L',1, R2,'L',1); pc(rig, R2,'R',1, Cf,'L',1);
pc(rig, Cw,'L',1, H1,'L',1); pc(rig, H1,'R',1, Ta,'L',1);
pc(rig, Cf,'L',1, H2,'L',1); pc(rig, H2,'R',1, Ta,'L',1);
pc(rig, Cw,'L',1, Tsn,'L',1);
TR0 = ab(rig, 'fl_lib/Thermal/Thermal Elements/Thermal Reference', 'Thermal ref', [tx-120 ty+80 tx-90 ty+110]);
pc(rig, Tsn,'R',1, TR0,'L',1);

% ---------------- PS -> Simulink outputs
o = struct();
o.I    = ps2s(rig, 'i coil',  'A', Isns, 'R', 1, [1800 280]);
o.VM   = ps2s(rig, 'v VM',    'V', Vsns, 'R', 1, [1800 340]);
o.prop = ps2s(rig, 'v IPROPI','V', HB, 'R', 3, [1800 400]);
o.act  = ps2s(rig, 'bridge active','1', HB, 'R', 4, [1800 460]);
o.fuse = ps2s(rig, 'fuse blown','1', FU, 'R', 2, [1800 520]);
o.gap  = ps2s(rig, 'gap',     'm', EMh, 'R', 4, [1800 580]);
o.Fm   = ps2s(rig, 'magnetic force', 'N', EMh, 'R', 3, [1800 640]);
o.Tw   = ps2s(rig, 'T winding', 'K', Tsn, 'R', 2, [1800 700]);

% ---------------- analog front ends
% optical sensor E06: geometry -> photocurrent -> TIA -> clamp -> RC
ab(rig,'simulink/User-Defined Functions/MATLAB Function','Shadow optics (E06)',[1500 1250 1640 1330]);
setMF([rig '/Shadow optics (E06)'], sprintf(['function [frac, Iph] = fcn(p, OP)\n%%#codegen\n' ...
    '%% LED beam through a slit, shadowed by the ball. See shadow_sensor.m\n' ...
    '[frac, Iph] = shadow_sensor(p, OP);\n']), {'OP'});
setParamData([rig '/Shadow optics (E06)'], {'OP','OP'});
add_line(rig,'ball pos/1','Shadow optics (E06)/1');
ab(rig,'simulink/Sources/Sine Wave','100 Hz flicker',[1500 1360 1530 1390]);
set_param([rig '/100 Hz flicker'],'Amplitude','OP.Iflick','Frequency','2*pi*100','Bias','OP.Iamb + OP.Idark');
ab(rig,'simulink/Math Operations/Sum','photo sum',[1680 1280 1700 1300]);
add_line(rig,'Shadow optics (E06)/2','photo sum/1'); add_line(rig,'100 Hz flicker/1','photo sum/2');
ab(rig,'simulink/Continuous/Transfer Fcn','TIA (Rf, GBW)',[1740 1270 1820 1310]);
set_param([rig '/TIA (Rf, GBW)'],'Numerator','OP.Rf','Denominator','[1/OP.wTIA 1]');
ab(rig,'simulink/Discontinuities/Saturation','op-amp rails',[1850 1270 1890 1310]); set_param([rig '/op-amp rails'],'UpperLimit','OP.Vsat','LowerLimit','0.01');
ab(rig,'simulink/Continuous/Transfer Fcn','RC anti-alias',[1920 1270 2000 1310]); set_param([rig '/RC anti-alias'],'Denominator','[1/OP.wAA 1]');
ab(rig,'simulink/Sources/Random Number','sensor noise',[1920 1340 1960 1370]);
set_param([rig '/sensor noise'],'Variance','OP.vnoise^2','Seed','MAGLEV_SEED(1)','SampleTime','P.mcu.Ts');
ab(rig,'simulink/Math Operations/Sum','vpos',[2040 1280 2060 1300]);
add_line(rig,'photo sum/1','TIA (Rf, GBW)/1'); add_line(rig,'TIA (Rf, GBW)/1','op-amp rails/1');
add_line(rig,'op-amp rails/1','RC anti-alias/1'); add_line(rig,'RC anti-alias/1','vpos/1'); add_line(rig,'sensor noise/1','vpos/2');
% IPROPI RC
ab(rig,'simulink/Continuous/Transfer Fcn','IPROPI RC',[1900 390 1980 420]); set_param([rig '/IPROPI RC'],'Denominator','[1e-4 1]');
add_line(rig, o.prop, 'IPROPI RC/1');
% NTC
ab(rig,'simulink/Continuous/Transfer Fcn','NTC bead lag',[1900 690 1980 720]); set_param([rig '/NTC bead lag'],'Denominator','[P.ntc.tau 1]');
ab(rig,'simulink/Math Operations/Bias','T offset',[1860 740 1890 760]); set_param([rig '/T offset'],'Bias','-INIT.Tamb');
ab(rig,'simulink/Math Operations/Bias','T restore',[2000 690 2030 720]); set_param([rig '/T restore'],'Bias','INIT.Tamb');
add_line(rig, o.Tw, 'T offset/1'); add_line(rig,'T offset/1','NTC bead lag/1'); add_line(rig,'NTC bead lag/1','T restore/1');
ab(rig,'simulink/User-Defined Functions/MATLAB Function','NTC divider (E10)',[2060 680 2180 730]);
setMF([rig '/NTC divider (E10)'], sprintf(['function v = fcn(T, R25, B, Rdiv)\n%%#codegen\n' ...
    'R = R25*exp(B*(1/T - 1/298.15));\nv = 3.3*R/(R + Rdiv);\n']), {'R25','B','Rdiv'});
setParamData([rig '/NTC divider (E10)'], {'R25','P.ntc.R25';'B','P.ntc.B';'Rdiv','P.ntc.Rdiv'});
add_line(rig,'T restore/1','NTC divider (E10)/1');
ab(rig,'simulink/Math Operations/Gain','VM divider',[1900 330 1940 360]); set_param([rig '/VM divider'],'Gain','P.mcu.vbusDiv');
add_line(rig, o.VM, 'VM divider/1');
ab(rig,'simulink/Signal Routing/Mux','analog mux',[2250 60 2255 160]); set_param([rig '/analog mux'],'Inputs','4');
add_line(rig,'vpos/1','analog mux/1'); add_line(rig,'IPROPI RC/1','analog mux/2');
add_line(rig,'NTC divider (E10)/1','analog mux/3'); add_line(rig,'VM divider/1','analog mux/4');
add_line(rig,'analog mux/1','analog_V/1');
add_line(rig, o.gap, 'gap_true/1');
add_line(rig, o.I, 'coil_current/1');
add_line(rig, o.VM, 'VM/1');
add_line(rig, o.Tw, 'T_winding/1');
ab(rig,'simulink/Signal Routing/Mux','ball mux',[2250 980 2255 1140]); set_param([rig '/ball mux'],'Inputs','5');
add_line(rig,'ball pos/1','ball mux/1'); add_line(rig,'ball vel/1','ball mux/2'); add_line(rig,'ball omega/1','ball mux/3');
add_line(rig, o.Fm, 'ball mux/4'); add_line(rig,'Contact & air forces/3','ball mux/5');
add_line(rig,'ball mux/1','ball_state/1');
ab(rig,'simulink/Signal Routing/Mux','elec mux',[2250 400 2255 560]); set_param([rig '/elec mux'],'Inputs','5');
add_line(rig, o.prop, 'elec mux/1'); add_line(rig, o.act, 'elec mux/2'); add_line(rig, o.fuse, 'elec mux/3');
add_line(rig,'Shadow optics (E06)/1','elec mux/4'); add_line(rig,'vpos/1','elec mux/5');
add_line(rig,'elec mux/1','electrical/1');
end

%% ====================================================================== helpers
function L = libpaths()
L.world = sprintf('sm_lib/Frames and\nTransforms/World Frame');
L.rt    = sprintf('sm_lib/Frames and\nTransforms/Rigid\nTransform');
L.ts    = sprintf('sm_lib/Frames and\nTransforms/Transform\nSensor');
L.mc    = 'sm_lib/Utilities/Mechanism Configuration';
L.j6    = 'sm_lib/Joints/6-DOF Joint';
L.pj    = sprintf('sm_lib/Joints/Prismatic\nJoint');
L.fs    = 'sm_lib/Body Elements/File Solid';
L.sph   = 'sm_lib/Body Elements/Spherical Solid';
L.ef    = sprintf('sm_lib/Forces and\nTorques/External Force\nand Torque');
L.solver= 'nesl_utility/Solver Configuration';
L.s2ps  = 'nesl_utility/Simulink-PS Converter';
L.ps2s  = 'nesl_utility/PS-Simulink Converter';
L.cport = 'nesl_utility/Connection Port';
L.psadd = 'fl_lib/Physical Signals/Functions/PS Add';
L.cap   = 'fl_lib/Electrical/Electrical Elements/Capacitor';
L.res   = 'fl_lib/Electrical/Electrical Elements/Resistor';
L.eref  = 'fl_lib/Electrical/Electrical Elements/Electrical Reference';
L.isens = 'fl_lib/Electrical/Electrical Sensors/Current Sensor';
L.vsens = 'fl_lib/Electrical/Electrical Sensors/Voltage Sensor';
L.tmass = 'fl_lib/Thermal/Thermal Elements/Thermal Mass';
L.tres  = 'fl_lib/Thermal/Thermal Elements/Thermal Resistance';
L.conv  = sprintf('fl_lib/Thermal/Thermal Elements/Convective Heat\nTransfer');
L.tsrc  = 'fl_lib/Thermal/Thermal Sources/Temperature Source';
L.tsens = 'fl_lib/Thermal/Thermal Sensors/Temperature Sensor';
b = find_system('maglev_lib','SearchDepth',1,'Type','Block');
pick = @(key) b{contains(strrep(b,newline,' '), key)};
L.em   = pick('Electromagnet');
L.hb   = pick('DRV8874');
L.psu  = pick('DC Adapter');
L.fuse = pick('Fuse');
end

function h = ab(sys, lib, name, pos)
h = add_block(lib, [sys '/' name], 'Position', pos);
end

function s = mksub(parent, name, pos)
s = [parent '/' name];
add_block('built-in/Subsystem', s, 'Position', pos);
end

function pc(sys, h1, s1, i1, h2, s2, i2)
p1 = get_param(h1,'PortHandles'); p2 = get_param(h2,'PortHandles');
a = pick(p1, s1, i1); b = pick(p2, s2, i2);
add_line(sys, a, b, 'autorouting', 'on');
end
function p = pick(ph, s, i)
if s == 'L', p = ph.LConn(i); else, p = ph.RConn(i); end
end

function h = named(sys, src, dst, nm)
h = add_line(sys, src, dst, 'autorouting', 'on');
set_param(h, 'Name', nm);
end

function out = ps2s(sys, name, unit, hsrc, side, idx, xy)
h = ab(sys, 'nesl_utility/PS-Simulink Converter', name, [xy(1) xy(2) xy(1)+40 xy(2)+30]);
set_param(h,'Unit',unit);
pc(sys, hsrc, side, idx, h, 'L', 1);
out = [name '/1'];
end

function setSolid(h, part)
m = part.mat;
[~, f, e] = fileparts(part.file);
set_param(h, 'ExtGeomFileName', [f e], 'UnitType','Custom', 'ExtGeomFileUnits','mm', ...
    'InertiaType','PointMass', 'Mass','0.05', ...
    'GraphicType','FromGeometry', 'GraphicVisPropType','AdvancedVisualProperties', ...
    'GraphicDiffuseColor', mat2str([m.rgb m.opacity],4), ...
    'GraphicSpecularColor', mat2str(m.spec,3), ...
    'GraphicAmbientColor', mat2str([0.25*m.rgb 1],3), ...
    'GraphicEmissiveColor', mat2str(m.emis,3), ...
    'GraphicShininess', num2str(min(128,m.shin)));
end

function setCap(h, C, esr)
set_param(h,'c',C,'r',esr,'g','1e-9');
try
    set_param(h,'vc_specify','on','vc','P.psu.Vset','vc_priority','High');
catch
end
end

function setTM(h, Cth)
set_param(h,'mass',[Cth '/385'],'sp_heat','385');
try
    set_param(h,'T_specify','on','T','INIT.Tamb','T_priority','High');
catch
end
end

function setMF(blk, code, params) %#ok<INUSD>
rt = sfroot;
ch = rt.find('-isa','Stateflow.EMChart','Path',blk);
ch.Script = code;
end

function setParamData(blk, map)
rt = sfroot;
ch = rt.find('-isa','Stateflow.EMChart','Path',blk);
for k = 1:size(map,1)
    d = ch.find('-isa','Stateflow.Data','Name',map{k,1});
    d.Scope = 'Parameter';
end
% Parameters are resolved by name from the workspace. Map names that differ
% from the workspace expression are resolved through block-level aliases.
for k = 1:size(map,1)
    if ~strcmp(map{k,1}, map{k,2})
        aliasParam(blk, map{k,1}, map{k,2});
    end
end
end

function aliasParam(blk, name, expr)
% Wrap the MATLAB Function block in a masked subsystem parameter: simplest
% robust approach is a mask on the MATLAB Function block itself.
mk = Simulink.Mask.get(blk);
if isempty(mk), mk = Simulink.Mask.create(blk); end
if isempty(mk.getParameter(name))
    mk.addParameter('Name', name, 'Prompt', name, 'Value', expr, 'Type', 'edit');
end
end

function buildDashboard(mdl)
% Student control panel: live controls (bound to the UI constants) and
% live displays (bound to signals). Interactive while the model runs.
% Plumbing (UI constants, unit conversions) sits in a column to the right
% and reaches the model through Goto/From tags.
x0 = 40; y0 = 760; P = evalin('base','P');
caption(mdl, [x0 y0-110], sprintf(['STUDENT CONTROL PANEL - press Run in the toolstrip, set the gap with the knob, then press Start levitation\n' ...
    'The piston carries the ball to the set-point, lets go when the controller starts, and at Finish lifts it off the magnet and lowers it.']), 12, 'bold');
% ---------------- plumbing column (right)
px = x0 + 1220;
caption(mdl, [px y0-110], 'Panel plumbing (do not edit)', 9, 'normal');
c = {'UI setpoint [mm]', num2str(P.ui.setpoint0); 'UI stop', '0'; 'UI flick', '0'; 'UI finish', '0'; 'UI start', '0'};
for k = 1:5
    ab(mdl, 'simulink/Sources/Constant', c{k,1}, [px y0-80+k*40 px+60 y0-60+k*40]);
    set_param([mdl '/' c{k,1}], 'Value', c{k,2});
end
ab(mdl, 'simulink/Signal Routing/Mux', 'ui mux', [px+120 y0-40 px+125 y0+150]); set_param([mdl '/ui mux'], 'Inputs', '5');
for k = 1:5, add_line(mdl, [c{k,1} '/1'], sprintf('ui mux/%d', k)); end
tagOut(mdl, 'ui mux/1', 'UI', [px+150 y0+45 px+200 y0+65]);
tagIn(mdl, 'Experiment/1', 'UI', [-60 115 -5 135]);
% display signals, each from a tag, named for the panel
sig = {'GAP', 'Rig (Simscape)/2', 'Air gap [mm]', 'Gain', '1e3';
       'IC',  'Rig (Simscape)/3', 'Coil current [A]', 'Gain', '1';
       'TW',  'Rig (Simscape)/5', 'Winding temperature [degC]', 'Bias', '-273.15';
       'EL',  'Rig (Simscape)/7', 'Driver on', 'Selector', '2';
       'STP', 'Experiment/4', 'STOP pressed', 'Gain', '1'};
for k = 1:size(sig,1)
    yy = y0 + 200 + (k-1)*50;
    tagOut(mdl, sig{k,2}, sig{k,1}, [1240 470+k*30 1290 485+k*30]);
    tagIn(mdl, '', sig{k,1}, [px yy px+50 yy+20]);
    blk = [mdl '/' sig{k,3}];
    switch sig{k,4}
        case 'Gain', add_block('simulink/Math Operations/Gain', blk, 'Position', [px+80 yy-5 px+130 yy+25], 'Gain', sig{k,5});
        case 'Bias', add_block('simulink/Math Operations/Bias', blk, 'Position', [px+80 yy-5 px+130 yy+25], 'Bias', sig{k,5});
        case 'Selector', add_block('simulink/Signal Routing/Selector', blk, 'Position', [px+80 yy-5 px+130 yy+25], ...
                'InputPortWidth', '5', 'Indices', sig{k,5});
    end
    add_line(mdl, ['From ' sig{k,1} '/1'], [sig{k,3} '/1']);
    ab(mdl, 'simulink/Sinks/Terminator', ['t ' sig{k,1}], [px+160 yy px+175 yy+20]);
    h = add_line(mdl, [sig{k,3} '/1'], ['t ' sig{k,1} '/1']); set_param(h, 'Name', sig{k,3});
    logOut([mdl '/' sig{k,3}]);
end
tagOut(mdl, 'Experiment/8', 'STATUS', [470 395 530 415]);
tagIn(mdl, '', 'STATUS', [px y0+470 px+50 y0+490]);
ab(mdl, 'simulink/Signal Routing/Demux', 'status demux', [px+80 y0+450 px+85 y0+690]); set_param([mdl '/status demux'], 'Outputs', '6');
add_line(mdl, 'From STATUS/1', 'status demux/1');
nm = {'Run phase','Levitating','Set-point [mm]','Finish requested','Flicks','Piston z [m]'};
for k = 1:6
    yy = y0 + 440 + k*38;
    ab(mdl, 'simulink/Signal Attributes/Signal Conversion', nm{k}, [px+120 yy px+170 yy+20]);
    add_line(mdl, sprintf('status demux/%d', k), [nm{k} '/1']);
    ab(mdl, 'simulink/Sinks/Terminator', ['t ' nm{k}], [px+200 yy px+215 yy+20]);
    h = add_line(mdl, [nm{k} '/1'], ['t ' nm{k} '/1']); set_param(h, 'Name', nm{k});
    logOut([mdl '/' nm{k}]);
end
% ---------------- controls (row 1)
kn = ab(mdl, 'simulink_hmi_blocks/Knob', 'Set-point knob', [x0 y0 x0+170 y0+170]);
set_param(kn, 'Limits', [P.ui.gapRange(1) 0.5 P.ui.gapRange(2)], 'LabelPosition', 'Hide');
bindParam(kn, [mdl '/UI setpoint [mm]']);
caption(mdl, [x0+20 y0+175], sprintf('SET-POINT GAP [mm]\n(%.1f - %.1f mm)', P.ui.gapRange), 10, 'bold');
tg = ab(mdl, 'simulink_hmi_blocks/Toggle Switch', 'Stop switch', [x0+210 y0+30 x0+300 y0+150]);
try
    st = get_param(tg, 'States'); st(1).Value = 0; st(2).Value = 1;
    if isfield(st, 'Label'), st(1).Label = 'RUN'; st(2).Label = 'STOP'; end
    set_param(tg, 'States', st);
catch
end
set_param(tg, 'LabelPosition', 'Hide'); bindParam(tg, [mdl '/UI stop']);
caption(mdl, [x0+200 y0+175], sprintf('EMERGENCY STOP\n(latching)'), 10, 'bold');
sb = ab(mdl, 'simulink_hmi_blocks/Push Button', 'Start button', [x0+340 y0-20 x0+470 y0+25]);
% Latching buttons: every click toggles the value and the supervisor treats
% each change as one click, so a quick click is never missed by the
% slower-than-real-time simulation.
set_param(sb, 'ButtonText', 'Start levitation', 'ButtonType', 'Latch', 'OnValue', '1');
bindParam(sb, [mdl '/UI start']);
fl = ab(mdl, 'simulink_hmi_blocks/Push Button', 'Flick button', [x0+340 y0+45 x0+470 y0+90]);
set_param(fl, 'ButtonText', 'Flick ball', 'ButtonType', 'Latch', 'OnValue', '1');
bindParam(fl, [mdl '/UI flick']);
d3 = ab(mdl, 'simulink_hmi_blocks/Display', 'Flick count display', [x0+478 y0+50 x0+505 y0+85]);
set_param(d3, 'LabelPosition', 'Hide'); bindSig(d3, [mdl '/Flicks'], 1);
fi = ab(mdl, 'simulink_hmi_blocks/Push Button', 'Finish button', [x0+340 y0+110 x0+470 y0+155]);
set_param(fi, 'ButtonText', 'Finish & catch', 'ButtonType', 'Latch', 'OnValue', '1');
bindParam(fi, [mdl '/UI finish']);
caption(mdl, [x0+345 y0+175], sprintf('Start = controller on, release ball\nFlick = tap the ball (number = flicks so far)\nFinish = catch, lower, end run'), 9, 'normal');
% ---------------- gauges (row 1)
g1 = ab(mdl, 'simulink_hmi_blocks/Gauge', 'Gap gauge', [x0+510 y0 x0+680 y0+170]);
set_param(g1, 'Limits', [0 1 12], 'LabelPosition', 'Hide'); bindSig(g1, [mdl '/Air gap [mm]'], 1);
caption(mdl, [x0+550 y0+175], 'AIR GAP [mm]', 10, 'bold');
g2 = ab(mdl, 'simulink_hmi_blocks/Gauge', 'Current gauge', [x0+710 y0 x0+880 y0+170]);
set_param(g2, 'Limits', [0 0.5 3], 'LabelPosition', 'Hide'); bindSig(g2, [mdl '/Coil current [A]'], 1);
caption(mdl, [x0+735 y0+175], 'COIL CURRENT [A]', 10, 'bold');
% ---------------- status row
yS = y0 + 230;
d1 = ab(mdl, 'simulink_hmi_blocks/Display', 'Temperature display', [x0 yS x0+170 yS+45]);
set_param(d1, 'LabelPosition', 'Hide', 'Format', 'short'); bindSig(d1, [mdl '/Winding temperature [degC]'], 1);
caption(mdl, [x0 yS+50], 'WINDING TEMPERATURE [degC]', 9, 'bold');
d2 = ab(mdl, 'simulink_hmi_blocks/Display', 'Phase display', [x0+210 yS x0+300 yS+45]);
set_param(d2, 'LabelPosition', 'Hide'); bindSig(d2, [mdl '/Run phase'], 1);
caption(mdl, [x0+200 yS+50], sprintf(['RUN PHASE\n-1 waiting for Start   0 hold   1 release   2 run\n' ...
    '3-5 catching   6 hand-over   7 lowering   8 done\n' ...
    '10 STOPPED   11 recovering   12 ball lost (Finish ends the run)']), 9, 'bold');
lampSpec = {'Levitating lamp', [mdl '/Levitating'], [0.1 0.75 0.2], 'LEVITATING';
            'Driver lamp', [mdl '/Driver on'], [0.1 0.75 0.2], 'DRIVER ON';
            'Stop lamp', [mdl '/STOP pressed'], [0.9 0.1 0.1], 'STOP'};
for k = 1:3
    xx = x0 + 380 + (k-1)*130;
    lp = ab(mdl, 'simulink_hmi_blocks/Lamp', lampSpec{k,1}, [xx yS xx+45 yS+45]);
    set_param(lp, 'LabelPosition', 'Hide');
    try
        sc = get_param(lp, 'StateColors'); sc(1).Value = 1; sc(1).Color = lampSpec{k,3}; set_param(lp, 'StateColors', sc(1));
    catch
    end
    bindSig(lp, lampSpec{k,2}, 1);
    caption(mdl, [xx-10 yS+50], lampSpec{k,4}, 9, 'bold');
end
% ---------------- live scope
yC = y0 + 330;
ds = ab(mdl, 'simulink_hmi_blocks/Dashboard Scope', 'Gap scope live', [x0 yC x0+880 yC+230]);
set_param(ds, 'YLimits', [0 12], 'TimeSpan', '10', 'LegendPosition', 'Top', 'LabelPosition', 'Hide');
bindSig(ds, {[mdl '/Air gap [mm]'], 1; [mdl '/Set-point [mm]'], 1});
caption(mdl, [x0 yC+235], 'LIVE: air gap (true) and set-point [mm], last 10 s of simulated time', 9, 'bold');
end

function logOut(blk)
% mark a block output for logging: keeps the signal alive for the dashboard
ph = get_param(blk, 'PortHandles');
set_param(ph.Outport(1), 'DataLogging', 'on');
end

function tagOut(mdl, src, tag, pos)
g = [mdl '/Goto ' tag];
add_block('simulink/Signal Routing/Goto', g, 'Position', pos, 'GotoTag', tag, 'TagVisibility', 'local', 'ShowName', 'off');
add_line(mdl, src, ['Goto ' tag '/1'], 'autorouting', 'on');
end

function tagIn(mdl, dst, tag, pos)
f = [mdl '/From ' tag];
if pos(1) < 0          % placed relative to the destination block's input port
    pp = get_param([mdl '/' strtok(dst, '/')], 'PortConnectivity');
    n = str2double(dst(find(dst == '/', 1, 'last')+1:end));
    xy = pp(n).Position; pos = [xy(1)-80 xy(2)-10 xy(1)-30 xy(2)+10];
end
add_block('simulink/Signal Routing/From', f, 'Position', pos, 'GotoTag', tag, 'ShowName', 'off');
if ~isempty(dst), add_line(mdl, ['From ' tag '/1'], dst, 'autorouting', 'on'); end
end

function caption(sys, xy, txt, fs, fw)
a = Simulink.Annotation([sys '/' 'caption']);
a.Text = txt; a.FontSize = fs; a.FontWeight = fw;
a.Position = [xy(1) xy(2) xy(1)+400 xy(2)+30];
end

function bindParam(dash, blk)
p = Simulink.HMI.ParamSourceInfo;
p.BlockPath = Simulink.BlockPath(blk);
p.ParamName = 'Value';
p.Element = '';
set_param(dash, 'Binding', p);
end

function bindSig(dash, blk, port)
if iscell(blk)
    specs = cell(1, size(blk,1));               % Dashboard Scope: cell array of specs
    for k = 1:size(blk,1)
        s = Simulink.HMI.SignalSpecification;
        s.BlockPath = Simulink.BlockPath(blk{k,1}); s.OutputPortIndex = blk{k,2};
        specs{k} = s;
    end
    set_param(dash, 'Binding', specs);
else
    s = Simulink.HMI.SignalSpecification;
    s.BlockPath = Simulink.BlockPath(blk); s.OutputPortIndex = port;
    set_param(dash, 'Binding', s);
end
end

function nameOutLines(blk)
% name every line leaving a subsystem after the outport it comes from
ph = get_param(blk,'PortHandles');
ob = find_system(blk,'SearchDepth',1,'BlockType','Outport');
for k = 1:numel(ob)
    n = str2double(get_param(ob{k},'Port'));
    l = get_param(ph.Outport(n),'Line');
    if l > 0, set_param(l,'Name',get_param(ob{k},'Name')); end
end
end

function logPort(blk, idx)
ph = get_param(blk,'PortHandles');
for k = idx
    set_param(ph.Outport(k),'DataLogging','on');
end
end

function annot(sys, xy, txt)
a = Simulink.Annotation([sys '/' 'note']);
a.Text = txt; a.Position = [xy(1) xy(2) xy(1)+900 xy(2)+40];
end
