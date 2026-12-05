function out = run_maglev(varargin)
%RUN_MAGLEV  Run the Maglev digital twin and plot the results.
%
%   out = run_maglev()                         template controller, default experiment
%   out = run_maglev('controller','student')   your controllers/student_controller.m
%   out = run_maglev('Tsim', 3, 'tStop', 2.5)  shorter run, press the stop at 2.5 s
%   out = run_maglev('visual', false)          no Mechanics Explorer (faster)
%   out = run_maglev('plot', false)
%   out = run_maglev('unreal', true)           photoreal Unreal Engine view (Simulink 3D Animation)
%   out = run_maglev('scene', true)            lab room and props in Multibody Explorer
%
%   The defaults for 'unreal', 'visual', 'plot' and 'scene' come from the SETTINGS
%   block at the top of startup_maglev.m.
%
%   Experiment options (override params/maglev_params.m for this run):
%     'Tsim'       stop time [s]
%     'tStop'      time the hardware stop button is pressed [s] (inf = never)
%     'tapForce'   [Fx Fy Fz] lateral flick applied for 4 ms at P.exp.tap.t [N]
%     'refGap'     constant reference gap [m] (replaces the step sequence)
%     'Tamb'       lab temperature [degC]
%     'student_ID' personalise the plant (mass, resistance, disturbance, noise); 0 = nominal
%     'catchAtEnd' false = no piston catch at the end of the run
root = fileparts(mfilename('fullpath'));
S = startup_maglev();                  % defaults for unreal / visual / plot live there
o = struct('student_ID',0,'catchAtEnd',[],'controller','template','Tsim',[],'tStop',[],'tapForce',[],'refGap',[], ...
    'Tamb',[],'visual',S.visual,'plot',S.plot,'unreal',S.unreal,'scene',S.scene,'model','maglev_digital_twin');
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k+1}; end

maglev_init('controller', o.controller, 'student_ID', o.student_ID);
EXP = evalin('base','EXP'); INIT = evalin('base','INIT');
if ~isempty(o.Tsim),     EXP.Tsim = o.Tsim; end
if ~isempty(o.tStop),    EXP.tStop = o.tStop; end
if ~isempty(o.tapForce), EXP.tap.F = o.tapForce; end
if ~isempty(o.catchAtEnd), EXP.catchAtEnd = o.catchAtEnd; end
if ~isempty(o.refGap),   EXP.refGap(:) = o.refGap; EXP.sineAmp = 0; end
if ~isempty(o.Tamb),     INIT.Tamb = 273.15 + o.Tamb; end
assignin('base','EXP',EXP); assignin('base','INIT',INIT);

mdl = o.model;
if ~bdIsLoaded(mdl), load_system(fullfile(root,[mdl '.slx'])); end
maglev_apply_view(mdl, o.unreal, o.visual, o.scene);
assignin('base', 'MAGLEV_VIEW_SET', true);      % tell the model's InitFcn not to re-apply defaults
cleanup = onCleanup(@() evalin('base', 'clear MAGLEV_VIEW_SET')); %#ok<NASGU>
fprintf('Simulating %g s with the %s controller (Unreal view %s, Multibody Explorer %s) ...\n', ...
    EXP.Tsim, o.controller, onoff(o.unreal), onoff(o.visual));
tic; out = sim(mdl); fprintf('done in %.1f s wall time\n', toc);
if o.plot, plot_maglev_results(out); end
end

function s = onoff(b)
if b, s = 'on'; else, s = 'off'; end
end
