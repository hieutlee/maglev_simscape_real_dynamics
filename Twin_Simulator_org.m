function [T, Y, U, out] = Twin_Simulator(control_law_handle, student_ID, varargin)
%Twin_Simulator Runs a discrete control law on the full digital twin of the rig.
%
%   [T, Y, U, out] = Twin_Simulator(control_law_handle, student_ID)
%   [T, Y, U, out] = Twin_Simulator(control_law_handle, student_ID, Name, Value, ...)
%
%   The same controller handle as for System_Simulator, tested on the
%   Simulink / Simscape digital twin (folder digital_twin): the detailed
%   magnet, the ball moving in 3D (sway, contacts), the optical sensor and
%   its calibration, the 12-bit ADC, the DRV8874 H-bridge on a 24 V supply,
%   the 10 kHz NUCLEO-G474RE loop with its one-sample delay, coil heating,
%   and the start-up piston that holds the ball until it is released.
%
%   Inputs:
%       control_law_handle: Function handle for the discrete control law.
%                           Expected signature: u = g(t, y)
%                           t : time since the controller was switched on [s]
%                               (t = 0, Ts, 2 Ts, ...)
%                           y : measured air gap [m] (optical sensor)
%                           u : coil voltage [V] (limited to the supply)
%       student_ID:         Student ID for personalising the plant (same
%                           variation as Maglev_Dynamics); 0 = nominal.
%
%   Options (Name, Value):
%       'Tsim'    simulated time [s]                              (4)
%       'refGap'  gap at which the piston holds the ball at the start;
%                 use your equilibrium x_bar(1) [m]               (5e-3)
%       'visual'  show the ball in Multibody Explorer             (startup_maglev setting)
%
%   Outputs:
%       T:   Column vector of the controller sample times (Ts = 1e-4 s).
%       Y:   Measured air gap y(t) given to the controller [m].
%       U:   Coil voltage u(t) applied (after the supply limit) [V].
%       out: Full Simulink output (logsout: gap_true, coil_current, ...).
%
%   Timeline: the controller is switched on at t = 0 while the piston still
%   holds the ball at 'refGap'; the piston drops away at t = 0.6 s and the
%   ball must then levitate on your controller alone.

    if nargin < 2 || isempty(student_ID), student_ID = 0; end
    switch class(control_law_handle)
        case 'function_handle'
        case 'double'
            c = control_law_handle; control_law_handle = @(t, y) c;
        otherwise
            error('control_law_handle must be a function handle or a constant.');
    end
    if ~isscalar(student_ID) || floor(student_ID) ~= student_ID
        error('student_ID must be an integer.');
    end

    % --- Options
    root = fileparts(mfilename('fullpath'));
    twin = fullfile(root, 'digital_twin');
    addpath(root);
    here = pwd; cd(twin); S = startup_maglev(); cd(here);
    if ~startsWith(which('run_maglev'), twin)
        error('Twin_Simulator:path', ['Another copy of the digital twin is on the MATLAB path (%s).\n' ...
            'Remove it (rmpath) or restart MATLAB, then run again.'], fileparts(which('run_maglev')));
    end
    o = struct('Tsim', 4, 'refGap', 5e-3, 'visual', S.visual);
    for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k+1}; end
    Ts = 1e-4;                                   % NUCLEO control period

    % --- Check the control law once before the (long) simulation
    try
        u0 = control_law_handle(0, o.refGap);
    catch e
        error('Twin_Simulator:badController', ...
            'Your control law failed when called as u = g(0, %.4g):\n  %s', o.refGap, e.message);
    end
    if ~isnumeric(u0) || isempty(u0) || ~isfinite(u0(1))
        error('Twin_Simulator:badController', 'Your control law must return a finite number (the coil voltage).');
    end
    clear u0

    % --- Hand the control law to the twin and run it
    twin_controller_call('set', {control_law_handle, Ts});
    cleanupH = onCleanup(@() twin_controller_call('clear'));
    mdl = 'maglev_digital_twin';
    % Simulink build files (slprj, .slxc) go to a temporary folder, not into
    % your working folder
    cacheDir = fullfile(tempdir, 'maglev_twin_cache');
    if ~exist(cacheDir, 'dir'), mkdir(cacheDir); end
    oldCfg = Simulink.fileGenControl('getConfig');
    Simulink.fileGenControl('set', 'CacheFolder', cacheDir, 'CodeGenFolder', cacheDir);
    cleanupC = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', oldCfg));
    wasDirty = bdIsLoaded(mdl) && strcmp(get_param(mdl, 'Dirty'), 'on');
    out = run_maglev('controller', 'handle', 'student_ID', student_ID, 'Tsim', o.Tsim, ...
        'refGap', o.refGap, 'tapForce', [0 0 0], 'catchAtEnd', false, 'plot', false, ...
        'visual', o.visual);
    if ~wasDirty && bdIsLoaded(mdl), set_param(mdl, 'Dirty', 'off'); end

    % --- Controller-side signals: what the controller saw and what it applied
    d = out.logsout.getElement('ctrl_dbg').Values;
    D = squeeze(d.Data); if size(D, 1) ~= numel(d.Time), D = D.'; end
    on = D(:, 6) >= 1;                             % controller switched on (and not tripped)
    i0 = find(on, 1);
    if isempty(i0)
        error('Twin_Simulator:neverStarted', 'The controller was never switched on.');
    end
    T = d.Time(i0:end) - d.Time(i0);
    Y = D(i0:end, 1);
    U = D(i0:end, 2);
    if any(D(i0:end, 6) == 2)
        warning('Twin_Simulator:ballLost', ...
            'The driver was switched off at t = %.3f s: the ball was lost (or the coil overheated).', ...
            T(find(D(i0:end, 6) == 2, 1)));
    end
end
