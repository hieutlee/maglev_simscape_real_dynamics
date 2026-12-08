function u = twin_controller_call(cmd, y, r)
%TWIN_CONTROLLER_CALL  Bridge between the twin's controller block and a
%   control law handle (see Twin_Simulator).
%
%   twin_controller_call('set', {handle, Ts})   store the handle, reset the clock
%   twin_controller_call('reset')               restart the clock (t = 0 on the next call)
%   u = twin_controller_call('call', y, r)      one controller sample (NaN if no handle)
%   twin_controller_call('clear')               forget the handle
%
%   Runs as ordinary MATLAB (called extrinsically from maglev_controller),
%   so any function handle works, including closures with persistent state.
%   The handle is called with t = k*Ts, k = 0, 1, 2, ... counted from the
%   moment the controller is switched on, so t == 0 on the first call of
%   every run.
%
%   A handle with two inputs is called as u = g(t, y). A handle with three
%   inputs is called as u = g(t, y, r), with r the gap set-point [m]: the
%   set-point knob when you press Run in Simulink, 'refGap' in Twin_Simulator.
%
%   Twin_Simulator hands its controller over with 'set' and leaves it here,
%   so pressing Run in Simulink afterwards uses the same controller. Without
%   a Twin_Simulator run, hand one over yourself:
%       twin_controller_call('set', {Controller, 1e-4});
persistent h Ts k warned nIn
switch cmd
    case 'set'
        h = y{1}; Ts = y{2}; k = 0; u = 0; warned = [];
        nIn = nargin(h);
    case 'reset'
        k = 0; u = 0;
    case 'clear'
        h = []; k = 0; u = 0; warned = [];
    case 'call'
        if isempty(h)
            if isempty(warned)
                fprintf(2, ['No controller: the driver stays off and the ball is not held.\n' ...
                    'Run your controller once with Twin_Simulator (the twin keeps it), or hand it over:\n' ...
                    '  twin_controller_call(''set'', {Controller, 1e-4});\n']);
                warned = true;
            end
            u = NaN;
            return
        end
        if nIn >= 3 || nIn < 0
            u = h(k*Ts, y, r);
        else
            u = h(k*Ts, y);
        end
        u = double(u(1));
        if ~isfinite(u), u = 0; end
        k = k + 1;
    otherwise
        error('twin_controller_call: unknown command %s', cmd);
end
end
