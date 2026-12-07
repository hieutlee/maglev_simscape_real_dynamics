function u = twin_controller_call(cmd, y)
%TWIN_CONTROLLER_CALL  Bridge between the twin's controller block and a
%   student's control law handle u = g(t, y) (see Twin_Simulator).
%
%   twin_controller_call('set', {handle, Ts})   store the handle, reset the clock
%   u = twin_controller_call('call', y)         one controller sample (NaN if no handle)
%   twin_controller_call('clear')               forget the handle
%
%   Runs as ordinary MATLAB (called extrinsically from maglev_controller),
%   so any function handle works, including closures with persistent state.
%   The handle is called with t = k*Ts, k = 0, 1, 2, ... counted from the
%   moment the controller is switched on, so t == 0 on the first call.
persistent h Ts k warned
switch cmd
    case 'set'
        h = y{1}; Ts = y{2}; k = 0; u = 0; warned = [];
    case 'clear'
        h = []; k = 0; u = 0; warned = [];
    case 'call'
        if isempty(h)
            if isempty(warned)
                fprintf(['No controller: the driver stays off and the ball is not held.\n' ...
                    'Run your controller with Twin_Simulator(Controller, student_ID).\n']);
                warned = true;
            end
            u = NaN;
            return
        end
        u = h(k*Ts, y);
        u = double(u(1));
        if ~isfinite(u), u = 0; end
        k = k + 1;
    otherwise
        error('twin_controller_call: unknown command %s', cmd);
end
end
