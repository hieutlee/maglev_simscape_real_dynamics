function maglev_apply_view(mdl, visual, scene)
%MAGLEV_APPLY_VIEW  Switch Multibody Explorer and the lab scene (room and
%   props around the rig in Multibody Explorer).
%   maglev_apply_view(mdl, visual)          lab scene from the settings
%   maglev_apply_view(mdl, visual, scene)
%   maglev_apply_view(mdl)                  all from the settings in startup_maglev.m
%   maglev_apply_view(mdl, 'init')          nothing to change while a run initialises
%                                           (Simulink no longer allows changing the
%                                           Multibody Explorer flag then)
%
%   Called by run_maglev, when the model is opened (PostLoadFcn), and at
%   every Run from Simulink (InitFcn), unless run_maglev already applied
%   its own choice.
if nargin == 2 && ischar(visual) && strcmp(visual, 'init'), return; end
S = startup_maglev();
if nargin < 2, visual = S.visual; end
if nargin < 3, scene = S.scene; end
lab = [mdl '/Rig (Simscape)/Lab scene (visual)'];
if getSimulinkBlockHandle(lab) > 0 && ~strcmp(get_param(lab, 'Commented'), onoff(~scene))
    set_param(lab, 'Commented', onoff(~scene));
end
if ~strcmp(get_param(mdl, 'SimMechanicsOpenEditorOnUpdate'), onoff(visual))
    set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', onoff(visual));
end
end

function s = onoff(b)
if b, s = 'on'; else, s = 'off'; end
end
