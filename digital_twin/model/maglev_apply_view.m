function maglev_apply_view(mdl, unreal, visual, scene)
%MAGLEV_APPLY_VIEW  Switch the Unreal Engine view, Multibody Explorer and
%   the lab scene (room and props around the rig in Multibody Explorer).
%   maglev_apply_view(mdl, unreal, visual)         lab scene from the settings
%   maglev_apply_view(mdl, unreal, visual, scene)
%   maglev_apply_view(mdl)            all from the settings in startup_maglev.m
%   maglev_apply_view(mdl, 'init')    Unreal only (used while a run initialises,
%                                     when Simulink no longer allows changing
%                                     the Multibody Explorer flag)
%
%   Called by run_maglev, when the model is opened (PostLoadFcn), and at
%   every Run from Simulink (InitFcn), unless run_maglev already applied
%   its own choice.
initOnly = nargin == 2 && ischar(unreal) && strcmp(unreal, 'init');
S = startup_maglev();
if nargin < 2 || initOnly
    unreal = S.unreal; visual = S.visual;
end
if nargin < 4, scene = S.scene; end
lab = [mdl '/Rig (Simscape)/Lab scene (visual)'];
if getSimulinkBlockHandle(lab) > 0 && ~strcmp(get_param(lab, 'Commented'), onoff(~scene))
    set_param(lab, 'Commented', onoff(~scene));
end
if ~initOnly && ~strcmp(get_param(mdl, 'SimMechanicsOpenEditorOnUpdate'), onoff(visual))
    set_param(mdl, 'SimMechanicsOpenEditorOnUpdate', onoff(visual));
end
ue = [mdl '/Unreal 3D view (S3DA)'];
if getSimulinkBlockHandle(ue) > 0
    if unreal, evalin('base', 'maglev_vis_init'); end
    if ~strcmp(get_param(ue, 'Commented'), onoff(~unreal))
        set_param(ue, 'Commented', onoff(~unreal));
    end
elseif unreal
    warning('maglev:noUnreal', ...
        'Unreal view not in the model (Simulink 3D Animation was missing when it was built).');
end
end

function s = onoff(b)
if b, s = 'on'; else, s = 'off'; end
end
