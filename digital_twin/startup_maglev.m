function S = startup_maglev()
%STARTUP_MAGLEV  Add the Maglev digital-twin folders to the MATLAB path and
%   return the user settings below.
%
%   Edit the SETTINGS block to choose how the twin is shown. They apply to
%   both run_maglev and pressing Run in Simulink. Arguments passed to
%   run_maglev, e.g. run_maglev('unreal', false), override them for that run.

%% ============================== SETTINGS ===============================
S.unreal = false;   % true  = photoreal Unreal Engine view (Simulink 3D Animation)
                    % false = no Unreal window (faster runs)
S.visual = true;    % true  = Multibody Explorer 3D window
S.plot   = true;    % true  = results dashboard after run_maglev
S.scene  = false;   % true  = lab room, props and camera frames around the rig
                    %         in Multibody Explorer (for showcase captures)
%% =======================================================================

root = fileparts(mfilename('fullpath'));
addpath(root, fullfile(root,'params'), fullfile(root,'geometry'), fullfile(root,'geometry','stl'), ...
    fullfile(root,'model'), fullfile(root,'controllers'), fullfile(root,'tools'));
end
