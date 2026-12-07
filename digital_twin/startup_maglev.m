function S = startup_maglev()
%STARTUP_MAGLEV  Add the Maglev digital-twin folders to the MATLAB path and
%   return the user settings below.
%
%   Edit the SETTINGS block to choose how the twin is shown. They apply to
%   Twin_Simulator and to pressing Run in Simulink. Twin_Simulator(...,
%   'visual', false) overrides S.visual for one run.

%% ============================== SETTINGS ===============================
S.visual = true;    % true  = Multibody Explorer 3D window
S.scene  = false;   % true  = lab room, props and camera frames around the rig
                    %         in Multibody Explorer (for showcase captures)
%% =======================================================================

root = fileparts(mfilename('fullpath'));
addpath(root, fullfile(root,'params'), fullfile(root,'geometry','stl'), ...
    fullfile(root,'model'), fullfile(root,'controllers'));
end
