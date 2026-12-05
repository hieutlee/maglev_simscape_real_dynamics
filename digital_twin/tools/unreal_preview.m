function img = unreal_preview(pngFile, camPos, camRot)
%UNREAL_PREVIEW  Render the rig in the Unreal Engine view without running the
%   physics (static pose: ball at the nominal gap). Saves the lecture-camera
%   frame. Useful to set up camera angles for lectures and videos.
%   img = unreal_preview('unreal_view.png')        saves to captures/ (see maglev_output)
%   img = unreal_preview('', [x y z], [roll pitch yaw])   custom camera
%       position in the Unreal frame (rig frame with y -> -y) [m], angles [rad]
startup_maglev(); maglev_init(); maglev_vis_init();
VIS = evalin('base','VIS');
if nargin >= 2 && ~isempty(camPos), VIS.camPos = camPos; end
if nargin >= 3 && ~isempty(camRot), VIS.camRot = camRot; end
assignin('base','VIS',VIS);
if nargin >= 2 && ~isempty(camPos), assignin('base','visCamPos',camPos - [0 0 VIS.camZbias]); end
if nargin >= 3 && ~isempty(camRot), assignin('base','visCamRot',camRot); end
mdl = 'maglev_unreal_preview';
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl);
build_unreal_view(mdl, 'Unreal 3D view (S3DA)', [300 50 500 200]);
INIT = evalin('base','INIT'); P = evalin('base','P');
add_block('simulink/Sources/Constant', [mdl '/ball'], 'Position', [50 60 120 80], 'Value', mat2str(INIT.ball));
add_block('simulink/Sources/Constant', [mdl '/cup'], 'Position', [50 110 120 130], 'Value', num2str(P.support.z0));
add_block('simulink/Sources/Constant', [mdl '/stop'], 'Position', [50 160 120 180], 'Value', '0');
add_line(mdl, 'ball/1', 'Unreal 3D view (S3DA)/1'); add_line(mdl, 'cup/1', 'Unreal 3D view (S3DA)/2');
add_line(mdl, 'stop/1', 'Unreal 3D view (S3DA)/3');
set_param(mdl, 'StopTime', '3.0', 'Solver', 'FixedStepDiscrete', 'FixedStep', 'visTs');   % let auto-exposure and temporal AA settle
out = sim(mdl);
img = out.unrealFrame;
img = squeeze(img(:,:,:,end));
if nargin >= 1 && ~isempty(pngFile), pngFile = maglev_output(pngFile); imwrite(img, pngFile); fprintf('saved %s\n', pngFile); end
close_system(mdl, 0);
end
