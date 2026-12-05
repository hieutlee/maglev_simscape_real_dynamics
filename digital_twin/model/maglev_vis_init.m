function maglev_vis_init()
%MAGLEV_VIS_INIT  Settings of the Unreal Engine (Simulink 3D Animation) view.
%   VIS.Ts       frame period of the 3D view [s]
%   VIS.z0       rig lift above the Unreal ground plane [m] (bench rests on it)
%   VIS.camPos   lecture camera position [m] (Unreal frame), VIS.camRot [roll pitch yaw] [rad]
P = evalin('base','P');
VIS.Ts = 1/50;
VIS.z0 = 0;                                   % rig frame = Unreal origin; lab floor is 900 mm below the bench top
VIS.sunAz = 135; VIS.sunAlt = 55;
flip = [1 -1 1];                               % right-handed rig frame -> left-handed Unreal
% Cameras mounted on the Scene Origin render from ~0.19 m above the commanded
% height (measured during bring-up); command lower so they really sit at camPos.
VIS.camZbias = 0.19;
target = [0.02 -0.03 0.15].*flip;               % aim point: middle of the rig
VIS.camPos = [-0.46 -0.78 0.42].*flip;          % lecture camera, front-left, slightly above
d = target - VIS.camPos;
VIS.camRot = [0, atan2(d(3), hypot(d(1),d(2))), atan2(d(2), d(1))];   % [roll pitch yaw] rad, pitch < 0 looks down
VIS.camRes = [1600 900]; VIS.camFOV = 45;
% close-up of the gap: front-right, at ball height, looking past the ruler
t2 = [0 -0.035 0.185].*flip;
VIS.cam2Pos = [0.10 -0.25 0.200].*flip;
d2 = t2 - VIS.cam2Pos;
VIS.cam2Rot = [0, atan2(d2(3), hypot(d2(1),d2(2))), atan2(d2(2), d2(1))];
assignin('base','VIS',VIS);
% flat copies: the Simulation 3D blocks accept only numbers or plain variable names
INIT = evalin('base','INIT');
flat = struct('visFlip',flip,'visTs',VIS.Ts,'visSunAz',VIS.sunAz,'visSunAlt',VIS.sunAlt,'visRigXYZ',[0 0 VIS.z0], ...
    'visBall0',INIT.ball.*flip,'visCup0',[P.axisXY P.support.z0].*flip,'visStop0',P.geom.estopPos*1e-3.*flip, ...
    'visCamPos',VIS.camPos - [0 0 VIS.camZbias],'visCamRot',VIS.camRot,'visCam2Pos',VIS.cam2Pos - [0 0 VIS.camZbias],'visCam2Rot',VIS.cam2Rot,'visCamW',VIS.camRes(1),'visCamH',VIS.camRes(2),'visCamFOV',VIS.camFOV);
f = fieldnames(flat);
for k = 1:numel(f), assignin('base', f{k}, flat.(f{k})); end
end
