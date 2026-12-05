function sub = build_unreal_view(parent, name, pos)
%BUILD_UNREAL_VIEW  Add the Simulink 3D Animation (Unreal Engine) view.
%   sub = build_unreal_view(parentSystem, 'Unreal 3D view (S3DA)', position)
%
%   Inputs of the subsystem (all from the Simscape twin, world frame, SI):
%     1 ball_pos      ball centre [x y z] (m)
%     2 cup_z         start-support cup frame height (m)
%     3 stop_pressed  hardware stop state (0/1)
%
%   Simscape does all the physics; this subsystem only renders. The static
%   rig is built once at setup from geometry/unreal_meshes.mat (smooth
%   normals, PBR materials); the ball, support cup and stop button are
%   moved every frame (VIS.Ts) with Simulation 3D Actor Transform Set.
%   A Simulation 3D camera renders a lecture view into "unrealFrame".
%   Unreal is left-handed: every position crossing into it has y -> -y
%   (visFlip), and the meshes are mirrored the same way at export.
sub = [parent '/' name];
add_block('built-in/Subsystem', sub, 'Position', pos);
ins = {'ball_pos','cup_z','stop_pressed'};
for k = 1:3
    add_block('built-in/Inport', [sub '/' ins{k}], 'Position', [20 60+k*80 50 74+k*80]);
    add_block('simulink/Discrete/Zero-Order Hold', [sub '/ZOH ' num2str(k)], ...
        'Position', [90 55+k*80 130 80+k*80], 'SampleTime', 'VIS.Ts');
    add_line(sub, [ins{k} '/1'], ['ZOH ' num2str(k) '/1']);
end

% ---- scene: empty world, sun, our own lighting comes from the sun/sky
sc = [sub '/Scene Configuration'];
add_block('sim3dlib/Simulation 3D Scene Configuration', sc, 'Position', [500 20 640 90]);
set_param(sc, 'ProjectFormat', 'Default Scenes');
set_param(sc, 'SceneDesc', 'Empty scene', 'Ts', 'visTs', 'EnableWindow', 'on', ...
    'SunAzimuth', 'visSunAz', 'SunAltitude', 'visSunAlt');

% ---- actors
mkActor(sub, 'Rig', 'Scene Origin', 'visRigXYZ', ...
    sprintf(['Actor.Mobility = sim3d.utils.MobilityTypes.Movable;\n' ...
             'maglev_unreal_setup(Actor, World, ''world+room'');']), [500 120 640 180]);
mkActor(sub, 'MaglevBall', 'Rig', 'visBall0', sprintf(['createShape(Actor, ''sphere'', 2*6.35e-3*[1 1 1]);\n' ...
    'Actor.Color = [0.80 0.81 0.83]; Actor.Metallic = 0.98; Actor.Shininess = 0.97;\n' ...
    'Actor.Specular = 0.95; Actor.Shadows = true;\n' ...
    'Actor.Mobility = sim3d.utils.MobilityTypes.Movable;']), [500 200 640 260]);
mkActor(sub, 'SupportCup', 'Rig', 'visCup0', sprintf(['Actor.Mobility = sim3d.utils.MobilityTypes.Movable;\n' ...
    'maglev_unreal_setup(Actor, World, ''support'');']), [500 280 640 340]);
mkActor(sub, 'StopMushroom', 'Rig', 'visStop0', sprintf(['Actor.Mobility = sim3d.utils.MobilityTypes.Movable;\n' ...
    'maglev_unreal_setup(Actor, World, ''estop'');']), [500 360 640 420]);

% ---- per-frame transforms
ts = {'MaglevBall','SupportCup','StopMushroom'};
for k = 1:3
    blk = [sub '/Set ' ts{k}];
    add_block('sim3dlib/Simulation 3D Actor Transform Set', blk, 'Position', [800 60+k*100 920 120+k*100]);
    set_param(blk, 'ActorTag', ts{k}, 'Ts', 'visTs');
    add_block('simulink/Sources/Constant', [sub '/rot0 ' num2str(k)], 'Position', [700 80+k*100 730 95+k*100], ...
        'Value', '[0 0 0]', 'SampleTime', 'visTs', 'VectorParams1D', 'off');
    add_block('simulink/Sources/Constant', [sub '/scale1 ' num2str(k)], 'Position', [700 100+k*100 730 115+k*100], ...
        'Value', '[1 1 1]', 'SampleTime', 'visTs', 'VectorParams1D', 'off');
    add_line(sub, ['rot0 ' num2str(k) '/1'], ['Set ' ts{k} '/2']);
    add_line(sub, ['scale1 ' num2str(k) '/1'], ['Set ' ts{k} '/3']);
end
% ball: position straight from the 6-DOF joint
add_block('simulink/Math Operations/Reshape', [sub '/row'], 'Position', [180 135 210 165], 'OutputDimensionality', 'Row vector (2-D)');
add_block('simulink/Math Operations/Gain', [sub '/to UE'], 'Position', [230 135 270 165], 'Gain', 'visFlip', 'Multiplication', 'Element-wise(K.*u)');
add_line(sub, 'ZOH 1/1', 'row/1'); add_line(sub, 'row/1', 'to UE/1'); add_line(sub, 'to UE/1', 'Set MaglevBall/1');
% support cup: [axis x, axis y, cup z]
add_block('simulink/Sources/Constant', [sub '/axis xy'], 'Position', [180 200 230 220], 'Value', 'P.axisXY.*[1 -1]', 'SampleTime', 'visTs');
add_block('simulink/Signal Routing/Mux', [sub '/cup xyz'], 'Position', [260 200 265 250], 'Inputs', '[2 1]');
add_block('simulink/Math Operations/Reshape', [sub '/row2'], 'Position', [290 210 320 240], 'OutputDimensionality', 'Row vector (2-D)');
add_line(sub, 'axis xy/1', 'cup xyz/1'); add_line(sub, 'ZOH 2/1', 'cup xyz/2');
add_line(sub, 'cup xyz/1', 'row2/1'); add_line(sub, 'row2/1', 'Set SupportCup/1');
% stop mushroom: rest position minus the latch stroke (smoothed 8 ms)
add_block('simulink/Discrete/Discrete Filter', [sub '/press motion'], 'Position', [180 290 260 320], ...
    'Numerator', '1-exp(-VIS.Ts/8e-3)', 'Denominator', '[1 -exp(-VIS.Ts/8e-3)]', 'SampleTime', 'VIS.Ts');
add_block('simulink/Math Operations/Gain', [sub '/stroke'], 'Position', [280 290 320 320], ...
    'Gain', '[0 0 -P.geom.estopTravel*1e-3]');   % y already mirrored in the bias
add_block('simulink/Math Operations/Bias', [sub '/rest'], 'Position', [340 290 380 320], 'Bias', 'P.geom.estopPos*1e-3.*visFlip');
add_line(sub, 'ZOH 3/1', 'press motion/1'); add_line(sub, 'press motion/1', 'stroke/1');
add_block('simulink/Math Operations/Reshape', [sub '/row3'], 'Position', [400 290 430 320], 'OutputDimensionality', 'Row vector (2-D)');
add_line(sub, 'stroke/1', 'rest/1'); add_line(sub, 'rest/1', 'row3/1'); add_line(sub, 'row3/1', 'Set StopMushroom/1');

% ---- lecture camera -> workspace (last frame) for documentation / video
cam = [sub '/Lecture camera'];
add_block('sim3dlib/Simulation 3D Camera Get', cam, 'Position', [500 460 640 520]);
set_param(cam, 'offsetFlag', 'on', 'tmountOffset', 'visCamPos', 'rmountOffset', 'visCamRot', ...
    'HorizontalResolution', 'visCamW', 'VerticalResolution', 'visCamH', ...
    'HorizontalFOV', 'visCamFOV', 'SampleTime', 'visTs');
add_block('simulink/Sinks/To Workspace', [sub '/frame'], 'Position', [700 475 780 505], ...
    'VariableName', 'unrealFrame', 'MaxDataPoints', '1', 'SaveFormat', 'Array');
add_line(sub, 'Lecture camera/1', 'frame/1');
cam2 = [sub '/Ball close-up camera'];
add_block('sim3dlib/Simulation 3D Camera Get', cam2, 'Position', [500 560 640 620]);
set_param(cam2, 'offsetFlag', 'on', 'tmountOffset', 'visCam2Pos', 'rmountOffset', 'visCam2Rot', ...
    'HorizontalResolution', 'visCamW', 'VerticalResolution', 'visCamH', ...
    'HorizontalFOV', '30', 'SampleTime', 'visTs', 'sensorId', '2');
add_block('simulink/Sinks/To Workspace', [sub '/frame2'], 'Position', [700 575 780 605], ...
    'VariableName', 'unrealCloseup', 'MaxDataPoints', '1', 'SaveFormat', 'Array');
add_line(sub, 'Ball close-up camera/1', 'frame2/1');
end

function mkActor(sub, name, parentName, xyz, script, pos)
blk = [sub '/Actor ' name];
add_block('sim3dlib/Simulation 3D Actor', blk, 'Position', pos);
set_param(blk, 'ActorName', name, 'ParentName', parentName, 'Operation', 'Create at setup', ...
    'Translation', xyz, 'InitScriptText', script, 'SampleTime', 'visTs');
end
