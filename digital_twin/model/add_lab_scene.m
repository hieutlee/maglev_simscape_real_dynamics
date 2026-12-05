function add_lab_scene(mdl)
%ADD_LAB_SCENE  Add (or rebuild) the "Lab scene (visual)" subsystem of the
%   Multibody model: the lab room and props behind the rig (parts with body
%   'room' in the parts manifest) and fixed camera-mount frames for
%   showcase captures in Multibody Explorer.
%
%   add_lab_scene()          maglev_digital_twin (saves the model)
%   add_lab_scene(mdl)
%
%   Visual only: the solids are rigidly fixed to the World frame and carry
%   no dynamics. The subsystem is commented out unless the lab scene is on
%   (startup_maglev S.scene, or run_maglev('scene', true)), so normal
%   student runs keep the tight default view of the rig.
%
%   Camera frames (use them in Multibody Explorer > Camera Manager:
%   position = a "Camera ..." frame, aim = an "Aim ..." frame or the ball):
%     Camera hero      front-left, above the bench (the lecture view)
%     Camera low       low three-quarter view from the right
%     Camera close-up  at ball height, looking at the gap and the ruler
%     Camera wide      the whole bench and the lab behind it
%     Aim rig          middle of the rig
%     Aim lab          middle of the bench, for the wide camera
if nargin < 1, mdl = 'maglev_digital_twin'; end
root = fileparts(fileparts(mfilename('fullpath')));
if ~bdIsLoaded(mdl), load_system(fullfile(root, [mdl '.slx'])); end
load_system('sm_lib');
M = load(fullfile(root, 'geometry', 'stl', 'parts_manifest.mat'));
parts = M.parts(strcmp({M.parts.body}, 'room'));

rig = [mdl '/Rig (Simscape)'];
sub = [rig '/Lab scene (visual)'];
if getSimulinkBlockHandle(sub) > 0
    commented = get_param(sub, 'Commented');
    lh = get_param(sub, 'LineHandles'); lh = lh.LConn(lh.LConn > 0);
    if ~isempty(lh), delete_line(lh); end
    delete_block(sub);
else
    commented = 'on';
end
add_block('built-in/Subsystem', sub, 'Position', [420 660 560 700]);
cp = add_block('nesl_utility/Connection Port', [sub '/W'], 'Position', [20 100 50 120]);
set_param(cp, 'Side', 'Left');

fs = 'sm_lib/Body Elements/File Solid';
for k = 1:numel(parts)
    col = floor((k-1)/20); row = mod(k-1, 20);
    h = add_block(fs, [sub '/' parts(k).name], 'Position', [200+col*260 30+row*70 260+col*260 70+row*70]);
    setSolid(h, parts(k));
    connect(sub, cp, h);
end

rt = sprintf('sm_lib/Frames and\nTransforms/Rigid\nTransform');
cams = { ...
    'Camera hero',     [-0.46 -0.78 0.42]; ...
    'Camera low',      [ 0.36 -0.52 0.09]; ...
    'Camera close-up', [ 0.10 -0.25 0.20]; ...
    'Camera wide',     [-0.95 -1.75 0.60]; ...
    'Aim rig',         [ 0.02 -0.03 0.15]; ...
    'Aim lab',         [ 0.00  0.15 0.22]};
for k = 1:size(cams, 1)
    h = add_block(rt, [sub '/' cams{k,1}], 'Position', [800 30+k*80 840 70+k*80]);
    set_param(h, 'TranslationMethod', 'Cartesian', 'TranslationCartesianOffset', mat2str(cams{k,2}), ...
        'TranslationCartesianOffsetUnits', 'm');
    connect(sub, cp, h);
    % a tiny invisible marker on the follower frame, so Multibody keeps the
    % frame (an unconnected frame is ignored) and Explorer lists it
    mk = add_block('sm_lib/Body Elements/Spherical Solid', [sub '/' cams{k,1} ' marker'], ...
        'Position', [900 35+k*80 940 65+k*80]);
    set_param(mk, 'SphereRadius', '1e-4', 'InertiaType', 'PointMass', 'Mass', '1e-6', ...
        'GraphicType', 'None');
    pt = get_param(h, 'PortHandles'); pm = get_param(mk, 'PortHandles');
    add_line(sub, pt.RConn(1), pm.RConn(1), 'autorouting', 'on');
end
set_param(sub, 'Commented', commented);

% connect to the World frame of the rig
W = get_param([rig '/World'], 'PortHandles');
S = get_param(sub, 'PortHandles');
add_line(rig, W.RConn(1), S.LConn(1), 'autorouting', 'on');
save_system(mdl);
fprintf('Lab scene: %d props, %d camera frames in %s (commented = %s)\n', numel(parts), size(cams,1), sub, commented);
end

function connect(sys, a, b)
% connection port (frame on its right) -> base frame of a Rigid Transform
% (left port) or the reference frame of a File Solid (its only port)
pa = get_param(a, 'PortHandles'); pb = get_param(b, 'PortHandles');
if ~isempty(pb.LConn), dst = pb.LConn(1); else, dst = pb.RConn(1); end
add_line(sys, pa.RConn(1), dst, 'autorouting', 'on');
end

function setSolid(h, part)
% same visual mapping as build_maglev_model
m = part.mat;
[~, f, e] = fileparts(part.file);
set_param(h, 'ExtGeomFileName', [f e], 'UnitType', 'Custom', 'ExtGeomFileUnits', 'mm', ...
    'InertiaType', 'PointMass', 'Mass', '0.05', ...
    'GraphicType', 'FromGeometry', 'GraphicVisPropType', 'AdvancedVisualProperties', ...
    'GraphicDiffuseColor', mat2str([m.rgb m.opacity], 4), ...
    'GraphicSpecularColor', mat2str(m.spec, 3), ...
    'GraphicAmbientColor', mat2str([0.25*m.rgb 1], 3), ...
    'GraphicEmissiveColor', mat2str(m.emis, 3), ...
    'GraphicShininess', num2str(min(128, m.shin)));
end
