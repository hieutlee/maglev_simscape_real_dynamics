function files = render_rig(out, varargin)
%RENDER_RIG  Studio-quality renders of the twin from a run: the model's own
%   CAD parts (geometry/stl), moved by the simulated ball and piston motion,
%   with chosen cameras, three-point lighting and the parts' materials.
%   Unlike Multibody Explorer, the camera is fully scriptable, so captures
%   are repeatable.
%
%   files = render_rig(out)                          stills + video to captures/
%   files = render_rig(out, 'video', false)          stills only
%   files = render_rig(out, 'stills', false)         video only
%
%   Optional presentation cut with a side panel (title card, live readouts,
%   charts): render with 'videoSize', [1320 1080], then
%   capture_showcase('raw', files.video, 'out', out, 'interactive', false)
%
%   Options (name, value):
%     'name'       file name prefix                          ('maglev_render')
%     'room'       show the lab room behind the rig          (true)
%     'stills'     render the still set                      (true)
%     'stillSize'  still size [W H] in pixels                ([3840 2160])
%     'stillT'     simulation time of the stills [s]         (1.2, levitating)
%     'video'      render the raw video                      (true)
%     'videoSize'  video size [W H] in pixels                ([1920 1080])
%     'fps'        frame rate                                (30)
%
%   files: struct with the still and video file names.
o = struct('name', 'maglev_render', 'room', true, 'stills', true, 'stillSize', [3840 2160], ...
    'stillT', 1.2, 'video', true, 'videoSize', [1920 1080], 'fps', 30);
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k+1}; end
files = struct('stills', {{}}, 'video', '');

M = motion(out);
R = buildScene(o.room);

if o.stills
    shots = { ...                                   name, camera, target, view angle, time
        'hero',     [-560 -900 470],  [ 20 -30 160], 19, o.stillT; ...
        'low',      [ 520 -640 120],  [  0 -35 165], 21, o.stillT; ...
        'closeup',  [-210 -330 240],  [  0 -35 192], 13, o.stillT; ...
        'wide',     [-950 -1750 600], [  0 150 220], 30, o.stillT; ...
        'electronics', [-470 -430 260], [-100 -40 55], 19, o.stillT; ...
        'caught',   [-330 -560 195],  [  0 -35 174], 12, M.t(end) - 0.2};
    for s = 1:size(shots, 1)
        t = shots{s, 5};
        if ~isfinite(t), continue; end
        pose(R, M, t);
        cam(R, shots{s, 2}, shots{s, 3}, shots{s, 4});
        f = maglev_output(sprintf('%s_%s.png', o.name, shots{s, 1}));
        img = snap(R, o.stillSize);
        imwrite(img, f);
        files.stills{end+1} = f;
        fprintf('saved %s\n', f);
    end
end

if o.video
    f = maglev_output([o.name '_video.mp4']);
    vw = VideoWriter(f, 'MPEG-4'); vw.FrameRate = o.fps; vw.Quality = 98; open(vw);
    cleanupV = onCleanup(@() close(vw));
    T = M.t(end); n = floor(T*o.fps) + 1;
    fprintf('Rendering %d frames (%dx%d) ...\n', n, o.videoSize);
    for k = 1:n
        t = (k - 1)/o.fps;
        pose(R, M, t);
        [cp, tg, va] = dolly(t, T);
        cam(R, cp, tg, va);
        writeVideo(vw, snap(R, o.videoSize));
        if mod(k, 60) == 0, fprintf('  %d / %d\n', k, n); end
    end
    clear cleanupV;
    files.video = f;
    fprintf('saved %s\n', f);
end
close(R.fig);
end

%% ---------------------------------------------------------------- motion
function M = motion(out)
L = out.logsout;
b = L.getElement('ball_state').Values;
B = squeeze(b.Data); if size(B, 1) ~= numel(b.Time), B = B.'; end
[M.t, iu] = unique(b.Time, 'last'); M.ball = 1e3*B(iu, 1:3);           % [mm], world
P = evalin('base', 'P');
try
    c = L.getElement('cup_z').Values; cz = squeeze(c.Data);
    [M.tCup, iu] = unique(c.Time, 'last'); M.cup = 1e3*cz(iu);
catch
    M.tCup = [0; M.t(end)]; M.cup = 1e3*P.support.z0*[1; 1];
end
M.cup0 = 1e3*P.support.z0;
EXP = evalin('base', 'EXP');
M.tFlick = EXP.tap.t;
try
    s = L.getElement('status').Values; ph = squeeze(s.Data); if size(ph, 1) ~= numel(s.Time), ph = ph.'; end
    i = find(ph(:, 1) == 7, 1);                % piston lowering the caught ball
    M.tLower = s.Time(i) + 0.35; if isempty(M.tLower), M.tLower = inf; end
catch
    M.tLower = inf;
end
end

%% ---------------------------------------------------------------- scene
function R = buildScene(withRoom)
root = fileparts(fileparts(mfilename('fullpath')));
S = load(fullfile(root, 'geometry', 'stl', 'parts_manifest.mat'));
P = maglev_params();
R.fig = figure('Visible', 'off', 'Color', [0.05 0.06 0.08], 'Units', 'pixels', ...
    'Position', [0 0 1280 720], 'InvertHardcopy', 'off', 'GraphicsSmoothing', 'on', 'MenuBar', 'none', 'ToolBar', 'none');
R.ax = axes(R.fig, 'Position', [0 0 1 1], 'Color', [0.05 0.06 0.08]);
hold(R.ax, 'on'); axis(R.ax, 'equal', 'off');
R.support = gobjects(0); R.supportV = {};
for k = 1:numel(S.parts)
    p = S.parts(k);
    if strcmp(p.body, 'room') && ~withRoom, continue; end
    [~, nm] = fileparts(p.file);
    TR = stlread(fullfile(root, 'geometry', 'stl', [nm '.stl']));
    V = TR.Points;
    if strcmp(p.body, 'estop'), V = V + P.geom.estopPos; end
    if strcmp(p.body, 'support'), V = V + [P.geom.axisX P.geom.axisY 0]; end
    h = matPatch(R.ax, TR.ConnectivityList, V, p.mat);
    if strcmp(p.body, 'support')
        R.support(end+1) = h; R.supportV{end+1} = V;
    end
end
[x, y, z] = sphere(96); r = 1e3*P.ball.R;
R.ballXYZ = {r*x, r*y, r*z};
R.ball = surf(R.ax, r*x, r*y, r*z, 'FaceColor', [0.80 0.82 0.85], 'EdgeColor', 'none', ...
    'FaceLighting', 'gouraud', 'AmbientStrength', 0.25, 'DiffuseStrength', 0.45, ...
    'SpecularStrength', 1.0, 'SpecularExponent', 80, 'SpecularColorReflectance', 0.6);
% three-point lighting (positions in mm, rig frame) plus a soft overhead fill
light(R.ax, 'Position', [-600 -900 900], 'Style', 'local', 'Color', [1.00 0.97 0.92]);   % key
light(R.ax, 'Position', [ 700 -500 400], 'Style', 'local', 'Color', [0.45 0.52 0.62]);   % fill (cool)
light(R.ax, 'Position', [ 200  700 700], 'Style', 'local', 'Color', [0.70 0.70 0.75]);   % rim
light(R.ax, 'Position', [   0    0 1500], 'Style', 'local', 'Color', [0.30 0.30 0.30]);  % top
lighting(R.ax, 'gouraud');
view(R.ax, 3); camproj(R.ax, 'perspective'); R.ax.CameraUpVector = [0 0 1];
% freeze the scene bounds: with automatic limits MATLAB recomputes them
% whenever the ball or piston moves, which rescales the whole picture from
% one frame to the next (visible as flicker in a video)
drawnow;
lim = [R.ax.XLim; R.ax.YLim; R.ax.ZLim] + [-50 50];
set(R.ax, 'XLim', lim(1,:), 'YLim', lim(2,:), 'ZLim', lim(3,:) + [0 60], ...
    'DataAspectRatio', [1 1 1], 'PlotBoxAspectRatioMode', 'manual', 'Clipping', 'off');
end

function h = matPatch(ax, F, V, m)
spec = min(1, mean(m.spec(1:3)));
glow = any(m.emis(1:3) > 0.05);
h = patch(ax, 'Faces', F, 'Vertices', V, 'FaceColor', m.rgb, 'EdgeColor', 'none', ...
    'FaceAlpha', m.opacity, 'BackFaceLighting', 'lit', 'FaceLighting', 'gouraud', ...
    'AmbientStrength', 0.35, 'DiffuseStrength', 0.75, ...
    'SpecularStrength', max(0.1, spec), 'SpecularExponent', max(5, m.shin/4), ...
    'SpecularColorReflectance', 0.8);
if glow                                       % screens, LEDs: self-lit
    set(h, 'FaceColor', min(1, m.rgb + m.emis(1:3)), 'FaceLighting', 'none');
end
if m.opacity < 1                              % clear PC tube: keep it subtle
    set(h, 'SpecularStrength', 0.9, 'SpecularExponent', 60, 'DiffuseStrength', 0.3);
end
end

function pose(R, M, t)
pb = interp1(M.t, M.ball, min(max(t, M.t(1)), M.t(end)));
set(R.ball, 'XData', R.ballXYZ{1} + pb(1), 'YData', R.ballXYZ{2} + pb(2), 'ZData', R.ballXYZ{3} + pb(3));
cz = interp1(M.tCup, M.cup, min(max(t, M.tCup(1)), M.tCup(end)));
for k = 1:numel(R.support)
    R.support(k).Vertices = R.supportV{k} + [0 0 cz];
end
end

function cam(R, pos, target, va)
set(R.ax, 'CameraPosition', pos, 'CameraTarget', target, 'CameraViewAngle', va, ...
    'CameraPositionMode', 'manual', 'CameraTargetMode', 'manual', 'CameraViewAngleMode', 'manual');
end

function [cp, tg, va] = dolly(t, T)
% slow cinematic orbit around the levitation axis: starts as a medium
% three-quarter shot of the rig, drifts in to frame the coil, ball and
% piston, then eases back out for the catch at the end.
u = t/T; e = (1 - cos(pi*u))/2;                       % eased 0..1
az = deg2rad(-128 + 40*e);                            % orbit angle around the axis
d = 560 - 170*sin(pi*u);                              % distance from the axis [mm]
cp = [d*cos(az), -35 + d*sin(az), 262 - 22*sin(pi*u)];
tg = [0, -35, 186];                                   % between pole face and piston
va = 13;
end

function img = snap(R, sz)
% Render off-screen at exactly sz = [W H] pixels. getframe is not used: it
% grabs the screen, so a frame taller than the free screen area (taskbar)
% comes back clipped. The figure is kept small and printed at k times the
% screen resolution, with k a whole number so the output size is exact.
ppi = get(groot, 'ScreenPixelsPerInch');
k = max(1, ceil(max(sz(1)/1280, sz(2)/720)));
figSz = sz/k;
if any(abs(R.fig.Position(3:4) - figSz) > 0.01)
    R.fig.Position = [0 0 figSz];
end
drawnow;
img = print(R.fig, '-RGBImage', '-opengl', sprintf('-r%d', round(ppi*k)));
if size(img, 1) ~= sz(2) || size(img, 2) ~= sz(1)      % at most a pixel of rounding: crop/pad, never stretch
    out = zeros(sz(2), sz(1), 3, 'like', img);
    h = min(sz(2), size(img, 1)); w = min(sz(1), size(img, 2));
    out(1:h, 1:w, :) = img(1:h, 1:w, :);
    img = out;
end
end
