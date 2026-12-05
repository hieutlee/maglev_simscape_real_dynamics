function files = capture_showcase(varargin)
%CAPTURE_SHOWCASE  Showcase video and stills of the twin from Multibody Explorer.
%
%   files = capture_showcase()                 run, pause to frame the shot, capture
%   files = capture_showcase('interactive', false)   capture the current view, no pause
%   files = capture_showcase('raw', 'captures/x_raw.mp4')   re-compose an existing capture
%
%   1. Runs the scripted experiment (run_maglev) with the lab scene on.
%   2. Waits while you frame the shot in Multibody Explorer: pick a camera
%      (Camera Manager, using the "Camera ..." frames of the lab scene) or
%      orbit by hand, and set the Background in the toolstrip.
%   3. Renders the Explorer view to video from the simulation results with
%      smwritevideo, so playback is real time and smooth, however slowly the
%      physics ran.
%   4. Composes a 1920x1080 showcase cut: title card, the 3D view, live
%      readouts (air gap, coil current, set-point, run phase), strip charts,
%      captions for each part of the experiment, and an end card with the
%      run's metrics. Also writes PNG stills of key moments.
%
%   Options (name, value):
%     'outDir'       output folder                       (captures/)
%     'name'         file name prefix                    ('maglev')
%     'interactive'  pause to frame the shot             (true)
%     'frameSize'    raw Explorer capture size [W H]     ([1920 1080])
%     'fps'          frame rate                          (30)
%     'controller'   controller to run                   ('template')
%     'raw'          existing raw capture: skip the run and capture steps
%                    (needs the matching 'out' from the same run)
%     'out'          simulation output to use with 'raw'
%     'stills'       times of the PNG stills [s]         (auto: one per caption)
%     'Tsim'         shorter run for a quick test [s]    (full scripted run)
%
%   files: struct with the raw video, final video and still file names.
o = struct('outDir', '', 'name', 'maglev', 'interactive', true, 'frameSize', [1920 1080], ...
    'fps', 30, 'controller', 'template', 'raw', '', 'out', [], 'stills', [], 'Tsim', []);
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k+1}; end
root = fileparts(fileparts(mfilename('fullpath')));
if isempty(o.outDir), o.outDir = maglev_output(); elseif ~(numel(o.outDir) > 1 && o.outDir(2) == ':'), o.outDir = fullfile(root, o.outDir); end   % captures/ by default (see maglev_output)
if ~exist(o.outDir, 'dir'), mkdir(o.outDir); end
mdl = 'maglev_digital_twin';
files.raw   = fullfile(o.outDir, [o.name '_explorer_raw.mp4']);
files.final = fullfile(o.outDir, [o.name '_showcase.mp4']);
files.stills = {};

%% 1-3: run and capture the Explorer view
if isempty(o.raw)
    args = {'controller', o.controller, 'scene', true, 'visual', true, 'plot', false, 'unreal', false};
    if ~isempty(o.Tsim), args = [args {'Tsim', o.Tsim}]; end
    out = run_maglev(args{:});
    assignin('base', 'showcaseOut', out);
    if o.interactive
        fprintf(['\n=== Frame the shot in Multibody Explorer ===\n' ...
            '  * Camera Manager: new camera, Position = a "Camera ..." frame of the\n' ...
            '    Lab scene, Aim = "Aim rig" (or the ball for the close-up). Or orbit by hand.\n' ...
            '  * Toolstrip > Background: pick the backdrop colour.\n' ...
            '  * Scrub the timeline to check the framing.\n' ...
            'Press Enter here to render the video ... ']);
        input('', 's');
    end
    fprintf('Rendering the Explorer view (%dx%d, %d fps) ...\n', o.frameSize, o.fps);
    for attempt = 1:20                     % Explorer finishes loading the results after sim() returns
        try
            drawnow;
            smwritevideo(mdl, files.raw, 'PlaybackSpeedRatio', 1, 'FrameRate', o.fps, ...
                'FrameSize', o.frameSize, 'VideoFormat', 'mpeg-4');
            break
        catch e
            if attempt == 20, rethrow(e); end
            pause(3);
        end
    end
else
    files.raw = o.raw;
    out = o.out;
    if isempty(out), out = evalin('base', 'showcaseOut'); end
end

%% 4: compose the showcase cut
files = composeCut(files, out, o);
fprintf('Showcase video: %s\n', files.final);
end

%% ======================================================================
function files = composeCut(files, out, o)
D = runData(out);
cap = captions(D);
W = 1920; H = 1080; videoW = 1320;
vr = VideoReader(files.raw);
fps = o.fps; Tsim = D.t(end);
nIntro = round(1.8*fps); nOutro = round(3.0*fps); nFade = round(0.5*fps);
nRun = floor(min(vr.Duration, Tsim)*fps);

% ---- palette
C.bg = [0.055 0.075 0.115]; C.panel = [0.075 0.10 0.15]; C.line = [0.16 0.20 0.27];
C.text = [0.93 0.95 0.98]; C.dim = [0.58 0.64 0.72]; C.accent = [0.24 0.85 0.92];
C.gap = [0.24 0.85 0.92]; C.ref = [1.00 0.78 0.28]; C.cur = [0.98 0.45 0.35];
font = 'Segoe UI';

f = figure('Visible', 'off', 'Color', C.bg, 'Units', 'pixels', 'Position', [0 0 W H], ...
    'MenuBar', 'none', 'ToolBar', 'none', 'InvertHardcopy', 'off');
try, theme(f, 'dark'); catch, end
px = @(x, y, w, h) [x/W, 1 - (y + h)/H, w/W, h/H];      % top-left pixel box -> normalized

% 3D view
axV = axes(f, 'Position', px(0, 0, videoW, H));
frame0 = readFrameAt(vr, 0);
crop = cropCols(size(frame0, 2), size(frame0, 1), videoW/H);
hImg = image(axV, frame0(:, crop, :)); axis(axV, 'off'); axV.Position = px(0, 0, videoW, H);
set(axV, 'XLim', [0.5 numel(crop)+0.5], 'YLim', [0.5 size(frame0,1)+0.5]);
% overlay layer on the 3D view (captions, clock)
axO = axes(f, 'Position', px(0, 0, videoW, H), 'Color', 'none', 'XLim', [0 videoW], 'YLim', [0 H], ...
    'YDir', 'reverse', 'Visible', 'off'); hold(axO, 'on');
patch(axO, [40 760 760 40], [H-150 H-150 H-48 H-48], C.bg, 'FaceAlpha', 0.78, 'EdgeColor', 'none');
patch(axO, [40 46 46 40], [H-150 H-150 H-48 H-48], C.accent, 'EdgeColor', 'none');
hCapT = text(axO, 66, H-118, '', 'Color', C.text, 'FontName', font, 'FontSize', 21, 'FontWeight', 'bold');
hCapS = text(axO, 66, H-78, '', 'Color', C.dim, 'FontName', font, 'FontSize', 14);
patch(axO, [40 400 400 40], [40 40 92 92], C.bg, 'FaceAlpha', 0.70, 'EdgeColor', 'none');
hClock = text(axO, 58, 66, '', 'Color', C.text, 'FontName', 'Consolas', 'FontSize', 17);

% right panel
axP = axes(f, 'Position', px(videoW, 0, W-videoW, H), 'Color', C.panel, 'XLim', [0 W-videoW], ...
    'YLim', [0 H], 'YDir', 'reverse', 'XColor', 'none', 'YColor', 'none'); hold(axP, 'on');
x0 = 44;
text(axP, x0, 70, 'MAGLEV DIGITAL TWIN', 'Color', C.text, 'FontName', font, 'FontSize', 26, 'FontWeight', 'bold');
text(axP, x0, 112, 'Simscape Multibody  ·  Simscape Electrical  ·  STM32 NUCLEO-G474RE', ...
    'Color', C.dim, 'FontName', font, 'FontSize', 12);
plot(axP, [x0 x0+90], [140 140], 'Color', C.accent, 'LineWidth', 3);
hBadge = text(axP, x0, 186, '', 'Color', C.bg, 'FontName', font, 'FontSize', 14, 'FontWeight', 'bold', ...
    'BackgroundColor', C.accent, 'Margin', 6);
tiles = {'AIR GAP', 'mm'; 'COIL CURRENT', 'A'; 'SET-POINT', 'mm'};
tileX = x0 + (0:2)*176; hVal = gobjects(1, 3);
for k = 1:3
    rectangle(axP, 'Position', [tileX(k) 232 160 116], 'Curvature', 0.08, 'FaceColor', C.bg, 'EdgeColor', C.line);
    text(axP, tileX(k)+16, 260, tiles{k,1}, 'Color', C.dim, 'FontName', font, 'FontSize', 10, 'FontWeight', 'bold');
    hVal(k) = text(axP, tileX(k)+16, 308, '', 'Color', C.text, 'FontName', font, 'FontSize', 27, 'FontWeight', 'bold');
    text(axP, tileX(k)+144, 334, tiles{k,2}, 'Color', C.dim, 'FontName', font, 'FontSize', 11, 'HorizontalAlignment', 'right');
end
set(hVal(1), 'Color', C.gap); set(hVal(2), 'Color', C.cur); set(hVal(3), 'Color', C.ref);
% strip charts
axG = stripAxes(f, px(videoW+x0+40, 410, 470, 270), C, font, [0 Tsim], gapLim(D));
ylabel(axG, 'air gap [mm]'); set(axG, 'YDir', 'reverse');
title(axG, 'Ball position below the pole face', 'Color', C.text, 'FontName', font, 'FontSize', 12, 'FontWeight', 'normal');
hRef = stairs(axG, NaN, NaN, '--', 'Color', C.ref, 'LineWidth', 1.4);
hGap = plot(axG, NaN, NaN, 'Color', C.gap, 'LineWidth', 2.0);
hGapDot = plot(axG, NaN, NaN, 'o', 'MarkerSize', 7, 'MarkerFaceColor', C.gap, 'MarkerEdgeColor', C.text);
legend(axG, [hGap hRef], {'simulated gap', 'set-point'}, 'TextColor', C.dim, 'Color', 'none', ...
    'EdgeColor', 'none', 'Location', 'southeast', 'FontName', font, 'FontSize', 10);
axI = stripAxes(f, px(videoW+x0+40, 740, 470, 230), C, font, [0 Tsim], [0 max(1, 1.15*max(D.I))]);
ylabel(axI, 'coil current [A]'); xlabel(axI, 'time [s]');
title(axI, 'Coil current (DRV8874 H-bridge)', 'Color', C.text, 'FontName', font, 'FontSize', 12, 'FontWeight', 'normal');
hCur = plot(axI, NaN, NaN, 'Color', C.cur, 'LineWidth', 1.6);
text(axP, x0, H-34, 'Real-time playback of the simulation  ·  physics: Simscape', ...
    'Color', C.dim, 'FontName', font, 'FontSize', 10);

% title / end cards (full-frame overlay)
axC = axes(f, 'Position', [0 0 1 1], 'XLim', [0 W], 'YLim', [0 H], 'YDir', 'reverse', 'Visible', 'off');
hold(axC, 'on');
hCardBg = patch(axC, [0 W W 0], [0 0 H H], C.bg, 'EdgeColor', 'none', 'FaceAlpha', 1);
hCard = [ ...
    text(axC, W/2, H/2-70, 'MAGLEV DIGITAL TWIN', 'Color', C.text, 'FontName', font, 'FontSize', 54, ...
        'FontWeight', 'bold', 'HorizontalAlignment', 'center'), ...
    text(axC, W/2, H/2+10, 'Electromagnetic levitation teaching rig  ·  high-fidelity Simulink / Simscape model', ...
        'Color', C.dim, 'FontName', font, 'FontSize', 20, 'HorizontalAlignment', 'center'), ...
    plot(axC, W/2 + [-70 70], [H/2+70 H/2+70], 'Color', C.accent, 'LineWidth', 4), ...
    text(axC, W/2, H/2+130, '', 'Color', C.dim, 'FontName', font, 'FontSize', 16, 'HorizontalAlignment', 'center')];
endLines = sprintf(['Hold accuracy  %.1f µm RMS     ·     Peak coil current  %.2f A     ·     ' ...
    'Max lateral sway  %.2f mm'], D.R.rmsErrHold_um, D.R.maxI, D.R.maxLateral_mm);

% ---- render
vw = VideoWriter(files.final, 'MPEG-4'); vw.FrameRate = fps; vw.Quality = 97; open(vw);
cleanupV = onCleanup(@() close(vw));
stillT = o.stills; if isempty(stillT), stillT = [cap.tShot]; end
stillDone = false(size(stillT));
total = nIntro + nRun + nOutro;
fprintf('Composing %d frames ...\n', total);
for n = 1:total
    if n <= nIntro                                  % title card, fading into the run
        t = 0;
        a = min(1, (nIntro - n)/nFade);
        setCard(hCardBg, hCard, a, 'MAGLEV DIGITAL TWIN', '');
    elseif n <= nIntro + nRun
        t = (n - nIntro - 1)/fps;
        setCard(hCardBg, hCard, 0, '', '');
    else                                            % end card fading in
        t = Tsim;
        a = min(1, (n - nIntro - nRun)/nFade);
        setCard(hCardBg, hCard, a, 'MAGLEV DIGITAL TWIN', endLines);
    end
    fr = readFrameAt(vr, t);
    hImg.CData = fr(:, crop, :);
    k = find(cap.t0 <= t, 1, 'last'); if isempty(k), k = 1; end
    hCapT.String = cap.title{k}; hCapS.String = cap.sub{k};
    hClock.String = sprintf('t = %5.2f s   real time', t);
    ph = interp1(D.tS, D.phase, t, 'previous', 'extrap');
    [lbl, col] = phaseBadge(ph, C);
    hBadge.String = ['  ' lbl '  ']; hBadge.BackgroundColor = col;
    g = interp1(D.t, D.gap, t); i = interp1(D.tI, D.I, t); r = interp1(D.tRef, D.ref, t, 'previous', 'extrap');
    hVal(1).String = sprintf('%.2f', g); hVal(2).String = sprintf('%.2f', i); hVal(3).String = sprintf('%.1f', r);
    m = D.t <= t; set(hGap, 'XData', D.t(m), 'YData', D.gap(m)); set(hGapDot, 'XData', t, 'YData', g);
    m = D.tRef <= t; set(hRef, 'XData', [D.tRef(m); t], 'YData', [D.ref(m); r]);
    m = D.tI <= t; set(hCur, 'XData', D.tI(m), 'YData', D.I(m));
    img = grab(f, W, H);
    writeVideo(vw, img);
    if n > nIntro && n <= nIntro + nRun
        for s = find(~stillDone & stillT <= t)
            stillDone(s) = true;
            fs = fullfile(o.outDir, sprintf('%s_still_%02d_t%.1fs.png', o.name, s, t));
            imwrite(img, fs); files.stills{end+1} = fs;
            fr2 = readFrameAt(vr, t);
            fs = fullfile(o.outDir, sprintf('%s_still_%02d_t%.1fs_3d.png', o.name, s, t));
            imwrite(fr2, fs); files.stills{end+1} = fs;
        end
    end
    if mod(n, 60) == 0, fprintf('  %d / %d\n', n, total); end
end
clear cleanupV; close(f);
end

%% ---------------------------------------------------------------- helpers
function D = runData(out)
tmp = [tempname '.png'];
R = plot_maglev_results(out, tmp); delete(tmp);
D.R = R;
D.t = R.t; D.gap = 1e3*R.gap; D.tRef = R.tRef; D.ref = 1e3*R.ref; D.tI = R.tI; D.I = R.I;
st = out.logsout.getElement('status').Values;
ph = squeeze(st.Data); if size(ph, 1) ~= numel(st.Time), ph = ph.'; end
D.tS = st.Time; D.phase = ph(:, 1);
[D.tRef, iu] = unique(D.tRef, 'last'); D.ref = D.ref(iu);
[D.t, iu] = unique(D.t, 'last'); D.gap = D.gap(iu);
[D.tI, iu] = unique(D.tI, 'last'); D.I = D.I(iu);
[D.tS, iu] = unique(D.tS, 'last'); D.phase = D.phase(iu);
end

function cap = captions(D)
% captions follow the scripted experiment in params/maglev_params.m
EXP = evalin('base', 'EXP');
tRel = D.tS(find(D.phase >= 1, 1)); if isempty(tRel), tRel = EXP.tRetract; end
tCatch = D.tS(find(D.phase >= 3 & D.phase <= 8, 1)); if isempty(tCatch), tCatch = inf; end
rg = 1e3*EXP.refGap(:)'; rt = EXP.refT(:)';
steps = rt(find(diff(rg) ~= 0) + 1); if isempty(steps), steps = inf; end
c = { ...
    0,              'Ball seated on the start piston', 'Controller engaged, piston still carries the weight'; ...
    tRel,           'Piston retracts: closed-loop levitation', sprintf('12.7 mm steel ball held at a %.0f mm air gap', rg(1)); ...
    steps(1),       'Set-point steps', sprintf('%s mm, tracked by the controller', strjoin(compose('%.0f', rg([true diff(rg) ~= 0])), ' → ')); ...
    EXP.tap.t,      'Disturbance rejection', 'A simulated finger flick knocks the ball; the loop recovers'; ...
    EXP.sineT(1),   'Tracking a moving set-point', sprintf('%.1f mm, %.0f Hz sinusoid on the air gap', 1e3*EXP.sineAmp, EXP.sineFreq); ...
    tCatch,         'Automatic catch and lower', 'Piston rises to the ball, takes its weight, then lowers it'};
c = c(isfinite([c{:,1}]), :);
[~, i] = sort([c{:,1}]); c = c(i, :);
cap.t0 = [c{:,1}]; cap.title = c(:,2)'; cap.sub = c(:,3)';
nxt = [cap.t0(2:end) D.t(end)];
cap.tShot = cap.t0 + 0.6*(nxt - cap.t0);           % still: well into each part
end

function [lbl, col] = phaseBadge(ph, C)
switch ph
    case 0,           lbl = 'HOLD';        col = [0.62 0.66 0.74];
    case 1,           lbl = 'RELEASE';     col = [1.00 0.78 0.28];
    case 2,           lbl = 'LEVITATING';  col = C.accent;
    case {3, 4, 5, 6, 7}, lbl = 'CATCH';   col = [0.62 0.55 0.98];
    case 8,           lbl = 'DONE';        col = [0.45 0.85 0.45];
    case {10, 11, 12}, lbl = 'STOP';       col = [0.95 0.30 0.25];
    otherwise,        lbl = 'WAITING';     col = [0.62 0.66 0.74];
end
end

function ax = stripAxes(f, pos, C, font, xl, yl)
ax = axes(f, 'Position', pos, 'Color', C.bg, 'XColor', C.dim, 'YColor', C.dim, 'GridColor', C.line, ...
    'GridAlpha', 1, 'FontName', font, 'FontSize', 10, 'XLim', xl, 'YLim', yl, 'Box', 'off', 'LineWidth', 0.8);
grid(ax, 'on'); hold(ax, 'on');
end

function yl = gapLim(D)
lo = min([D.gap; D.ref]); hi = max([D.gap; D.ref]);
lo = max(0, floor(lo) - 0.5); hi = min(hi, 12) + 0.5;
yl = [lo hi];
end

function idx = cropCols(w, h, aspect)
cw = min(w, round(h*aspect));
s = floor((w - cw)/2);
idx = s + (1:cw);
end

function fr = readFrameAt(vr, t)
t = min(max(t, 0), vr.Duration - 1/vr.FrameRate);
vr.CurrentTime = t;
fr = readFrame(vr);
end

function setCard(bg, h, a, ttl, sub)
% background fades; the card text shows while the card is mostly opaque
bg.Visible = a > 0.001; bg.FaceAlpha = a;
set(h, 'Visible', a > 0.6);
h(1).String = ttl; h(4).String = sub;
end

function img = grab(f, W, H)
drawnow;
fr = getframe(f);
img = fr.cdata;
if size(img, 1) ~= H || size(img, 2) ~= W
    if exist('imresize', 'file'), img = imresize(img, [H W]);
    else                                              % no Image Processing Toolbox
        [X, Y] = meshgrid(linspace(1, size(img,2), W), linspace(1, size(img,1), H));
        out = zeros(H, W, 3, 'uint8');
        for c = 1:3, out(:,:,c) = uint8(interp2(double(img(:,:,c)), X, Y, 'linear')); end
        img = out;
    end
end
end
