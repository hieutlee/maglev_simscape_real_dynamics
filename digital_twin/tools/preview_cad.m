function preview_cad(outPng, view_az_el, zoomBox, showSupport)
%PREVIEW_CAD  Render the generated CAD with MATLAB graphics (independent of
%   Simscape) to check geometry, colours and clearances.
%   preview_cad('cad_overview.png', [-35 22])            -> captures/
%   preview_cad('docs/cad_overview.png', [-35 22])       update the README image
%   preview_cad('cad_coil.png', [-30 15], [-70 70 -110 40 150 300])
if nargin < 1, outPng = ''; end
if nargin < 2 || isempty(view_az_el), view_az_el = [-35 22]; end
if nargin < 3, zoomBox = []; end
if nargin < 4, showSupport = true; end
root = fileparts(fileparts(mfilename('fullpath')));
S = load(fullfile(root,'geometry','stl','parts_manifest.mat'));
P = maglev_params();
f = figure('Color','w','Position',[50 50 1600 1100],'Visible','off');
ax = axes(f); hold(ax,'on');
for k = 1:numel(S.parts)
    p = S.parts(k);
    [~,nm] = fileparts(p.file);
    TR = stlread(fullfile(root,'geometry','stl',[nm '.stl']));
    V = TR.Points;
    if strcmp(p.body,'support')
        if ~showSupport, continue; end
        V = V + [P.geom.axisX P.geom.axisY P.support.z0*1e3];
    elseif strcmp(p.body,'estop')
        V = V + P.geom.estopPos;
    end
    if ~isempty(zoomBox)
        c = mean(V,1);
        if any(c < zoomBox([1 3 5])-80) || any(c > zoomBox([2 4 6])+80), continue; end
    end
    m = p.mat;
    patch(ax,'Faces',TR.ConnectivityList,'Vertices',V,'FaceColor',m.rgb, ...
        'EdgeColor','none','FaceAlpha',m.opacity,'FaceLighting','gouraud', ...
        'SpecularStrength',min(1,mean(m.spec(1:3))),'SpecularExponent',max(5,m.shin/4), ...
        'AmbientStrength',0.35,'DiffuseStrength',0.75, 'BackFaceLighting','lit');
end
[x,y,z] = sphere(48); R = P.ball.R*1e3;
surf(ax, R*x + P.geom.axisX + P.ball0_xy(1)*1e3, R*y + P.geom.axisY + P.ball0_xy(2)*1e3, R*z + P.zBall0*1e3, ...
    'FaceColor',[0.82 0.83 0.85],'EdgeColor','none','SpecularStrength',1,'SpecularExponent',60,'FaceLighting','gouraud');
axis(ax,'equal'); axis(ax,'off');
view(ax, view_az_el(1), view_az_el(2));
camlight(ax,'headlight'); light(ax,'Position',[-400 -600 900]); light(ax,'Position',[500 300 600],'Color',[0.6 0.6 0.6]);
lighting(ax,'gouraud'); material(ax,'shiny');
if ~isempty(zoomBox), axis(ax, zoomBox); else, axis(ax,[-230 260 -200 400 -20 300]); end
camproj(ax,'perspective');
if ~isempty(outPng)
    outPng = maglev_output(outPng);
    exportgraphics(f, outPng, 'Resolution', 110);
    fprintf('saved %s\n', outPng);
end
close(f);
end
