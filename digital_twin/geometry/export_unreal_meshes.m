function U = export_unreal_meshes(outFile)
%EXPORT_UNREAL_MESHES  Convert the CAD parts into render-ready meshes for the
%   Simulink 3D Animation (Unreal Engine) view: metres, crease-angle smooth
%   normals, and physically based material settings mapped from the
%   Multibody visual properties, converted to the left-handed Unreal frame.
%   Writes geometry/unreal_meshes.mat.
root = fileparts(fileparts(mfilename('fullpath')));
if nargin < 1, outFile = fullfile(root,'geometry','unreal_meshes.mat'); end
S = load(fullfile(root,'geometry','stl','parts_manifest.mat'));
U = struct('name',{},'body',{},'V',{},'F',{},'N',{},'color',{},'transparency',{}, ...
           'metallic',{},'shininess',{},'specular',{},'twoSided',{});
for k = 1:numel(S.parts)
    p = S.parts(k);
    [~, nm] = fileparts(p.file);
    TR = stlread(fullfile(root,'geometry','stl',[nm '.stl']));
    [Vw, Fw] = orientOutward(TR.Points*1e-3, TR.ConnectivityList);
    [V, F, N] = gm.creaseNormals(Vw, Fw, 35);
    % Unreal Engine is left-handed (X forward, Y right, Z up). Mirror the
    % right-handed CAD frame (y -> -y) so the model is not shown mirror-
    % imaged. The triangle order is kept: tested in the S3DA view, this is
    % the combination that shows outward faces with correct shading.
    V(:,2) = -V(:,2); N(:,2) = -N(:,2);
    m = p.mat;
    u.name = nm; u.body = p.body;
    u.V = V; u.F = F; u.N = N;
    u.color = m.rgb;
    u.transparency = 1 - m.opacity;
    [u.metallic, u.shininess, u.specular] = finish(p.matName, m);
    u.twoSided = m.opacity < 1;
    U(end+1) = u; %#ok<AGROW>
end
save(outFile, 'U', '-v7.3');
fprintf('Unreal meshes: %d parts, %d triangles -> %s\n', numel(U), ...
    sum(arrayfun(@(u) size(u.F,1), U)), outFile);
end

function [met, smooth, spec] = finish(name, m)
% Physically based finish per material: [metallic, smoothness, specular].
% Smoothness = 1 - roughness. Bead-blasted / anodised aluminium is satin,
% machined steel and plated parts are semi-gloss, the chrome ball and
% copper wire are close to mirrors; plastics are dielectric.
T = struct( ...
  'al_blast',[0.85 0.30 0.5], 'al_anod',[0.85 0.45 0.5], 'al_cast',[0.80 0.25 0.4], ...
  'steel_ss',[0.90 0.60 0.6], 'zinc',[0.85 0.50 0.5], 'iron',[0.85 0.45 0.5], ...
  'copper',[0.90 0.70 0.6], 'brass',[0.90 0.62 0.6], 'gold',[0.90 0.70 0.6], ...
  'tin',[0.85 0.55 0.5], 'alu_bright',[0.90 0.70 0.6], 'label_silver',[0.70 0.40 0.5], ...
  'heatsink',[0.50 0.30 0.4], 'chrome',[0.97 0.95 0.9], 'steel_powder',[0.30 0.35 0.4], ...
  'wall_paint',[0.01 0.03 0.05], 'floor_vinyl',[0.01 0.08 0.10], 'laminate',[0.01 0.10 0.15]);   % large matte surfaces: no mirror-like reflections
if isfield(T, name)
    v = T.(name); met = v(1); smooth = v(2); spec = v(3);
elseif m.opacity < 1                      % polycarbonate, acrylic, glass, kapton
    met = 0.02; smooth = 0.35; spec = 0.30;
else                                      % plastics, rubber, paint, PCBs
    met = 0.02; smooth = min(0.35, 0.10 + m.shin/250); spec = 0.40;
end
% Unreal's screen-space reflections turn smooth surfaces into mirrors that
% show phantom copies of the rig; keep everything satin except the ball
% (which is rendered separately as a chrome sphere).
smooth = min(smooth, 0.35);
if ~any(strcmp(name, {'chrome','copper','gold'})), spec = min(spec, 0.15); end
end

function [V, F] = orientOutward(V, F)
% Make every closed shell of the part point its faces outwards (positive
% signed volume). Unreal culls back faces, so inside-out shells would show
% as missing faces (Multibody Explorer draws both sides and hides this).
[V, ~, ic] = unique(round(V*1e7)/1e7, 'rows', 'stable');
F = reshape(ic(F), [], 3);
nF = size(F,1); nV = size(V,1);
A = sparse([F(:,1); F(:,2); F(:,3)], [F(:,2); F(:,3); F(:,1)], 1, nV, nV);
comp = conncomp(graph(A + A' > 0));
fc = comp(F(:,1));
vol = accumarray(fc(:), dot(V(F(:,1),:), cross(V(F(:,2),:), V(F(:,3),:), 2), 2)/6, [max(comp) 1]);
bad = vol(fc) < 0;
F(bad,:) = F(bad,[1 3 2]);
end

