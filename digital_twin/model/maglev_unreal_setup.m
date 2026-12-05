function maglev_unreal_setup(Actor, World, body)
%MAGLEV_UNREAL_SETUP  Populate a Simulation 3D Actor with the rig's parts.
%   Called from the init script of the "Simulation 3D Actor" blocks in the
%   Unreal view: every CAD part whose body is listed in BODY ('world',
%   'room', 'support', 'estop'; several joined with '+') is added as a child
%   actor with its render mesh and physically based material.
%
%   Notes from bring-up (Simulink 3D Animation R2025b):
%   * Simulink evaluates actor init scripts several times (mask init,
%     compile); only the final call receives the model's real World, the
%     earlier ones get throwaway worlds, so no de-duplication is needed.
%   * Opaque parts must have Transparency exactly 0. Any value > 0 puts the
%     part on Unreal's translucent path, which does not write depth and
%     produces see-through parts and phantom copies of the rig.
%   * Meshes are already converted to Unreal's left-handed frame by
%     export_unreal_meshes (y -> -y).
persistent U
if isempty(U)
    f = which('unreal_meshes.mat');
    if isempty(f), export_unreal_meshes(); f = which('unreal_meshes.mat'); end
    S = load(f); U = S.U;
end
bodies = strsplit(body, '+');
for k = 1:numel(U)
    u = U(k);
    if ~any(strcmp(u.body, bodies)), continue; end
    c = sim3d.Actor('ActorName', [u.body '_' u.name]);
    createMesh(c, u.V, u.N, u.F);          % signature: vertices, normals, faces
    c.Color = u.color;
    if u.transparency > 0
        c.Transparency = clamp01(u.transparency);
    else
        c.Transparency = 0;                 % opaque, depth-writing
    end
    c.Metallic = clamp01(u.metallic);
    c.Shininess = clamp01(u.shininess);
    c.Specular = clamp01(u.specular);
    c.TwoSided = u.twoSided;
    c.Shadows = u.transparency < 0.5 && ~startsWith(u.name, {'lab_wall','room_wall'});  % walls never shade the rig
    c.Mobility = sim3d.utils.MobilityTypes.Movable;
    World.add(c, Actor);
end
end

function y = clamp01(x)
% material parameters must lie strictly inside (0, 1)
y = min(max(x, 0.01), 0.99);
end
