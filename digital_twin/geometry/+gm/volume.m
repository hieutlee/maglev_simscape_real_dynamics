function v = volume(m)
%GM.VOLUME  Signed enclosed volume (positive when normals point outwards).
V = m.V; F = m.F;
v = sum(dot(V(F(:,1),:), cross(V(F(:,2),:), V(F(:,3),:), 2), 2))/6;
end
