function R = rot(axis, deg)
%GM.ROT  Rotation matrix about 'x', 'y' or 'z' by deg degrees.
c = cosd(deg); s = sind(deg);
switch axis
    case 'x', R = [1 0 0; 0 c -s; 0 s c];
    case 'y', R = [c 0 s; 0 1 0; -s 0 c];
    case 'z', R = [c -s 0; s c 0; 0 0 1];
end
end
