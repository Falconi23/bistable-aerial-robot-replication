function R = Rz_rad(a)
% Elementary rotation about z (angle in radians).
c = cos(a); s = sin(a);
R = [c -s 0; s c 0; 0 0 1];
end
