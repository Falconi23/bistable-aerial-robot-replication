function R = Rx_rad(a)
% Elementary rotation about x (angle in radians).
% (Named differently from rotx: in MATLAB toolboxes rotx works in DEGREES.)
c = cos(a); s = sin(a);
R = [1 0 0; 0 c -s; 0 s c];
end
