function R = rot_axis(k, a)
% Rodrigues formula: rotation of a [rad] about the unit vector k.
% Ref. Eq. (2): Rj(gamma) = rot(j, gamma)
k = k(:) / norm(k);
K = [0 -k(3) k(2); k(3) 0 -k(1); -k(2) k(1) 0];
R = eye(3) + sin(a)*K + (1 - cos(a))*(K*K);
end
