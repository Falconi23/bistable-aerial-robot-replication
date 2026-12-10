function [P, z, dA] = wing_elements(R, tip_dir_sign, r0, span, chord, N, d_chord)
%% =========================================================
%  wing_elements.m  -  Discretise a flat wing into N blade elements
%
%  Elements lie on the CoP line (quarter chord, Sec. III-D) and the line passes
%  through the origin (CoM ~ joint, same hypothesis as the paper: tau_hat = j.x_l).
%
%  INPUT  R            [3x3] wing frame [x y z] in the body frame (Eq. 1 / Eq. 2)
%         tip_dir_sign  +1 if root->tip = +y (left wing), -1 if = -y (right wing, Fig. 4)
%         r0            [m] root distance from the origin along the span
%         span, chord   [m]
%         N             number of elements
%         d_chord       [m] (opt.) CoP shift along the wing +x (extension)
%  OUTPUT P [3xN] positions, z [3xN] normals, dA [1xN] areas
%
%  The right wing uses -y_r as its root->tip direction, as in the paper.
% =========================================================
if nargin < 7, d_chord = 0; end
dr = span / N;
r  = r0 + dr/2 : dr : r0 + span;
r  = r(1:N);
P  = tip_dir_sign * R(:,2) * r + d_chord * R(:,1);
z  = repmat(R(:,3), 1, N);
dA = dr * chord * ones(1, N);
end
