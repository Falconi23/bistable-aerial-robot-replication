function [F, M, Fe] = flatplate_force(P, z, dA, v_cm, omega, rho, extra_vel)
%% =========================================================
%  flatplate_force.m  -  Element-wise flat-plate model, Eq. (5)
%
%  For every element k (position P(:,k) w.r.t. the CoM, normal z(:,k)):
%    v_air = -(v_cm + omega x P_k + v_extra)     air velocity relative to the element
%    dF    = rho dA sin(alpha) |U|^2 z = rho dA (v_air.z) |v_air| z
%  Identity used: CL = 2 sin a cos a, CD = 2 sin^2 a  =>  normal resultant
%    C_N = CL cos a + CD sin a = 2 sin a  =>  |F| = 1/2 rho U^2 S * 2 sin a = rho S U^2 sin a.
%  The (v.z)|v| form holds for ANY alpha, including 90 deg (flat-plate fall).
%
%  All vectors are expressed in the body frame.
%  INPUT  P [3xN], z [3xN] unit normals, dA [1xN],
%         v_cm [3x1] CoM velocity, omega [3x1] angular velocity,
%         extra_vel [3xN] (opt.) additional element velocities
%         (e.g. wing rotation about the joint: phidot j x P)
%  OUTPUT F [3x1] total force, M [3x1] moment about the CoM, Fe [3xN] element forces
% =========================================================
N = size(P, 2);
if nargin < 7 || isempty(extra_vel), extra_vel = zeros(3, N); end
v_air = -(v_cm(:) + cross(repmat(omega(:), 1, N), P) + extra_vel);
vn    = sum(v_air .* z, 1);                 % normal component (sign = side of impact)
U     = sqrt(sum(v_air.^2, 1));
Fe    = rho * (dA .* vn .* U) .* z;         % [3xN]
F     = sum(Fe, 2);
M     = sum(cross(P, Fe), 2);
end
