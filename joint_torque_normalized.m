function tau_hat = joint_torque_normalized(theta, j, psi, d_over_l)
%% =========================================================
%  joint_torque_normalized.m  -  Torque on the reversal joint, Eq. (6)
%
%  tau_hat = tau_r / (fA * l_span) in forward flight (y-axis of Fig. 6a).
%
%  Closed-form derivation (can be done on the whiteboard):
%    tau_r = -j.(fA z_l x l y_l) = fA l * j.(y_l x z_l) = fA l * j.x_l
%    x_l(theta) = Rx(psi/2) Rz(-theta) e1 = [cos th; -sin th cos(psi/2); -sin th sin(psi/2)]
%    => tau_hat(theta) = j1 cos th - (j2 cos(psi/2) + j3 sin(psi/2)) sin th
%  => threshold theta* = atan( j1 / (j2 cos(psi/2) + j3 sin(psi/2)) ): it depends
%     almost only on the SMALL component j1 ~ 0.05 of the axis -> high sensitivity.
%
%  Revolving, Eq. (7): the force is along -z_lg and x_lg = Rj(gamma) x_l has the
%  same component along j as x_l (a rotation about j preserves it), hence
%    tau_r,rev = -fA l * j.x_l = -tau_r,fwd .
%  The stoppers (fwd: only -j rotation allowed; rev: only +j) make BOTH
%  configurations stable under the same condition tau_hat > 0, i.e. theta < theta*.
%  This is the core of the "aerodynamic bistability".
%
%  EXTENSION (not in the paper): CoP shifted by d along the chord (+x_l):
%    r = l y_l + d x_l  =>  tau_hat = j.x_l - (d/l) j.y_l
%  with j.y_l ~ 1, so d shifts the curve almost rigidly downwards.
%
%  INPUT  theta [rad] (vector), j [3x1], psi [rad], d_over_l [-] (default 0)
% =========================================================
if nargin < 4, d_over_l = 0; end
j = j(:) / norm(j);
cp = cos(psi/2); sp = sin(psi/2);
xl_dot_j = j(1)*cos(theta) - (j(2)*cp + j(3)*sp)*sin(theta);
yl_dot_j = j(1)*sin(theta) + (j(2)*cp + j(3)*sp)*cos(theta);
tau_hat  = xl_dot_j - d_over_l * yl_dot_j;
end
