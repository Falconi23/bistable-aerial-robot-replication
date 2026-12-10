function [Rr, Rl] = wing_frames(theta, psi)
%% Wing orientation in the body frame  -  Eq. (1)
%   Rr(theta) = Rx(-psi/2) Rz(theta) Rb ,   Rl(theta) = Rx(psi/2) Rz(-theta) Rb ,  Rb = I
% Columns: [x y z] of the wing. Root->tip direction: -y_r (right), +y_l (left).
% Body convention: xb forward, zb up  =>  yb points to the LEFT.
Rr = Rx_rad(-psi/2) * Rz_rad(theta);
Rl = Rx_rad(+psi/2) * Rz_rad(-theta);
end
