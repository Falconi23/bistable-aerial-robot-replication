function out = check_trim_forward(p)
%% =========================================================
%  check_trim_forward.m  -  Consistency of the flat-plate model in cruise
%
%  Question: with the paper's model (Eq. 5 + tail, Eq. 8) and the conditions
%  measured in Sec. V-B (U = 5.2 m/s, AoA ~ 18 deg, level flight), do the forces
%  balance? If not, the model alone does not describe the real flight.
%
%  Assumptions: thrust along xb, body pitch = alpha (flight-path angle 0 deg),
%  tail incidence -beta_t w.r.t. the body (Sec. III-B "negative pitch").
% =========================================================
U = p.U_cruise; a = p.alpha_cruise;
q = p.rho * U^2;
% Wings (two): normal force rho S U^2 sin(alpha) along z_wing, tilted by psi/2 sideways.
fw = 2 * q * p.S_w * sin(a) * cos(p.psi/2);
% Tail: AoA = alpha - beta_t
ft = q * p.S_t * sin(a - p.beta_t);
% Total normal force (along body zb) -> wind axes
Fn = fw + ft;
L  = Fn * cos(a);          % lift (vertical)
D  = Fn * sin(a);          % drag (horizontal, backwards)
% Thrust needed (along xb, inclined by alpha): T cos(a) = D,  T sin(a) + L = W
W = p.m * p.g;
out.L = L;  out.D = D;  out.W = W;
out.T_needed_horizontal = D / cos(a);
out.T_needed_vertical   = (W - L) / sin(a);
out.lift_fraction = L / W;
out.CL_flatplate  = 2*sin(a)*cos(a);
out.fA_per_wing   = q * p.S_w * sin(a);
end
