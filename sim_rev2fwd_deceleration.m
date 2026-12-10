function out = sim_rev2fwd_deceleration(p, d, outdir)
%% =========================================================
%  sim_rev2fwd_deceleration.m  -  Phase 1 of the REVOLVING -> FORWARD transition
%
%  REPLICATION of the Supplementary-Material simulation (Sec. IV-B):
%    "reducing the revolving speed from 20 rad/s to 0 rad/s takes 0.53 s,
%     during which the robot descends by 0.6 m"
%
%  Assumptions (the same ones stated by the authors):
%   - motors off, lateral motion neglected, robot perfectly "upright"
%     (revolving axis n_rev vertical), tail neglected;
%   - 2 DOF: spin rate omega about n_rev, and altitude h;
%   - wings in revolving configuration: right = R_r(theta-), left = R_lg (Eq. 2).
%
%     I_n omegadot = M_aero.n       m wdot = F_aero.n - m g       hdot = w
%
%  By-products (validation):
%   - hover spin rate predicted by the flat-plate model (lift = weight, w = 0),
%     vs the ~16 rad/s measured in Sec. V-D;
%   - force balance at the MEASURED 16 rad/s including propeller thrust.
% =========================================================
n   = d.n_rev;
I_n = n' * p.I_body * n;

[Pr, zr, dAr] = wing_elements(d.R_r,  -1, p.wing_root, p.wing_span, p.wing_chord, p.N_elem);
[Pl, zl, dAl] = wing_elements(d.R_lg, +1, p.wing_root, p.wing_span, p.wing_chord, p.N_elem);
P = [Pr Pl];  Z = [zr zl];  dA = [dAr dAl];

aero = @(om, w) flatplate_force(P, Z, dA, w*n, om*n, p.rho);

%% Spin direction: the one that produces positive lift along n
F_plus = aero(+p.yaw_rate_sim0, 0);
s = sign(F_plus' * n);

%% Hover spin rate predicted by the model (w = 0) for both masses in the paper
lift = @(om) aero(s*om, 0)' * n;
out.omega_hover_38g = fzero(@(om) lift(om) - p.m    * p.g, [1 100]);
out.omega_hover_47g = fzero(@(om) lift(om) - p.m_PL * p.g, [1 100]);

%% Consistency of the MEASURED hover (16 rad/s) including propeller thrust
% Propellers at mid-span (Sec. III-A), axes along the wing x: x_r (right), x_lg (left).
% Yaw equilibrium -> T from the drag torque; then vertical force balance.
r_p = p.wing_root + p.wing_span/2;
Pp  = [-r_p*d.R_r(:,2), r_p*d.R_lg(:,2)];
Xp  = [d.R_r(:,1), d.R_lg(:,1)];
tq_per_N = sum(cross(Pp, Xp), 2)' * n;        % torque about n for 1 N on each propeller
vz_per_N = sum(Xp, 2)' * n;                   % vertical component for 1 N on each propeller
[Fh, Mh] = aero(s*p.yaw_rate_hover, 0);
T_each = -(Mh' * n) / tq_per_N;               % thrust that cancels the drag torque
out.hover_T_each   = T_each;
out.hover_lift_w   = Fh' * n;                 % lift of the wings alone at 16 rad/s
out.hover_lift_tot = Fh' * n + T_each * vz_per_N;
out.hover_thrust_spins_correct_way = sign(tq_per_N) == s;

%% Simulation with motors off
    function dx = rhs(~, x)
        om = x(1); w = x(2);
        [F, M] = aero(s*om, w);
        dx = [s*(M' * n) / I_n;          % omega expressed in the "lifting" direction
              (F' * n) / p.m - p.g;
              w];
    end
    function [v, term, dir] = ev_stop(~, x)
        v = x(1); term = 1; dir = -1;    % omega crosses zero
    end
x0 = [p.yaw_rate_sim0; 0; 0];
opts = odeset('RelTol', 1e-8, 'AbsTol', 1e-10, 'Events', @ev_stop);
[t, x, te, xe] = ode45(@rhs, [0 3], x0, opts);

out.t = t; out.x = x;
out.t_stop    = te;              % time to reach omega = 0
out.drop_stop = -xe(3);          % descent at that time
out.drop_freefall = 0.5 * p.g * te^2;   % reference: free fall over the same time
out.I_n = I_n;
out.n_rev = n;

%% Figure
f = fig_light([100 100 820 330]);
subplot(1,2,1); plot(t, x(:,1), 'b-', 'LineWidth', 1.5); grid on; hold on;
xline(0.53, 'k--', 'paper sim: 0.53 s'); xlabel('t (s)'); ylabel('\omega (rad/s)');
title(sprintf('Spin-down: \\omega = 0 at t = %.2f s', te));
subplot(1,2,2); plot(t, -x(:,3), 'r-', 'LineWidth', 1.5); grid on; hold on;
yline(0.6, 'k--', 'paper sim: 0.6 m'); yline(1.4, 'k:', 'experiment: ~1.4 m');
xlabel('t (s)'); ylabel('descent (m)');
title(sprintf('Descent at \\omega = 0: %.2f m', out.drop_stop));
exportgraphics(f, fullfile(outdir, 'sim_rev2fwd_spindown.png'), 'Resolution', 200);
end
