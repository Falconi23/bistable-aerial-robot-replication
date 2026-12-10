function out = sim_fwd2rev_reversal(p, d, outdir)
%% =========================================================
%  sim_fwd2rev_reversal.m  -  FORWARD -> REVOLVING transition (Sec. IV-A), reduced model
%
%  EXTENSION (the paper only shows experiments, Fig. 7): dynamics of the reversal
%  joint alone, phi in [gamma, 0], with the body "frozen" in cruise
%  (U = 5.2 m/s, alpha = 18 deg, Sec. V-B). It shows the MECHANISM; it does not
%  reproduce the Fig. 7 trajectory (pitch-up, altitude loss, ...).
%
%  The joint is FREE (Sec. III-D), with one-sided stoppers; here:
%   - aerodynamic torque computed on the rotated wing, tau = j . sum P_k x dF_k
%     (includes aerodynamic damping from phidot: v_k += phidot j x P_k);
%   - direct torque of the left propeller thrust (mounted on the wing, it rotates
%     with it): tau_T = j.(l y x T x) = -l T (j.z_l)    <- neglected in the paper;
%   - one-sided stoppers (phi = 0 forward, phi = gamma revolving) modelled as
%     stiff damped penalty contacts;
%   - quasi-static sweep theta as a function of thrust (ASSUMED map, params_robot).
% =========================================================
j = d.j;  gam = d.gamma;
U = p.U_cruise;  a = p.alpha_cruise;
v_cm = U * [cos(a); 0; -sin(a)];          % relative air = U[-cos a, 0, sin a]

sweep_of_T = @(T) p.theta_minus + (p.theta_plus - p.theta_minus) * ...
                  min(1, max(0, (T - p.T_sweep_a) / (p.T_sweep_b - p.T_sweep_a)));

% Per-motor thrust profile: cruise -> ramp -> high value (operator command)
T_lo = p.T_sweep_a;  T_hi = 0.25;  t0 = 0.2;  t_ramp = 0.3;
T_of_t = @(t) T_lo + (T_hi - T_lo) * min(1, max(0, (t - t0) / t_ramp));

    function tau = joint_torque(phi, phidot, T, use_thrust)
        [~, Rl] = wing_frames(sweep_of_T(T), p.psi);
        Rj = rot_axis(j, phi);
        [P, z, dA] = wing_elements(Rj * Rl, +1, p.wing_root, p.wing_span, p.wing_chord, p.N_elem);
        vj = phidot * cross(repmat(j, 1, size(P,2)), P);
        [~, ~, Fe] = flatplate_force(P, z, dA, v_cm, [0;0;0], p.rho, vj);
        tau = j' * sum(cross(P, Fe), 2);
        if use_thrust
            tau = tau - p.l_span * T * (j' * Rl(:,3));
        end
    end

%% --- Torque landscape tau(phi) - sign tells where the wing goes
phis = linspace(gam, 0, 181);
T_cases = [T_lo, T_hi];
tau_land = zeros(numel(T_cases), numel(phis));
tau_land_noT = zeros(size(tau_land));
for i = 1:numel(T_cases)
    for k = 1:numel(phis)
        tau_land(i,k)     = joint_torque(phis(k), 0, T_cases(i), true);
        tau_land_noT(i,k) = joint_torque(phis(k), 0, T_cases(i), false);
    end
end

%% --- Dynamic simulation with penalty stoppers
k_stop = 0.5;  c_stop = 2e-3;            % [N m/rad], [N m s/rad]  stiff contact
    function dx = rhs(t, x)
        phi = x(1); w = x(2);
        tau = joint_torque(phi, w, T_of_t(t), true) - p.c_joint * w;
        if phi > 0,   tau = tau - k_stop*phi         - c_stop*w; end
        if phi < gam, tau = tau - k_stop*(phi - gam) - c_stop*w; end
        dx = [w; tau / p.I_joint];
    end
opts = odeset('RelTol', 1e-6, 'AbsTol', 1e-8, 'MaxStep', 2e-3);
[t, x] = ode15s(@rhs, [0 1.5], [0; 0], opts);

i_rel  = find(x(:,1) < deg2rad(-1), 1);
i_snap = find(x(:,1) < gam + deg2rad(1), 1);
out.t = t; out.phi = x(:,1);
out.t_release = NaN; out.t_snap = NaN; out.T_release = NaN; out.theta_release = NaN;
if ~isempty(i_rel),  out.t_release = t(i_rel);  out.T_release = T_of_t(t(i_rel));
                     out.theta_release = sweep_of_T(out.T_release); end
if ~isempty(i_snap), out.t_snap = t(i_snap); end
out.reversal_duration = out.t_snap - out.t_release;
% Thrust contribution to the threshold (normalised torque added at T_hi)
fA = p.rho * p.S_w * sin(a) * U^2;
out.fA_cruise = fA;
out.thrust_term_hat = -p.l_span * T_hi * (j' * d.R_l(:,3)) / (fA * p.l_span);
% Release sweep with and without the thrust torque (quasi-static, phi = 0)
Ts = linspace(T_lo, p.T_sweep_b, 400);
tq_T  = arrayfun(@(T) joint_torque(0, 0, T, true),  Ts);
tq_nT = arrayfun(@(T) joint_torque(0, 0, T, false), Ts);
out.theta_release_with_thrust = sweep_of_T(Ts(find(tq_T  < 0, 1)));
out.theta_release_no_thrust   = sweep_of_T(Ts(find(tq_nT < 0, 1)));
out.phis = phis; out.tau_land = tau_land; out.tau_land_noT = tau_land_noT;

%% --- Figures
f = fig_light([100 100 960 360]);
subplot(1,2,1); hold on; grid on; box on;
plot(rad2deg(phis), 1e3*tau_land(1,:), 'b-', 'LineWidth', 1.4);
plot(rad2deg(phis), 1e3*tau_land(2,:), 'r-', 'LineWidth', 1.4);
plot(rad2deg(phis), 1e3*tau_land_noT(2,:), 'r:', 'LineWidth', 1.2);
yline(0, 'k:', 'HandleVisibility', 'off');
xlabel('joint angle \phi (°)   [\gamma = revolving ... 0 = forward]'); ylabel('\tau_j (mN m)');
legend({sprintf('T = %.2f N/motor (cruise)', T_lo), sprintf('T = %.2f N/motor (command)', T_hi), ...
        'command, propeller torque excluded'}, 'Location', 'north');
ylim([-12 42]);
title('Torque on the reversal joint (\tau>0: back to forward)');
subplot(1,2,2); hold on; grid on; box on;
yyaxis left;  plot(t, rad2deg(x(:,1)), 'k-', 'LineWidth', 1.4); ylabel('\phi (°)');
yyaxis right; plot(t, arrayfun(T_of_t, t), 'r--'); ylabel('thrust per motor (N)');
xlabel('t (s)');
title(sprintf('Snap-through: flip takes %.2f s', out.reversal_duration));
exportgraphics(f, fullfile(outdir, 'sim_fwd2rev_joint.png'), 'Resolution', 200);
end
