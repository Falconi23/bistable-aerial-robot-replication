%% =========================================================
%  run_all.m  -  Runs the whole package and prints a summary
%  Paper: Jia et al., "An Aerial Robot Passively Transforming Between Hovering
%         and Forward Flight via Aerodynamically Bistable Structure",
%         IEEE/ASME Trans. Mechatron., 31(1), 2026
%
%  Usage: from this folder, >> run_all
%  Output: figures in ./figures (PNG, white background), summary in the console
% =========================================================
clear; close all; clc;
here   = fileparts(mfilename('fullpath'));
outdir = fullfile(here, 'figures');
if ~exist(outdir, 'dir'), mkdir(outdir); end

p = params_robot();

%% 1) Reversal-joint design, Eq. (3)-(4)  [REPLICATION]
d = design_reversal_joint(p);
fprintf('=== 1) Reversal-joint design (Sec. III-C) ===\n');
fprintf('  j      = [%.3f %.3f %.3f]   (paper: [0.05 0.96 0.09], norm %.3f)\n', d.j, norm(p.j_paper));
fprintf('  gamma  = %.1f deg CW / %.1f deg CCW   (paper: -142 / 218)\n', rad2deg(d.gamma), rad2deg(d.gamma_ccw));
fprintf('  c      = %.3f,  beta_w check = %.2f deg\n', d.c, rad2deg(d.beta_w));
fprintf('  theta* = %.2f deg (paper: 2.7)  | with the printed j: %.2f deg\n', ...
        rad2deg(d.theta_crit), rad2deg(atan2(p.j_paper(1), p.j_paper(2)*cos(p.psi/2) + p.j_paper(3)*sin(p.psi/2))));
fprintf('  revolving axis: paper''s y_lg x y_l gives pitch %.1f / %.1f deg (R/L);\n', ...
        rad2deg(d.pitch_r_paper), rad2deg(d.pitch_l_paper));
fprintf('                  symmetric axis is %.1f deg away (pitch 19/19 deg)\n\n', rad2deg(d.axis_error));

%% 2) Bistability, Fig. 6(a)  [REPLICATION + EXTENSION]
b = fig6a_bistability(p, d, outdir);
fprintf('=== 2) Aerodynamic bistability (Fig. 6a) ===\n');
fprintf('  threshold: ours %.2f | text 2.70 | printed j %.2f | line drawn in Fig. 6a %.2f deg\n', ...
        rad2deg(b.theta_crit_model), rad2deg(b.theta_crit_paperj), rad2deg(b.theta_crit_plotted));
fprintf('  RMSE of the paper''s own drawn line vs its data: %.3f\n', b.rmse_paperline);
fprintf('  RMSE nominal model vs data        : %.3f\n', b.rmse_nofit);
fprintf('  H1 sweep offset   %+5.1f deg      : RMSE %.3f\n', rad2deg(b.H1_dtheta), b.H1_rmse);
fprintf('  H2 chordwise CoP  %+5.1f mm       : RMSE %.3f  -> threshold %.1f deg\n', ...
        1e3*b.H2_d, b.H2_rmse, rad2deg(b.H2_theta_crit));
fprintf('  Sensitivity: %.2f deg of threshold per mm of CoP shift\n\n', rad2deg(b.dthetacrit_per_mm));

%% 3) Cruise trim with the flat-plate model  [CHECK]
tr = check_trim_forward(p);
fprintf('=== 3) Cruise trim (U = 5.2 m/s, alpha = 18 deg) ===\n');
fprintf('  fA per wing = %.3f N,  wings+tail lift = %.3f N = %.0f%% of weight (%.3f N)\n', ...
        tr.fA_per_wing, tr.L, 100*tr.lift_fraction, tr.W);
fprintf('  thrust needed: %.3f N (horizontal balance) vs %.3f N (vertical balance) -> inconsistent\n\n', ...
        tr.T_needed_horizontal, tr.T_needed_vertical);

%% 4) Revolving -> forward spin-down  [REPLICATION of Supplementary simulation]
s = sim_rev2fwd_deceleration(p, d, outdir);
fprintf('=== 4) Revolving -> forward, phase 1 (Sec. IV-B) ===\n');
fprintf('  omega 20 -> 0 rad/s in %.2f s, descent %.2f m  (paper sim: 0.53 s / 0.6 m; exp: ~0.5 s / 1.4 m)\n', ...
        s.t_stop, s.drop_stop);
fprintf('  (free fall over the same time: %.2f m)\n', s.drop_freefall);
fprintf('  model hover spin rate: %.1f rad/s (38.8 g), %.1f rad/s (47.4 g)  vs measured 16 rad/s\n', ...
        s.omega_hover_38g, s.omega_hover_47g);
fprintf('  at 16 rad/s: wing lift %.3f N + thrust share -> %.3f N  vs weight %.3f N (%.0f%%)\n\n', ...
        s.hover_lift_w, s.hover_lift_tot, p.m*p.g, 100*s.hover_lift_tot/(p.m*p.g));

%% 5) Forward -> revolving joint snap-through  [EXTENSION]
r = sim_fwd2rev_reversal(p, d, outdir);
fprintf('=== 5) Forward -> revolving, joint snap-through (reduced model) ===\n');
fprintf('  release sweep: %.1f deg with propeller torque, %.1f deg without (model theta* %.1f)\n', ...
        rad2deg(r.theta_release_with_thrust), rad2deg(r.theta_release_no_thrust), rad2deg(d.theta_crit));
fprintf('  release at t = %.2f s (T = %.3f N/motor), flip duration %.2f s (paper: ~0.9 s incl. body motion)\n\n', ...
        r.t_release, r.T_release, r.reversal_duration);

%% 6) Power loading, Fig. 3  [REPLICATION + CHECK]
pl = fig3_power_loading(p, outdir);
fprintf('=== 6) Power loading (Fig. 3) ===\n');
fprintf('  claimed (47.4 g): fwd %.2f g/W, hover %.2f g/W\n', pl.PL_fwd_claim, pl.PL_hov_claim);
fprintf('  Table I (38.8 g): fwd %.2f g/W, hover %.2f g/W\n\n', pl.PL_fwd_388, pl.PL_hov_388);

%% 7) Forward -> revolving experiments, Fig. 7(e)  [REPLICATION from digitised data]
e = fig7e_replica(fullfile(here, 'data'), outdir);
fprintf('=== 7) Fig. 7(e), digitised experimental curves ===\n');
fprintf('  steady yaw rate (t > 2 s): %.1f +/- %.1f rad/s   (text: ~16 rad/s)\n', e.yaw_ss_mean, e.yaw_ss_std);
fprintf('  yaw rate first > 15 rad/s at t = %s s\n', mat2str(e.t_reach_15, 3));
fprintf('  z: start %s m, climb %s m\n', mat2str(e.z_start, 2), mat2str(e.z_climb, 2));
fprintf('  altitude loss: %s m from start, %s m from climb peak   (text: ~1.2 m)\n\n', ...
        mat2str(e.z_drop_from_start, 2), mat2str(e.z_drop_from_peak, 2));

%% 8) Forward -> revolving trajectory, Fig. 7(d)  [REPLICATION from reconstructed 3-D data]
g = fig7d_replica(p, d, fullfile(here, 'data'), outdir);
fprintf('=== 8) Fig. 7(d), 3-D trajectory reconstructed from the three projections ===\n');
fprintf('  start height %.2f m, peak %.2f m, lowest point after the flip %.2f m (text: hover at 0.25 m)\n', ...
        g.z_start, g.z_peak, g.z_min_transition);
fprintf('  altitude loss from the climb peak: %.2f m   (text: ~1.2 m)\n', g.alt_loss_from_peak);
fprintf('  mean speed before the transformation: %.1f m/s   (cruise in Sec. V-B: 5.2 +/- 0.7 m/s)\n', g.speed_forward);
fprintf('  snapshot re-projection error (px): %s\n\n', mat2str(round(g.glyph_err_px)));

%% 9) Side-by-side comparison with the published figures
compare_with_paper(outdir);

%% 10) 3-D video of the robot and its two transformations  [ILLUSTRATION, ~4 min to render]
anim_robot_3d(p, d, outdir);
fprintf('=== 10) Video saved: robot_transformation_3d.mp4 (kinematic, replicated geometry) ===\n\n');

fprintf('Figures saved in %s\n', outdir);
