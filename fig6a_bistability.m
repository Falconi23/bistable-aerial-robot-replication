function out = fig6a_bistability(p, d, outdir)
%% =========================================================
%  fig6a_bistability.m  -  Replication of Fig. 6(a) + critique + extension
%
%  Outputs
%   fig6a_replica.png    same layout/style as the paper, model curve computed
%                        with the axis j DERIVED from Eq. (3)-(4)
%   fig6a_critique.png   the three thresholds the paper implies (text 2.7 deg,
%                        printed j 2.97 deg, plotted line 2.26 deg) vs ours (2.64 deg)
%   fig6a_extension.png  two 1-parameter hypotheses for the model/data offset
%      H1 (authors, Sec. V-A): rigid sweep offset, tau_hat(theta - dtheta0)
%      H2 (ours):              CoP shifted along the chord by d,
%                              tau_hat = j.x_l - (d/l) j.y_l
%
%  Experimental points: DIGITISED from the published Fig. 6(a) by pixel-centroid
%  detection of the coloured markers, axes calibrated on the frame
%  (0.3 -> row 24, -0.3 -> row 580.5, checked against the y = 0 line at row 302).
%  Accuracy ~ +/-0.002. The raw data are not published.
%  The model line of the paper was digitised the same way (209 pixels, fit
%  residual 0.001): tau_hat = 0.0380 cos(theta) - 0.9620 sin(theta).
% =========================================================
th_def = p.theta_minus;

%% --- Data digitised from Fig. 6(a)  (rows: alpha = 10, 15, 20 deg)
th_exp  = p.theta_tunnel;                        % [rad]  -15.5 -7.6 -1.3 10.4 13.8 deg
tau_exp = [0.210  0.071 -0.002 -0.181 -0.250;    % alpha = 10 deg
           0.201  0.060 -0.009 -0.191 -0.258;    % alpha = 15 deg
           0.187  0.038 -0.023 -0.214 -0.288];   % alpha = 20 deg
TH = repmat(th_exp, 3, 1);
paper_line = @(t) 0.0380*cos(t) - 0.9620*sin(t); % model line as drawn in the paper

%% --- Model (replication)
th  = linspace(deg2rad(-17.5), deg2rad(14.5), 400);
dth = rad2deg(th - th_def);
tau_model  = joint_torque_normalized(th, d.j, p.psi);
tau_paperj = joint_torque_normalized(th, p.j_paper, p.psi);

%% --- Extension: fit H1 and H2
res0 = joint_torque_normalized(TH(:), d.j, p.psi) - tau_exp(:);
res1 = @(x) joint_torque_normalized(TH(:) - x, d.j, p.psi) - tau_exp(:);
res2 = @(x) joint_torque_normalized(TH(:), d.j, p.psi, x)  - tau_exp(:);
dth0 = fminbnd(@(x) sum(res1(x).^2), deg2rad(-20), deg2rad(20));
dl0  = fminbnd(@(x) sum(res2(x).^2), -0.5, 0.5);

out.theta_crit_model  = d.theta_crit;
out.theta_crit_paperj = atan2(p.j_paper(1), p.j_paper(2)*cos(p.psi/2) + p.j_paper(3)*sin(p.psi/2));
out.theta_crit_plotted = atan2(0.0380, 0.9620);
out.rmse_nofit = sqrt(mean(res0.^2));
out.rmse_paperline = sqrt(mean((paper_line(TH(:)) - tau_exp(:)).^2));
out.H1_dtheta  = dth0;  out.H1_rmse = sqrt(mean(res1(dth0).^2));
out.H2_d_over_l = dl0;  out.H2_d = dl0 * p.l_span;  out.H2_rmse = sqrt(mean(res2(dl0).^2));
out.H2_theta_crit = fzero(@(t) joint_torque_normalized(t, d.j, p.psi, dl0), 0);
dd = 1e-3 / p.l_span;   % local sensitivity: threshold shift per mm of chordwise CoP shift
out.dthetacrit_per_mm = fzero(@(t) joint_torque_normalized(t, d.j, p.psi, dd), 0) - d.theta_crit;

cols = {[0.929 0.694 0.125], [0.851 0.325 0.098], [0 0.447 0.741]};   % MATLAB defaults, as in the paper

%% --- Figure 1: replica (paper layout)
f = fig_light([100 100 620 440]);
ax = axes(f); hold(ax, 'on'); box(ax, 'on');
plot(ax, dth, tau_model, 'k-', 'LineWidth', 1.3);
for k = 1:3
    plot(ax, rad2deg(th_exp - th_def), tau_exp(k,:), '.', 'Color', cols{k}, 'MarkerSize', 13);
end
plot(ax, [-2 30], [0 0], 'k--', 'LineWidth', 1.8, 'HandleVisibility', 'off');
plot(ax, rad2deg(d.theta_crit - th_def)*[1 1], [-0.3 0.3], 'k--', 'LineWidth', 1.8, 'HandleVisibility', 'off');
draw_stability_arrow(ax);
legend(ax, {'model', '$\alpha = 10^\circ$', '$\alpha = 15^\circ$', '$\alpha = 20^\circ$'}, ...
       'Interpreter', 'latex', 'Location', 'southwest', 'Box', 'off', 'FontSize', 13);
set(ax, 'XLim', [-2 30], 'YLim', [-0.3 0.3], 'XTick', 0:5:30, 'YTick', -0.3:0.1:0.3, 'FontSize', 12);
xlabel(ax, '$\Delta\,\theta\;(^\circ)$', 'Interpreter', 'latex', 'FontSize', 14);
ylabel(ax, '\tau_f \cdot f_A^{-1} \cdot l_{span}^{-1}', 'Interpreter', 'tex', 'FontSize', 14);
text(ax, -0.14, 1.0, '(a)', 'Units', 'normalized', 'FontName', 'Times', 'FontSize', 14);
exportgraphics(f, fullfile(outdir, 'fig6a_replica.png'), 'Resolution', 200);

%% --- Figure 2: critique, four thresholds for the same model
f2 = fig_light([150 120 640 460]);
ax = axes(f2); hold(ax, 'on'); box(ax, 'on'); grid(ax, 'on');
plot(ax, dth, tau_model, 'k-', 'LineWidth', 1.6);
plot(ax, dth, paper_line(th), '-', 'Color', [0.85 0.33 0.10], 'LineWidth', 1.3);
plot(ax, dth, tau_paperj, ':', 'Color', [0 0.45 0.74], 'LineWidth', 1.6);
plot(ax, rad2deg(TH(:) - th_def), tau_exp(:), 'o', 'Color', [.4 .4 .4], 'MarkerFaceColor', [.75 .75 .75], 'MarkerSize', 5);
plot(ax, [-2 30], [0 0], 'k:', 'HandleVisibility', 'off');
xline(ax, rad2deg(p.theta_crit_paper - th_def), '--', 'Color', [.3 .3 .3], 'HandleVisibility', 'off');
legend(ax, {sprintf('ours: j solved from Eq. 3-4, \\theta^* = %.2f°', rad2deg(d.theta_crit)), ...
            sprintf('line drawn in paper Fig. 6a (digitised), \\theta^* = %.2f°', rad2deg(out.theta_crit_plotted)), ...
            sprintf('j as printed in paper, \\theta^* = %.2f°', rad2deg(out.theta_crit_paperj)), ...
            'measurements (digitised)'}, 'Location', 'southwest', 'FontSize', 10);
text(ax, rad2deg(p.theta_crit_paper - th_def) + 0.3, 0.27, 'text: 2.7°', 'FontSize', 10);
set(ax, 'XLim', [-2 30], 'YLim', [-0.3 0.3], 'FontSize', 11);
xlabel(ax, '\Delta\theta (°)'); ylabel(ax, '\tau_r f_A^{-1} l_{span}^{-1}');
title(ax, 'One model, four thresholds');
exportgraphics(f2, fullfile(outdir, 'fig6a_critique.png'), 'Resolution', 200);

%% --- Figure 3: extension, H1 vs H2
f3 = fig_light([650 100 600 440]);
ax = axes(f3); hold(ax, 'on'); box(ax, 'on'); grid(ax, 'on');
plot(ax, dth, tau_model, 'k-', 'LineWidth', 1.2);
plot(ax, dth, joint_torque_normalized(th - dth0, d.j, p.psi), 'b--', 'LineWidth', 1.5);
plot(ax, dth, joint_torque_normalized(th, d.j, p.psi, dl0), 'r-', 'LineWidth', 1.3);
plot(ax, rad2deg(TH(:) - th_def), tau_exp(:), 'ko', 'MarkerFaceColor', [.6 .6 .6], 'MarkerSize', 5);
plot(ax, [-2 30], [0 0], 'k:', 'HandleVisibility', 'off');
legend(ax, {sprintf('nominal model (RMSE %.3f)', out.rmse_nofit), ...
            sprintf('H1: sweep offset %.1f° (RMSE %.3f)', rad2deg(dth0), out.H1_rmse), ...
            sprintf('H2: chordwise CoP shift %.1f mm (RMSE %.3f)', 1e3*out.H2_d, out.H2_rmse), ...
            'measurements (digitised)'}, 'Location', 'southwest', 'FontSize', 10);
set(ax, 'XLim', [-2 30], 'YLim', [-0.3 0.3], 'FontSize', 11);
xlabel(ax, '\Delta\theta (°)'); ylabel(ax, '\tau_r f_A^{-1} l_{span}^{-1}');
title(ax, 'Extension: what explains the offset?');
exportgraphics(f3, fullfile(outdir, 'fig6a_extension.png'), 'Resolution', 200);
end

function draw_stability_arrow(ax)
% Double arrow with "stable"/"unstable" labels, as on the right of the paper's Fig. 6(a)
x = 29.05;
plot(ax, [x x], [-0.17 0.17], 'k-', 'LineWidth', 1.0, 'HandleVisibility', 'off');
plot(ax, x, 0.17,  'k^', 'MarkerFaceColor', 'k', 'MarkerSize', 5, 'HandleVisibility', 'off');
plot(ax, x, -0.17, 'kv', 'MarkerFaceColor', 'k', 'MarkerSize', 5, 'HandleVisibility', 'off');
text(ax, x - 0.75, 0.065, 'stable', 'Rotation', 90, 'HorizontalAlignment', 'center', 'FontSize', 13);
text(ax, x - 0.75, -0.085, 'unstable', 'Rotation', 90, 'HorizontalAlignment', 'center', 'FontSize', 13);
end
