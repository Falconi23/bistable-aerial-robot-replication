function out = fig7e_replica(datadir, outdir)
%% =========================================================
%  fig7e_replica.m  -  Replication of Fig. 7(e): position and yaw rate of the
%                      robot in three forward->revolving transformation trials
%
%  The raw data are not published. The curves are DIGITISED from the vector
%  figure (600 dpi) by tools/digitize_fig7e.py -> data/fig7e_*.csv
%  (see that file for method and accuracy). The three trials share one colour
%  in the paper, so after a crossing the trial label of a segment is not
%  recoverable: "curve1..3" are three curves, not necessarily trials 1..3.
%
%  Quantities checked against the text (Sec. V-D), from the digitised curves:
%   - steady yaw rate ("approximately 16 rad/s")
%   - altitude loss during the transformation ("approximately 1.2 m")
%   - time to reach the revolving regime
% =========================================================
rd = @(n) readmatrix(fullfile(datadir, ['fig7e_' n '.csv']));   % columns: curve, t_s, value
X = rd('x'); Y = rd('y'); Z = rd('z'); W = rd('yaw_rate');
crv = @(M, k) M(M(:,1) == k, 2:3);                                  % [t value] of curve k

cb = [0 0.447 0.741]; cy = [0.929 0.694 0.125]; cr = [0.851 0.325 0.098];

f = fig_light([100 100 1000 400]);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'loose', 'Padding', 'compact');

ax1 = nexttile(tl); hold(ax1, 'on'); box(ax1, 'on');
for k = 1:3
    a = crv(X, k); plot(ax1, a(:,1), a(:,2), '-', 'Color', cb, 'LineWidth', 1.0);
    a = crv(Y, k); plot(ax1, a(:,1), a(:,2), '-', 'Color', cy, 'LineWidth', 1.0);
    a = crv(Z, k); plot(ax1, a(:,1), a(:,2), '-', 'Color', cr, 'LineWidth', 1.0);
end
text(ax1, 6.7, 2.62, 'x', 'Color', cb, 'FontSize', 15);
text(ax1, 7.7, 2.62, 'y', 'Color', cy, 'FontSize', 15);
text(ax1, 8.7, 2.62, 'z', 'Color', cr, 'FontSize', 15);
set(ax1, 'XLim', [0 10], 'YLim', [-1 3], 'XTick', 0:5:10, 'YTick', -1:3, 'FontSize', 13);
xlabel(ax1, 'time (s)', 'FontSize', 15); ylabel(ax1, 'position (m)', 'FontSize', 15);
text(ax1, -0.27, 1.0, '(e)', 'Units', 'normalized', 'FontName', 'Times', 'FontSize', 15);

ax2 = nexttile(tl); hold(ax2, 'on'); box(ax2, 'on');
for k = 1:3
    a = crv(W, k); plot(ax2, a(:,1), a(:,2), '-', 'Color', cb, 'LineWidth', 0.8);
end
set(ax2, 'XLim', [0 10], 'YLim', [-5 20], 'XTick', 0:5:10, 'YTick', -5:5:20, 'FontSize', 13);
xlabel(ax2, 'time (s)', 'FontSize', 15); ylabel(ax2, 'yaw rate (rad/s)', 'FontSize', 15);
exportgraphics(f, fullfile(outdir, 'fig7e_replica.png'), 'Resolution', 200);

%% --- Checks against the text
ss = W(:,2) > 2;                                   % revolving regime
out.yaw_ss_mean = mean(W(ss, 3));
out.yaw_ss_std  = std(W(ss, 3));
for k = 1:3
    w = crv(W, k);  z = crv(Z, k);
    out.t_reach_15(k) = w(find(w(:,2) > 15, 1), 1);         % first crossing of 15 rad/s
    out.z_start(k) = z(1, 2);
    zpk  = max(z(z(:,1) < 1.5, 2));                        % pitch-up/climb peak before the drop
    zmin = min(z(z(:,1) < 3, 2));                          % lowest point during the transition
    out.z_climb(k) = zpk - z(1, 2);
    out.z_drop_from_peak(k)  = zpk - zmin;
    out.z_drop_from_start(k) = z(1, 2) - zmin;
end
end
