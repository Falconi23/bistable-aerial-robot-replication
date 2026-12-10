function out = fig7d_replica(p, d, datadir, outdir)
%% =========================================================
%  fig7d_replica.m  -  Replication of Fig. 7(d): 3-D trajectory of one
%                      forward->revolving transformation, with robot snapshots
%
%  DATA: no numeric data are published. The 3-D trajectory is RECONSTRUCTED from
%  the three projections drawn in the paper's figure (floor, back wall, side wall)
%  by tools/digitize_fig7d.py -> data/fig7d_trajectory.csv, data/fig7d_glyphs.csv
%  (method, calibration and checks are documented in that file).
%
%  WHAT IS FAITHFUL / WHAT IS NOT
%   - the three dotted projections: each drawn from its own curve extracted from the
%     figure (smoothed along arc length), shown only where the figure has ink, so dots,
%     solid stretches and occlusions follow the paper;
%   - snapshot positions and times: from the reconstructed trajectory (re-projection
%     error 1-9 px in forward flight, up to ~30 px during the tumble);
%   - snapshot DRAWINGS: the 2-D shapes of wings, body and tail are extracted from the
%     figure and placed on the plane through each snapshot position normal to the view,
%     so in this view they look as in the paper. They are NOT 3-D attitudes (the paper
%     uses motion-capture attitudes that cannot be recovered from one 2-D view); seen
%     from another angle they would be flat.
% =========================================================
T = readmatrix(fullfile(datadir, 'fig7d_trajectory.csv'));   % t x y z z_back z_side
G = readmatrix(fullfile(datadir, 'fig7d_glyphs.csv'));       % k t x y z err_px
t = T(:,1); X = T(:,2:4);
xmax = 4.605; ymin = -1.0;                                    % wall planes (calibration)

% each projection is drawn from its own extracted curve (smoothed, sampled every 2 px),
% showing only the samples where the published figure has ink: this reproduces the
% paper's motion-capture dots, solid stretches and occlusions
f  = fig_light([60 60 900 650]);
ax = axes(f); hold(ax, 'on');
walls = {'floor', 'back', 'side'};
for k = 1:3
    W = readmatrix(fullfile(datadir, ['fig7d_proj_' walls{k} '.csv']));   % t, c1, c2, ink
    switch walls{k}
        case 'floor', P3 = [W(:,2), W(:,3), zeros(size(W,1),1)];
        case 'back',  P3 = [W(:,2), ymin*ones(size(W,1),1), W(:,3)];
        case 'side',  P3 = [xmax*ones(size(W,1),1), W(:,2), W(:,3)];
    end
    % runs of inked samples (2 px apart): short run = one motion-capture dot,
    % long run = dense samples drawn as a solid stroke (as in the paper)
    ink = [0; W(:,4); 0]; st = find(diff(ink) == 1); en = find(diff(ink) == -1) - 1;
    for r = 1:numel(st)
        idx = st(r):en(r);
        if numel(idx) <= 4
            c = round(mean(idx));
            plot3(ax, P3(c,1), P3(c,2), P3(c,3), 'k.', 'MarkerSize', 6);
        else
            plot3(ax, P3(idx,1), P3(idx,2), P3(idx,3), 'k-', 'LineWidth', 1.6);
        end
    end
end
[tu, iu] = unique(t);

% marker at the start of the transformation (t = 0.12 s) with construction lines
m = interp1(tu, X(iu,:), 0.12);
gc = [0.75 0.75 0.75];
plot3(ax, [m(1) m(1)], [m(2) m(2)], [0 m(3)], '-', 'Color', gc, 'LineWidth', 1.2);
plot3(ax, [m(1) m(1)], [m(2) ymin], [m(3) m(3)], '-', 'Color', gc, 'LineWidth', 1.2);
plot3(ax, [m(1) m(1) m(1)], [m(2) m(2) ymin], [m(3) 0 m(3)], 'ko', 'MarkerFaceColor', 'k', 'MarkerSize', 7);

% robot snapshots: 2-D drawings transferred from the published figure (see header)
cR = [0.851 0.325 0.098]; cL = [0 0.447 0.741]; cT = [0.929 0.694 0.125];
Sh = readcell(fullfile(datadir, 'fig7d_glyph_shapes.csv')); Sh = Sh(2:end, :);
sid = cell2mat(Sh(:,1));
for k = unique(sid)'
    r = Sh(sid == k, :); V = cell2mat(r(:, 5:7));
    switch r{1,3}
        case 'right_wing', c = cR;
        case 'left_wing',  c = cL;
        case 'tail',       c = cT;
        otherwise,         c = [1 1 1];
    end
    if strcmp(r{1,4}, 'line')
        plot3(ax, V(:,1), V(:,2), V(:,3), 'k-', 'LineWidth', 1.6);
    else
        patch(ax, V(:,1), V(:,2), V(:,3), c, 'EdgeColor', 'k', 'LineWidth', 0.9);
    end
end

% labels and leader lines at the paper's positions (mapped to 3-D by the digitiser)
A = readcell(fullfile(datadir, 'fig7d_annotations.csv'));
A = A(2:end, :);
ids = cell2mat(A(:,1));
for k = unique(ids)'
    r = A(ids == k, :); P3 = cell2mat(r(:, 4:6));
    switch r{1,2}
        case 'text'
            text(ax, P3(1,1), P3(1,2), P3(1,3), strsplit(r{1,3}, '|'), 'FontSize', 12, ...
                 'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle');
        case 'line'
            plot3(ax, P3(:,1), P3(:,2), P3(:,3), 'k-', 'LineWidth', 1.2, 'Clipping', 'off');
        case 'arrow'
            plot3(ax, P3(:,1), P3(:,2), P3(:,3), 'k-', 'LineWidth', 1.2, 'Clipping', 'off');
            plot3(ax, P3([1 end],1), P3([1 end],2), P3([1 end],3), 'k.', 'MarkerSize', 14, 'Clipping', 'off');
    end
end

set(ax, 'XLim', [-0.515 xmax], 'YLim', [ymin 2], 'ZLim', [0 2.2], ...
    'XTick', 0:4, 'YTick', -1:2, 'ZTick', 0:0.5:2, 'FontSize', 11, ...
    'DataAspectRatio', [1 1 1], 'Box', 'off', 'XGrid', 'on', 'YGrid', 'on', 'ZGrid', 'on');
view(ax, -137.2, 19.6);                     % azimuth/elevation from the calibration
xlabel(ax, 'x (m)', 'FontSize', 13); ylabel(ax, 'y (m)', 'FontSize', 13); zlabel(ax, 'z (m)', 'FontSize', 13);
text(ax, 0, 1, '(d)', 'Units', 'normalized', 'FontName', 'Times', 'FontSize', 14);

% legend with patch swatches
hL = gobjects(4,1);
cols = {cR, cL, [1 1 1], cT}; names = {'right wing', 'left wing', 'body', 'tail'};
for k = 1:4
    hL(k) = patch(ax, NaN, NaN, NaN, cols{k}, 'EdgeColor', 'k');
end
legend(ax, hL, names, 'Location', 'southwest', 'Box', 'off', 'FontSize', 12);
exportgraphics(f, fullfile(outdir, 'fig7d_replica.png'), 'Resolution', 200);

%% --- Quantities from the reconstruction (for the report)
v = vecnorm(diff(X(iu,:)) ./ diff(tu), 2, 2);
out.speed_forward = mean(v(tu(2:end) < 0.6));                 % before the transformation
out.z_start = X(1,3);
out.z_peak  = max(X(t < 1.5, 3));
out.z_min_transition = min(X(t > 1.0 & t < 2.5, 3));
out.alt_loss_from_peak = out.z_peak - out.z_min_transition;
out.glyph_err_px = G(:,6)';
end
