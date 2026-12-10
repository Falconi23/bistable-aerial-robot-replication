function out = fig3_power_loading(p, outdir)
%% =========================================================
%  fig3_power_loading.m  -  Replication of Fig. 3 + mass-consistency critique
%
%  Outputs
%   fig3_replica.png    same layout/style as the paper
%   fig3_critique.png   adds "This work" recomputed with the Table I mass
%
%  Data: DIGITISED from the published Fig. 3 by pixel-centroid detection of the
%  coloured markers; log-x axis calibrated on the 10/100/1000/10^4 g ticks,
%  y axis on the 2...22 g/W ticks (accuracy ~ +/-1% in mass, +/-0.05 g/W).
%  Table S1 of the Supplementary Material (exact values) is not available.
%
%  Check: the "This work" stars are drawn at 47.4 g (digitised: 47.4 g, 10.23 and
%  7.09 g/W). The claimed power loadings follow from 47.4 g (Sec. V-F), not from
%  the 38.8 g of Table I / "39 g" of the abstract:
%     47.4 / 4.63 = 10.24 g/W      47.4 / 6.67 = 7.11 g/W
%     38.8 / 4.63 =  8.38 g/W      38.8 / 6.67 = 5.82 g/W
% =========================================================
out.PL_fwd_claim = p.m_PL*1e3 / p.P_fwd;
out.PL_hov_claim = p.m_PL*1e3 / p.P_hover;
out.PL_fwd_388   = p.m*1e3    / p.P_fwd;
out.PL_hov_388   = p.m*1e3    / p.P_hover;

% --- Digitised data [mass g, PL g/W]
sub100 = [12.5 2.47; 15.8 4.59; 19.0 5.81; 20.0 5.33; 27.5 5.72; 28.2 5.00; 32.1 4.24];
rev    = [35.2 7.99; 42.8 7.36];                               % revolving-wing MAVs [26]
multi_m  = [300.4 600.6 1350.8 1601.4 2302.0 4303.0];          % multimodal MAVs
multi_hv = [6.00  6.19  2.74   4.90   6.64   10.24];
multi_fw = [12.09 5.31  3.18   21.22  7.79   14.41];
tw_m = p.m_PL * 1e3;                                           % "This work" as plotted (47.4 g)
hybrid = logical([0 1 0 1 1 1]);                               % pairs connected by a dashed line

c_star = [0.851 0.325 0.098]; c_blue = [0 0.447 0.741];
c_grn  = [0.247 0.686 0.318]; c_org  = [0.929 0.690 0.129];

for version = ["replica", "critique"]
    f  = fig_light([100 80 640 500]);
    ax = axes(f); hold(ax, 'on');
    set(ax, 'XScale', 'log', 'XLim', [10 1e4], 'YLim', [2 22], 'YTick', 2:2:22, ...
        'TickDir', 'out', 'Box', 'off', 'FontSize', 12, 'Layer', 'top');
    % soft background halos (radial alpha gradient, ellipses in log-x space)
    glow(ax, log10(25), 7.0, 0.60, 6.0, [1.00 0.86 0.35], 0.55);
    glow(ax, log10(1700), 11.5, 1.05, 12.5, [0.66 0.66 0.92], 0.40);
    % dashed connectors hover <-> forward: in the paper only for vehicles flying
    % in BOTH modes (the 300 g and 1351 g pairs are not connected)
    for k = find(hybrid)
        plot(ax, multi_m(k)*[1 1], [multi_hv(k) multi_fw(k)], 'k--', 'LineWidth', 0.6, 'HandleVisibility', 'off');
    end
    plot(ax, tw_m*[1 1], [out.PL_hov_claim out.PL_fwd_claim], 'k--', 'LineWidth', 0.6, 'HandleVisibility', 'off');
    h1 = plot(ax, tw_m*[1 1], [out.PL_fwd_claim out.PL_hov_claim], 'p', 'MarkerSize', 17, ...
              'MarkerFaceColor', c_star, 'MarkerEdgeColor', 'none', 'LineStyle', 'none');
    h2 = plot(ax, multi_m, multi_fw, '^', 'MarkerSize', 8, 'MarkerFaceColor', c_blue, 'MarkerEdgeColor', 'none', 'LineStyle', 'none');
    h3 = plot(ax, multi_m, multi_hv, 'o', 'MarkerSize', 8, 'MarkerFaceColor', c_blue, 'MarkerEdgeColor', 'none', 'LineStyle', 'none');
    h4 = plot(ax, sub100(:,1), sub100(:,2), 'o', 'MarkerSize', 8, 'MarkerFaceColor', c_grn, 'MarkerEdgeColor', 'none', 'LineStyle', 'none');
    h5 = plot(ax, rev(:,1), rev(:,2), 'o', 'MarkerSize', 8, 'MarkerFaceColor', c_org, 'MarkerEdgeColor', [.25 .25 .25], 'LineStyle', 'none');
    uistack(h1, 'top');
    text(ax, 85, 10.85, {'forward', 'flight'}, 'HorizontalAlignment', 'center', 'FontSize', 13);
    text(ax, 89, 7.55, {'revolving', 'flight'}, 'HorizontalAlignment', 'center', 'FontSize', 13);
    text(ax, 790, 9.55, {'revolving', 'flight'}, 'HorizontalAlignment', 'center', 'FontSize', 13);
    plot(ax, [740 655], [8.0 6.9], 'k-', 'LineWidth', 0.8, 'HandleVisibility', 'off');
    plot(ax, 655, 6.9, 'k', 'Marker', 'v', 'MarkerFaceColor', 'k', 'MarkerSize', 4, 'HandleVisibility', 'off');
    xlabel(ax, 'mass (g)', 'FontSize', 14); ylabel(ax, 'power loading (g/W)', 'FontSize', 14);
    H = [h1 h2 h3 h4 h5];
    L = {'This work', 'Multimodal MAVs (forward)', 'Multimodal MAVs (hovering)', ...
         'Sub-100-g MAVs (hovering)', 'Revolving-wing MAVs'};
    if version == "critique"
        h6 = plot(ax, p.m*1e3*[1 1], [out.PL_fwd_388 out.PL_hov_388], 'p', 'MarkerSize', 17, ...
                  'MarkerEdgeColor', c_star, 'MarkerFaceColor', 'w', 'LineWidth', 1.3, 'LineStyle', 'none');
        H = [H h6];
        L{1} = 'This work, as plotted (47.4 g)';
        L{end+1} = 'This work, Table I mass (38.8 g)';
    end
    legend(ax, H, L, 'Location', 'northwest', 'Box', 'off', 'FontSize', 12);
    exportgraphics(f, fullfile(outdir, "fig3_" + version + ".png"), 'Resolution', 200);
end
end

function glow(ax, lx0, y0, rx, ry, col, a0)
% Elliptical halo with alpha fading from a0 (centre) to 0 (rim); x in log10 units.
n  = 120; t = linspace(0, 2*pi, n+1); t(end) = [];
V  = [10.^lx0, y0; 10.^(lx0 + rx*cos(t')), y0 + ry*sin(t')];
F  = [ones(n,1), (2:n+1)', [3:n+1, 2]'];
A  = [a0; zeros(n,1)];
patch(ax, 'Vertices', V, 'Faces', F, 'FaceColor', col, 'EdgeColor', 'none', ...
      'FaceVertexAlphaData', A, 'FaceAlpha', 'interp', 'AlphaDataMapping', 'none', ...
      'HandleVisibility', 'off');
end
