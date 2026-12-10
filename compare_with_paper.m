function compare_with_paper(outdir, only)
% only (optional): figure tag to regenerate, e.g. 'Fig. 7(d)'
%% =========================================================
%  compare_with_paper.m  -  Side-by-side check: paper figure vs our replica
%
%  Needs the original figures cropped from the PDF in figures/paper_originals/
%  (paper_fig3.png, paper_fig6a.png at 300 dpi; paper_fig7d.png, paper_fig7e.png at 600 dpi). They are for a local
%  visual check only and must not be redistributed (IEEE copyright).
% =========================================================
pairs = {'paper_fig3.png',  'fig3_replica.png',  'comparison_fig3.png',  'Fig. 3';
         'paper_fig6a.png', 'fig6a_replica.png', 'comparison_fig6a.png', 'Fig. 6(a)';
         'paper_fig7d.png', 'fig7d_replica.png', 'comparison_fig7d.png', 'Fig. 7(d)';
         'paper_fig7e.png', 'fig7e_replica.png', 'comparison_fig7e.png', 'Fig. 7(e)'};
src = fullfile(outdir, 'paper_originals');
for k = 1:size(pairs, 1)
    if nargin > 1 && ~strcmp(pairs{k,4}, only), continue; end
    fp = fullfile(src, pairs{k,1});
    if ~isfile(fp)
        warning('compare_with_paper: %s not found, skipping %s', fp, pairs{k,4});
        continue
    end
    A = imread(fp);
    wide = size(A, 2) / size(A, 1) > 2;            % wide figures: stack vertically
    if wide
        f = fig_light([50 50 1100 900]);
        tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
    else
        f = fig_light([50 50 1500 560]);
        tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
    end
    nexttile(tl); imshow(A);
    title([pairs{k,4} ' - original (paper)'], 'FontSize', 14);
    nexttile(tl); imshow(imread(fullfile(outdir, pairs{k,2})));
    title([pairs{k,4} ' - replica (this package)'], 'FontSize', 14);
    exportgraphics(f, fullfile(outdir, pairs{k,3}), 'Resolution', 150);
end
end
