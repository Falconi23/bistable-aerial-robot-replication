function f = fig_light(pos)
% Figure with a WHITE background even when macOS/MATLAB use dark mode.
% (Since R2025a figures inherit the desktop theme: 'Color','w' is not enough,
%  axes stay dark and the black model line becomes invisible.)
f = figure('Theme', 'light', 'Color', 'w', 'Position', pos);
end
