function save_fig(fig, name)
% SAVE_FIG  Save a figure as <repo>/results/<name>.png (150 dpi).
%   save_fig(gcf, 'A1_sketch_q0')
%   The repo root is found from this file's location (matlab/..), so it works
%   no matter which folder MATLAB is currently in. An existing file is replaced.
root = fileparts(fileparts(mfilename('fullpath')));
out  = fullfile(root, 'results');
if ~exist(out, 'dir'), mkdir(out); end
exportgraphics(fig, fullfile(out, [name '.png']), 'Resolution', 150);
fprintf('  saved results/%s.png\n', name);
end
