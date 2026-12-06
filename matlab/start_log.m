function start_log(name)
% START_LOG  Save everything a script prints to <repo>/results/<name>_output.txt.
%   start_log('A3')   at the start of a script, and   diary off   at its end.
%   The previous run's file is replaced, so the file always holds one clean run.
diary off;                                  % in case an earlier run stopped with an error
root = fileparts(fileparts(mfilename('fullpath')));
out  = fullfile(root, 'results');
if ~exist(out, 'dir'), mkdir(out); end
f = fullfile(out, [name '_output.txt']);
if exist(f, 'file'), delete(f); end
diary(f);
end
