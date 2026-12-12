% M2: convert UCI single-stroke letters into the project's CSV format.
% Run from matlab/ after extracting the UCI archive into data/.
root = fileparts(fileparts(mfilename('fullpath')));
source = fullfile(root, 'data', 'mixoutALL_shifted.mat');
if ~isfile(source)
    error('Extract character+trajectories.zip into the project data folder first.');
end
raw = load(source, 'mixout', 'consts');
info = raw.consts;
out = fullfile(root, 'strokes');
if ~isfolder(out)
    mkdir(out);
end

letters = 'oac';
points = 100;
sampleIDs = strings(0, 1);
sourceIDs = zeros(0, 1);
for letter = letters
    classID = find(strcmp(info.key, letter));
    assert(isscalar(classID), 'Unknown UCI letter: %s', letter);
    ids = find(info.charlabels == classID);
    for k = 1:numel(ids)
        % Restore the different horizontal and vertical velocity scales.
        recording = raw.mixout{ids(k)};
        velocity = recording(1:2, :) .* info.datanorm(1:2);
        speed = hypot(velocity(1,:), velocity(2,:));
        active = find(speed > 0.01 * max(speed));
        assert(numel(active) >= 2, 'Insufficient motion in sample %d', ids(k));

        % Trim idle ends only. Keep pauses inside the stroke.
        velocity = velocity(:, active(1):active(end));
        originalTime = (0:size(velocity,2)-1)' * info.dt;
        xy = cumtrapz(originalTime, velocity.', 1);

        % Keep the measured duration and use a common number of points.
        t = linspace(0, originalTime(end), points)';
        xy = interp1(originalTime, xy, t, 'linear');
        xy = xy - min(xy, [], 1);
        height = max(xy(:,2));
        assert(height > 0 && all(isfinite(xy(:))), 'Invalid sample %d', ids(k));
        xy = xy / height;  % Same divisor for both axes preserves shape.

        % Each UCI recording contains one pen-down stroke.
        pen = ones(points, 1);
        stroke = ones(points, 1);
        data = table(t, xy(:,1), xy(:,2), pen, stroke, ...
            'VariableNames', {'t','x','y','pen','stroke'});
        name = sprintf('uci_%c_%03d', letter, k);
        writetable(data, fullfile(out, [name '.csv']));
        sampleIDs(end+1,1) = string(name);
        sourceIDs(end+1,1) = ids(k);
    end
    fprintf('%c: %d recordings exported\n', letter, numel(ids));
end

% Keep the index outside strokes/ so every stroke CSV has the same header.
index = table(sampleIDs, sourceIDs, 'VariableNames', {'sample_id','mixout_index'});
writetable(index, fullfile(root, 'data', 'uci_index.csv'));
fprintf('Total: %d recordings exported. Run M2_plot_strokes next.\n', numel(sourceIDs));
