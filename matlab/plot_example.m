% Read one complete demonstration. Time is in seconds.
folder = fileparts(mfilename('fullpath'));
data = readtable(fullfile(folder, '..', 'strokes', 'A_001.csv'));

% Plot each pen-down stroke separately so pen lifts leave no marks.
figure;
hold on;
for id = unique(data.stroke(data.pen == 1))'
    rows = data.pen == 1 & data.stroke == id;
    plot(data.x(rows), data.y(rows), 'b.-', 'LineWidth', 2);
end
axis equal;
grid on;
xlabel('x (normalized)');
ylabel('y (normalized)');
title('Example A: three pen-down strokes');
