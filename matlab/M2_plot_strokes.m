% M2: inspect the first three real recordings of each selected letter.
root = fileparts(fileparts(mfilename('fullpath')));
letters = 'oac';
fig = figure('Color','w','Position',[100 100 850 760]);
tiledlayout(3,3,'TileSpacing','compact');
for letter = letters
    for k = 1:3
        name = sprintf('uci_%c_%03d', letter, k);
        data = readtable(fullfile(root, 'strokes', [name '.csv']));
        assert(all(diff(data.t) > 0) && all(data.pen == 1 & data.stroke == 1));
        assert(abs(max(data.y) - min(data.y) - 1) < 1e-8);
        nexttile;
        plot(data.x, data.y, 'Color',[0.04 0.32 0.49], 'LineWidth',2);
        hold on;
        plot(data.x(1),data.y(1),'o','MarkerFaceColor',[0.95 0.45 0.15], ...
            'MarkerEdgeColor','none');
        axis equal;
        grid on;
        title(name,'Interpreter','none');
        xlabel('x (normalized)');
        ylabel('y (normalized)');
    end
end
sgtitle('UCI handwriting samples (orange dot = start)');
out = fullfile(root, 'results');
if ~isfolder(out)
    mkdir(out);
end
exportgraphics(fig, fullfile(out,'M2_strokes.png'),'Resolution',150);
