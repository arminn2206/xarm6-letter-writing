function M3_recorder(firstID)
% M3_RECORDER  Record real handwritten letters using a mouse or stylus.
% Run M3_recorder from matlab/. Optional: M3_recorder(101) starts at ID 101.
% Each press, drag and release makes one stroke. Release marks pen-up.
if nargin == 0
    firstID = 1;
end
validateattributes(firstID, {'numeric'}, {'scalar','integer','>=',1,'<=',999});
root = fileparts(fileparts(mfilename('fullpath')));
folder = fullfile(root, 'strokes');
if ~isfolder(folder)
    mkdir(folder);
end

% Rows give the start and end of each stroke, in upward-positive axes.
left = [.25 .83 .25 .17];
top = [.25 .83 .75 .83];
middle = [.25 .50 .75 .50];
paths.A = [.25 .17 .50 .83; .50 .83 .75 .17; .36 .46 .64 .46];
paths.E = [left; top; middle; .25 .17 .75 .17];
paths.F = [left; top; middle];
paths.H = [left; .75 .83 .75 .17; middle];
paths.K = [left; .75 .83 .25 .50; .25 .50 .75 .17];
paths.T = [top; .50 .83 .50 .17];
hints.A = {'Left leg up','Right leg down','Crossbar to the right'};
hints.E = {'Vertical down','Top bar to the right','Middle bar to the right','Bottom bar to the right'};
hints.F = hints.E(1:3);
hints.H = {'Left vertical down','Right vertical down','Crossbar to the right'};
hints.K = {'Vertical down','Upper right to middle left','Middle left to lower right'};
hints.T = {'Top bar to the right','Vertical down'};
letters = 'AEFHKT';
letter = 'A';
strokes = {};
drawing = false;
points = [];
timerStart = [];
ink = [];
guide = [];
saved = 0;

fig = figure('Name','M3  |  Handwriting recorder','NumberTitle','off', ...
    'MenuBar','none','ToolBar','none','Color',[.95 .97 .98], ...
    'Units','normalized','Position',[.10 .09 .80 .82], ...
    'WindowButtonDownFcn',@startStroke,'WindowButtonMotionFcn',@movePen, ...
    'WindowButtonUpFcn',@endStroke,'CloseRequestFcn',@closeRecorder);
ax = axes('Parent',fig,'Units','normalized','Position',[.04 .12 .63 .82], ...
    'XLim',[0 1],'YLim',[0 1],'YDir','normal','DataAspectRatio',[1 1 1], ...
    'XTick',[],'YTick',[],'Box','on','Color','white');
hold(ax,'on');
disableDefaultInteractivity(ax);
ax.Toolbar.Visible = 'off';
control('text',[.70 .87 .27 .06],'Choose a letter',[]);
picker = control('popupmenu',[.70 .80 .27 .065],cellstr(letters.'),@chooseLetter);
instructions = control('text',[.70 .65 .27 .13],'',[]);
control('text',[.70 .52 .27 .12],'Press at the green dot. Draw to the orange square and lift.',[]);
undoButton = control('pushbutton',[.70 .43 .13 .075],'Undo',@undoStroke);
control('pushbutton',[.84 .43 .13 .075],'Clear',@clearLetter);
saveButton = control('pushbutton',[.70 .32 .27 .085],'Save letter',@saveLetter);
status = control('text',[.69 .065 .29 .23],'',[]);
refresh('Draw one stroke at a time.');

    function obj = control(style,pos,label,callback)
        obj = uicontrol(fig,'Style',style,'Units','normalized','Position',pos, ...
            'String',label,'FontSize',12,'Callback',callback);
        if strcmp(style,'text')
            obj.BackgroundColor = fig.Color;
        end
    end

    function refresh(message)
        cla(ax);
        plan = paths.(letter);
        n = numel(strokes);
        for j = 1:size(plan,1)
            if j <= n
                s = strokes{j};
                plot(ax,s(:,2),s(:,3),'-','Color',[.05 .23 .40],'LineWidth',3);
            else
                plot(ax,plan(j,[1 3]),plan(j,[2 4]),'--','Color',[.80 .84 .87],'LineWidth',1.5);
            end
        end
        picker.Enable = 'off';
        undoButton.Enable = 'on';
        saveButton.Enable = 'off';
        if n == 0
            picker.Enable = 'on';
            undoButton.Enable = 'off';
        end
        if n < size(plan,1)
            guide = plan(n+1,:);
            plot(ax,guide([1 3]),guide([2 4]),':','LineWidth',2,'Color',[.12 .53 .49]);
            plot(ax,guide(1),guide(2),'o','MarkerSize',12,'MarkerFaceColor',[.1 .65 .36],'MarkerEdgeColor','none');
            plot(ax,guide(3),guide(4),'s','MarkerSize',10,'MarkerFaceColor',[.98 .48 .12],'MarkerEdgeColor','none');
            instructions.String = sprintf('%s  |  Stroke %d of %d\n%s',letter,n+1,size(plan,1),hints.(letter){n+1});
        else
            guide = [];
            instructions.String = 'Check your letter, then save or undo.';
            saveButton.Enable = 'on';
        end
        status.String = sprintf('%s\n\nSaved this session: %d',message,saved);
    end

    function chooseLetter(~,~)
        letter = letters(picker.Value);
        refresh('Ready.');
    end

    function xy = position()
        % CurrentPoint already uses the upward-positive axes, including on tablets.
        xy = ax.CurrentPoint(1,1:2);
    end

    function startStroke(~,~)
        if drawing || isempty(guide) || ~strcmp(fig.SelectionType,'normal')
            return
        end
        xy = position();
        if any(xy < 0 | xy > 1)
            return
        end
        if norm(xy-guide(1:2)) > .15
            status.String = 'Start closer to the green dot.';
            return
        end
        if isempty(strokes)
            timerStart = tic;
        end
        points = [toc(timerStart) xy];
        drawing = true;
        ink = animatedline(ax,'Color',[.05 .23 .40],'LineWidth',3);
        addpoints(ink,xy(1),xy(2));
    end

    function movePen(~,~)
        if ~drawing
            return
        end
        xy = position();
        if any(xy < 0 | xy > 1)
            drawing = false;
            refresh('Stroke went outside the canvas. Try it again.');
            return
        end
        elapsed = toc(timerStart);
        if elapsed > points(end,1) && any(xy ~= points(end,2:3))
            points(end+1,:) = [elapsed xy];
            addpoints(ink,xy(1),xy(2));
        end
    end

    function endStroke(~,~)
        if ~drawing
            return
        end
        drawing = false;
        released = toc(timerStart);
        target = guide(3:4) - guide(1:2);
        actual = points(end,2:3) - points(1,2:3);
        if size(points,1) < 3 || released <= points(end,1)
            refresh('Too few points. Drag more slowly and lift.');
            return
        end
        if norm(points(end,2:3)-guide(3:4)) > .15 || ...
                dot(actual,target) < .40*dot(target,target) || ...
                dot(actual,target) < .70*norm(actual)*norm(target)
            refresh('Follow the highlighted stroke to the orange square. Try again.');
            return
        end
        id = numel(strokes)+1;
        down = ones(size(points,1),1);
        % A release event holds the last contact position. The gap to the
        % next press records time in the air without inventing hover points.
        strokes{id} = [points down id*down; released points(end,2:3) 0 0];
        refresh('Stroke accepted.');
    end

    function undoStroke(~,~)
        drawing = false;
        if ~isempty(strokes)
            strokes(end) = [];
        end
        refresh('Repeat the highlighted stroke.');
    end

    function clearLetter(~,~)
        drawing = false;
        strokes = {};
        refresh('Ready for a new letter.');
    end

    function saveLetter(~,~)
        if drawing || numel(strokes) ~= size(paths.(letter),1)
            return
        end
        rows = vertcat(strokes{:});
        rows(:,1) = rows(:,1) - rows(1,1);
        xy = rows(:,2:3) - min(rows(:,2:3),[],1);
        height = max(xy(:,2));
        if height <= 0 || any(diff(rows(:,1)) <= 0) || any(~isfinite(rows(:)))
            status.String = 'Invalid height or timing. Clear and record again.';
            return
        end
        rows(:,2:3) = xy / height;
        data = array2table(rows,'VariableNames',{'t','x','y','pen','stroke'});
        % Reserve a fresh filename exclusively, including after a restart.
        % A_001 is the original artificial demo, even if later moved.
        try
            for k = max(firstID,1+(letter=='A')):999
                name = sprintf('%s_%03d.csv',letter,k);
                file = fullfile(folder,name);
                candidate = java.io.File(file);
                if candidate.createNewFile()
                    try
                        writetable(data,file);
                    catch err
                        candidate.delete();
                        rethrow(err);
                    end
                    saved = saved+1;
                    strokes = {};
                    refresh(['Saved strokes/' name]);
                    return
                end
            end
            status.String = 'All IDs in this range are taken.';
        catch err
            status.String = ['Save failed. Drawing retained. ' err.message];
        end
    end

    function closeRecorder(~,~)
        if drawing || ~isempty(strokes)
            answer = questdlg('Discard the unsaved letter?', ...
                'Close recorder','Discard','Keep drawing','Keep drawing');
            if ~strcmp(answer,'Discard')
                return
            end
        end
        delete(fig);
    end
end
