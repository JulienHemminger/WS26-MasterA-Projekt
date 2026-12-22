function keyboard_muscle_controller(action, modelName)
% Keyboard controller for the eight-muscle arm model.

if nargin < 1 || isempty(action)
    action = 'start';
end
if nargin < 2 || isempty(modelName)
    modelName = bdroot;
end

switch lower(action)
    case 'start'
        if ~bdIsLoaded(modelName)
            load_system(modelName);
        end

        [keys, labels, blocks] = muscleBindings(modelName);
        keyboard_muscle_controller('stop', modelName);
        for i = 1:numel(blocks)
            if ~isempty(blocks{i})
                set_param(blocks{i}, 'Value', '0');
            end
        end

        controllerFigure = figure( ...
            'Name', 'Muscle Keyboard Controller', ...
            'NumberTitle', 'off', ...
            'MenuBar', 'none', ...
            'ToolBar', 'none', ...
            'Tag', 'MuscleKeyboardController', ...
            'Position', [100 100 380 260], ...
            'WindowKeyPressFcn', @keyPressed, ...
            'WindowKeyReleaseFcn', @keyReleased, ...
            'CloseRequestFcn', @closeController);
        setappdata(controllerFigure, 'KeyboardBlockPaths', blocks);
        setappdata(controllerFigure, 'KeyboardModelName', modelName);
        uicontrol(controllerFigure, ...
            'Style', 'text', ...
            'Units', 'normalized', ...
            'Position', [0.05 0.05 0.9 0.9], ...
            'HorizontalAlignment', 'left', ...
            'FontSize', 11, ...
            'String', sprintf([ ...
                'Hold a key to activate its muscle at 100%%.\n' ...
                'Release the key to set activation to 0.\n\n' ...
                '%s  %s\n%s  %s\n%s  %s\n%s  %s\n' ...
                '%s  %s\n%s  %s\n%s  %s\n%s  %s'], ...
                upper(keys{1}), labels{1}, upper(keys{2}), labels{2}, ...
                upper(keys{3}), labels{3}, upper(keys{4}), labels{4}, ...
                upper(keys{5}), labels{5}, upper(keys{6}), labels{6}, ...
                upper(keys{7}), labels{7}, upper(keys{8}), labels{8}));
        if isprop(controllerFigure, 'WindowFocusLostFcn')
            set(controllerFigure, 'WindowFocusLostFcn', @focusLost);
        end
        setappdata(controllerFigure, 'PressedKeys', false(size(keys)));
        figure(controllerFigure);
        drawnow;

    case 'stop'
        controllerFigures = findall(groot, 'Type', 'figure', ...
            'Tag', 'MuscleKeyboardController');
        for i = 1:numel(controllerFigures)
            figureModel = getappdata(controllerFigures(i), 'KeyboardModelName');
            if ~strcmp(figureModel, modelName)
                continue;
            end

            figureBlocks = getappdata(controllerFigures(i), 'KeyboardBlockPaths');
            if bdIsLoaded(figureModel)
                for j = 1:numel(figureBlocks)
                    if ~isempty(figureBlocks{j})
                        set_param(figureBlocks{j}, 'Value', '0');
                    end
                end
            end
            delete(controllerFigures(i));
        end

    otherwise
        error('keyboard_muscle_controller:InvalidAction', ...
            'Action must be ''start'' or ''stop''.');
end

    function keyPressed(~, event)
        setKeyState(event, true);
    end

    function keyReleased(~, event)
        setKeyState(event, false);
    end

    function focusLost(~, ~)
        releaseAll();
    end

    function closeController(src, ~)
        releaseAll();
        delete(src);
    end

    function setKeyState(event, isPressed)
        keyIndex = find(strcmpi(keys, event.Key), 1);
        if isempty(keyIndex)
            return;
        end

        pressedKeys = getappdata(controllerFigure, 'PressedKeys');
        if pressedKeys(keyIndex) == isPressed
            return;
        end

        pressedKeys(keyIndex) = isPressed;
        setappdata(controllerFigure, 'PressedKeys', pressedKeys);
        if isPressed
            if ~isempty(blocks{keyIndex})
                set_param(blocks{keyIndex}, 'Value', '1');
            end
        else
            if ~isempty(blocks{keyIndex})
                set_param(blocks{keyIndex}, 'Value', '0');
            end
        end
    end

    function releaseAll()
        if ~isgraphics(controllerFigure)
            return;
        end

        pressedKeys = getappdata(controllerFigure, 'PressedKeys');
        for keyIndex = 1:numel(blocks)
            if pressedKeys(keyIndex) && ~isempty(blocks{keyIndex})
                set_param(blocks{keyIndex}, 'Value', '0');
            end
        end
        setappdata(controllerFigure, 'PressedKeys', false(size(keys)));
    end
end

function [keys, labels, blocks] = muscleBindings(modelName)
keys = {'a', 's', 'd', 'f', 'g', 'h', 'j', 'k'};
labels = { ...
    'Shoulder - Flexor', 'Shoulder - Extensor', ...
    'Elbow - Flexor', 'Elbow - Extensor', ...
    'Wrist - Flexor', 'Wrist - Extensor', ...
    'Shoulder-Elbow - Biarticular Flexor', ...
    'Shoulder-Elbow - Biarticular Extensor'};

candidates = { ...
    {'Muscles Shoulder/Subsystem1/Keyboard Input'}, ...
    {'Muscles Shoulder/Subsystem2/Keyboard Input'}, ...
    {'Muscles Underarm/Subsystem1/Keyboard Input'}, ...
    {'Muscles Underarm/Subsystem2/Keyboard Input'}, ...
    {'Muscles Hand/Subsystem1/Keyboard Input'}, ...
    {'Muscles Hand/Subsystem2/Keyboard Input'}, ...
    {'Muscles Shoulder-Elbow/Subsystem1/Keyboard Input', ...
     'Muscles Shoulder/Subsystem3/Keyboard Input'}, ...
    {'Muscles Shoulder-Elbow/Subsystem2/Keyboard Input', ...
     'Muscles Shoulder/Subsystem4/Keyboard Input'}};

blocks = cell(1, numel(keys));
for muscleIndex = 1:numel(candidates)
    blocks{muscleIndex} = '';
    for candidateIndex = 1:numel(candidates{muscleIndex})
        blockPath = sprintf('%s/%s', modelName, candidates{muscleIndex}{candidateIndex});
        if getSimulinkBlockHandle(blockPath) ~= -1
            blocks{muscleIndex} = blockPath;
            break;
        end
    end
end
end
