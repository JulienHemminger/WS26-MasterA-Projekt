function keyboard_muscle_controller(action, modelName)
% Keyboard controller for the six muscle actuators in the arm model.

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
            set_param(blocks{i}, 'Value', '0');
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
                '%s  %s\n%s  %s\n%s  %s\n' ...
                '%s  %s\n%s  %s\n%s  %s'], ...
                upper(keys{1}), labels{1}, upper(keys{2}), labels{2}, ...
                upper(keys{3}), labels{3}, upper(keys{4}), labels{4}, ...
                upper(keys{5}), labels{5}, upper(keys{6}), labels{6}));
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
                    set_param(figureBlocks{j}, 'Value', '0');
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
            set_param(blocks{keyIndex}, 'Value', '1');
        else
            set_param(blocks{keyIndex}, 'Value', '0');
        end
    end

    function releaseAll()
        if ~isgraphics(controllerFigure)
            return;
        end

        pressedKeys = getappdata(controllerFigure, 'PressedKeys');
        for keyIndex = 1:numel(blocks)
            if pressedKeys(keyIndex)
                set_param(blocks{keyIndex}, 'Value', '0');
            end
        end
        setappdata(controllerFigure, 'PressedKeys', false(size(keys)));
    end
end

function [keys, labels, blocks] = muscleBindings(modelName)
keys = {'a', 's', 'd', 'f', 'g', 'h'};
labels = { ...
    'Hand - Flexor', 'Hand - Extensor', ...
    'Shoulder - Flexor', 'Shoulder - Extensor', ...
    'Underarm - Flexor', 'Underarm - Extensor'};
groups = {'Muscles Hand', 'Muscles Shoulder', 'Muscles Underarm'};
subsystems = {'Subsystem1', 'Subsystem2'};
blocks = cell(1, numel(keys));

index = 1;
for groupIndex = 1:numel(groups)
    for subsystemIndex = 1:numel(subsystems)
        blocks{index} = sprintf('%s/%s/%s/Keyboard Input', ...
            modelName, groups{groupIndex}, subsystems{subsystemIndex});
        if getSimulinkBlockHandle(blocks{index}) == -1
            error('keyboard_muscle_controller:MissingInput', ...
                'Keyboard input block not found: %s', blocks{index});
        end
        index = index + 1;
    end
end
end
