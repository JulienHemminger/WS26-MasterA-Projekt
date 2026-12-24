function configure_sinusoidal_controller(model_name, min_period, max_period, active_muscles)
% Configure full-range sine waves that complete a cycle during the simulation.

restrict_active_muscles = nargin >= 4;
if ~restrict_active_muscles
    active_muscles = {};
elseif ~iscellstr(active_muscles)
    error('active_muscles must be a cell array of muscle-name strings.');
end

validateattributes(min_period, {'numeric'}, {'scalar', 'real', 'finite', 'positive'});
validateattributes(max_period, {'numeric'}, {'scalar', 'real', 'finite', 'positive'});
if max_period < min_period
    error('max_period must be greater than or equal to min_period.');
end
if ~bdIsLoaded(model_name)
    error('The Simulink model "%s" must be loaded before controller setup.', model_name);
end
start_time = str2double(get_param(model_name, 'StartTime'));
stop_time = str2double(get_param(model_name, 'StopTime'));
simulation_duration = stop_time - start_time;
if isnan(start_time) || isinf(start_time) || isnan(stop_time) || ...
        isinf(stop_time) || simulation_duration <= 0
    error('The model must have a finite, positive simulation interval for sinusoidal control.');
end
max_period = min(max_period, simulation_duration);
min_period = min(min_period, max_period);
if ~bdIsLoaded('simulink')
    load_system('simulink');
end

channel_parents = {};
channel_variables = {};
channel_constants = {};
channel_sines = {};

constant_blocks = find_system(model_name, 'LookUnderMasks', 'all', ...
    'FollowLinks', 'on', 'BlockType', 'Constant');
mode_blocks = {};
for i = 1:numel(constant_blocks)
    block = constant_blocks{i};
    variable = strtrim(get_param(block, 'Value'));
    if ~isempty(regexp(variable, '^mode_[A-Za-z0-9_]+$', 'once'))
        mode_blocks{end + 1} = block;
        assignin('base', variable, 1);
    end
end

for i = 1:numel(constant_blocks)
    block = constant_blocks{i};
    variable = strtrim(get_param(block, 'Value'));
    if isempty(regexp(variable, '^u_open_[A-Za-z0-9_]+$', 'once'))
        continue;
    end
    variable = canonicalize_input(block, variable, mode_blocks);
    [channel_parents, channel_variables, channel_constants, channel_sines] = ...
        add_channel_block(channel_parents, channel_variables, channel_constants, ...
        channel_sines, get_param(block, 'Parent'), variable, block, true);
end

sine_blocks = find_system(model_name, 'LookUnderMasks', 'all', ...
    'FollowLinks', 'on', 'BlockType', 'Sin');
for i = 1:numel(sine_blocks)
    block = sine_blocks{i};
    variable = get_param(block, 'Name');
    if isempty(regexp(variable, '^u_open_[A-Za-z0-9_]+$', 'once'))
        continue;
    end
    variable = canonicalize_input(block, variable, mode_blocks);
    [channel_parents, channel_variables, channel_constants, channel_sines] = ...
        add_channel_block(channel_parents, channel_variables, channel_constants, ...
        channel_sines, get_param(block, 'Parent'), variable, block, false);
end

if isempty(channel_parents)
    error('No Constant or Sine Wave blocks using a u_open_* muscle input were found in "%s".', ...
        model_name);
end

seed = mod(floor(now * 86400 * 1000), 2^32 - 1);
stream = RandStream('mt19937ar', 'Seed', seed);
for i = 1:numel(channel_parents)
    mode_variable = ['mode_' channel_variables{i}(length('u_open_') + 1:end)];
    assignin('base', mode_variable, 1);

    muscle_name = channel_variables{i}(length('u_open_') + 1:end);
    if restrict_active_muscles && ~any(strcmp(active_muscles, muscle_name))
        for j = 1:numel(channel_constants{i})
            set_param(channel_constants{i}{j}, 'Value', '0');
        end
        for j = 1:numel(channel_sines{i})
            set_param(channel_sines{i}{j}, 'Amplitude', '0', 'Bias', '0');
        end
        continue;
    end

    % A period no longer than the run reaches both extrema at any phase.
    period = min_period + (max_period - min_period) * rand(stream);
    phase = 2 * pi * rand(stream);
    frequency = 2 * pi / period;

    for j = 1:numel(channel_constants{i})
        old_block = channel_constants{i}{j};
        block_name = get_param(old_block, 'Name');
        new_blocks = replace_block(channel_parents{i}, 'Name', block_name, ...
            'simulink/Sources/Sine Wave', 'noprompt');
        if ischar(new_blocks)
            new_blocks = {new_blocks};
        end
        if isempty(new_blocks)
            error('Could not replace muscle input block "%s" with a Sine Wave block.', old_block);
        end
        for k = 1:numel(new_blocks)
            set_param(new_blocks{k}, 'Amplitude', '0.5', 'Bias', '0.5', ...
                'Frequency', num2str(frequency, 17), 'Phase', num2str(phase, 17));
        end
    end

    for j = 1:numel(channel_sines{i})
        set_param(channel_sines{i}{j}, 'Amplitude', '0.5', 'Bias', '0.5', ...
            'Frequency', num2str(frequency, 17), 'Phase', num2str(phase, 17));
    end

    fprintf('%s (%s): period %.3f s, phase %.3f rad\n', ...
        channel_parents{i}, channel_variables{i}, period, phase);
end
end

function [parents, variables, constants, sines] = ...
        add_channel_block(parents, variables, constants, sines, parent, variable, block, is_constant)
index = find(strcmp(parents, parent) & strcmp(variables, variable), 1);
if isempty(index)
    index = numel(parents) + 1;
    parents{index} = parent;
    variables{index} = variable;
    constants{index} = {};
    sines{index} = {};
end

if is_constant
    constants{index}{end + 1} = block;
else
    sines{index}{end + 1} = block;
end
end

function variable = canonicalize_input(block, variable, mode_blocks)
parent = get_param(block, 'Parent');
mode_variables = {};
for i = 1:numel(mode_blocks)
    mode_block = mode_blocks{i};
    if strcmp(get_param(mode_block, 'Parent'), parent)
        mode_variables{end + 1} = strtrim(get_param(mode_block, 'Value'));
    end
end

mode_variable = ['mode_' variable(length('u_open_') + 1:end)];
if any(strcmp(mode_variables, mode_variable))
    return;
end

base_variable = regexprep(variable, '\d+$', '');
base_mode = ['mode_' base_variable(length('u_open_') + 1:end)];
if any(strcmp(mode_variables, base_mode))
    variable = base_variable;
else
    error('No matching mode Constant block was found for muscle input "%s" in "%s".', ...
        variable, parent);
end
end
