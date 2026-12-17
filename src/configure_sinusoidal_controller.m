function configure_sinusoidal_controller(model_name, min_period, max_period)
% Configure an independent full-range sine wave for every u_open_* input.

validateattributes(min_period, {'numeric'}, {'scalar', 'real', 'finite', 'positive'});
validateattributes(max_period, {'numeric'}, {'scalar', 'real', 'finite', 'positive'});
if max_period < min_period
    error('max_period must be greater than or equal to min_period.');
end
if ~bdIsLoaded(model_name)
    error('The Simulink model "%s" must be loaded before controller setup.', model_name);
end
if ~bdIsLoaded('simulink')
    load_system('simulink');
end

channel_parents = {};
channel_variables = {};
channel_constants = {};
channel_sines = {};

constant_blocks = find_system(model_name, 'LookUnderMasks', 'all', ...
    'FollowLinks', 'on', 'BlockType', 'Constant');
for i = 1:numel(constant_blocks)
    block = constant_blocks{i};
    variable = strtrim(get_param(block, 'Value'));
    if isempty(regexp(variable, '^u_open_[A-Za-z0-9_]+$', 'once'))
        continue;
    end
    [channel_parents, channel_variables, channel_constants, channel_sines] = ...
        add_channel_block(channel_parents, channel_variables, channel_constants, ...
        channel_sines, get_param(block, 'Parent'), variable, block, true);
end

sine_blocks = find_system(model_name, 'LookUnderMasks', 'all', ...
    'FollowLinks', 'on', 'BlockType', 'Sine');
for i = 1:numel(sine_blocks)
    block = sine_blocks{i};
    variable = get_param(block, 'UserData');
    if ~ischar(variable) || isempty(regexp(variable, '^u_open_[A-Za-z0-9_]+$', 'once'))
        variable = get_param(block, 'Name');
    end
    if isempty(regexp(variable, '^u_open_[A-Za-z0-9_]+$', 'once'))
        continue;
    end
    [channel_parents, channel_variables, channel_constants, channel_sines] = ...
        add_channel_block(channel_parents, channel_variables, channel_constants, ...
        channel_sines, get_param(block, 'Parent'), variable, block, false);
end

if isempty(channel_parents)
    error('No Constant or Sine Wave blocks using a u_open_* muscle input were found in "%s".', ...
        model_name);
end

seed = mod(floor(now * 86400), 2^32 - 1);
stream = RandStream('mt19937ar', 'Seed', seed);
for i = 1:numel(channel_parents)
    period = min_period + (max_period - min_period) * rand(stream);
    phase = 2 * pi * rand(stream);
    frequency = 2 * pi / period;

    mode_variable = ['mode_' channel_variables{i}(length('u_open_') + 1:end)];
    assignin('base', mode_variable, 1);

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
                'Frequency', num2str(frequency, 17), 'Phase', num2str(phase, 17), ...
                'UserData', channel_variables{i}, 'UserDataPersistent', 'on');
        end
    end

    for j = 1:numel(channel_sines{i})
        set_param(channel_sines{i}{j}, 'Amplitude', '0.5', 'Bias', '0.5', ...
            'Frequency', num2str(frequency, 17), 'Phase', num2str(phase, 17), ...
            'UserData', channel_variables{i}, 'UserDataPersistent', 'on');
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
