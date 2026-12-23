function configure_wrist_x_controller(model_name, target_min, target_max, ...
        position_gain, velocity_gain, integral_gain, excitation_limit)
% Reuse shoulder X feedback to control the wrist center with both joints.

validateattributes(target_min, {'numeric'}, {'scalar', 'real', 'finite'});
validateattributes(target_max, {'numeric'}, {'scalar', 'real', 'finite'});
if target_max <= target_min || target_min < -0.58 || target_max > 0.58
    error('The wrist X target range must be increasing and within [-0.58, 0.58] m.');
end
if ~bdIsLoaded(model_name)
    error('The Simulink model "%s" must be loaded before controller setup.', model_name);
end

% The existing X controller builds the shoulder feedback and muscle overrides.
configure_elbow_x_controller(model_name, -0.31, 0.31, position_gain, ...
    velocity_gain, integral_gain, excitation_limit);
remove_obsolete_elbow_y_feedback(model_name);

assignin('base', 'wrist_x_target', ...
    target_min + (target_max - target_min) * rand);
assignin('base', 'mode_EE', 1);
assignin('base', 'mode_EF', 1);
configure_wrist_position_sensor(model_name);
configure_shoulder_wrist_feedback(model_name);
configure_elbow_muscle_overrides(model_name, excitation_limit);
configure_wrist_target_debug_line(model_name);
configure_target_init_callback(model_name, target_min, target_max);
end

function remove_obsolete_elbow_y_feedback(model_name)
shoulder = [model_name '/Muscles Shoulder'];
obsolete_blocks = {'ElbowYTarget', 'ElbowYError', 'ElbowYVelocity', ...
    'ElbowXYTargetAndPosition', 'ElbowXYAngleError', ...
    'ElbowXYCurrentPosition', 'ElbowXYCurrentAngle', 'ElbowXYZero'};
for i = 1:numel(obsolete_blocks)
    blocks = find_system(shoulder, 'SearchDepth', 1, ...
        'Name', obsolete_blocks{i});
    for j = 1:numel(blocks)
        delete_block(blocks{j});
    end
end
end

function configure_wrist_position_sensor(model_name)
sensor_path = [model_name '/GlobalWristPositionSensor'];
converter_path = [model_name '/GlobalWristPositionConverter'];
components_path = [model_name '/GlobalWristPositionComponents'];
logger_path = [model_name '/GlobalWristXLog'];
block_names = {'GlobalWristPositionSensor', 'GlobalWristPositionConverter', ...
    'GlobalWristPositionComponents', 'GlobalWristXLog'};
exists = false(size(block_names));
for i = 1:numel(block_names)
    exists(i) = ~isempty(find_system(model_name, 'SearchDepth', 1, ...
        'Name', block_names{i}));
end
if any(exists) && ~all(exists)
    error('The global wrist position sensor is only partially configured in "%s".', ...
        model_name);
end

if ~all(exists)
    add_block('sm_lib/Frames and Transforms/Transform Sensor', sensor_path, ...
        'Position', [1210, 850, 1280, 910]);
    add_block('nesl_utility/PS-Simulink Converter', converter_path, ...
        'Unit', 'm', 'Position', [1330, 860, 1370, 900]);
    add_block('simulink/Signal Routing/Demux', components_path, ...
        'Outputs', '3', 'Position', [1420, 860, 1425, 900]);
    add_block('simulink/Sinks/To Workspace', logger_path, ...
        'VariableName', 'wrist_x_global', 'SaveFormat', 'Timeseries', ...
        'MaxDataPoints', 'inf', 'SampleTime', '-1', ...
        'Position', [1490, 855, 1575, 885]);
end

set_param(sensor_path, 'SenseXYZ', 'on', ...
    'ObservationFrame', 'Base', 'ExpressedInFrame', 'Base');
set_param(converter_path, 'Unit', 'm');
set_param(components_path, 'Outputs', '3');
set_param(logger_path, 'VariableName', 'wrist_x_global', ...
    'SaveFormat', 'Timeseries', 'MaxDataPoints', 'inf', 'SampleTime', '-1');

if ~all(exists)
    add_line(model_name, 'World Frame/RConn1', ...
        'GlobalWristPositionSensor/LConn1', 'autorouting', 'on');
    add_line(model_name, 'Wrist Joint/RConn1', ...
        'GlobalWristPositionSensor/RConn1', 'autorouting', 'on');
    add_line(model_name, 'GlobalWristPositionSensor/RConn2', ...
        'GlobalWristPositionConverter/LConn1', 'autorouting', 'on');
    add_line(model_name, 'GlobalWristPositionConverter/1', ...
        'GlobalWristPositionComponents/1', 'autorouting', 'on');
    add_line(model_name, 'GlobalWristPositionComponents/1', ...
        'GlobalWristXLog/1', 'autorouting', 'on');
end
end

function configure_shoulder_wrist_feedback(model_name)
shoulder = [model_name '/Muscles Shoulder'];
target_block = [shoulder '/ElbowXTarget'];
set_param(target_block, 'Value', 'wrist_x_target');

input_blocks = find_system(shoulder, 'SearchDepth', 1, ...
    'BlockType', 'Inport', 'Name', 'elbow_x_global');
if numel(input_blocks) ~= 1
    error('Expected exactly one elbow X feedback input in "%s".', shoulder);
end
port_number = str2double(get_param(input_blocks{1}, 'Port'));
shoulder_ports = get_param(shoulder, 'PortHandles');
if port_number > numel(shoulder_ports.Inport)
    error('The wrist X feedback input is missing from "%s".', shoulder);
end

position_port = shoulder_ports.Inport(port_number);
line_handle = get_param(position_port, 'Line');
source_ports = get_param([model_name '/GlobalWristPositionComponents'], 'PortHandles');
if line_handle ~= -1
    delete_line(line_handle);
end
add_line(model_name, source_ports.Outport(1), position_port, 'autorouting', 'on');
end

function configure_elbow_muscle_overrides(model_name, excitation_limit)
shoulder = [model_name '/Muscles Shoulder'];
underarm = [model_name '/Muscles Underarm'];
add_override_input([underarm '/Subsystem1']);
add_override_input([underarm '/Subsystem2']);
replace_open_input([underarm '/Subsystem1'], 'EE');
replace_open_input([underarm '/Subsystem2'], 'EF');

output_path = [shoulder '/WristXEffortOutput'];
if isempty(find_system(shoulder, 'SearchDepth', 1, 'Name', 'WristXEffortOutput'))
    shoulder_outports = find_system(shoulder, 'SearchDepth', 1, ...
        'BlockType', 'Outport');
    if isempty(shoulder_outports)
        port_number = 1;
    else
        port_numbers = cellfun(@(block) str2double(get_param(block, 'Port')), ...
            shoulder_outports);
        port_number = max(port_numbers) + 1;
    end
    add_block('simulink/Ports & Subsystems/Out1', output_path, ...
        'Port', num2str(port_number), 'Position', [720, 205, 750, 225]);
end
ensure_signal_connection(shoulder, 'LimitShoulderEffort', 1, ...
    'WristXEffortOutput', 1);

input_path = [underarm '/WristXEffortInput'];
if isempty(find_system(underarm, 'SearchDepth', 1, 'Name', 'WristXEffortInput'))
    underarm_inports = find_system(underarm, 'SearchDepth', 1, ...
        'BlockType', 'Inport');
    if isempty(underarm_inports)
        port_number = 1;
    else
        port_numbers = cellfun(@(block) str2double(get_param(block, 'Port')), ...
            underarm_inports);
        port_number = max(port_numbers) + 1;
    end
    add_block('simulink/Ports & Subsystems/In1', input_path, ...
        'Port', num2str(port_number), 'Position', [-320, 500, -290, 520]);
end
source_ports = get_param(shoulder, 'PortHandles');
destination_ports = get_param(underarm, 'PortHandles');
source_port = source_ports.Outport(str2double(get_param(output_path, 'Port')));
destination_port = destination_ports.Inport(str2double(get_param(input_path, 'Port')));
line_handle = get_param(destination_port, 'Line');
if line_handle == -1
    add_line(model_name, source_port, destination_port, 'autorouting', 'on');
elseif get_param(line_handle, 'SrcPortHandle') ~= source_port
    error('The elbow effort input of "%s" has an unexpected source.', underarm);
end

% Select the elbow polarity from the target side at simulation initialization.
% Negative targets need flexion; positive targets use the original mapping.
configure_elbow_effort_pair(underarm, 'EE', '-sign(wrist_x_target)', excitation_limit, ...
    [underarm '/WristXEEActivationGain'], ...
    [underarm '/WristXEEExcitationLimit']);
configure_elbow_effort_pair(underarm, 'EF', 'sign(wrist_x_target)', excitation_limit, ...
    [underarm '/WristXEFActivationGain'], ...
    [underarm '/WristXEFExcitationLimit']);
end

function configure_elbow_effort_pair(underarm, muscle, gain_expression, ...
        excitation_limit, gain_path, limit_path)
gain_name = ['WristX' muscle 'ActivationGain'];
limit_name = ['WristX' muscle 'ExcitationLimit'];
vertical_offset = 100 * strcmp(muscle, 'EF');
if isempty(find_system(underarm, 'SearchDepth', 1, 'Name', gain_name))
    add_block('simulink/Math Operations/Gain', gain_path, ...
        'Gain', gain_expression, ...
        'Position', [180, 470 + vertical_offset, 245, 500 + vertical_offset]);
end
if isempty(find_system(underarm, 'SearchDepth', 1, 'Name', limit_name))
    add_block('simulink/Discontinuities/Saturation', limit_path, ...
        'UpperLimit', num2str(excitation_limit, 17), 'LowerLimit', '0', ...
        'Position', [280, 470 + vertical_offset, 310, 500 + vertical_offset]);
end
set_param(gain_path, 'Gain', gain_expression);
set_param(limit_path, 'UpperLimit', num2str(excitation_limit, 17), ...
    'LowerLimit', '0');
ensure_signal_connection(underarm, 'WristXEffortInput', 1, gain_name, 1);
ensure_signal_connection(underarm, gain_name, 1, limit_name, 1);
if strcmp(muscle, 'EE')
    muscle_subsystem = 'Subsystem1';
else
    muscle_subsystem = 'Subsystem2';
end
ensure_signal_connection(underarm, limit_name, 1, ...
    muscle_subsystem, 2);
end

function add_override_input(controller)
if isempty(find_system(controller, 'SearchDepth', 1, ...
        'BlockType', 'Inport', 'Name', 'u_open_override'))
    inports = find_system(controller, 'SearchDepth', 1, 'BlockType', 'Inport');
    port_numbers = cellfun(@(block) str2double(get_param(block, 'Port')), inports);
    if isempty(port_numbers)
        next_port = 1;
    else
        next_port = max(port_numbers) + 1;
    end
    add_block('simulink/Ports & Subsystems/In1', ...
        [controller '/u_open_override'], 'Port', num2str(next_port), ...
        'Position', [-420, 160, -390, 180]);
end
end

function replace_open_input(controller, muscle)
override = [controller '/u_open_override'];
source_names = {['u_open_' muscle], ['u_open_' muscle '1']};
found_source = false;
for i = 1:numel(source_names)
    source_blocks = find_system(controller, 'SearchDepth', 1, ...
        'Name', source_names{i});
    for j = 1:numel(source_blocks)
        found_source = true;
        source = source_blocks{j};
        source_ports = get_param(source, 'PortHandles');
        line_handle = get_param(source_ports.Outport, 'Line');
        if line_handle == -1
            error('The open-loop input block "%s" is not connected.', source);
        end
        destination_ports = get_param(line_handle, 'DstPortHandle');
        delete_line(line_handle);
        delete_block(source);
        override_ports = get_param(override, 'PortHandles');
        for k = 1:numel(destination_ports)
            add_line(controller, override_ports.Outport, destination_ports(k), ...
                'autorouting', 'on');
        end
    end
end
if ~found_source && isempty(find_system(controller, 'SearchDepth', 1, ...
        'BlockType', 'Inport', 'Name', 'u_open_override'))
    error('Could not find the open-loop input blocks for muscle "%s".', muscle);
end
end

function ensure_signal_connection(system, source_name, source_index, ...
        destination_name, destination_index)
source_ports = get_param([system '/' source_name], 'PortHandles');
destination_ports = get_param([system '/' destination_name], 'PortHandles');
source_port = source_ports.Outport(source_index);
destination_port = destination_ports.Inport(destination_index);
line_handle = get_param(destination_port, 'Line');
if line_handle == -1
    add_line(system, source_port, destination_port, 'autorouting', 'on');
elseif get_param(line_handle, 'SrcPortHandle') ~= source_port
    delete_line(line_handle);
    add_line(system, source_port, destination_port, 'autorouting', 'on');
end
end

function configure_wrist_target_debug_line(model_name)
debug_line = [model_name '/DebugLineXF'];
if ~isempty(find_system(model_name, 'SearchDepth', 1, 'Name', 'DebugLineXF'))
    set_param(debug_line, 'TranslationCartesianOffset', '[wrist_x_target 0 0]');
end
debug_y_names = {'DebugLineYF', 'DebugLineYCyl'};
for i = 1:numel(debug_y_names)
    blocks = find_system(model_name, 'SearchDepth', 1, ...
        'Name', debug_y_names{i});
    for j = 1:numel(blocks)
        delete_block(blocks{j});
    end
end
end

function configure_target_init_callback(model_name, target_min, target_max)
marker = '% configure_wrist_x_controller target';
callback = get_param(model_name, 'InitFcn');
callback_lines = regexp(callback, '\r\n|\n|\r', 'split');
keep_line = true(size(callback_lines));
old_markers = {'% configure_elbow_x_controller target', ...
    '% configure_elbow_y_controller target', ...
    '% configure_elbow_xy_controller target', ...
    '% configure_wrist_xy_controller target', marker};
for i = 1:numel(callback_lines)
    for j = 1:numel(old_markers)
        if ~isempty(strfind(callback_lines{i}, old_markers{j}))
            keep_line(i) = false;
            break;
        end
    end
end
callback = strjoin(callback_lines(keep_line), sprintf('\n'));
target_line = sprintf(['wrist_x_target = %.17g + (%.17g - %.17g) * rand; ' ...
    '%s'], target_min, target_max, target_min, marker);
if isempty(callback)
    callback = target_line;
else
    callback = sprintf('%s\n%s', callback, target_line);
end
set_param(model_name, 'InitFcn', callback);
end
