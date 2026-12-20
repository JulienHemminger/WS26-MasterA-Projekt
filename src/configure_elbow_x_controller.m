function configure_elbow_x_controller(model_name, target_min, target_max, ...
        arm_length, position_gain, velocity_gain, excitation_limit)
% Configure X-position feedback for the shoulder's existing MEE/MEF pair.

validateattributes(target_min, {'numeric'}, {'scalar', 'real', 'finite'});
validateattributes(target_max, {'numeric'}, {'scalar', 'real', 'finite'});
validateattributes(arm_length, {'numeric'}, {'scalar', 'real', 'finite', 'positive'});
validateattributes(position_gain, {'numeric'}, {'scalar', 'real', 'finite', 'positive'});
validateattributes(velocity_gain, {'numeric'}, {'scalar', 'real', 'finite', 'positive'});
validateattributes(excitation_limit, {'numeric'}, ...
    {'scalar', 'real', 'finite', 'positive', '<=', 1});
if target_max <= target_min || max(abs([target_min, target_max])) > arm_length
    error('The target range must be increasing and within the elbow reach.');
end
if ~bdIsLoaded(model_name)
    error('The Simulink model "%s" must be loaded before controller setup.', model_name);
end

shoulder_blocks = find_system(model_name, 'SearchDepth', 1, ...
    'BlockType', 'SubSystem', 'Name', 'Muscles Shoulder');
if numel(shoulder_blocks) ~= 1
    error('Expected exactly one "Muscles Shoulder" subsystem in "%s".', model_name);
end
shoulder = shoulder_blocks{1};

target_x = target_min + (target_max - target_min) * rand;
assignin('base', 'elbow_x_target', target_x);
configure_target_init_callback(model_name, target_min, target_max);

configure_debug_target_line(model_name);
configure_global_elbow_position_sensor(model_name);
ensure_global_x_input(model_name, shoulder);
add_override_input([shoulder '/Subsystem1']);
add_override_input([shoulder '/Subsystem2']);
replace_open_input([shoulder '/Subsystem1'], 'MEF');
replace_open_input([shoulder '/Subsystem2'], 'MEE');
configure_feedback_blocks(shoulder, position_gain, velocity_gain, excitation_limit);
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
    if isempty(source_blocks)
        continue;
    end
    found_source = true;
    source = source_blocks{1};
    source_ports = get_param(source, 'PortHandles');
    line_handle = get_param(source_ports.Outport, 'Line');
    if line_handle == -1
        error('The open-loop input block "%s" is not connected.', source);
    end
    destination_ports = get_param(line_handle, 'DstPortHandle');
    delete_line(line_handle);
    delete_block(source);
    override_ports = get_param(override, 'PortHandles');
    for j = 1:numel(destination_ports)
        add_line(controller, override_ports.Outport, destination_ports(j), ...
            'autorouting', 'on');
    end
end

if ~found_source && isempty(find_system(controller, 'SearchDepth', 1, ...
        'BlockType', 'Inport', 'Name', 'u_open_override'))
    error('Could not find the open-loop input blocks for muscle "%s".', muscle);
end
end

function configure_feedback_blocks(shoulder, position_gain, velocity_gain, excitation_limit)
required_blocks = {'ElbowXTarget', 'ElbowXError', 'PositionFeedback', ...
    'VelocityDamping', 'ShoulderEffort', 'LimitShoulderEffort', ...
    'MEFActivationGain', 'MEFExcitationLimit', 'MEEActivationGain', ...
    'MEEExcitationLimit'};
legacy_blocks = {'ElbowXIntegralGain', 'ElbowXIntegrator', 'XToAngleRatio', ...
    'ReachableXLimit', 'TargetShoulderAngle', 'ShoulderAngleError', ...
    'MEFActivationBias', 'MEEActivationBias', 'MEFActivationLimit', ...
    'MEEActivationLimit'};
complete = true;
for i = 1:numel(required_blocks)
    if isempty(find_system(shoulder, 'SearchDepth', 1, ...
            'Name', required_blocks{i}))
        complete = false;
        break;
    end
end
for i = 1:numel(legacy_blocks)
    if ~isempty(find_system(shoulder, 'SearchDepth', 1, ...
            'Name', legacy_blocks{i}))
        complete = false;
        break;
    end
end

if ~complete
    old_blocks = [required_blocks, legacy_blocks];
    for i = 1:numel(old_blocks)
        paths = find_system(shoulder, 'SearchDepth', 1, 'Name', old_blocks{i});
        for j = 1:numel(paths)
            delete_block(paths{j});
        end
    end
    add_feedback_blocks(shoulder, position_gain, velocity_gain, excitation_limit);
else
    set_param([shoulder '/PositionFeedback'], ...
        'Gain', num2str(position_gain, 17));
    set_param([shoulder '/VelocityDamping'], ...
        'Gain', num2str(velocity_gain, 17));
    set_param([shoulder '/ShoulderEffort'], 'Inputs', '++');
    set_param([shoulder '/LimitShoulderEffort'], ...
        'UpperLimit', num2str(excitation_limit, 17), ...
        'LowerLimit', num2str(-excitation_limit, 17));
    set_param([shoulder '/MEFActivationGain'], 'Gain', '-1');
    set_param([shoulder '/MEEActivationGain'], 'Gain', '1');
    set_param([shoulder '/MEFExcitationLimit'], ...
        'UpperLimit', num2str(excitation_limit, 17), 'LowerLimit', '0');
    set_param([shoulder '/MEEExcitationLimit'], ...
        'UpperLimit', num2str(excitation_limit, 17), 'LowerLimit', '0');
end
connect_feedback_blocks(shoulder);
connect_override(shoulder, 'MEFExcitationLimit', 'Subsystem1');
connect_override(shoulder, 'MEEExcitationLimit', 'Subsystem2');
end

function add_feedback_blocks(shoulder, position_gain, velocity_gain, excitation_limit)
add_block('simulink/Sources/Constant', [shoulder '/ElbowXTarget'], ...
    'Value', 'elbow_x_target', 'Position', [30, 25, 115, 55]);
add_block('simulink/Math Operations/Sum', [shoulder '/ElbowXError'], ...
    'Inputs', '+-', 'Position', [155, 25, 175, 75]);
add_block('simulink/Math Operations/Gain', [shoulder '/PositionFeedback'], ...
    'Gain', num2str(position_gain, 17), 'Position', [215, 25, 285, 55]);
add_block('simulink/Math Operations/Gain', [shoulder '/VelocityDamping'], ...
    'Gain', num2str(velocity_gain, 17), 'Position', [215, 95, 285, 125]);
add_block('simulink/Math Operations/Sum', [shoulder '/ShoulderEffort'], ...
    'Inputs', '++', 'Position', [335, 45, 355, 105]);
add_block('simulink/Discontinuities/Saturation', [shoulder '/LimitShoulderEffort'], ...
    'UpperLimit', num2str(excitation_limit, 17), ...
    'LowerLimit', num2str(-excitation_limit, 17), 'Position', [405, 55, 435, 95]);
% Positive effort recruits MEE, producing negative shoulder torque and positive X motion.
add_block('simulink/Math Operations/Gain', [shoulder '/MEFActivationGain'], ...
    'Gain', '-1', 'Position', [485, 25, 550, 55]);
add_block('simulink/Discontinuities/Saturation', [shoulder '/MEFExcitationLimit'], ...
    'UpperLimit', num2str(excitation_limit, 17), ...
    'LowerLimit', '0', 'Position', [585, 25, 615, 55]);
add_block('simulink/Math Operations/Gain', [shoulder '/MEEActivationGain'], ...
    'Gain', '1', 'Position', [485, 125, 550, 155]);
add_block('simulink/Discontinuities/Saturation', [shoulder '/MEEExcitationLimit'], ...
    'UpperLimit', num2str(excitation_limit, 17), ...
    'LowerLimit', '0', 'Position', [585, 125, 615, 155]);
end

function connect_feedback_blocks(shoulder)
ensure_signal_connection(shoulder, 'ElbowXTarget', 1, 'ElbowXError', 1);
ensure_signal_connection(shoulder, 'elbow_x_global', 1, 'ElbowXError', 2);
ensure_signal_connection(shoulder, 'ElbowXError', 1, 'PositionFeedback', 1);
ensure_signal_connection(shoulder, 'PositionFeedback', 1, 'ShoulderEffort', 1);
ensure_signal_connection(shoulder, 'qdot2', 1, 'VelocityDamping', 1);
ensure_signal_connection(shoulder, 'VelocityDamping', 1, 'ShoulderEffort', 2);
ensure_signal_connection(shoulder, 'ShoulderEffort', 1, 'LimitShoulderEffort', 1);
ensure_signal_connection(shoulder, 'LimitShoulderEffort', 1, 'MEFActivationGain', 1);
ensure_signal_connection(shoulder, 'LimitShoulderEffort', 1, 'MEEActivationGain', 1);
ensure_signal_connection(shoulder, 'MEFActivationGain', 1, 'MEFExcitationLimit', 1);
ensure_signal_connection(shoulder, 'MEEActivationGain', 1, 'MEEExcitationLimit', 1);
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
    return;
end

connected_source = get_param(line_handle, 'SrcPortHandle');
if connected_source ~= source_port
    delete_line(line_handle);
    add_line(system, source_port, destination_port, 'autorouting', 'on');
end
end

function ensure_global_x_input(model_name, shoulder)
input_blocks = find_system(shoulder, 'SearchDepth', 1, ...
    'BlockType', 'Inport', 'Name', 'elbow_x_global');
if isempty(input_blocks)
    input_blocks = find_system(shoulder, 'SearchDepth', 1, ...
        'BlockType', 'Inport');
    port_numbers = cellfun(@(block) str2double(get_param(block, 'Port')), input_blocks);
    if isempty(port_numbers)
        port_number = 1;
    else
        port_number = max(port_numbers) + 1;
    end
    add_block('simulink/Ports & Subsystems/In1', ...
        [shoulder '/elbow_x_global'], 'Port', num2str(port_number), ...
        'Position', [-320, 600, -290, 620]);
else
    port_number = str2double(get_param(input_blocks{1}, 'Port'));
end

shoulder_ports = get_param(shoulder, 'PortHandles');
if port_number > numel(shoulder_ports.Inport)
    error('The elbow X input port is missing from "%s".', shoulder);
end
global_x_port = shoulder_ports.Inport(port_number);
line_handle = get_param(global_x_port, 'Line');
if line_handle == -1
    source_ports = get_param([model_name '/GlobalElbowPositionComponents'], 'PortHandles');
    add_line(model_name, source_ports.Outport(1), global_x_port, 'autorouting', 'on');
else
    source_port = get_param(line_handle, 'SrcPortHandle');
    source_ports = get_param([model_name '/GlobalElbowPositionComponents'], 'PortHandles');
    if source_port ~= source_ports.Outport(1)
        error('The elbow X input of "%s" is connected to an unexpected signal.', shoulder);
    end
end
end

function connect_override(shoulder, source, destination)
source_ports = get_param([shoulder '/' source], 'PortHandles');
destination_ports = get_param([shoulder '/' destination], 'PortHandles');
if numel(destination_ports.Inport) < 2
    error('The "%s" muscle subsystem does not expose its override input.', destination);
end
destination_port = destination_ports.Inport(2);
line_handle = get_param(destination_port, 'Line');
if line_handle == -1
    add_line(shoulder, source_ports.Outport, destination_port, 'autorouting', 'on');
    return;
end

connected_source = get_param(line_handle, 'SrcPortHandle');
if connected_source ~= source_ports.Outport
    delete_line(line_handle);
    add_line(shoulder, source_ports.Outport, destination_port, 'autorouting', 'on');
end
end

function configure_target_init_callback(model_name, target_min, target_max)
marker = '% configure_elbow_x_controller target';
target_line = sprintf('elbow_x_target = %.17g + (%.17g - %.17g) * rand; %s', ...
    target_min, target_max, target_min, marker);
callback = get_param(model_name, 'InitFcn');
callback_lines = regexp(callback, '\r\n|\n|\r', 'split');
keep_line = true(size(callback_lines));
for i = 1:numel(callback_lines)
    if ~isempty(strfind(callback_lines{i}, marker))
        keep_line(i) = false;
    end
end
callback = strjoin(callback_lines(keep_line), sprintf('\n'));
if isempty(callback)
    callback = target_line;
else
    callback = sprintf('%s\n%s', callback, target_line);
end
set_param(model_name, 'InitFcn', callback);
end

function configure_debug_target_line(model_name)
transform_path = [model_name '/DebugLineXF'];
cylinder_path = [model_name '/DebugLineCyl'];
transform_blocks = find_system(model_name, 'SearchDepth', 1, 'Name', 'DebugLineXF');
cylinder_blocks = find_system(model_name, 'SearchDepth', 1, 'Name', 'DebugLineCyl');
if xor(isempty(transform_blocks), isempty(cylinder_blocks))
    error('Both DebugLineXF and DebugLineCyl must exist together in "%s".', model_name);
end

if isempty(transform_blocks)
    % Rotate the cylinder's local Z axis onto the model's Y axis.
    add_block('sm_lib/Frames and Transforms/Rigid Transform', transform_path, ...
        'TranslationMethod', 'Cartesian', ...
        'TranslationCartesianOffset', '[elbow_x_target 0 0]', ...
        'RotationMethod', 'StandardAxis', 'RotationStandardAxis', '+X', ...
        'RotationAngle', '-90');
    add_block('sm_lib/Body Elements/Cylindrical Solid', cylinder_path, ...
        'CylinderLength', '2', 'CylinderRadius', '0.002');
    add_line(model_name, 'World Frame/RConn1', 'DebugLineXF/LConn1');
    add_line(model_name, 'DebugLineXF/RConn1', 'DebugLineCyl/RConn1');
else
    set_param(transform_path, 'TranslationMethod', 'Cartesian', ...
        'TranslationCartesianOffset', '[elbow_x_target 0 0]', ...
        'RotationMethod', 'StandardAxis', 'RotationStandardAxis', '+X', ...
        'RotationAngle', '-90');
    set_param(cylinder_path, 'CylinderLength', '2', 'CylinderRadius', '0.002');
end
end

function configure_global_elbow_position_sensor(model_name)
sensor_path = [model_name '/GlobalElbowPositionSensor'];
converter_path = [model_name '/GlobalElbowPositionConverter'];
demux_path = [model_name '/GlobalElbowPositionComponents'];
logger_path = [model_name '/GlobalElbowXLog'];
block_names = {'GlobalElbowPositionSensor', 'GlobalElbowPositionConverter', ...
    'GlobalElbowPositionComponents', 'GlobalElbowXLog'};
exists = false(size(block_names));
for i = 1:numel(block_names)
    exists(i) = ~isempty(find_system(model_name, 'SearchDepth', 1, ...
        'Name', block_names{i}));
end
if any(exists) && ~all(exists)
    error('The global elbow position sensor is only partially configured in "%s".', ...
        model_name);
end

if ~all(exists)
    add_block('sm_lib/Frames and Transforms/Transform Sensor', sensor_path, ...
        'Position', [1210, 670, 1280, 730]);
    add_block('nesl_utility/PS-Simulink Converter', converter_path, ...
        'Unit', 'm', 'Position', [1330, 680, 1370, 720]);
    add_block('simulink/Signal Routing/Demux', demux_path, ...
        'Outputs', '3', 'Position', [1420, 680, 1425, 720]);
    add_block('simulink/Sinks/To Workspace', logger_path, ...
        'VariableName', 'elbow_x_global', 'SaveFormat', 'Timeseries', ...
        'MaxDataPoints', 'inf', 'SampleTime', '-1', ...
        'Position', [1490, 685, 1575, 715]);
end

set_param(sensor_path, 'SenseXYZ', 'on', ...
    'ObservationFrame', 'Base', 'ExpressedInFrame', 'Base');
set_param(converter_path, 'Unit', 'm');
set_param(demux_path, 'Outputs', '3');
set_param(logger_path, 'VariableName', 'elbow_x_global', ...
    'SaveFormat', 'Timeseries', 'MaxDataPoints', 'inf', 'SampleTime', '-1');

if ~all(exists)
    add_line(model_name, 'World Frame/RConn1', ...
        'GlobalElbowPositionSensor/LConn1', 'autorouting', 'on');
    add_line(model_name, 'Elbow Joint/RConn1', ...
        'GlobalElbowPositionSensor/RConn1', 'autorouting', 'on');
    add_line(model_name, 'GlobalElbowPositionSensor/RConn2', ...
        'GlobalElbowPositionConverter/LConn1', 'autorouting', 'on');
    add_line(model_name, 'GlobalElbowPositionConverter/1', ...
        'GlobalElbowPositionComponents/1', 'autorouting', 'on');
    add_line(model_name, 'GlobalElbowPositionComponents/1', ...
        'GlobalElbowXLog/1', 'autorouting', 'on');
end
end
