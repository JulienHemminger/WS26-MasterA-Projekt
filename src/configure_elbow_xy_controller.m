function configure_elbow_xy_controller(model_name, target_radius, ...
        position_gain, velocity_gain, integral_gain, excitation_limit)
% Configure shoulder feedback for an elbow target on a fixed-radius circle.

validateattributes(target_radius, {'numeric'}, ...
    {'scalar', 'real', 'finite', 'positive'});
validateattributes(position_gain, {'numeric'}, {'scalar', 'real', 'finite', 'positive'});
validateattributes(velocity_gain, {'numeric'}, {'scalar', 'real', 'finite', 'positive'});
validateattributes(integral_gain, {'numeric'}, {'scalar', 'real', 'finite', 'positive'});
validateattributes(excitation_limit, {'numeric'}, ...
    {'scalar', 'real', 'finite', 'positive', '<=', 1});

remove_obsolete_wrist_xy_controller(model_name);
configure_elbow_x_controller(model_name, -target_radius, target_radius, ...
    position_gain, velocity_gain, integral_gain, excitation_limit);

shoulder_blocks = find_system(model_name, 'SearchDepth', 1, ...
    'BlockType', 'SubSystem', 'Name', 'Muscles Shoulder');
if numel(shoulder_blocks) ~= 1
    error('Expected exactly one "Muscles Shoulder" subsystem in "%s".', model_name);
end
shoulder = shoulder_blocks{1};

theta = -pi * rand;
target_x = target_radius * cos(theta);
target_y = target_radius * sin(theta);
target_shoulder_angle = atan2(target_y, target_x) + pi / 2;
target_shoulder_angle = atan2(sin(target_shoulder_angle), ...
    cos(target_shoulder_angle));
target_shoulder_angle = min(max(target_shoulder_angle, -pi / 2), pi / 2);
assignin('base', 'elbow_x_target', target_x);
assignin('base', 'elbow_y_target', target_y);
assignin('base', 'elbow_xy_shoulder_target', target_shoulder_angle);

configure_global_elbow_y_input(model_name, shoulder);
configure_global_elbow_y_logger(model_name);
configure_target_xy_debug_line(model_name);
configure_xy_feedback_blocks(shoulder, target_radius, position_gain, ...
    velocity_gain, integral_gain, excitation_limit);
configure_target_init_callback(model_name, target_radius);
end

function remove_obsolete_wrist_xy_controller(model_name)
obsolete_blocks = {'WristXYCurrentGeometry', ...
    'WristXYShoulderAnglePair', 'WristXYElbowAnglePair', ...
    'WristXYTargetShoulderAngle', 'WristXYTargetElbowAngle', ...
    'WristXYCurrentShoulderAngle', 'WristXYCurrentElbowAngle', ...
    'WristXYShoulderAngleError', 'WristXYElbowAngleError', ...
    'WristXYShoulderAngularVelocity', 'WristXYElbowAngularVelocity', ...
    'WristXYShoulderPositionGain', 'WristXYShoulderErrorIntegrator', ...
    'WristXYShoulderIntegralGain', 'WristXYShoulderVelocityDamping', ...
    'WristXYShoulderEffort', 'WristXYShoulderEffortLimit', ...
    'WristXYElbowPositionGain', 'WristXYElbowErrorIntegrator', ...
    'WristXYElbowIntegralGain', 'WristXYElbowVelocityDamping', ...
    'WristXYElbowEffort', 'WristXYElbowEffortLimit', ...
    'WristXYTargetAndGeometry', 'WristXYTargetX', 'WristXYTargetY', ...
    'WristXYVelocityX', 'WristXYVelocityY', ...
    'WristXYShoulderPositionProjection', ...
    'WristXYShoulderVelocityProjection', ...
    'WristXYElbowPositionProjection', ...
    'WristXYElbowVelocityProjection', 'WristXYShoulderVelocitySign'};
for i = 1:numel(obsolete_blocks)
    blocks = find_system(model_name, 'SearchDepth', 1, ...
        'Name', obsolete_blocks{i});
    for j = 1:numel(blocks)
        delete_block(blocks{j});
    end
end

shoulder = [model_name '/Muscles Shoulder'];
obsolete_inputs = {'WristXYShoulderEffortInput', 'WristXYElbowEffortInput'};
for i = 1:numel(obsolete_inputs)
    blocks = find_system(shoulder, 'SearchDepth', 1, ...
        'BlockType', 'Inport', 'Name', obsolete_inputs{i});
    for j = 1:numel(blocks)
        delete_block(blocks{j});
    end
end

underarm = [model_name '/Muscles Underarm'];
elbow_muscle_names = {'EE', 'EF'};
elbow_muscle_gains = {'-1', '1'};
for i = 1:numel(elbow_muscle_names)
    gain_blocks = find_system(underarm, 'SearchDepth', 1, ...
        'Name', ['WristX' elbow_muscle_names{i} 'ActivationGain']);
    for j = 1:numel(gain_blocks)
        set_param(gain_blocks{j}, 'Gain', elbow_muscle_gains{i});
    end
    limit_blocks = find_system(underarm, 'SearchDepth', 1, ...
        'Name', ['WristX' elbow_muscle_names{i} 'ExcitationLimit']);
    for j = 1:numel(limit_blocks)
        set_param(limit_blocks{j}, 'UpperLimit', '0', 'LowerLimit', '0');
    end
end
end

function configure_xy_feedback_blocks(shoulder, target_radius, ...
        position_gain, velocity_gain, integral_gain, excitation_limit)
target_angle_path = [shoulder '/ElbowXYTargetShoulderAngle'];
if isempty(find_system(shoulder, 'SearchDepth', 1, ...
        'Name', 'ElbowXYTargetShoulderAngle'))
    add_block('simulink/Sources/Constant', target_angle_path, ...
        'Value', 'elbow_xy_shoulder_target', 'Position', [30, 250, 115, 280]);
else
    set_param(target_angle_path, 'Value', 'elbow_xy_shoulder_target');
end

legacy_target_mux = find_system(shoulder, 'SearchDepth', 1, ...
    'Name', 'ElbowXYTargetAndPosition');
for i = 1:numel(legacy_target_mux)
    delete_block(legacy_target_mux{i});
end

angle_pair_path = [shoulder '/ElbowXYShoulderAnglePair'];
if isempty(find_system(shoulder, 'SearchDepth', 1, ...
        'Name', 'ElbowXYShoulderAnglePair'))
    add_block('simulink/Signal Routing/Mux', angle_pair_path, ...
        'Inputs', '2', 'Position', [170, 285, 175, 325]);
end

legacy_target_y = find_system(shoulder, 'SearchDepth', 1, ...
    'Name', 'ElbowYTarget');
for i = 1:numel(legacy_target_y)
    delete_block(legacy_target_y{i});
end

angle_error_path = [shoulder '/ElbowXYAngleError'];
if isempty(find_system(shoulder, 'SearchDepth', 1, 'Name', 'ElbowXYAngleError'))
    add_block('simulink/User-Defined Functions/Fcn', angle_error_path, ...
        'Expr', 'atan2(sin(u(1)-u(2)),cos(u(1)-u(2)))', ...
        'Position', [220, 285, 340, 325]);
else
    set_param(angle_error_path, 'Expr', ...
        'atan2(sin(u(1)-u(2)),cos(u(1)-u(2)))');
end

current_mux_path = [shoulder '/ElbowXYCurrentPosition'];
if isempty(find_system(shoulder, 'SearchDepth', 1, ...
        'Name', 'ElbowXYCurrentPosition'))
    add_block('simulink/Signal Routing/Mux', current_mux_path, ...
        'Inputs', '2', 'Position', [30, 370, 35, 410]);
else
    set_param(current_mux_path, 'Inputs', '2');
end

current_angle_path = [shoulder '/ElbowXYCurrentAngle'];
if isempty(find_system(shoulder, 'SearchDepth', 1, ...
        'Name', 'ElbowXYCurrentAngle'))
    add_block('simulink/User-Defined Functions/Fcn', current_angle_path, ...
        'Expr', 'atan2(u(1),-u(2))', 'Position', [80, 370, 190, 410]);
else
    set_param(current_angle_path, 'Expr', 'atan2(u(1),-u(2))');
end

zero_path = [shoulder '/ElbowXYZero'];
if isempty(find_system(shoulder, 'SearchDepth', 1, 'Name', 'ElbowXYZero'))
    add_block('simulink/Sources/Constant', zero_path, ...
        'Value', '0', 'Position', [220, 345, 260, 375]);
end

set_param([shoulder '/PositionFeedback'], ...
    'Gain', num2str(target_radius * position_gain, 17));
set_param([shoulder '/VelocityDamping'], ...
    'Gain', num2str(-target_radius * velocity_gain, 17));
set_param([shoulder '/ShoulderErrorIntegrator'], ...
    'LimitOutput', 'on', ...
    'UpperSaturationLimit', num2str(excitation_limit / ...
        (target_radius * integral_gain), 17), ...
    'LowerSaturationLimit', num2str(-excitation_limit / ...
        (target_radius * integral_gain), 17));
set_param([shoulder '/IntegralFeedback'], ...
    'Gain', num2str(target_radius * integral_gain, 17));

ensure_signal_connection(shoulder, 'ElbowXYTargetShoulderAngle', 1, ...
    'ElbowXYShoulderAnglePair', 1);
ensure_signal_connection(shoulder, 'ElbowXYCurrentAngle', 1, ...
    'ElbowXYShoulderAnglePair', 2);
ensure_signal_connection(shoulder, 'ElbowXYShoulderAnglePair', 1, ...
    'ElbowXYAngleError', 1);
ensure_signal_connection(shoulder, 'elbow_x_global', 1, ...
    'ElbowXYCurrentPosition', 1);
ensure_signal_connection(shoulder, 'elbow_y_global', 1, ...
    'ElbowXYCurrentPosition', 2);
ensure_signal_connection(shoulder, 'ElbowXYCurrentPosition', 1, ...
    'ElbowXYCurrentAngle', 1);
ensure_signal_connection(shoulder, 'ElbowXYAngleError', 1, 'ElbowXError', 1);
ensure_signal_connection(shoulder, 'ElbowXYZero', 1, 'ElbowXError', 2);
ensure_signal_connection(shoulder, 'ElbowXYCurrentAngle', 1, ...
    'ElbowXVelocity', 1);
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

function configure_global_elbow_y_input(model_name, shoulder)
input_blocks = find_system(shoulder, 'SearchDepth', 1, ...
    'BlockType', 'Inport', 'Name', 'elbow_y_global');
if isempty(input_blocks)
    input_blocks = find_system(shoulder, 'SearchDepth', 1, 'BlockType', 'Inport');
    port_numbers = cellfun(@(block) str2double(get_param(block, 'Port')), input_blocks);
    if isempty(port_numbers)
        port_number = 1;
    else
        port_number = max(port_numbers) + 1;
    end
    add_block('simulink/Ports & Subsystems/In1', ...
        [shoulder '/elbow_y_global'], 'Port', num2str(port_number), ...
        'Position', [-320, 630, -290, 650]);
else
    port_number = str2double(get_param(input_blocks{1}, 'Port'));
end

shoulder_ports = get_param(shoulder, 'PortHandles');
if port_number > numel(shoulder_ports.Inport)
    error('The elbow Y input port is missing from "%s".', shoulder);
end
global_y_port = shoulder_ports.Inport(port_number);
source_ports = get_param([model_name '/GlobalElbowPositionComponents'], 'PortHandles');
line_handle = get_param(global_y_port, 'Line');
if line_handle == -1
    add_line(model_name, source_ports.Outport(2), global_y_port, 'autorouting', 'on');
elseif get_param(line_handle, 'SrcPortHandle') ~= source_ports.Outport(2)
    error('The elbow Y input of "%s" is connected to an unexpected signal.', shoulder);
end
end

function configure_global_elbow_y_logger(model_name)
logger_path = [model_name '/GlobalElbowYLog'];
logger_blocks = find_system(model_name, 'SearchDepth', 1, 'Name', 'GlobalElbowYLog');
if isempty(logger_blocks)
    add_block('simulink/Sinks/To Workspace', logger_path, ...
        'VariableName', 'elbow_y_global', 'SaveFormat', 'Timeseries', ...
        'MaxDataPoints', 'inf', 'SampleTime', '-1', ...
        'Position', [1490, 735, 1575, 765]);
end
set_param(logger_path, 'VariableName', 'elbow_y_global', ...
    'SaveFormat', 'Timeseries', 'MaxDataPoints', 'inf', 'SampleTime', '-1');

source_ports = get_param([model_name '/GlobalElbowPositionComponents'], 'PortHandles');
destination_ports = get_param(logger_path, 'PortHandles');
destination_port = destination_ports.Inport(1);
line_handle = get_param(destination_port, 'Line');
if line_handle == -1
    add_line(model_name, source_ports.Outport(2), destination_port, 'autorouting', 'on');
elseif get_param(line_handle, 'SrcPortHandle') ~= source_ports.Outport(2)
    delete_line(line_handle);
    add_line(model_name, source_ports.Outport(2), destination_port, 'autorouting', 'on');
end
end

function configure_target_xy_debug_line(model_name)
transform_path = [model_name '/DebugLineXF'];
transform_blocks = find_system(model_name, 'SearchDepth', 1, 'Name', 'DebugLineXF');
if numel(transform_blocks) ~= 1
    error('Expected exactly one "DebugLineXF" block in "%s".', model_name);
end

set_param(transform_path, 'TranslationMethod', 'Cartesian', ...
    'TranslationCartesianOffset', '[elbow_x_target elbow_y_target 0]');

obsolete_blocks = {'DebugLineYF', 'DebugLineYCyl'};
for i = 1:numel(obsolete_blocks)
    blocks = find_system(model_name, 'SearchDepth', 1, ...
        'Name', obsolete_blocks{i});
    for j = 1:numel(blocks)
        delete_block(blocks{j});
    end
end
end

function configure_target_init_callback(model_name, target_radius)
marker = '% configure_elbow_xy_controller target';
callback = get_param(model_name, 'InitFcn');
callback_lines = regexp(callback, '\r\n|\n|\r', 'split');
keep_line = true(size(callback_lines));
markers_to_replace = {marker, '% configure_elbow_x_controller target', ...
    '% configure_elbow_y_controller target', ...
    '% configure_wrist_x_controller target', ...
    '% configure_wrist_xy_controller target'};
for i = 1:numel(callback_lines)
    for j = 1:numel(markers_to_replace)
        if ~isempty(strfind(callback_lines{i}, markers_to_replace{j}))
            keep_line(i) = false;
            break;
        end
    end
end
callback = strjoin(callback_lines(keep_line), sprintf('\n'));
target_line = sprintf(['elbow_xy_theta = -pi * rand; ' ...
    'elbow_x_target = %.17g * cos(elbow_xy_theta); ' ...
    'elbow_y_target = %.17g * sin(elbow_xy_theta); ' ...
    'elbow_xy_shoulder_target = atan2(elbow_y_target, elbow_x_target) + pi/2; ' ...
    'elbow_xy_shoulder_target = atan2(sin(elbow_xy_shoulder_target), ' ...
    'cos(elbow_xy_shoulder_target)); ' ...
    'elbow_xy_shoulder_target = min(max(elbow_xy_shoulder_target, -pi/2), pi/2); %s'], ...
    target_radius, target_radius, marker);
if isempty(callback)
    callback = target_line;
else
    callback = sprintf('%s\n%s', callback, target_line);
end
set_param(model_name, 'InitFcn', callback);
end
