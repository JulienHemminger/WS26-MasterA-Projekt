%% Initialization of muscle parameters
init_muscle_SE;
init_muscle_SF;
init_muscle_EE;
init_muscle_EF;
init_muscle_WE;
init_muscle_WF;
%% Controller initialization
controller_settings;
model_name = bdroot;
if isempty(model_name) || strcmp(model_name, 'simulink')
    expected_model = 'TwoSegmentArm_Musclesr2020a';
    if bdIsLoaded(expected_model)
        model_name = expected_model;
    else
        error('Open the Simulink arm model before running init.m.');
    end
end
if ~exist('elbow_controller_task', 'var') || isempty(elbow_controller_task)
    elbow_controller_task = 'x';
end
active_muscles = {'SE', 'SF'};
if any(strcmp(elbow_controller_task, {'wrist_x', 'wrist_xy'}))
    active_muscles = [active_muscles, {'EE', 'EF'}];
end
configure_sinusoidal_controller(model_name, controller_period_min, ...
    controller_period_max, active_muscles);
if ~strcmp(elbow_controller_task, 'wrist_x')
    wrist_elbow_limits = {'WristXEEExcitationLimit', 'WristXEFExcitationLimit'};
    for i = 1:numel(wrist_elbow_limits)
        limit_blocks = find_system(model_name, 'SearchDepth', 2, ...
            'Name', wrist_elbow_limits{i});
        for j = 1:numel(limit_blocks)
            set_param(limit_blocks{j}, 'UpperLimit', '0', 'LowerLimit', '0');
        end
    end
end
switch elbow_controller_task
    case 'x'
        configure_elbow_x_controller(model_name, elbow_x_target_min, elbow_x_target_max, ...
            elbow_x_position_gain, elbow_x_velocity_gain, elbow_x_integral_gain, ...
            elbow_x_excitation_limit);
    case 'y'
        configure_elbow_y_controller(model_name, elbow_y_target_min, elbow_y_target_max, ...
            elbow_y_position_gain, elbow_y_velocity_gain, elbow_y_integral_gain, ...
            elbow_y_excitation_limit);
    case 'xy'
        configure_elbow_xy_controller(model_name, elbow_xy_target_radius, ...
            elbow_x_position_gain, elbow_x_velocity_gain, elbow_x_integral_gain, ...
            elbow_x_excitation_limit);
    case 'wrist_x'
        configure_wrist_x_controller(model_name, wrist_x_target_min, ...
            wrist_x_target_max, elbow_x_position_gain, elbow_x_velocity_gain, ...
            elbow_x_integral_gain, elbow_x_excitation_limit);
    case 'wrist_xy'
        configure_wrist_xy_controller(model_name, wrist_xy_target_radius, ...
            elbow_x_position_gain, elbow_x_velocity_gain, ...
            elbow_x_integral_gain, elbow_x_excitation_limit);
    otherwise
        error(['Unsupported elbow_controller_task "%s". Use "x", "y", ' ...
            '"xy", "wrist_x", or "wrist_xy".'], ...
            elbow_controller_task);
end
