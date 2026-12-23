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
configure_sinusoidal_controller(model_name, controller_period_min, controller_period_max, ...
    {'SE', 'SF'});
if ~exist('elbow_controller_task', 'var') || isempty(elbow_controller_task)
    elbow_controller_task = 'x';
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
    otherwise
        error('Unsupported elbow_controller_task "%s". Use "x", "y", or "xy".', ...
            elbow_controller_task);
end
