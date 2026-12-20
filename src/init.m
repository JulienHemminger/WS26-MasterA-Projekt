%% Initialization of muscle parameters
init_muscle_MEE;
init_muscle_MEF;
init_muscle_BEF;
init_muscle_BEE;
init_muscle_BIClong;
init_muscle_BICshort;
init_muscle_BRA;
init_muscle_BRD;
init_muscle_TRIlong;
init_muscle_TRIlat;
init_muscle_TRImed;
init_muscle_DELT1;
init_muscle_DELT2;
init_muscle_DELT3;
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
configure_sinusoidal_controller(model_name, controller_period_min, controller_period_max);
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
    otherwise
        error('Unsupported elbow_controller_task "%s". Use "x" or "y".', ...
            elbow_controller_task);
end
%% Peturbation settings
perturbation_control;
