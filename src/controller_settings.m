%% Controller Setting
% Use this script to set different parameters for your controller

%% Sinusoidal muscle excitation
% Each wired muscle controller receives an independent sine wave spanning
% the full activation range from 0 to 1.
controller_period_min = 2; % [s]
controller_period_max = 6; % [s]

% Retained for the feedback blocks in the model. The sinusoidal controller
% selects feedforward-only mode for each discovered muscle input.
lambda_extensor = 0.05; % [m]
k_extensor = 10;
lambda_flexor = 0.1; % [m]
k_flexor = 10;

% Elbow X-position controller
elbow_x_target_min = -0.31; % [m]
elbow_x_target_max = 0.31; % [m]
elbow_x_position_gain = 20; % excitation command per meter of elbow X error
elbow_x_velocity_gain = 0.2 * elbow_x_position_gain; % [command*s/m], 0.2 s damping time
elbow_x_integral_gain = elbow_x_position_gain / controller_period_min; % [command/(m*s)]
elbow_x_excitation_limit = 1; % [0..1], full available shoulder-muscle command

% Wrist X-position controller
wrist_x_target_min = -0.58; % [m]
wrist_x_target_max = 0.58; % [m]
wrist_xy_target_radius = 0.598; % [m]

% Elbow Y-position controller
elbow_y_target_min = -0.31; % [m]
elbow_y_target_max = 0.0; % [m]
elbow_y_position_gain = 20; % excitation command per meter of elbow Y error
elbow_y_velocity_gain = 0.2 * elbow_y_position_gain; % [command*s/m], 0.2 s damping time
elbow_y_integral_gain = elbow_y_position_gain / controller_period_min; % [command/(m*s)]
elbow_y_excitation_limit = 1; % [0..1], full available shoulder-muscle command

% Elbow XY-position controller
elbow_xy_target_radius = 0.335; % [m]