%% Controller Setting
% Use this script to set different parameters for your controller

%% Sinusoidal muscle excitation
% Each wired muscle controller receives an independent sine wave spanning
% the full activation range from 0 to 1.
controller_period_min = 2; % [s]
controller_period_max = 6; % [s]

% Retained for the feedback blocks in the model. The sinusoidal controller
% selects feedforward-only mode for each discovered muscle input.
lambda_MEF = 0.05; % [m]
k_MEF = 10;
lambda_MEE = 0.1; % [m]
k_MEE = 10;

% Elbow X-position controller
elbow_x_target_min = -0.31; % [m]
elbow_x_target_max = 0.31; % [m]
elbow_x_arm_length = 0.31; % [m]
elbow_x_position_gain = 5;
elbow_x_velocity_gain = 1;