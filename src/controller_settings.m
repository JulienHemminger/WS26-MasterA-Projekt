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
elbow_x_position_gain = 1; % excitation command per radian of shoulder-angle error
elbow_x_velocity_gain = controller_period_min / (2 * pi); % [s], damping time constant
elbow_x_integral_gain = 1 / controller_period_min; % [1/s], removes steady holding error
elbow_x_excitation_limit = 1; % [0..1], full available shoulder-muscle command