%% Controller Setting
% Use this script to set different parameters for your controller

if ~exist('Param_Mus_MEE', 'var') || ~exist('Param_Mus_MEF', 'var')
    error('controller_settings:MusclesNotInitialized', ...
        'Run init before controller_settings to load the muscle parameters.');
end

%% Flexor controller parameter (MEF in the model)
mode_MEF = 3; % 1 = feedforward, 2 = feedback, 3 = feedforward + feedback

% Feedforward control
u_open_MEF = 0.2;  % Match the extensor baseline to avoid a resting torque bias
u_open_MEF_shoulder = u_open_MEF;
u_open_MEF_elbow = 0.3;
u_open_MEF_wrist = u_open_MEF;

% Feedback control (stretch reflex)
lambda_MEF_0 = Param_Mus_MEF.CE.l_CE_init; % Initial contractile-element length [m]
k_MEF = 15;
k_MEF_shoulder = k_MEF;
k_MEF_elbow = 80;
k_MEF_wrist = k_MEF;


%% Extensor controller parameter (MEE in the model)
mode_MEE = 3; % 1 = feedforward, 2 = feedback, 3 = feedforward + feedback

% Feedforward control
u_open_MEE = 0.2;  % Feedforward stimulus for the extensor muscle

% Feedback control (stretch reflex)
lambda_MEE_0 = Param_Mus_MEE.CE.l_CE_init; % Initial contractile-element length [m]
k_MEE = 15;
k_MEE_shoulder = k_MEE;
k_MEE_elbow = k_MEE;
k_MEE_wrist = k_MEE;
lambda_MEE = lambda_MEE_0;
lambda_MEF = lambda_MEF_0;
lambda_MEE_shoulder_ws = [];
lambda_MEF_shoulder_ws = [];
lambda_MEE_elbow_ws = [];
lambda_MEF_elbow_ws = [];
lambda_MEE_wrist_ws = [];
lambda_MEF_wrist_ws = [];
lambda_MEE_ws = [];
lambda_MEF_ws = [];

% Each muscle group receives the corresponding joint angle as q2. The model
% uses +0.025 m for MEE and -0.025 m for MEF in all three groups.
hasTrajectoryTime = exist('t', 'var') == 1;
hasTheta1 = exist('theta1', 'var') == 1;
hasTheta2 = exist('theta2', 'var') == 1;
hasTheta3 = exist('theta3', 'var') == 1;
hasAnyJointReference = hasTheta1 || hasTheta2 || hasTheta3;
hasAllJointReferences = hasTheta1 && hasTheta2 && hasTheta3;
if hasTrajectoryTime ~= hasAllJointReferences || ...
        (hasAnyJointReference && ~hasAllJointReferences)
    error('controller_settings:IncompleteTrajectory', ...
        'Define t, theta1, theta2, and theta3 to create time-varying reflex targets.');
end

if hasTrajectoryTime
    validateattributes(t, {'numeric'}, {'real', 'finite', 'vector', 'nonempty'}, ...
        mfilename, 't');
    validateattributes(theta1, {'numeric'}, ...
        {'real', 'finite', 'vector', 'nonempty'}, mfilename, 'theta1');
    validateattributes(theta2, {'numeric'}, ...
        {'real', 'finite', 'vector', 'nonempty'}, mfilename, 'theta2');
    validateattributes(theta3, {'numeric'}, ...
        {'real', 'finite', 'vector', 'nonempty'}, mfilename, 'theta3');
    if any([numel(theta1), numel(theta2), numel(theta3)] ~= numel(t))
        error('controller_settings:TrajectorySizeMismatch', ...
            't and all three joint references must contain the same number of samples.');
    end
    t_controller = t(:);
    theta1_controller = theta1(:);
    theta2_controller = theta2(:);
    theta3_controller = theta3(:);
    if any(diff(t_controller) <= 0) || t_controller(1) < 0
        error('controller_settings:InvalidTimeVector', ...
            't must be nonnegative and strictly increasing.');
    end

    r_MEE = 0.025;
    r_MEF = -0.025;
    lambda_MEE_shoulder_ws = [t_controller, lambda_MEE_0 + r_MEE .* theta1_controller];
    lambda_MEF_shoulder_ws = [t_controller, lambda_MEF_0 + r_MEF .* theta1_controller];
    lambda_MEE_elbow_ws = [t_controller, lambda_MEE_0 + r_MEE .* theta2_controller];
    lambda_MEF_elbow_ws = [t_controller, lambda_MEF_0 + r_MEF .* theta2_controller];
    lambda_MEE_wrist_ws = [t_controller, lambda_MEE_0 + r_MEE .* theta3_controller];
    lambda_MEF_wrist_ws = [t_controller, lambda_MEF_0 + r_MEF .* theta3_controller];
end