% Run the randomized elbow XY-position task and plot Euclidean tracking error.

model_name = 'TwoSegmentArm_Musclesr2020a';
if ~bdIsLoaded(model_name)
    error('Open the Simulink arm model before running tests/test_elbow_xy.m.');
end

project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(project_root, 'src')));
open_system(model_name);
elbow_controller_task = 'xy';
run(fullfile(project_root, 'src', 'init.m'));

simulation_output = sim(model_name);
[time_x, elbow_x_global] = extract_logged_signal( ...
    simulation_output.get('elbow_x_global'));
[time_y, elbow_y_global] = extract_logged_signal( ...
    simulation_output.get('elbow_y_global'));
if numel(time_x) ~= numel(time_y) || any(time_x ~= time_y)
    error('Global elbow X and Y samples must have matching timestamps.');
end

target_x = evalin('base', 'elbow_x_target');
target_y = evalin('base', 'elbow_y_target');
target_shoulder_angle = atan2(target_y, target_x) + pi / 2;
target_shoulder_angle = atan2(sin(target_shoulder_angle), ...
    cos(target_shoulder_angle));
configured_shoulder_angle = evalin('base', 'elbow_xy_shoulder_target');
shoulder_angle_error = atan2( ...
    sin(configured_shoulder_angle - target_shoulder_angle), ...
    cos(configured_shoulder_angle - target_shoulder_angle));
if abs(shoulder_angle_error) > 1e-10
    error('The configured elbow target angle does not match the IK solution.');
end
current_shoulder_angle = atan2(elbow_x_global, -elbow_y_global);
tracking_error = sqrt((elbow_x_global - target_x).^2 + ...
    (elbow_y_global - target_y).^2);

sample_indices = unique(round(linspace(1, numel(time_x), min(20, numel(time_x)))));
fprintf('\nElbow XY tracking samples (global coordinates):\n');
fprintf('IK target shoulder angle: %+.6f rad\n', target_shoulder_angle);
fprintf('%10s %14s %14s %14s %14s %14s %14s\n', ...
    'Time (s)', 'Elbow X (m)', 'Target X (m)', ...
    'Elbow Y (m)', 'Target Y (m)', 'Theta1 (rad)', 'Error (m)');
for i = 1:numel(sample_indices)
    sample = sample_indices(i);
    fprintf('%10.4f %+14.6f %+14.6f %+14.6f %+14.6f %+14.6f %14.6f\n', ...
        time_x(sample), elbow_x_global(sample), target_x, ...
        elbow_y_global(sample), target_y, current_shoulder_angle(sample), ...
        tracking_error(sample));
end

figure;
plot(time_x, tracking_error, 'LineWidth', 1.5);
grid on;
xlabel('Time (s)');
ylabel('Euclidean elbow position error (m)');
title(sprintf('Elbow XY tracking error (target %.3f m, %.3f m)', ...
    target_x, target_y));

function [time, position] = extract_logged_signal(logged_signal)
if isa(logged_signal, 'timeseries')
    time = logged_signal.Time;
    position = logged_signal.Data;
elseif isstruct(logged_signal) && isfield(logged_signal, 'time')
    time = logged_signal.time;
    position = logged_signal.signals.values;
elseif isnumeric(logged_signal) && size(logged_signal, 2) >= 2
    time = logged_signal(:, 1);
    position = logged_signal(:, 2);
else
    error('Unsupported global elbow position logging format: %s.', ...
        class(logged_signal));
end
time = time(:);
position = position(:);
if numel(time) ~= numel(position)
    error('Global elbow position samples and timestamps must have matching lengths.');
end
end
