% Run the randomized wrist XY-position task and plot Euclidean tracking error.

model_name = 'TwoSegmentArm_Musclesr2020a';
if ~bdIsLoaded(model_name)
    error('Open the Simulink arm model before running tests/test_wrist_xy.m.');
end

project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(project_root, 'src')));
open_system(model_name);
elbow_controller_task = 'wrist_xy';
run(fullfile(project_root, 'src', 'init.m'));

simulation_output = sim(model_name);
[time_x, wrist_x_global] = extract_logged_signal( ...
    simulation_output.get('wrist_x_global'));
[time_y, wrist_y_global] = extract_logged_signal( ...
    simulation_output.get('wrist_y_global'));
if numel(time_x) ~= numel(time_y) || any(time_x ~= time_y)
    error('Global wrist X and Y samples must have matching timestamps.');
end

target_x = evalin('base', 'wrist_x_target');
target_y = evalin('base', 'wrist_y_target');
tracking_error = sqrt((wrist_x_global - target_x).^2 + ...
    (wrist_y_global - target_y).^2);

sample_indices = unique(round(linspace(1, numel(time_x), min(20, numel(time_x)))));
fprintf('\nWrist XY tracking samples (global coordinates):\n');
fprintf('%10s %14s %14s %14s %14s %14s\n', ...
    'Time (s)', 'Wrist X (m)', 'Target X (m)', ...
    'Wrist Y (m)', 'Target Y (m)', 'Error (m)');
for i = 1:numel(sample_indices)
    sample = sample_indices(i);
    fprintf('%10.4f %+14.6f %+14.6f %+14.6f %+14.6f %14.6f\n', ...
        time_x(sample), wrist_x_global(sample), target_x, ...
        wrist_y_global(sample), target_y, tracking_error(sample));
end

figure;
plot(time_x, tracking_error, 'LineWidth', 1.5);
grid on;
xlabel('Time (s)');
ylabel('Euclidean wrist position error (m)');
title(sprintf('Wrist XY tracking error (target %.3f m, %.3f m)', ...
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
    error('Unsupported global wrist position logging format: %s.', ...
        class(logged_signal));
end
time = time(:);
position = position(:);
if numel(time) ~= numel(position)
    error('Global wrist position samples and timestamps must have matching lengths.');
end
end
