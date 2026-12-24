% Run the randomized wrist X-position task and plot absolute tracking error.

model_name = 'TwoSegmentArm_Musclesr2020a';
if ~bdIsLoaded(model_name)
    error('Open the Simulink arm model before running tests/test_wrist_x.m.');
end

project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(project_root, 'src')));
open_system(model_name);
elbow_controller_task = 'wrist_x';
run(fullfile(project_root, 'src', 'init.m'));

simulation_output = sim(model_name);
wrist_position = simulation_output.get('wrist_x_global');
if isa(wrist_position, 'timeseries')
    time = wrist_position.Time;
    wrist_x_global = wrist_position.Data;
elseif isstruct(wrist_position) && isfield(wrist_position, 'time')
    time = wrist_position.time;
    wrist_x_global = wrist_position.signals.values;
elseif isnumeric(wrist_position) && size(wrist_position, 2) >= 2
    time = wrist_position(:, 1);
    wrist_x_global = wrist_position(:, 2);
else
    error('Unsupported global wrist X logging format: %s.', class(wrist_position));
end

target_x = evalin('base', 'wrist_x_target');
time = time(:);
wrist_x_global = wrist_x_global(:);
if numel(time) ~= numel(wrist_x_global)
    error('Global wrist X samples and timestamps must have matching lengths.');
end
tracking_error = abs(wrist_x_global - target_x);

sample_indices = unique(round(linspace(1, numel(time), min(20, numel(time)))));
fprintf('\nWrist X tracking samples (global coordinates):\n');
fprintf('%10s %16s %16s %16s\n', ...
    'Time (s)', 'Wrist X (m)', 'Target X (m)', 'Abs Error (m)');
for i = 1:numel(sample_indices)
    sample = sample_indices(i);
    fprintf('%10.4f %+16.6f %+16.6f %16.6f\n', ...
        time(sample), wrist_x_global(sample), target_x, tracking_error(sample));
end

figure;
plot(time, tracking_error, 'LineWidth', 1.5);
grid on;
xlabel('Time (s)');
ylabel('|X_{wrist} - X_{target}| (m)');
title(sprintf('Wrist X tracking error (target %.3f m)', target_x));
