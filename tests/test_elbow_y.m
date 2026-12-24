% Run the randomized elbow Y-position task and plot absolute tracking error.

model_name = 'TwoSegmentArm_Musclesr2020a';
if ~bdIsLoaded(model_name)
    error('Open the Simulink arm model before running tests/test_elbow_y.m.');
end

project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(project_root, 'src')));
open_system(model_name);
elbow_controller_task = 'y';
run(fullfile(project_root, 'src', 'init.m'));

simulation_output = sim(model_name);

elbow_position = simulation_output.get('elbow_y_global');
if isa(elbow_position, 'timeseries')
    time = elbow_position.Time;
    elbow_y_global = elbow_position.Data;
elseif isstruct(elbow_position) && isfield(elbow_position, 'time')
    time = elbow_position.time;
    elbow_y_global = elbow_position.signals.values;
elseif isnumeric(elbow_position) && size(elbow_position, 2) >= 2
    time = elbow_position(:, 1);
    elbow_y_global = elbow_position(:, 2);
else
    error('Unsupported global elbow Y logging format: %s.', class(elbow_position));
end

target_y = evalin('base', 'elbow_y_target');
time = time(:);
elbow_y_global = elbow_y_global(:);
if numel(time) ~= numel(elbow_y_global)
    error('Global elbow Y samples and timestamps must have matching lengths.');
end
tracking_error = abs(elbow_y_global - target_y);

sample_indices = unique(round(linspace(1, numel(time), min(20, numel(time)))));
fprintf('\nElbow Y tracking samples (global coordinates):\n');
fprintf('%10s %16s %16s %16s\n', ...
    'Time (s)', 'Elbow Y (m)', 'Target Y (m)', 'Abs Error (m)');
for i = 1:numel(sample_indices)
    sample = sample_indices(i);
    fprintf('%10.4f %+16.6f %+16.6f %16.6f\n', ...
        time(sample), elbow_y_global(sample), target_y, tracking_error(sample));
end

figure;
yyaxis left;
plot(time, tracking_error, 'LineWidth', 1.5);
ylabel('|Y_{elbow,global} - Y_{target,global}| (m)');
yyaxis right;
plot(time, elbow_y_global, 'LineWidth', 1.5);
ylabel('Global Y_{elbow} (m)');
grid on;
xlabel('Time (s)');
title(sprintf('Elbow Y tracking error (target %.3f m)', target_y));
