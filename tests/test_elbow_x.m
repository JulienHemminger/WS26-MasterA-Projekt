% Run the randomized elbow X-position task and plot absolute tracking error.

model_name = 'TwoSegmentArm_Musclesr2020a';
if ~bdIsLoaded(model_name)
    error('Open the Simulink arm model before running tests/test_elbow_x.m.');
end

project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(fullfile(project_root, 'src')));
open_system(model_name);
elbow_controller_task = 'x';
run(fullfile(project_root, 'src', 'init.m'));

simulation_output = sim(model_name);

elbow_position = simulation_output.get('elbow_x_global');
if isa(elbow_position, 'timeseries')
    time = elbow_position.Time;
    elbow_x_global = elbow_position.Data;
elseif isstruct(elbow_position) && isfield(elbow_position, 'time')
    time = elbow_position.time;
    elbow_x_global = elbow_position.signals.values;
elseif isnumeric(elbow_position) && size(elbow_position, 2) >= 2
    time = elbow_position(:, 1);
    elbow_x_global = elbow_position(:, 2);
else
    error('Unsupported global elbow X logging format: %s.', class(elbow_position));
end

target_x = evalin('base', 'elbow_x_target');
time = time(:);
elbow_x_global = elbow_x_global(:);
if numel(time) ~= numel(elbow_x_global)
    error('Global elbow X samples and timestamps must have matching lengths.');
end
tracking_error = abs(elbow_x_global - target_x);

sample_indices = unique(round(linspace(1, numel(time), min(20, numel(time)))));
fprintf('\nElbow X tracking samples (global coordinates):\n');
fprintf('%10s %16s %16s %16s\n', ...
    'Time (s)', 'Elbow X (m)', 'Target X (m)', 'Abs Error (m)');
for i = 1:numel(sample_indices)
    sample = sample_indices(i);
    fprintf('%10.4f %+16.6f %+16.6f %16.6f\n', ...
        time(sample), elbow_x_global(sample), target_x, tracking_error(sample));
end

figure;
yyaxis left;
plot(time, tracking_error, 'LineWidth', 1.5);
ylabel('|X_{elbow,global} - X_{target,global}| (m)');
yyaxis right;
plot(time, elbow_x_global, 'LineWidth', 1.5);
ylabel('Global X_{elbow} (m)');
grid on;
xlabel('Time (s)');
title(sprintf('Elbow X tracking error (target %.3f m)', target_x));
