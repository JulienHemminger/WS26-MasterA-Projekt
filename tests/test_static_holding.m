% Simulate the current model for three seconds and report joint-coordinate drift.
% The current model logs q1 and q2 only; it does not expose muscle activations
% or the complete 14-muscle equilibrium map.
project_root = fileparts(fileparts(mfilename('fullpath')));
model_name = 'TwoSegmentArm_Musclesr2020a';
addpath(fullfile(project_root, 'src'));
addpath(fullfile(project_root, 'src', 'init_muscles'));
addpath(fullfile(project_root, 'models'));

run(fullfile(project_root, 'src', 'init.m'));

% Keep the run free of the configured perturbations.
perturbation_start_time = 4;
perturbation_end_time = 5;
perturbation_onset = 4;
perturbation_stop = 5;
perturbation_magnitude = 0;

model_path = fullfile(project_root, 'models', [model_name, '.slx']);
model_cleanup = [];
if bdIsLoaded(model_name)
    loaded_model_path = get_param(model_name, 'FileName');
    if ~strcmpi(loaded_model_path, model_path)
        error('test_static_holding:WrongModelLoaded', ...
            'A different model named %s is already loaded.', model_name);
    end
else
    load_system(model_path);
    model_cleanup = onCleanup(@() close_system(model_name, 0));
end
simulation_output = sim(model_name, 'StopTime', '3');

[time_q1, q1] = read_joint_signal(simulation_output, 'q1');
[time_q2, q2] = read_joint_signal(simulation_output, 'q2');
if size(q1, 2) ~= 1 || size(q2, 2) ~= 1
    error('test_static_holding:InvalidJointSignalDimensions', ...
        'The q1 and q2 outputs must each contain one joint coordinate.');
end
if numel(time_q1) < 2 || numel(time_q2) < 2
    error('test_static_holding:IncompleteSimulation', ...
        'The model output must contain multiple samples over the requested run.');
end
if numel(time_q1) ~= numel(time_q2) || ...
        max(abs(time_q1(:) - time_q2(:))) > 1e-10
    error('test_static_holding:InconsistentTimeVectors', ...
        'The q1 and q2 outputs must use the same time vector.');
end
if time_q1(end) < 3
    error('test_static_holding:IncompleteSimulation', ...
        'The model output did not reach the requested three-second stop time.');
end

joint_drift = abs([q1(end, :); q2(end, :)] - [q1(1, :); q2(1, :)]);
fprintf('Absolute q1 drift at 3 s: %s\n', mat2str(joint_drift(1, :)));
fprintf('Absolute q2 drift at 3 s: %s\n', mat2str(joint_drift(2, :)));

figure;
subplot(2, 1, 1);
plot(time_q1, q1);
xlabel('Time (s)');
ylabel('q1');
title('Shoulder joint coordinate');
grid on;

subplot(2, 1, 2);
plot(time_q2, q2);
xlabel('Time (s)');
ylabel('q2');
title('Elbow joint coordinate');
grid on;

if ~isempty(model_cleanup)
    clear model_cleanup;
end

function [time, values] = read_joint_signal(simulation_output, signal_name)
    signal = simulation_output.get(signal_name);
    if isa(signal, 'Simulink.SimulationData.Dataset')
        if numElements(signal) ~= 1
            error('test_static_holding:UnexpectedDatasetSize', ...
                'The %s output dataset must contain exactly one signal.', signal_name);
        end
        signal = signal.getElement(1);
    end
    if isa(signal, 'Simulink.SimulationData.Signal')
        signal = signal.Values;
    end

    if isa(signal, 'timeseries')
        time = signal.Time;
        values = signal.Data;
    elseif isstruct(signal) && isfield(signal, 'time') && ...
            isfield(signal, 'signals') && isfield(signal.signals, 'values')
        time = signal.time;
        values = signal.signals.values;
    elseif isnumeric(signal) && size(signal, 2) >= 2
        time = signal(:, 1);
        values = signal(:, 2:end);
    elseif isnumeric(signal) && isvector(signal)
        time = simulation_output.get('tout');
        if ~isnumeric(time) || numel(time) ~= numel(signal)
            error('test_static_holding:MissingTimeVector', ...
                'The %s output is a value vector without an aligned simulation time vector.', ...
                signal_name);
        end
        time = time(:);
        values = signal(:);
    else
        error('test_static_holding:UnsupportedSignalFormat', ...
            'The %s output has unsupported To Workspace format class %s.', ...
            signal_name, class(signal));
    end

    time = time(:);
    values = squeeze(values);
    if size(values, 1) ~= numel(time) || any(~isfinite(values(:)))
        error('test_static_holding:InvalidSignalData', ...
            'The %s output must contain finite values aligned with its time vector.', ...
            signal_name);
    end
end
