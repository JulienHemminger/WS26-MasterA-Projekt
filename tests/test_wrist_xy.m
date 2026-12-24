% Run wrist XY control and report IK and measured pose diagnostics.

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
[elbow_time_x, elbow_x] = extract_logged_signal( ...
    simulation_output.get('elbow_x_global'));
[elbow_time_y, elbow_y] = extract_logged_signal( ...
    simulation_output.get('elbow_y_global'));
[shoulder_time_x, shoulder_x] = extract_logged_signal( ...
    simulation_output.get('shoulder_x_global'));
[shoulder_time_y, shoulder_y] = extract_logged_signal( ...
    simulation_output.get('shoulder_y_global'));
[wrist_time_x, wrist_x] = extract_logged_signal( ...
    simulation_output.get('wrist_x_global'));
[wrist_time_y, wrist_y] = extract_logged_signal( ...
    simulation_output.get('wrist_y_global'));
[effort_time, elbow_effort] = extract_logged_signal( ...
    simulation_output.get('wrist_xy_elbow_effort'));
[limited_effort_time, elbow_effort_limited] = extract_logged_signal( ...
    simulation_output.get('wrist_xy_elbow_effort_limited'));
[ee_excitation_time, ee_excitation] = extract_logged_signal( ...
    simulation_output.get('wrist_xy_ee_excitation'));
[ef_excitation_time, ef_excitation] = extract_logged_signal( ...
    simulation_output.get('wrist_xy_ef_excitation'));
if numel(wrist_time_x) ~= numel(wrist_time_y) || ...
        any(wrist_time_x ~= wrist_time_y)
    error('Global wrist X and Y samples must have matching timestamps.');
end

target_x = evalin('base', 'wrist_x_target');
target_y = evalin('base', 'wrist_y_target');
[ik_shoulder, ik_elbow, minimum_error, ik_elbow_position, ...
    ik_wrist_position] = solve_wrist_target_xy(target_x, target_y);
configured_shoulder = evalin('base', 'wrist_xy_shoulder_target');
configured_elbow = evalin('base', 'wrist_xy_elbow_target');
if abs(wrap_angle(configured_shoulder - ik_shoulder)) > 1e-10 || ...
        abs(wrap_angle(configured_elbow - ik_elbow)) > 1e-10
    error('Configured wrist targets do not match the IK solution.');
end

tracking_error = hypot(wrist_x - target_x, wrist_y - target_y);
sample_indices = unique(round(linspace(1, numel(wrist_time_x), ...
    min(20, numel(wrist_time_x)))));
fprintf('\nWrist XY target and IK solution:\n');
fprintf('  Target:                (%+.6f, %+.6f) m\n', target_x, target_y);
fprintf('  Shoulder angle:        %+.6f rad (%+.2f deg)\n', ...
    ik_shoulder, rad2deg(ik_shoulder));
fprintf('  Elbow angle:           %+.6f rad (%+.2f deg)\n', ...
    ik_elbow, rad2deg(ik_elbow));
fprintf('  IK elbow position:     (%+.6f, %+.6f) m\n', ...
    ik_elbow_position(1), ik_elbow_position(2));
fprintf('  IK wrist position:     (%+.6f, %+.6f) m\n', ...
    ik_wrist_position(1), ik_wrist_position(2));
fprintf('  Closest possible error: %.6f m\n\n', minimum_error);

fprintf('Wrist XY tracking samples:\n');
fprintf('%10s %14s %14s %14s %14s %14s\n', ...
    'Time (s)', 'Wrist X (m)', 'Target X (m)', ...
    'Wrist Y (m)', 'Target Y (m)', 'Error (m)');
for i = 1:numel(sample_indices)
    sample = sample_indices(i);
    fprintf('%10.4f %+14.6f %+14.6f %+14.6f %+14.6f %14.6f\n', ...
        wrist_time_x(sample), wrist_x(sample), target_x, ...
        wrist_y(sample), target_y, tracking_error(sample));
end

diagnostic_times = [3, 5];
for i = 1:numel(diagnostic_times)
    diagnostic_time = diagnostic_times(i);
    positions = [elbow_time_x(1), elbow_time_y(1), ...
        shoulder_time_x(1), shoulder_time_y(1), ...
        wrist_time_x(1), wrist_time_y(1), effort_time(1), ...
        limited_effort_time(1), ee_excitation_time(1), ef_excitation_time(1); ...
        elbow_time_x(end), elbow_time_y(end), ...
        shoulder_time_x(end), shoulder_time_y(end), ...
        wrist_time_x(end), wrist_time_y(end), effort_time(end), ...
        limited_effort_time(end), ee_excitation_time(end), ef_excitation_time(end)];
    if diagnostic_time < max(positions(1, :)) || ...
            diagnostic_time > min(positions(2, :))
        error('The simulation logs do not cover the requested diagnostic time %.1f s.', ...
            diagnostic_time);
    end

    measured_elbow_x = interp1(elbow_time_x, elbow_x, diagnostic_time, 'linear');
    measured_elbow_y = interp1(elbow_time_y, elbow_y, diagnostic_time, 'linear');
    measured_shoulder_x = interp1(shoulder_time_x, shoulder_x, diagnostic_time, 'linear');
    measured_shoulder_y = interp1(shoulder_time_y, shoulder_y, diagnostic_time, 'linear');
    measured_wrist_x = interp1(wrist_time_x, wrist_x, diagnostic_time, 'linear');
    measured_wrist_y = interp1(wrist_time_y, wrist_y, diagnostic_time, 'linear');
    measured_effort = interp1(effort_time, elbow_effort, diagnostic_time, 'linear');
    measured_limited_effort = interp1(limited_effort_time, ...
        elbow_effort_limited, diagnostic_time, 'linear');
    measured_ee_excitation = interp1(ee_excitation_time, ...
        ee_excitation, diagnostic_time, 'linear');
    measured_ef_excitation = interp1(ef_excitation_time, ...
        ef_excitation, diagnostic_time, 'linear');

    upper_x = measured_elbow_x - measured_shoulder_x;
    upper_y = measured_elbow_y - measured_shoulder_y;
    lower_x = measured_wrist_x - measured_elbow_x;
    lower_y = measured_wrist_y - measured_elbow_y;
    measured_shoulder_angle = atan2(upper_x, -upper_y);
    measured_elbow_angle = atan2(upper_x * lower_y - upper_y * lower_x, ...
        upper_x * lower_x + upper_y * lower_y);
    measured_error = hypot(measured_wrist_x - target_x, ...
        measured_wrist_y - target_y);
    shoulder_angle_error = wrap_angle(measured_shoulder_angle - ik_shoulder);
    elbow_angle_error = wrap_angle(measured_elbow_angle - ik_elbow);
    ik_is_exact = minimum_error <= 1e-8;
    shoulder_in_limits = measured_shoulder_angle >= -pi / 2 - 1e-6 && ...
        measured_shoulder_angle <= pi / 2 + 1e-6;
    elbow_in_limits = measured_elbow_angle >= -1e-6 && ...
        measured_elbow_angle <= 5 * pi / 6 + 1e-6;

    fprintf('\n=== Wrist IK diagnostic at t = %.1f s ===\n', diagnostic_time);
    fprintf('IK reachability: %s (closest feasible residual %.6f m)\n', ...
        ternary(ik_is_exact, 'exact target', 'joint-limit constrained'), ...
        minimum_error);
    fprintf('IK target angles: shoulder %+.5f rad, elbow %+.5f rad\n', ...
        ik_shoulder, ik_elbow);
    fprintf('Measured shoulder: (%+.5f, %+.5f) m\n', ...
        measured_shoulder_x, measured_shoulder_y);
    fprintf('Measured elbow:    (%+.5f, %+.5f) m\n', ...
        measured_elbow_x, measured_elbow_y);
    fprintf('Measured wrist:    (%+.5f, %+.5f) m\n', ...
        measured_wrist_x, measured_wrist_y);
    fprintf('Measured angles:   shoulder %+.5f rad, elbow %+.5f rad\n', ...
        measured_shoulder_angle, measured_elbow_angle);
    fprintf('Angle errors:      shoulder %+.5f rad, elbow %+.5f rad\n', ...
        shoulder_angle_error, elbow_angle_error);
    fprintf('Elbow command:     raw %+.5f, limited %+.5f\n', ...
        measured_effort, measured_limited_effort);
    fprintf('Elbow excitation:  EE %.5f, EF %.5f\n', ...
        measured_ee_excitation, measured_ef_excitation);
    fprintf('Position error:    %.6f m (%.6f m above IK residual)\n', ...
        measured_error, measured_error - minimum_error);
    fprintf('Measured joint limits: shoulder %s, elbow %s\n', ...
        ternary(shoulder_in_limits, 'PASS', 'OUT OF RANGE'), ...
        ternary(elbow_in_limits, 'PASS', 'OUT OF RANGE'));
end

figure;
plot(wrist_time_x, tracking_error, 'LineWidth', 1.5);
hold on;
plot([wrist_time_x(1), wrist_time_x(end)], ...
    [minimum_error, minimum_error], '--', 'LineWidth', 1);
hold off;
grid on;
xlabel('Time (s)');
ylabel('Euclidean wrist position error (m)');
legend('Measured tracking error', 'Closest feasible IK residual', ...
    'Location', 'best');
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
    error('Unsupported logged position format: %s.', class(logged_signal));
end
time = time(:);
position = position(:);
if numel(time) ~= numel(position)
    error('Position samples and timestamps must have matching lengths.');
end
end

function angle = wrap_angle(angle)
angle = atan2(sin(angle), cos(angle));
end

function output = ternary(condition, true_value, false_value)
if condition
    output = true_value;
else
    output = false_value;
end
end
