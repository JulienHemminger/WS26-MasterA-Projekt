%% Simulate and compare the actual fingertip path with its reference
% Define t, x_ref, y_ref, and theta1/theta2/theta3 in the workspace first.
% Positions are relative to the shoulder and angles are in radians.

validateattributes(t, {'numeric'}, {'real', 'finite', 'vector', 'nonempty'});
validateattributes(x_ref, {'numeric'}, {'real', 'finite', 'vector', 'nonempty'});
validateattributes(y_ref, {'numeric'}, {'real', 'finite', 'vector', 'nonempty'});
validateattributes(theta1, {'numeric'}, {'real', 'finite', 'vector', 'nonempty'});
validateattributes(theta2, {'numeric'}, {'real', 'finite', 'vector', 'nonempty'});
validateattributes(theta3, {'numeric'}, {'real', 'finite', 'vector', 'nonempty'});
if ~isequal(size(t), size(x_ref), size(y_ref), ...
        size(theta1), size(theta2), size(theta3))
    error('plot_trajectory_tracking:ReferenceSizeMismatch', ...
        't, x_ref, y_ref, and all joint references must have the same size.');
end

t_ref = t(:);
x_ref = x_ref(:);
y_ref = y_ref(:);
theta1_ref = theta1(:);
theta2_ref = theta2(:);
theta3_ref = theta3(:);
fprintf(['Reference joint ranges [rad]: shoulder=[%.3f, %.3f], ' ...
    'elbow=[%.3f, %.3f], wrist=[%.3f, %.3f].\n'], ...
    min(theta1_ref), max(theta1_ref), min(theta2_ref), max(theta2_ref), ...
    min(theta3_ref), max(theta3_ref));

setup_trajectory_controller;
fprintf('Reference: %d samples, t=[%.3f, %.3f] s, x=[%.4f, %.4f] m, y=[%.4f, %.4f] m.\n', ...
    numel(t_ref), t_ref(1), t_ref(end), min(x_ref), max(x_ref), ...
    min(y_ref), max(y_ref));
simulationOutput = sim(model, 'ReturnWorkspaceOutputs', 'on');
activationNames = {'u_MEE_shoulder', 'u_MEF_shoulder', ...
    'u_MEE_elbow', 'u_MEF_elbow', 'u_MEE_wrist', 'u_MEF_wrist'};
activationStats = zeros(numel(activationNames), 5);
activationTimes = cell(numel(activationNames), 1);
activationValuesByMuscle = cell(numel(activationNames), 1);
for k = 1:numel(activationNames)
    activation = simulationOutput.get(activationNames{k});
    activationValues = activation.Data(:);
    activationTimes{k} = activation.Time(:);
    activationValuesByMuscle{k} = activationValues;
    activationStats(k, :) = [min(activationValues), max(activationValues), ...
        mean(activationValues), 100 * mean(activationValues <= 1e-3), ...
        100 * mean(activationValues >= 1 - 1e-3)];
end
fprintf('Muscle activation mean [min,max], lower/upper limit occupancy:\n');
jointNames = {'shoulder', 'elbow', 'wrist'};
for k = 1:numel(jointNames)
    meeStats = activationStats(2 * k - 1, :);
    mefStats = activationStats(2 * k, :);
    fprintf(['  %-8s MEE %.3f [%.3f,%.3f] %.1f/%.1f%%; ' ...
        'MEF %.3f [%.3f,%.3f] %.1f/%.1f%%\n'], ...
        jointNames{k}, meeStats(3), meeStats(1), meeStats(2), ...
        meeStats(4), meeStats(5), mefStats(3), mefStats(1), ...
        mefStats(2), mefStats(4), mefStats(5));
end

shoulder = simulationOutput.q1;
elbow = simulationOutput.q2;
wrist = simulationOutput.qWrist;
t_shoulder = shoulder.Time(:);
t_elbow = elbow.Time(:);
t_wrist = wrist.Time(:);

startTime = max([t_ref(1), t_shoulder(1), t_elbow(1), t_wrist(1)]);
endTime = min([t_ref(end), t_shoulder(end), t_elbow(end), t_wrist(end)]);
validSamples = t_shoulder >= startTime & t_shoulder <= endTime;
t_sim = t_shoulder(validSamples);
if numel(t_sim) < 2
    error('plot_trajectory_tracking:InsufficientOverlap', ...
        'Simulation and reference must overlap for at least two samples.');
end

theta1_sim = shoulder.Data(validSamples);
theta1_sim = theta1_sim(:);
theta2_sim = interp1(t_elbow, elbow.Data(:), t_sim, 'linear');
theta3_sim = interp1(t_wrist, wrist.Data(:), t_sim, 'linear');
theta1_ref_sim = interp1(t_ref, theta1_ref, t_sim, 'linear');
theta2_ref_sim = interp1(t_ref, theta2_ref, t_sim, 'linear');
theta3_ref_sim = interp1(t_ref, theta3_ref, t_sim, 'linear');
if any(~isfinite([theta1_sim; theta2_sim; theta3_sim; ...
        theta1_ref_sim; theta2_ref_sim; theta3_ref_sim]))
    error('plot_trajectory_tracking:NonfiniteJointAngles', ...
        'Simulation or reference joint angles contain non-finite values.');
end
fprintf(['Simulation: %d overlapping samples, t=[%.3f, %.3f] s; ' ...
    'joint ranges [rad] shoulder=[%.3f, %.3f], elbow=[%.3f, %.3f], ' ...
    'wrist=[%.3f, %.3f].\n'], ...
    numel(t_sim), t_sim(1), t_sim(end), ...
    min(theta1_sim), max(theta1_sim), min(theta2_sim), max(theta2_sim), ...
    min(theta3_sim), max(theta3_sim));
fprintf(['Joint-angle RMS errors [deg]: shoulder %.3f, elbow %.3f, ' ...
    'wrist %.3f.\n'], ...
    rad2deg(sqrt(mean((theta1_sim - theta1_ref_sim).^2))), ...
    rad2deg(sqrt(mean((theta2_sim - theta2_ref_sim).^2))), ...
    rad2deg(sqrt(mean((theta3_sim - theta3_ref_sim).^2))));

% Forward kinematics using the model's upper-arm, forearm, and hand lengths.
L1 = 0.335;
L2 = 0.263;
L3 = 0.18;
handAngle = theta1_sim + theta2_sim + theta3_sim;
x_sim = L1 .* sin(theta1_sim) + ...
    L2 .* sin(theta1_sim + theta2_sim) + ...
    L3 .* sin(handAngle);
y_sim = -L1 .* cos(theta1_sim) - ...
    L2 .* cos(theta1_sim + theta2_sim) - ...
    L3 .* cos(handAngle);

x_ref_sim = interp1(t_ref, x_ref, t_sim, 'linear');
y_ref_sim = interp1(t_ref, y_ref, t_sim, 'linear');
positionError = hypot(x_sim - x_ref_sim, y_sim - y_ref_sim);
if any(~isfinite(positionError))
    error('plot_trajectory_tracking:NonfinitePosition', ...
        'The simulated fingertip position or tracking error is non-finite.');
end
rmsXError = sqrt(mean((x_sim - x_ref_sim).^2));
rmsYError = sqrt(mean((y_sim - y_ref_sim).^2));
rmsPositionError = sqrt(mean(positionError.^2));
[peakPositionError, peakErrorIndex] = max(positionError);
trackingData = table(t_sim, x_ref_sim, y_ref_sim, x_sim, y_sim, ...
    rad2deg(theta1_ref_sim), rad2deg(theta1_sim), ...
    rad2deg(theta2_ref_sim), rad2deg(theta2_sim), ...
    rad2deg(theta3_ref_sim), rad2deg(theta3_sim), positionError, ...
    'VariableNames', {'Time_s', 'Xref_m', 'Yref_m', 'Xsim_m', 'Ysim_m', ...
    'ShoulderRef_deg', 'ShoulderSim_deg', 'ElbowRef_deg', 'ElbowSim_deg', ...
    'WristRef_deg', 'WristSim_deg', 'Error_m'});

fprintf(['Position RMS: x=%.6g m, y=%.6g m, Euclidean=%.6g m. ' ...
    'Peak=%.6g m at %.4f s; start=%.6g m; end=%.6g m.\n'], ...
    rmsXError, rmsYError, rmsPositionError, peakPositionError, ...
    t_sim(peakErrorIndex), positionError(1), positionError(end));
fprintf(['Position ranges [m]: reference x=[%.4f, %.4f], y=[%.4f, %.4f]; ' ...
    'simulation x=[%.4f, %.4f], y=[%.4f, %.4f].\n'], ...
    min(x_ref_sim), max(x_ref_sim), min(y_ref_sim), max(y_ref_sim), ...
    min(x_sim), max(x_sim), min(y_sim), max(y_sim));
phasePercent = [0, 25, 50, 75, 100];
phaseIndices = zeros(size(phasePercent));
for k = 1:numel(phasePercent)
    phaseTime = t_sim(1) + (phasePercent(k) / 100) * ...
        (t_sim(end) - t_sim(1));
    [~, phaseIndices(k)] = min(abs(t_sim - phaseTime));
end
fprintf('Cycle checkpoints (ref -> sim; angles in degrees):\n');
for k = 1:numel(phaseIndices)
    i = phaseIndices(k);
    fprintf(['  %3d%% t=%.3f: xy (%.3f,%.3f)->(%.3f,%.3f) m, ' ...
        'shoulder %.1f->%.1f, elbow %.1f->%.1f; error=%.3f m\n'], ...
        phasePercent(k), t_sim(i), x_ref_sim(i), y_ref_sim(i), ...
        x_sim(i), y_sim(i), rad2deg(theta1_ref_sim(i)), ...
        rad2deg(theta1_sim(i)), rad2deg(theta2_ref_sim(i)), ...
        rad2deg(theta2_sim(i)), positionError(i));
end
fprintf('MEE/MEF activation at those checkpoints (shoulder, elbow, wrist):\n');
for k = 1:numel(phaseIndices)
    sampleTime = t_sim(phaseIndices(k));
    phaseActivation = zeros(1, numel(activationNames));
    for j = 1:numel(activationNames)
        [~, activationIndex] = min(abs(activationTimes{j} - sampleTime));
        phaseActivation(j) = activationValuesByMuscle{j}(activationIndex);
    end
    fprintf(['  %3d%%: shoulder %.2f/%.2f, elbow %.2f/%.2f, ' ...
        'wrist %.2f/%.2f\n'], ...
        phasePercent(k), phaseActivation(1), phaseActivation(2), ...
        phaseActivation(3), phaseActivation(4), phaseActivation(5), ...
        phaseActivation(6));
end

figure('Name', 'Fingertip trajectory tracking');
subplot(1, 2, 1);
plot(x_ref, y_ref, 'k--', 'LineWidth', 1.2);
hold on;
plot(x_sim, y_sim, 'b-', 'LineWidth', 1.2);
plot(x_ref(1), y_ref(1), 'ko', 'MarkerFaceColor', 'k');
plot(x_sim(1), y_sim(1), 'bo', 'MarkerFaceColor', 'b');
axis equal;
grid on;
xlabel('x relative to shoulder (m)');
ylabel('y relative to shoulder (m)');
legend('Reference', 'Simulated', 'Location', 'best');
title(sprintf('Fingertip path (RMS error %.4g m)', rmsPositionError));

subplot(1, 2, 2);
plot(t_sim, positionError, 'LineWidth', 1.2);
grid on;
xlabel('Time (s)');
ylabel('Position error (m)');
title('Tracking error');

figure('Name', 'Joint angle tracking');
jointReferences = {theta1_ref_sim, theta2_ref_sim, theta3_ref_sim};
jointSimulated = {theta1_sim, theta2_sim, theta3_sim};
jointNames = {'Shoulder', 'Elbow', 'Wrist'};
for k = 1:3
    subplot(3, 1, k);
    plot(t_sim, rad2deg(jointReferences{k}), 'k--', ...
        t_sim, rad2deg(jointSimulated{k}), 'b-', 'LineWidth', 1.1);
    grid on;
    ylabel([jointNames{k} ' (deg)']);
    if k == 1
        legend('Reference', 'Simulated', 'Location', 'best');
    end
end
xlabel('Time (s)');
