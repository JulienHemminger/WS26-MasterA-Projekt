%% Forward simulation smoke test for the two-segment arm
% Run from any folder. The fingertip coordinates are relative to the shoulder
% joint, in the model's x-y plane.

projectRoot = fileparts(mfilename('fullpath'));
addpath(fullfile(projectRoot, 'src'), ...
    fullfile(projectRoot, 'src', 'init_muscles'), ...
    fullfile(projectRoot, 'models'));

init;

% Constant feedforward muscle stimulation.
u_open_MEE = 0.2;
u_open_MEF = 0.5;
mode_MEE = 1;
mode_MEF = 1;

model = 'TwoSegmentArm_Musclesr2020a';
modelFile = fullfile(projectRoot, 'models', [model '.slx']);
wasLoaded = bdIsLoaded(model);
load_system(modelFile);

workspaceBlocks = {[model '/To Workspace'], [model '/To Workspace1']};
originalFormats = cell(size(workspaceBlocks));
wristLogBlock = [model '/ForwardSimulationWristLog'];
assert(getSimulinkBlockHandle(wristLogBlock) == -1, ...
    'A block named ForwardSimulationWristLog already exists in the model.');
cleanup = onCleanup(@() restoreModel( ...
    model, wasLoaded, workspaceBlocks, originalFormats, wristLogBlock));

for k = 1:numel(workspaceBlocks)
    originalFormats{k} = get_param(workspaceBlocks{k}, 'SaveFormat');
    set_param(workspaceBlocks{k}, 'SaveFormat', 'Timeseries');
end

% The model already logs shoulder and elbow positions. Add a temporary sink
% for the wrist position signal; cleanup restores the loaded model afterward.
add_block('simulink/Sinks/To Workspace', wristLogBlock, ...
    'VariableName', 'qWrist', ...
    'SaveFormat', 'Timeseries', ...
    'Position', [1260 490 1380 520]);
add_line(model, 'PS-Simulink Converter4/1', ...
    'ForwardSimulationWristLog/1', 'autorouting', 'on');

simulationOutput = sim(model, ...
    'StopTime', '2', ...
    'ReturnWorkspaceOutputs', 'on');

qShoulder = simulationOutput.q1;
qElbow = simulationOutput.q2;
qWrist = simulationOutput.qWrist;

time = qShoulder.Time;
shoulderAngle = qShoulder.Data(:);
elbowAngle = interp1(qElbow.Time, qElbow.Data(:), time, 'linear');
wristAngle = interp1(qWrist.Time, qWrist.Data(:), time, 'linear');

assert(all(isfinite([time(:); shoulderAngle; elbowAngle; wristAngle])), ...
    'Simulation produced non-finite times or joint angles.');
assert(time(1) <= 1e-9 && time(end) >= 2 - 1e-9, ...
    'Simulation output does not cover the requested 2-second interval.');

% Check that joint positions remain within the model's mechanical limits,
% allowing a small tolerance for the compliant limit elements.
limitTolerance = deg2rad(1);
assert(all(shoulderAngle >= deg2rad(-90) - limitTolerance & ...
    shoulderAngle <= deg2rad(200) + limitTolerance), ...
    'Shoulder angle exceeded its mechanical limits.');
assert(all(elbowAngle >= -limitTolerance & ...
    elbowAngle <= 2.45 + limitTolerance), ...
    'Elbow angle exceeded its mechanical limits.');
assert(all(wristAngle >= deg2rad(-80) - limitTolerance & ...
    wristAngle <= deg2rad(80) + limitTolerance), ...
    'Wrist angle exceeded its mechanical limits.');

% Segment lengths are taken from the model geometry (metres).
upperArmLength = 0.335;
lowerArmLength = 0.263;
handLength = 0.18;

handAngle = shoulderAngle + elbowAngle + wristAngle;
xTip = upperArmLength .* sin(shoulderAngle) + ...
    lowerArmLength .* sin(shoulderAngle + elbowAngle) + ...
    handLength .* sin(handAngle);
yTip = -upperArmLength .* cos(shoulderAngle) - ...
    lowerArmLength .* cos(shoulderAngle + elbowAngle) - ...
    handLength .* cos(handAngle);

assert(all(isfinite([xTip; yTip])), ...
    'Fingertip position contains non-finite values.');

jointAngles = table(time, rad2deg(shoulderAngle), ...
    rad2deg(elbowAngle), rad2deg(wristAngle), ...
    'VariableNames', {'Time_s', 'Shoulder_deg', 'Elbow_deg', 'Wrist_deg'});
fingertipPosition = table(time, xTip, yTip, ...
    'VariableNames', {'Time_s', 'X_m', 'Y_m'});

fprintf('Simulation completed for %.2f seconds (%d samples).\n', ...
    time(end), numel(time));
fprintf('Joint angles and fingertip coordinates are finite and within limits.\n');
fprintf(['Maximum sample-to-sample joint changes: shoulder %.3g deg, ' ...
    'elbow %.3g deg, wrist %.3g deg.\n'], ...
    max(abs(diff(rad2deg(shoulderAngle)))), ...
    max(abs(diff(rad2deg(elbowAngle)))), ...
    max(abs(diff(rad2deg(wristAngle)))));

figure('Name', 'Forward simulation smoke test');
subplot(1, 2, 1);
plot(time, rad2deg(shoulderAngle), ...
    time, rad2deg(elbowAngle), ...
    time, rad2deg(wristAngle), 'LineWidth', 1.2);
grid on;
xlabel('Time (s)');
ylabel('Joint angle (deg)');
legend('Shoulder', 'Elbow', 'Wrist', 'Location', 'best');
title('Joint angles');

subplot(1, 2, 2);
plot(xTip, yTip, 'LineWidth', 1.2);
grid on;
axis equal;
xlabel('x relative to shoulder (m)');
ylabel('y relative to shoulder (m)');
title('Fingertip trajectory');

clear cleanup;

function restoreModel(model, wasLoaded, workspaceBlocks, originalFormats, wristLogBlock)
    if getSimulinkBlockHandle(wristLogBlock) ~= -1
        delete_block(wristLogBlock);
    end
    for k = 1:numel(workspaceBlocks)
        if getSimulinkBlockHandle(workspaceBlocks{k}) ~= -1
            if ~isempty(originalFormats{k})
                set_param(workspaceBlocks{k}, 'SaveFormat', originalFormats{k});
            end
        end
    end
    if ~wasLoaded && bdIsLoaded(model)
        close_system(model, 0);
    end
end
