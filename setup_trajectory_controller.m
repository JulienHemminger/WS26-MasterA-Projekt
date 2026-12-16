%% Prepare the Simulink reflex controllers for joint-angle references
% Define t, theta1, theta2, and theta3 in the workspace first. Angles are in
% radians; theta1, theta2, and theta3 refer to shoulder, elbow, and wrist.
% This converts the controller lambda blocks in memory; the model file is
% not saved, so rerun this script after reopening the model.

if ~exist('t', 'var') || ~exist('theta1', 'var') || ...
        ~exist('theta2', 'var') || ~exist('theta3', 'var')
    error('setup_trajectory_controller:MissingReference', ...
        'Define t and all three joint references before running setup.');
end
validateattributes(t, {'numeric'}, {'real', 'finite', 'vector', 'nonempty'});
validateattributes(theta1, {'numeric'}, ...
    {'real', 'finite', 'vector', 'nonempty'});
validateattributes(theta2, {'numeric'}, ...
    {'real', 'finite', 'vector', 'nonempty'});
validateattributes(theta3, {'numeric'}, ...
    {'real', 'finite', 'vector', 'nonempty'});
if any([numel(theta1), numel(theta2), numel(theta3)] ~= numel(t)) || ...
        t(1) ~= 0 || any(diff(t(:)) <= 0)
    error('setup_trajectory_controller:InvalidReference', ...
        'All references must match t; t must start at zero and increase.');
end

projectRoot = fileparts(mfilename('fullpath'));
addpath(fullfile(projectRoot, 'src'), ...
    fullfile(projectRoot, 'src', 'init_muscles'), ...
    fullfile(projectRoot, 'models'));
init;

expectedSize = [numel(t), 2];
lambdaData = {lambda_MEE_shoulder_ws, lambda_MEF_shoulder_ws, ...
    lambda_MEE_elbow_ws, lambda_MEF_elbow_ws, ...
    lambda_MEE_wrist_ws, lambda_MEF_wrist_ws};
if any(~cellfun(@(values) isequal(size(values), expectedSize), lambdaData))
    error('setup_trajectory_controller:InvalidLambdaData', ...
        'Each joint-specific target must be an N-by-2 [time, value] matrix.');
end
if any(~cellfun(@(values) all(isfinite(values(:))), lambdaData)) || ...
        any(~cellfun(@(values) isequal(values(:, 1), t(:)), lambdaData))
    error('setup_trajectory_controller:InvalidLambdaSamples', ...
        'Each lambda time series must be finite and use the reference time vector.');
end
if ~isscalar(lambda_MEE) || ~isscalar(lambda_MEF)
    error('setup_trajectory_controller:NonScalarControllerDefaults', ...
        'Shared controller defaults must remain scalar.');
end
fprintf('Prepared joint-specific reflex targets: %d samples over %.3f s.\n', ...
    numel(t), t(end));
fprintf(['MEE ranges [m] shoulder/elbow/wrist: ' ...
    '[%.4f, %.4f] / [%.4f, %.4f] / [%.4f, %.4f].\n'], ...
    min(lambda_MEE_shoulder_ws(:, 2)), max(lambda_MEE_shoulder_ws(:, 2)), ...
    min(lambda_MEE_elbow_ws(:, 2)), max(lambda_MEE_elbow_ws(:, 2)), ...
    min(lambda_MEE_wrist_ws(:, 2)), max(lambda_MEE_wrist_ws(:, 2)));
fprintf(['MEF ranges [m] shoulder/elbow/wrist: ' ...
    '[%.4f, %.4f] / [%.4f, %.4f] / [%.4f, %.4f].\n'], ...
    min(lambda_MEF_shoulder_ws(:, 2)), max(lambda_MEF_shoulder_ws(:, 2)), ...
    min(lambda_MEF_elbow_ws(:, 2)), max(lambda_MEF_elbow_ws(:, 2)), ...
    min(lambda_MEF_wrist_ws(:, 2)), max(lambda_MEF_wrist_ws(:, 2)));
fprintf('Scalar Constant-block defaults: MEE=%.4f m, MEF=%.4f m.\n', ...
    lambda_MEE, lambda_MEF);
fprintf('Feedforward excitation defaults: MEE=%.3f, MEF=%.3f.\n', ...
    u_open_MEE, u_open_MEF);
fprintf('Reflex gains: k_MEE=%.1f, k_MEF=%.1f.\n', k_MEE, k_MEF);
fprintf(['Joint reflex gains [1/m] shoulder MEE/MEF=%.1f/%.1f, ' ...
    'elbow=%.1f/%.1f, wrist=%.1f/%.1f.\n'], ...
    k_MEE_shoulder, k_MEF_shoulder, k_MEE_elbow, k_MEF_elbow, ...
    k_MEE_wrist, k_MEF_wrist);
fprintf(['MEF feedforward excitation shoulder/elbow/wrist=%.2f/%.2f/%.2f.\n'], ...
    u_open_MEF_shoulder, u_open_MEF_elbow, u_open_MEF_wrist);

model = 'TwoSegmentArm_Musclesr2020a';
load_system(fullfile(projectRoot, 'models', [model '.slx']));
if ~bdIsLoaded('simulink')
    load_system('simulink');
end
if getSimulinkBlockHandle('simulink/Sources/From Workspace') == -1
    error('setup_trajectory_controller:MissingFromWorkspaceBlock', ...
        'Could not load Simulink Sources/From Workspace.');
end
set_param(model, 'StopTime', num2str(t(end), 17));

jointLogBlocks = {[model '/To Workspace'], [model '/To Workspace1']};
for k = 1:numel(jointLogBlocks)
    set_param(jointLogBlocks{k}, 'SaveFormat', 'Timeseries');
end

% Log the wrist angle from its existing sensor output for fingertip FK.
wristLogBlock = [model '/ForwardSimulationWristLog'];
if getSimulinkBlockHandle(wristLogBlock) == -1
    add_block('simulink/Sinks/To Workspace', wristLogBlock, ...
        'VariableName', 'qWrist', ...
        'SaveFormat', 'Timeseries', ...
        'Position', [1260 490 1380 520]);
else
    if ~strcmp(get_param(wristLogBlock, 'VariableName'), 'qWrist')
        error('setup_trajectory_controller:WristLogNameConflict', ...
            'The wrist logging block already exists with a different variable name.');
    end
    set_param(wristLogBlock, 'SaveFormat', 'Timeseries');
end
lineHandles = get_param(wristLogBlock, 'LineHandles');
if lineHandles.Inport == -1
    add_line(model, 'PS-Simulink Converter4/1', ...
        'ForwardSimulationWristLog/1', 'autorouting', 'on');
end

% Each joint group has separate flexor and extensor controllers.
configureMuscleGroup([model '/Muscles Shoulder'], 'shoulder');
configureMuscleGroup([model '/Muscles Underarm'], 'elbow');
configureMuscleGroup([model '/Muscles Hand'], 'wrist');

function configureMuscleGroup(muscleGroupPath, jointName)
    flexorControllerPath = [muscleGroupPath '/Subsystem1'];
    extensorControllerPath = [muscleGroupPath '/Subsystem2'];
    configureLambdaBlock(flexorControllerPath, ...
        'lambda_MEF', ['lambda_MEF_' jointName '_ws']);
    configureLambdaBlock(flexorControllerPath, ...
        'lambda_MEF1', ['lambda_MEF_' jointName '_ws']);
    configureLambdaBlock(extensorControllerPath, ...
        'lambda_MEE', ['lambda_MEE_' jointName '_ws']);
    configureLambdaBlock(extensorControllerPath, ...
        'lambda_MEE1', ['lambda_MEE_' jointName '_ws']);
    configureActivationLog(flexorControllerPath, ...
        ['u_MEF_' jointName]);
    configureActivationLog(extensorControllerPath, ...
        ['u_MEE_' jointName]);
    configureReflexGain(flexorControllerPath, 'k_MEF', ...
        ['k_MEF_' jointName]);
    configureReflexGain(extensorControllerPath, 'k_MEE', ...
        ['k_MEE_' jointName]);
    configureFeedforward(flexorControllerPath, 'u_open_MEF', ...
        ['u_open_MEF_' jointName]);
    configureMuscleLengthLog(flexorControllerPath, 'MEF', jointName);
    configureMuscleLengthLog(extensorControllerPath, 'MEE', jointName);
    configureWorkspaceLog(muscleGroupPath, 'M_MTU1', ...
        ['tau_MEF_' jointName], 'TrajectoryTorqueLog_MEF');
    configureWorkspaceLog(muscleGroupPath, 'M_MTU2', ...
        ['tau_MEE_' jointName], 'TrajectoryTorqueLog_MEE');
    configureWorkspaceLog(muscleGroupPath, 'Sum', ...
        ['tauNet_' jointName], 'TrajectoryTorqueLog_Net');
    if strcmp(jointName, 'elbow')
        configureWorkspaceLog(muscleGroupPath, 'qdot2', ...
            'qdot_elbow', 'TrajectoryVelocityLog');
    end
end

function configureFeedforward(controllerPath, feedforwardBlockName, ...
        feedforwardVariableName)
    blockNames = {feedforwardBlockName, [feedforwardBlockName '1']};
    for k = 1:numel(blockNames)
        blockPath = [controllerPath '/' blockNames{k}];
        if getSimulinkBlockHandle(blockPath) == -1
            error('setup_trajectory_controller:MissingFeedforward', ...
                'Could not find feedforward block %s.', blockPath);
        end
        if ~strcmp(get_param(blockPath, 'BlockType'), 'Constant')
            error('setup_trajectory_controller:UnexpectedFeedforward', ...
                'Expected a Constant block at %s.', blockPath);
        end
        set_param(blockPath, 'Value', feedforwardVariableName);
    end
end

function configureReflexGain(controllerPath, gainBlockName, gainVariableName)
    gainBlockNames = {gainBlockName, [gainBlockName '1']};
    for k = 1:numel(gainBlockNames)
        gainBlockPath = [controllerPath '/' gainBlockNames{k}];
        if getSimulinkBlockHandle(gainBlockPath) == -1
            error('setup_trajectory_controller:MissingReflexGain', ...
                'Could not find reflex gain block %s.', gainBlockPath);
        end
        if ~strcmp(get_param(gainBlockPath, 'BlockType'), 'Gain')
            error('setup_trajectory_controller:UnexpectedReflexGain', ...
                'Expected a Gain block at %s.', gainBlockPath);
        end
        set_param(gainBlockPath, 'Gain', gainVariableName);
    end
end

function configureActivationLog(controllerPath, variableName)
    saturationPath = [controllerPath '/Saturation1'];
    if getSimulinkBlockHandle(saturationPath) == -1
        error('setup_trajectory_controller:MissingActivationOutput', ...
            'Could not find controller output saturation at %s.', saturationPath);
    end

    configureWorkspaceLog(controllerPath, 'Saturation1', variableName, ...
        'TrajectoryActivationLog');
end

function configureMuscleLengthLog(controllerPath, muscleName, jointName)
    configureWorkspaceLog(controllerPath, ['Ice_' muscleName], ...
        ['lCE_' muscleName '_' jointName], ...
        ['TrajectoryCELog_' muscleName]);
    configureWorkspaceLog(controllerPath, ['lambda_' muscleName], ...
        ['lambdaRef_' muscleName '_' jointName], ...
        ['TrajectoryLambdaLog_' muscleName]);
end

function configureWorkspaceLog(controllerPath, sourceBlockName, ...
        variableName, logBlockName)
    sourceBlockPath = [controllerPath '/' sourceBlockName];
    if getSimulinkBlockHandle(sourceBlockPath) == -1
        error('setup_trajectory_controller:MissingSignalSource', ...
            'Could not find signal source block %s.', sourceBlockPath);
    end

    logBlockPath = [controllerPath '/' logBlockName];
    if strcmp(sourceBlockName, 'Saturation1')
        logPosition = [1370 350 1510 380];
    elseif strncmp(sourceBlockName, 'Ice_', 4)
        logPosition = [1370 390 1510 420];
    elseif strcmp(sourceBlockName, 'M_MTU1')
        logPosition = [1540 350 1680 380];
    elseif strcmp(sourceBlockName, 'M_MTU2')
        logPosition = [1540 390 1680 420];
    elseif strcmp(sourceBlockName, 'Sum')
        logPosition = [1540 430 1680 460];
    elseif strcmp(sourceBlockName, 'qdot2')
        logPosition = [1370 470 1510 500];
    else
        logPosition = [1370 430 1510 460];
    end
    if getSimulinkBlockHandle(logBlockPath) == -1
        add_block('simulink/Sinks/To Workspace', logBlockPath, ...
            'VariableName', variableName, ...
            'SaveFormat', 'Timeseries', ...
            'Position', logPosition);
    else
        if ~strcmp(get_param(logBlockPath, 'VariableName'), variableName)
            error('setup_trajectory_controller:SignalLogNameConflict', ...
                'The signal logger at %s has an unexpected variable name.', ...
                logBlockPath);
        end
        set_param(logBlockPath, 'SaveFormat', 'Timeseries');
    end

    lineHandles = get_param(logBlockPath, 'LineHandles');
    if lineHandles.Inport == -1
        add_line(controllerPath, [sourceBlockName '/1'], ...
            [logBlockName '/1'], 'autorouting', 'on');
    end
end

function configureLambdaBlock(controllerPath, blockName, variableName)
    blockPath = [controllerPath '/' blockName];
    if getSimulinkBlockHandle(blockPath) == -1
        error('setup_trajectory_controller:MissingLambdaBlock', ...
            'Could not find controller block %s.', blockPath);
    end

    blockType = get_param(blockPath, 'BlockType');
    if strcmp(blockType, 'Constant')
        replaced = replace_block(controllerPath, 'Name', blockName, ...
            'simulink/Sources/From Workspace');
        if isempty(replaced)
            error('setup_trajectory_controller:BlockReplacementFailed', ...
                'Could not replace controller block %s.', blockPath);
        end
    elseif ~strcmp(blockType, 'FromWorkspace')
        error('setup_trajectory_controller:UnexpectedLambdaBlock', ...
            'Expected a Constant or From Workspace block at %s.', blockPath);
    end

    set_param(blockPath, ...
        'VariableName', variableName, ...
        'Interpolate', 'on');
end
