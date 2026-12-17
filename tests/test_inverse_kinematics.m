% Verification script for inverse_kinematics.
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(project_root, 'src', 'kinematics'));

segment_lengths = [0.30, 0.26, 0.18];
tolerance = 1e-10;

% Round-trip representative poses through forward and inverse kinematics.
test_angles = [20, 60, 10; -35, 40, -20; 70, 0, 30];
for index = 1:size(test_angles, 1)
    expected_angles = test_angles(index, :);
    points = forward_kinematics(expected_angles, segment_lengths);
    estimated_angles = inverse_kinematics(points.fingertip, segment_lengths);
    estimated_points = forward_kinematics(estimated_angles, segment_lengths);
    assert(norm(estimated_points.fingertip - points.fingertip) < tolerance);
end

% The fully extended pose lies on the outer workspace boundary.
boundary_target = [sum(segment_lengths), 0, 0];
boundary_angles = inverse_kinematics(boundary_target, segment_lengths);
boundary_points = forward_kinematics(boundary_angles, segment_lengths);
assert(norm(boundary_points.fingertip - boundary_target) < tolerance);

% Supplied joint limits constrain the selected inverse solution.
target_angles = [20, 60, 10];
target_points = forward_kinematics(target_angles, segment_lengths);
target = target_points.fingertip;
limits = [15, 25; 55, 65; 5, 15];
limited_angles = inverse_kinematics(target, segment_lengths, limits);
assert(all(limited_angles(:) >= limits(:, 1) - tolerance));
assert(all(limited_angles(:) <= limits(:, 2) + tolerance));

% A point beyond full extension and incompatible limits must fail explicitly.
assert_throws(@() inverse_kinematics(boundary_target + [1e-4, 0, 0], ...
    segment_lengths), 'inverse_kinematics:UnreachableTarget');
assert_throws(@() inverse_kinematics(target, segment_lengths, ...
    [100, 120; 100, 120; 30, 40]), ...
    'inverse_kinematics:NoSolutionWithinLimits');

fprintf('Inverse-kinematics verification passed.\n');

function assert_throws(action, expected_identifier)
    try
        action();
    catch exception
        assert(strcmp(exception.identifier, expected_identifier), ...
            'Unexpected error identifier: %s', exception.identifier);
        return;
    end
    error('test_inverse_kinematics:ExpectedError', ...
        'Expected error "%s" was not thrown.', expected_identifier);
end
