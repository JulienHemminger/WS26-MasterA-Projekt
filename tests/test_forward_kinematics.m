% Verification script for forward_kinematics.
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(project_root, 'src', 'kinematics'));

segment_lengths = [0.30, 0.26, 0.18];
tolerance = 1e-12;

% A 90-degree elbow flexion raises the forearm from the horizontal.
points = forward_kinematics([0, 90, 0], segment_lengths);
assert(norm(points.shoulder - [0, 0, 0]) < tolerance);
assert(norm(points.elbow - [0.30, 0, 0]) < tolerance);
assert(norm(points.wrist - [0.30, 0, 0.26]) < tolerance);
assert(norm(points.fingertip - [0.30, 0, 0.44]) < tolerance);

column_points = forward_kinematics([0; 90; 0], segment_lengths');
assert(norm(column_points.fingertip - points.fingertip) < tolerance);

% Shoulder elevation rotates all downstream segments in the X-Z plane.
points = forward_kinematics([90, 0, 0], segment_lengths);
assert(norm(points.elbow - [0, 0, 0.30]) < tolerance);
assert(norm(points.wrist - [0, 0, 0.56]) < tolerance);
assert(norm(points.fingertip - [0, 0, 0.74]) < tolerance);

% Wrist deviation moves the fingertip out of the X-Z plane.
points = forward_kinematics([0, 90, 90], segment_lengths);
assert(norm(points.fingertip - [0.30, 0.18, 0.26]) < tolerance);

fprintf('Forward-kinematics verification passed.\n');
