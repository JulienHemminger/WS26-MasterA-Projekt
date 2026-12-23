function [shoulder_angle, elbow_angle, error_distance] = ...
        solve_wrist_target_xy(target_x, target_y)
% Solve the two-link wrist target using the plan's shoulder and elbow limits.

validateattributes(target_x, {'numeric'}, {'scalar', 'real', 'finite'});
validateattributes(target_y, {'numeric'}, {'scalar', 'real', 'finite'});

upper_arm_length = 0.335;
lower_arm_length = 0.263;
shoulder_min = -pi / 2;
shoulder_max = pi / 2;
elbow_min = 0;
elbow_max = 5 * pi / 6;

distance_squared = target_x ^ 2 + target_y ^ 2;
cosine_elbow = (distance_squared - upper_arm_length ^ 2 - ...
    lower_arm_length ^ 2) / (2 * upper_arm_length * lower_arm_length);
if cosine_elbow >= cos(elbow_max) && cosine_elbow <= 1
    elbow_angle = acos(cosine_elbow);
    shoulder_angle = best_shoulder_angle(target_x, target_y, ...
        upper_arm_length, lower_arm_length, elbow_angle, ...
        shoulder_min, shoulder_max);
    error_distance = wrist_error(target_x, target_y, upper_arm_length, ...
        lower_arm_length, shoulder_angle, elbow_angle);
    if error_distance < 1e-9
        error_distance = 0;
        return;
    end
end

coarse_elbow_angles = linspace(elbow_min, elbow_max, 1501);
coarse_errors = zeros(size(coarse_elbow_angles));
for i = 1:numel(coarse_elbow_angles)
    candidate_elbow = coarse_elbow_angles(i);
    candidate_shoulder = best_shoulder_angle(target_x, target_y, ...
        upper_arm_length, lower_arm_length, candidate_elbow, ...
        shoulder_min, shoulder_max);
    coarse_errors(i) = wrist_error(target_x, target_y, upper_arm_length, ...
        lower_arm_length, candidate_shoulder, candidate_elbow);
end

[error_distance, best_index] = min(coarse_errors);
elbow_step = coarse_elbow_angles(2) - coarse_elbow_angles(1);
refine_min = max(elbow_min, coarse_elbow_angles(best_index) - 2 * elbow_step);
refine_max = min(elbow_max, coarse_elbow_angles(best_index) + 2 * elbow_step);
refined_elbow_angles = linspace(refine_min, refine_max, 401);
elbow_angle = coarse_elbow_angles(best_index);
for i = 1:numel(refined_elbow_angles)
    candidate_elbow = refined_elbow_angles(i);
    candidate_shoulder = best_shoulder_angle(target_x, target_y, ...
        upper_arm_length, lower_arm_length, candidate_elbow, ...
        shoulder_min, shoulder_max);
    candidate_error = wrist_error(target_x, target_y, upper_arm_length, ...
        lower_arm_length, candidate_shoulder, candidate_elbow);
    if candidate_error < error_distance
        error_distance = candidate_error;
        elbow_angle = candidate_elbow;
    end
end

shoulder_angle = best_shoulder_angle(target_x, target_y, ...
    upper_arm_length, lower_arm_length, elbow_angle, ...
    shoulder_min, shoulder_max);
end

function shoulder_angle = best_shoulder_angle(target_x, target_y, ...
        upper_arm_length, lower_arm_length, elbow_angle, ...
        shoulder_min, shoulder_max)
resultant_angle = atan2(lower_arm_length * sin(elbow_angle), ...
    upper_arm_length + lower_arm_length * cos(elbow_angle));
shoulder_angle = atan2(target_y, target_x) - resultant_angle;
shoulder_angle = min(max(shoulder_angle, shoulder_min), shoulder_max);
end

function error_distance = wrist_error(target_x, target_y, ...
        upper_arm_length, lower_arm_length, shoulder_angle, elbow_angle)
elbow_x = upper_arm_length * cos(shoulder_angle);
elbow_y = upper_arm_length * sin(shoulder_angle);
wrist_x = elbow_x + lower_arm_length * cos(shoulder_angle + elbow_angle);
wrist_y = elbow_y + lower_arm_length * sin(shoulder_angle + elbow_angle);
error_distance = hypot(wrist_x - target_x, wrist_y - target_y);
end
