function [shoulder_angle, elbow_angle, error_distance, ...
        elbow_position, wrist_position] = solve_wrist_target_xy(target_x, target_y)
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
elbow_angle = acos(min(max(cosine_elbow, -1), 1));
elbow_angle = min(max(elbow_angle, elbow_min), elbow_max);

beta = atan2(lower_arm_length * sin(elbow_angle), ...
    upper_arm_length + lower_arm_length * cos(elbow_angle));
shoulder_angle = atan2(target_y, target_x) + pi / 2 - beta;
shoulder_angle = wrap_angle(shoulder_angle);

if shoulder_angle < shoulder_min || shoulder_angle > shoulder_max
    plan_shoulder = min(max(shoulder_angle, shoulder_min), shoulder_max);
    [shoulder_angle, elbow_angle, error_distance] = ...
        best_elbow_at_shoulder(target_x, target_y, plan_shoulder, ...
        upper_arm_length, lower_arm_length, elbow_min, elbow_max);

    shoulder_candidates = linspace(shoulder_min, shoulder_max, 1501);
    candidate_errors = zeros(size(shoulder_candidates));
    for i = 1:numel(shoulder_candidates)
        [~, ~, candidate_errors(i)] = best_elbow_at_shoulder( ...
            target_x, target_y, shoulder_candidates(i), ...
            upper_arm_length, lower_arm_length, elbow_min, elbow_max);
    end

    [coarse_error, best_index] = min(candidate_errors);
    if coarse_error < error_distance
        error_distance = coarse_error;
        [shoulder_angle, elbow_angle] = best_elbow_at_shoulder( ...
            target_x, target_y, shoulder_candidates(best_index), ...
            upper_arm_length, lower_arm_length, elbow_min, elbow_max);
    end

    for i = 2:numel(shoulder_candidates) - 1
        if candidate_errors(i) <= candidate_errors(i - 1) && ...
                candidate_errors(i) <= candidate_errors(i + 1)
            [candidate_shoulder, candidate_elbow, candidate_error] = ...
                refine_shoulder_minimum(target_x, target_y, ...
                shoulder_candidates(i - 1), shoulder_candidates(i + 1), ...
                upper_arm_length, lower_arm_length, elbow_min, elbow_max);
            if candidate_error < error_distance
                shoulder_angle = candidate_shoulder;
                elbow_angle = candidate_elbow;
                error_distance = candidate_error;
            end
        end
    end
end

elbow_position = upper_arm_length * ...
    [sin(shoulder_angle); -cos(shoulder_angle)];
wrist_position = elbow_position + lower_arm_length * ...
    [sin(shoulder_angle + elbow_angle); ...
    -cos(shoulder_angle + elbow_angle)];
error_distance = hypot(wrist_position(1) - target_x, ...
    wrist_position(2) - target_y);
end

function [shoulder_angle, elbow_angle, error_distance] = ...
        best_elbow_at_shoulder(target_x, target_y, shoulder_angle, ...
        upper_arm_length, lower_arm_length, elbow_min, elbow_max)
elbow_position = upper_arm_length * ...
    [sin(shoulder_angle); -cos(shoulder_angle)];
shoulder_polar_angle = shoulder_angle - pi / 2;
target_polar_angle = atan2(target_y - elbow_position(2), ...
    target_x - elbow_position(1));
candidate_elbow = wrap_angle(target_polar_angle - shoulder_polar_angle);
if candidate_elbow >= elbow_min && candidate_elbow <= elbow_max
    elbow_angle = candidate_elbow;
else
    lower_limit_error = abs(wrap_angle(target_polar_angle - ...
        shoulder_polar_angle - elbow_min));
    upper_limit_error = abs(wrap_angle(target_polar_angle - ...
        shoulder_polar_angle - elbow_max));
    if lower_limit_error <= upper_limit_error
        elbow_angle = elbow_min;
    else
        elbow_angle = elbow_max;
    end
end

wrist_position = elbow_position + lower_arm_length * ...
    [sin(shoulder_angle + elbow_angle); ...
    -cos(shoulder_angle + elbow_angle)];
error_distance = hypot(wrist_position(1) - target_x, ...
    wrist_position(2) - target_y);
end

function [best_shoulder, best_elbow, best_error] = ...
        refine_shoulder_minimum(target_x, target_y, lower_bound, upper_bound, ...
        upper_arm_length, lower_arm_length, elbow_min, elbow_max)
golden_ratio = (sqrt(5) - 1) / 2;
left = upper_bound - golden_ratio * (upper_bound - lower_bound);
right = lower_bound + golden_ratio * (upper_bound - lower_bound);
[~, ~, left_error] = best_elbow_at_shoulder(target_x, target_y, left, ...
    upper_arm_length, lower_arm_length, elbow_min, elbow_max);
[~, ~, right_error] = best_elbow_at_shoulder(target_x, target_y, right, ...
    upper_arm_length, lower_arm_length, elbow_min, elbow_max);

for i = 1:80
    if left_error <= right_error
        upper_bound = right;
        right = left;
        right_error = left_error;
        left = upper_bound - golden_ratio * (upper_bound - lower_bound);
        [~, ~, left_error] = best_elbow_at_shoulder(target_x, target_y, ...
            left, upper_arm_length, lower_arm_length, elbow_min, elbow_max);
    else
        lower_bound = left;
        left = right;
        left_error = right_error;
        right = lower_bound + golden_ratio * (upper_bound - lower_bound);
        [~, ~, right_error] = best_elbow_at_shoulder(target_x, target_y, ...
            right, upper_arm_length, lower_arm_length, elbow_min, elbow_max);
    end
end

best_shoulder = (lower_bound + upper_bound) / 2;
[best_shoulder, best_elbow, best_error] = best_elbow_at_shoulder( ...
    target_x, target_y, best_shoulder, upper_arm_length, ...
    lower_arm_length, elbow_min, elbow_max);
end

function angle = wrap_angle(angle)
angle = atan2(sin(angle), cos(angle));
end
