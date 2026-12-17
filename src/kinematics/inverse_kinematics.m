function joint_angles_deg = inverse_kinematics(target_position, segment_lengths, joint_limits_deg)
%INVERSE_KINEMATICS Solve arm joint angles for a fingertip target.
%   ANGLES = INVERSE_KINEMATICS([X Y Z], [UPPER FOREARM HAND]) returns one
%   solution in degrees using the angle convention of FORWARD_KINEMATICS.
%   Optional JOINT_LIMITS_DEG is a 3-by-2 [min max] matrix in
%   [shoulder; elbow; wrist] order. Without limits, the principal wrist
%   branch and positive elbow branch are preferred.

    narginchk(2, 3);

    if ~isnumeric(target_position) || ~isreal(target_position) || ...
            ~isvector(target_position) || numel(target_position) ~= 3 || ...
            any(~isfinite(target_position))
        error('inverse_kinematics:InvalidTarget', ...
            'target_position must be a finite real vector [x, y, z].');
    end
    if ~isnumeric(segment_lengths) || ~isreal(segment_lengths) || ...
            ~isvector(segment_lengths) || numel(segment_lengths) ~= 3 || ...
            any(~isfinite(segment_lengths)) || any(segment_lengths <= 0)
        error('inverse_kinematics:InvalidSegmentLengths', ...
            'segment_lengths must be three finite positive values [upper arm, forearm, hand].');
    end

    target_position = reshape(target_position, 1, 3);
    segment_lengths = reshape(segment_lengths, 1, 3);

    use_limits = nargin == 3 && ~isempty(joint_limits_deg);
    if use_limits
        if ~isnumeric(joint_limits_deg) || ~isreal(joint_limits_deg) || ...
                ~isequal(size(joint_limits_deg), [3, 2]) || ...
                any(~isfinite(joint_limits_deg(:))) || ...
                any(joint_limits_deg(:, 1) > joint_limits_deg(:, 2))
            error('inverse_kinematics:InvalidJointLimits', ...
                'joint_limits_deg must be a finite 3-by-2 [min max] matrix.');
        end
    end

    upper_arm_length = segment_lengths(1);
    forearm_length = segment_lengths(2);
    hand_length = segment_lengths(3);
    scale = sum(segment_lengths);
    tolerance = 1e-10 * max(1, scale);

    wrist_sine = target_position(2) / hand_length;
    if abs(wrist_sine) > 1 + tolerance / hand_length
        error('inverse_kinematics:UnreachableTarget', ...
            'Target is outside the reachable workspace.');
    end
    wrist_sine = min(1, max(-1, wrist_sine));
    wrist_angle_1 = asin(wrist_sine);
    wrist_angles = [wrist_angle_1, pi - wrist_angle_1];
    has_geometric_solution = false;

    for wrist_index = 1:numel(wrist_angles)
        theta_w = wrist_angles(wrist_index);
        effective_forearm_length = forearm_length + hand_length * cos(theta_w);
        planar_target = [target_position(1), target_position(3)];
        radius_squared = sum(planar_target .^ 2);

        if abs(effective_forearm_length) <= tolerance
            if abs(sqrt(radius_squared) - upper_arm_length) <= tolerance
                has_geometric_solution = true;
                candidate = wrap_to_180([ ...
                    rad2deg(atan2(planar_target(2), planar_target(1))), ...
                    0, ...
                    rad2deg(theta_w)]);
                if ~use_limits || all(candidate(:) >= joint_limits_deg(:, 1) - 1e-9 & ...
                        candidate(:) <= joint_limits_deg(:, 2) + 1e-9)
                    joint_angles_deg = candidate;
                    return;
                end
            end
            continue;
        end

        denominator = 2 * upper_arm_length * effective_forearm_length;
        elbow_cosine = (radius_squared - upper_arm_length^2 - ...
            effective_forearm_length^2) / denominator;
        if elbow_cosine < -1 - 1e-10 || elbow_cosine > 1 + 1e-10
            continue;
        end
        has_geometric_solution = true;
        elbow_cosine = min(1, max(-1, elbow_cosine));
        elbow_magnitude = acos(elbow_cosine);

        for elbow_sign = [1, -1]
            theta_e = elbow_sign * elbow_magnitude;
            theta_s = atan2(planar_target(2), planar_target(1)) - ...
                atan2(effective_forearm_length * sin(theta_e), ...
                upper_arm_length + effective_forearm_length * cos(theta_e));
            candidate = wrap_to_180(rad2deg([theta_s, theta_e, theta_w]));

            if ~use_limits || all(candidate(:) >= joint_limits_deg(:, 1) - 1e-9 & ...
                    candidate(:) <= joint_limits_deg(:, 2) + 1e-9)
                joint_angles_deg = candidate;
                return;
            end
        end
    end

    if use_limits && has_geometric_solution
        error('inverse_kinematics:NoSolutionWithinLimits', ...
            'Target is reachable, but no solution satisfies the supplied joint limits.');
    end
    error('inverse_kinematics:UnreachableTarget', ...
        'Target is outside the reachable workspace.');
end

function angles_deg = wrap_to_180(angles_deg)
    angles_deg = mod(angles_deg + 180, 360) - 180;
end
