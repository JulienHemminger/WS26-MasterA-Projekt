function points = forward_kinematics(joint_angles_deg, segment_lengths)
%FORWARD_KINEMATICS Calculate elbow, wrist, and fingertip positions.
%   POINTS = FORWARD_KINEMATICS([SHOULDER ELBOW WRIST], [UPPER FOREARM HAND])
%   takes angles in degrees and segment lengths in meters. Shoulder elevation
%   and elbow flexion are measured in the X-Z plane; positive wrist deviation
%   moves the hand toward +Y. The shoulder is at the origin.

    narginchk(2, 2);

    if ~isnumeric(joint_angles_deg) || ~isreal(joint_angles_deg) || ...
            ~isvector(joint_angles_deg) || numel(joint_angles_deg) ~= 3 || ...
            any(~isfinite(joint_angles_deg))
        error('forward_kinematics:InvalidJointAngles', ...
            'joint_angles_deg must be a finite real vector [shoulder, elbow, wrist].');
    end

    if ~isnumeric(segment_lengths) || ~isreal(segment_lengths) || ...
            ~isvector(segment_lengths) || numel(segment_lengths) ~= 3 || ...
            any(~isfinite(segment_lengths)) || any(segment_lengths <= 0)
        error('forward_kinematics:InvalidSegmentLengths', ...
            'segment_lengths must be three finite positive values [upper arm, forearm, hand].');
    end

    joint_angles_deg = reshape(joint_angles_deg, 1, 3);
    segment_lengths = reshape(segment_lengths, 1, 3);
    theta_s = deg2rad(joint_angles_deg(1));
    theta_e = deg2rad(joint_angles_deg(2));
    theta_w = deg2rad(joint_angles_deg(3));
    upper_arm_length = segment_lengths(1);
    forearm_length = segment_lengths(2);
    hand_length = segment_lengths(3);

    forearm_angle = theta_s + theta_e;
    hand_direction = [cos(forearm_angle) * cos(theta_w), ...
                      sin(theta_w), ...
                      sin(forearm_angle) * cos(theta_w)];

    points.shoulder = [0, 0, 0];
    points.elbow = [upper_arm_length * cos(theta_s), ...
                    0, ...
                    upper_arm_length * sin(theta_s)];
    points.wrist = points.elbow + ...
        forearm_length * [cos(forearm_angle), 0, sin(forearm_angle)];
    points.fingertip = points.wrist + hand_length * hand_direction;
end
