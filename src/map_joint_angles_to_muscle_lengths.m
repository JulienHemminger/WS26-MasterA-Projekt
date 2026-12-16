%% Map arm joint angles to the model's wrist muscle-tendon lengths
% Requires theta1, theta2, and theta3 angle vectors in radians with matching
% sizes. MEE and MEF are monoarticular wrist muscles in the model, so their
% lengths depend on theta3 only.

validateattributes(theta1, {'numeric'}, {'real', 'finite', 'vector', 'nonempty'}, ...
    mfilename, 'theta1');
validateattributes(theta2, {'numeric'}, {'real', 'finite', 'vector', 'nonempty'}, ...
    mfilename, 'theta2');
validateattributes(theta3, {'numeric'}, {'real', 'finite', 'vector', 'nonempty'}, ...
    mfilename, 'theta3');
if ~isequal(size(theta1), size(theta2), size(theta3))
    error('map_joint_angles_to_muscle_lengths:AngleSizeMismatch', ...
        'theta1, theta2, and theta3 must have the same size.');
end

% Initial MTC lengths: l_CEopt + l_SEE0 from the muscle initializers.
l_MTC_MEE_0 = 0.093 + 0.187;
l_MTC_MEF_0 = 0.092 + 0.172;

% Moment arms from the Muscles Hand subsystem (metres).
r_MEE = 0.025;
r_MEF = -0.025;

% The subsystem applies l_MTC = l_MTC_0 + r * q2; its q2 input is the
% wrist angle theta3 in the full arm model.
l_MTC_MEE = l_MTC_MEE_0 + r_MEE .* theta3;
l_MTC_MEF = l_MTC_MEF_0 + r_MEF .* theta3;
