function [theta1, theta2, theta3] = inverse_kinematics_planar_arm( ...
    x, y, L1, L2, L3, initialWristAngle)
%INVERSE_KINEMATICS_PLANAR_ARM Solve the arm's planar inverse kinematics.
%   Inputs x and y are fingertip coordinates relative to the shoulder.
%   L1, L2, and L3 are the upper-arm, forearm, and hand lengths. Angles are
%   in radians, measured from the downward vertical as in the arm model.
%   The wrist is held at initialWristAngle (default 0), and the positive
%   elbow-flexion solution is selected. Shoulder angles are unwrapped across
%   samples to preserve continuity. The forearm and hand are combined into
%   an equivalent link for the geometric two-link solution.
%
%   For this model, use L1 = 0.335, L2 = 0.263, and L3 = 0.18 metres.

validateattributes(x, {'numeric'}, {'real', 'finite', 'vector', 'nonempty'}, ...
    mfilename, 'x', 1);
validateattributes(y, {'numeric'}, {'real', 'finite', 'vector', 'nonempty'}, ...
    mfilename, 'y', 2);
if ~isequal(size(x), size(y))
    error('inverse_kinematics_planar_arm:CoordinateSizeMismatch', ...
        'x and y must have the same size.');
end
validateattributes(L1, {'numeric'}, {'real', 'finite', 'scalar', 'positive'}, ...
    mfilename, 'L1', 3);
validateattributes(L2, {'numeric'}, {'real', 'finite', 'scalar', 'positive'}, ...
    mfilename, 'L2', 4);
validateattributes(L3, {'numeric'}, {'real', 'finite', 'scalar', 'positive'}, ...
    mfilename, 'L3', 5);
if nargin < 6
    initialWristAngle = 0;
end
validateattributes(initialWristAngle, {'numeric'}, ...
    {'real', 'finite', 'scalar'}, mfilename, 'initialWristAngle', 6);

theta3 = initialWristAngle .* ones(size(x));
effectiveForearmLength = hypot( ...
    L2 + L3 * cos(initialWristAngle), ...
    L3 * sin(initialWristAngle));
forearmOffset = atan2( ...
    L3 * sin(initialWristAngle), ...
    L2 + L3 * cos(initialWristAngle));
if effectiveForearmLength <= eps(max(L2, L3))
    error('inverse_kinematics_planar_arm:DegenerateLinks', ...
        'The selected wrist angle makes the forearm and hand lengths cancel.');
end

targetDistance = hypot(x, y);

reachTolerance = 1e-10 * max(L1, effectiveForearmLength);
minReach = abs(L1 - effectiveForearmLength);
maxReach = L1 + effectiveForearmLength;
unreachable = targetDistance < minReach - reachTolerance | ...
    targetDistance > maxReach + reachTolerance;
firstUnreachable = find(unreachable, 1);
if ~isempty(firstUnreachable)
    error('inverse_kinematics_planar_arm:UnreachableTarget', ...
        'Target at sample %d is outside the reachable workspace.', ...
        firstUnreachable);
end

cosEffectiveElbow = (targetDistance.^2 - L1^2 - ...
    effectiveForearmLength^2) ./ (2 * L1 * effectiveForearmLength);
cosEffectiveElbow = min(1, max(-1, cosEffectiveElbow));
effectiveElbow = acos(cosEffectiveElbow);
elbowOffset = atan2(effectiveForearmLength .* sin(effectiveElbow), ...
    L1 + effectiveForearmLength .* cos(effectiveElbow));
targetDirection = atan2(x, -y);
theta1 = targetDirection - elbowOffset;
theta2 = effectiveElbow - forearmOffset;
theta1 = reshape(unwrap(theta1(:)), size(x));
end
