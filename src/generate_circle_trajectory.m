function [x, y, t] = generate_circle_trajectory(xc, yc, R, duration, dt)
%GENERATE_CIRCLE_TRAJECTORY Generate one sampled circle over the given duration.
%   The returned time vector includes both 0 and duration. If duration is
%   not a multiple of dt, the final sample interval is shorter than dt.

validateattributes(xc, {'numeric'}, {'real', 'finite', 'scalar'}, ...
    mfilename, 'xc', 1);
validateattributes(yc, {'numeric'}, {'real', 'finite', 'scalar'}, ...
    mfilename, 'yc', 2);
validateattributes(R, {'numeric'}, {'real', 'finite', 'scalar', 'nonnegative'}, ...
    mfilename, 'R', 3);
validateattributes(duration, {'numeric'}, {'real', 'finite', 'scalar', 'positive'}, ...
    mfilename, 'duration', 4);
validateattributes(dt, {'numeric'}, {'real', 'finite', 'scalar', 'positive'}, ...
    mfilename, 'dt', 5);

t = 0:dt:duration;
t = [t(t < duration), duration];
theta = 2 * pi * t / duration;

x = xc + R .* cos(theta);
y = yc + R .* sin(theta);
end
