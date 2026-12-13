function T = euler_rate_matrix(phi, theta)
% EULER_RATE_MATRIX
% Converts body angular rates into Euler angle rates.
%
% Inputs:
%   phi   - Roll angle  [rad]
%   theta - Pitch angle [rad]
%
% Output:
%   T     - 3x3 transformation matrix

if abs(cos(theta)) < 1e-6
    error('Euler angle singularity encountered.');
end

T = [1, sin(phi)*tan(theta), cos(phi)*tan(theta);
    0, cos(phi),           -sin(phi);
    0, sin(phi)/cos(theta), cos(phi)/cos(theta)];

end
