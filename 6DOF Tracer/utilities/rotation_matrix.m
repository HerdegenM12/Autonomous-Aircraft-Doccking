function R = rotation_matrix(phi, theta, psi)
% ROTATION_MATRIX Body-to-NED rotation matrix
%
% Inputs:
%   phi   - Roll angle  [rad]
%   theta - Pitch angle [rad]
%   psi   - Yaw angle   [rad]
%
% Output:
%   R     - 3x3 rotation matrix

%% Roll rotation

Rx = [1, 0,         0;
    0, cos(phi), -sin(phi);
    0, sin(phi),  cos(phi)];

%% Pitch rotation

Ry = [ cos(theta), 0, sin(theta);
    0,          1, 0;
    -sin(theta), 0, cos(theta)];

%% Yaw rotation

Rz = [cos(psi), -sin(psi), 0;
    sin(psi),  cos(psi), 0;
    0,         0,        1];

%% Combined body-to-NED rotation

R = Rz * Ry * Rx;

end
