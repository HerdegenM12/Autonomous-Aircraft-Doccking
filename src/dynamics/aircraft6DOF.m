function dx = aircraft6DOF(~, x, F, M, params)
% AIRCRAFT6DOF Nonlinear rigid-body equations
%
% Inputs:
%   x      - 12x1 state vector
%   F      - Non-gravitational body forces [N]
%   M      - Body moments about CG [N*m]
%   params - Physical parameters
%
% Output:
%   dx     - 12x1 state derivative

%% Extract states

V = x(4:6);

phi   = x(7);
theta = x(8);
psi   = x(9);

omega = x(10:12);

%% Physical parameters

m = params.mass;
I = params.inertia;
g = params.gravity;

%% Coordinate transformation

R = rotation_matrix(phi, theta, psi);

%% Gravity force in body frame

Fg = m * R.' * [0; 0; g];

%% Total body forces

Ftotal = F + Fg;

%% Position kinematics

position_dot = R * V;

%% Translational dynamics

velocity_dot = Ftotal/m - cross(omega, V);

%% Attitude kinematics

T = euler_rate_matrix(phi, theta);

attitude_dot = T * omega;

%% Rotational dynamics

omega_dot = I \ (M - cross(omega, I*omega));

%% Assemble state derivatives

dx = [position_dot;
    velocity_dot;
    attitude_dot;
    omega_dot];

end