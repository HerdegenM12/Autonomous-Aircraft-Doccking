function M = attitude_hold(x,reference,params)
% ATTITUDE_HOLD Idealized fixed-reference attitude controller.

%% Extract attitude and angular rates
attitude = x(7:9);
omega = x(10:12);

%% Calculate attitude error
error = reference - attitude;
error(1) = atan2(sin(error(1)),cos(error(1)));
error(3) = atan2(sin(error(3)),cos(error(3)));

%% Controller parameters
wn = 1.0; % Natural frequency [rad/s]
zeta = 0.9; % Damping ratio

%% Calculate normalized gains
Kp = wn^2;
Kd = 2*zeta*wn;

%% Calculate corrective moments
M = params.inertia*(Kp*error - Kd*omega);
end
