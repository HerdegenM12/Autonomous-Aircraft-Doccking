function [dx,data] = controlled_aircraft_model(t,x,throttle,reference,params,omega_ref)
% Aircraft with idealized attitude feedback and optional body rates [rad/s].
if nargin < 6
    omega_ref = zeros(3,1);
end

%% Calculate aircraft forces
[~,data] = aircraft_model(t,x,throttle,params);

%% Calculate control moments
M_control = attitude_hold(x,reference,params,omega_ref);

%% Combine moments
M_total = data.M_total + M_control;

%% Calculate controlled dynamics
dx = aircraft6DOF(t,x,data.F_total,M_total,params);

%% Store control data
data.M_control = M_control;
data.M_total = M_total;
data.attitude_error = reference - x(7:9);
end
