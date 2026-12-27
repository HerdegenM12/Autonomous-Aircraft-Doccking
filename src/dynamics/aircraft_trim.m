function [x_trim,throttle_trim,trim] = aircraft_trim(V,h,params)
% AIRCRAFT_TRIM Straight and level trim for feasible conditions only.

%% Enforce the angle and thrust limits before creating a state
d = level_flight_demand(V,h,params);
if strcmp(d.status,'angle_limit')
    error('AAR:AngleLimit','No trim solution within the selected angle range.');
end
if ~strcmp(d.status,'within_limits')
    error('AAR:ThrustLimit','Required trim thrust exceeds available propulsion limits.');
end

%% Initialize northbound level flight in NED
alpha_trim = d.alpha;
throttle_trim = d.fraction;
x_trim = [0;0;-h;V*cos(alpha_trim);0;V*sin(alpha_trim); ...
    0;alpha_trim;0;0;0;0];
dx = aircraft_model(0,x_trim,throttle_trim,params);

%% Preserve the original trim outputs
trim.V = V;
trim.altitude = h;
trim.alpha = alpha_trim;
trim.theta = alpha_trim;
trim.throttle = throttle_trim;
trim.thrust = d.required;
trim.lift = d.aero.L;
trim.drag = d.aero.D;
trim.CL = d.aero.CL;
trim.CD = d.aero.CD;
trim.residual = dx(4:12);
trim.residual_norm = norm(trim.residual);
end
