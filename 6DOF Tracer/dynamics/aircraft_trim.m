function [x_trim,throttle_trim,trim] = aircraft_trim(V,h,params)
% AIRCRAFT_TRIM Calculates simplified straight-and-level force trim.
% V: Desired airspeed [m/s]
% h: Desired altitude [m]
% params: Aircraft parameter structure

%% Validate input
if ~isscalar(V) || ~isfinite(V) || V <= 0
    error('Airspeed must be a positive finite scalar.');
end

%% Atmospheric conditions
atm = atmosphere(h);
qbar = 0.5*atm.rho*V^2;

%% Aerodynamic force functions
CL = @(alpha) params.CL0 + params.CLalpha*alpha;
CD = @(alpha) params.CD0 + params.k*CL(alpha)^2;

L = @(alpha) qbar*params.S*CL(alpha);
D = @(alpha) qbar*params.S*CD(alpha);

%% Vertical force equilibrium
residual = @(alpha) L(alpha) + D(alpha)*tan(alpha) - params.weight;

alpha_bounds = deg2rad([-5,10]);

if residual(alpha_bounds(1))*residual(alpha_bounds(2)) > 0
    error('No trim solution within the selected angle range.');
end

%% Solve for trim angle
alpha_trim = fzero(residual,alpha_bounds);
theta_trim = alpha_trim;

%% Calculate trim thrust and throttle
T_trim = D(alpha_trim)/cos(alpha_trim);
throttle_trim = T_trim/params.Tmax;

if throttle_trim < 0 || throttle_trim > 1
    error('Required trim thrust exceeds available propulsion limits.');
end

%% Calculate trim body velocities
u_trim = V*cos(alpha_trim);
v_trim = 0;
w_trim = V*sin(alpha_trim);

%% Assemble trim state vector
x_trim = [0;
    0;
    -h;
    u_trim;
    v_trim;
    w_trim;
    0;
    theta_trim;
    0;
    0;
    0;
    0];

%% Calculate trim residual
dx = aircraft_model(0,x_trim,throttle_trim,params);

%% Store trim data
trim.V = V;
trim.altitude = h;
trim.alpha = alpha_trim;
trim.theta = theta_trim;
trim.throttle = throttle_trim;
trim.thrust = T_trim;
trim.lift = L(alpha_trim);
trim.drag = D(alpha_trim);
trim.CL = CL(alpha_trim);
trim.CD = CD(alpha_trim);
trim.residual = dx(4:12);
trim.residual_norm = norm(trim.residual);
end
