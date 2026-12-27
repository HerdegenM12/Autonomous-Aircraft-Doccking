function [dx,data] = aircraft_model(t,x,throttle,params)
% AIRCRAFT_MODEL Integrated nonlinear aircraft model.
% t: Simulation time [s]
% x: Aircraft state vector
% throttle: Normalized throttle command
% params: Aircraft parameter structure
% dx: State derivatives
% data: Flight data

%% Extract aircraft states
h = -x(3);
V_body = x(4:6);

%% Atmospheric conditions
atm = atmosphere(h);

%% Aerodynamic forces
[F_aero,aero] = aerodynamics(V_body,atm.rho,params);
M_aero = zeros(3,1);

%% Propulsion forces and moments
mach = aero.V/atm.a;
[F_prop,M_prop,thrust,available] = propulsion(throttle,params,atm,mach);

%% Combined forces and moments
F_total = F_aero + F_prop;
M_total = M_aero + M_prop;

%% Nonlinear equations of motion
dx = aircraft6DOF(t,x,F_total,M_total,params);

%% Store flight data
data.altitude = h;
data.atmosphere = atm;
data.aero = aero;
data.thrust = thrust;
data.F_aero = F_aero;
data.F_prop = F_prop;
data.F_total = F_total;
data.M_total = M_total;
data.Mach = mach;
data.available_thrust = available;

end
