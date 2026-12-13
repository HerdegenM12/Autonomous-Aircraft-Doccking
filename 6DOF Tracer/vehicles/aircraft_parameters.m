function params = aircraft_parameters()
% AIRCRAFT_PARAMETERS
% Physical properties of a hypothetical fixed-wing aircraft.
% All quantities are expressed in SI units.

%% Aircraft identification
params.name = 'Generic Fixed-Wing Aircraft';

%% Mass and gravity
params.mass = 1000;       % kg
params.gravity = 9.81;    % m/s^2

%% Aircraft geometry
params.S = 16;   % Wing area [m^2]
params.b = 10;   % Wingspan [m]
params.c = 1.6;   % Reference chord [m]

%% Moments of inertia [kg*m^2]
params.Ixx = 1000;
params.Iyy = 1500;
params.Izz = 2000;

%% Products of inertia [kg*m^2]
params.Ixy = 0;
params.Ixz = 0;
params.Iyz = 0;

%% Inertia tensor
params.inertia = [
    params.Ixx, -params.Ixy, -params.Ixz;
    -params.Ixy,  params.Iyy, -params.Iyz;
    -params.Ixz, -params.Iyz,  params.Izz
    ];

%% Center of gravity
% Body-frame origin is located at the CG.
params.cg = [0; 0; 0];

%% Derived physical properties
params.weight = params.mass * params.gravity;
params.AR = params.b^2 / params.S;
params.wing_loading = params.weight / params.S;

%% Aerodynamic coefficients
params.CL0 = 0.25; % Zero-angle lift coefficient
params.CLalpha = 5.0; % Lift curve slope [1/rad]
params.CD0 = 0.03; % Zero-lift drag coefficient
params.k = 0.05; % Induced drag factor
params.rho0 = 1.225; % Reference air density [kg/m^3]

%% Propulsion parameters
params.Tmax = 2000; % Maximum thrust [N]

end
