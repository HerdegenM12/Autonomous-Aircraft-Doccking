function atm = atmosphere(h)
% ATMOSPHERE Simplified ISA troposphere model.
% h: Altitude above sea level [m]
% atm: Atmospheric properties

%% Atmospheric constants
T0 = 288.15; % Sea-level temperature [K]
P0 = 101325; % Sea-level pressure [Pa]
L = 0.0065; % Temperature lapse rate [K/m]
R = 287.05; % Specific gas constant [J/(kg*K)]
g0 = 9.80665; % Standard gravity [m/s^2]
gamma = 1.4; % Specific heat ratio

%% Validate altitude
if ~isscalar(h) || ~isfinite(h) || h < 0 || h > 11000
    error('Altitude must be between 0 and 11000 m.');
end

%% Calculate atmospheric properties
T = T0 - L*h;
P = P0*(T/T0)^(g0/(R*L));
rho = P/(R*T);
a = sqrt(gamma*R*T);

%% Store atmospheric data
atm.h = h;
atm.T = T;
atm.P = P;
atm.rho = rho;
atm.a = a;

end
