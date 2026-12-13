function [A,B] = aircraft_flight_requirements()
% AIRCRAFT_FLIGHT_REQUIREMENTS
% Defines nominal flight requirements in SI units.

%% Unit conversions
FT_TO_M = 0.3048;
KTS_TO_MS = 1852/3600;
MPH_TO_MS = 0.44704;

%% Aircraft A - Tanker
A.name = 'Aircraft A - Tanker';
A.type = 'Fixed-Wing';
A.propulsion = 'Jet';
A.initial_altitude = 25000*FT_TO_M;
A.max_altitude = 30000*FT_TO_M;
A.initial_airspeed = 300*KTS_TO_MS;
A.max_airspeed = 350*KTS_TO_MS;

%% Aircraft B - UAV
B.name = 'Aircraft B - UAV';
B.type = 'Fixed-Wing';
B.propulsion = 'Jet';
B.initial_altitude = 1000*FT_TO_M;
B.max_altitude = 30000*FT_TO_M;
B.initial_airspeed = 100*MPH_TO_MS;
B.max_airspeed = 350*MPH_TO_MS;
end
