function [A,B] = aircraft_flight_requirements(profile)
% AIRCRAFT_FLIGHT_REQUIREMENTS SI inputs for the two independent aircraft.

%% Preserve the original altitude for previous regression scenarios only
if nargin < 1
    profile = 'current';
end
switch profile
    case 'current'
        cruise_m = 9000;
    case 'legacy'
        cruise_m = 10000;
    otherwise
        error('AAR:RequirementsProfile','Use current or legacy.');
end

%% Unit conversions
FT_TO_M = 0.3048;
KTS_TO_MS = 1852/3600;
MPH_TO_MS = 0.44704;

%% Tanker
A.name = 'Aircraft A - Tanker';
A.type = 'Fixed-Wing';
A.propulsion = 'Jet';
A.initial_altitude = cruise_m;
A.legacy_max_altitude = 30000*FT_TO_M;
A.max_altitude = NaN; % Replacement ceiling unspecified. Do not use as a test height.
A.initial_airspeed = 300*KTS_TO_MS; % Inherited screening point
A.max_airspeed = 350*KTS_TO_MS;

%% Receiver
B.name = 'Aircraft B - UAV';
B.type = 'Fixed-Wing';
B.propulsion = 'Jet';
B.initial_altitude = 1000;
B.max_altitude = 30000*FT_TO_M; % Inherited limit
B.initial_airspeed = 100*MPH_TO_MS;
B.max_airspeed = 350*MPH_TO_MS;
end
