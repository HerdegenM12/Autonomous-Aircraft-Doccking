function [pA,pB] = aircraft_screening_parameters()
% AIRCRAFT_SCREENING_PARAMETERS Opt-in engineering estimates for simulation.
% Keep the original reference-only structures and generic aircraft unchanged.

%% Select the engine families without changing either published rating
[pA,pB] = aircraft_reference_parameters();
pA = attach_engine(pA,'high_bypass',11000);
pB = attach_engine(pB,'dry_turbojet',10000);
end

function p = attach_engine(p,family,max_height)
%% Model settings are assumptions, not measured installed performance
p.engine.family = family;
p.engine.TR = 1.0; % Assumed total-temperature break ratio
p.engine.retained = 1.0; % Fraction retained in a sensitivity scenario
p.engine.max_height_m = max_height;
p.engine.max_mach = 0.8; % Analysis domain, separate from aircraft limits
p.engine.is_estimate = true;
p.reference_only = false;
end
