function [F,M,T,available] = propulsion(throttle,params,atm,mach)
% PROPULSION Quasi-steady axial thrust [N] and moment about the CG [N m].
% Generic aircraft retain the two-input constant-thrust interface.
% Engine-class estimates require the current atmosphere and true Mach.

%% Select the current full-thrust estimate
validateattributes(throttle,{'numeric'},{'real','scalar','finite'});
if isfield(params,'reference_only') && params.reference_only
    error('AAR:ReferenceOnly','No in-flight thrust model is configured.');
end
if isfield(params,'engine')
    if nargin < 4
        error('AAR:FlightCondition','Supply atmosphere and Mach for this engine.');
    end
    engine = params.engine;
    validateattributes(engine.retained,{'numeric'},{'real','scalar','finite','>',0,'<=',1});
    validateattributes(params.rating_N,{'numeric'},{'real','scalar','finite','positive'});
    available = params.rating_N*engine.retained*jet_thrust_lapse(atm,mach,engine);
else
    available = params.Tmax;
end

%% Preserve bounded linear throttle and the existing thrust line
T = max(0,min(1,throttle))*available;
F = [T;0;0];
M = zeros(3,1);
end
