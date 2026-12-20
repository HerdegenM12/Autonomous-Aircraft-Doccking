function lapse = jet_thrust_lapse(atm,M,engine)
% JET_THRUST_LAPSE Normalized engine-class correlation at a given ISA state.
% See PHASE3.md for assumptions, equations and the static normalization.

%% Reject extrapolation beyond the screening domain
validateattributes(M,{'numeric'},{'real','scalar','finite','nonnegative'});
validateattributes(atm.h,{'numeric'},{'real','scalar','finite','nonnegative'});
validateattributes(atm.T,{'numeric'},{'real','scalar','finite','positive'});
validateattributes(atm.P,{'numeric'},{'real','scalar','finite','positive'});
if atm.h > engine.max_height_m || M > engine.max_mach
    error('AAR:EngineDomain','Outside the propulsion screening domain.');
end
if ~isequal(engine.TR,1.0)
    error('AAR:EngineTR','Static normalization assumes TR = 1.0.');
end

%% Total temperature and pressure relative to sea-level ISA
ram = 1 + 0.2*M^2;
theta = (atm.T/288.15)*ram;
delta = (atm.P/101325)*ram^3.5;
excess = max(theta - engine.TR,0);

%% Mattingly-type correlations normalized at static sea-level conditions
switch engine.family
    case 'high_bypass'
        shape = 1 - 0.49*sqrt(M) - 3*excess/(1.5 + M);
    case 'dry_turbojet'
        % The common 0.8 multiplier cancels in the static ratio.
        shape = 1 - 0.16*sqrt(M) - 24*excess/((9 + M)*theta);
    otherwise
        error('AAR:EngineFamily','Unknown propulsion family.');
end
lapse = delta*shape;
if ~isfinite(lapse) || lapse <= 0
    error('AAR:InvalidLapse','Nonpositive or nonfinite thrust ratio.');
end
end
