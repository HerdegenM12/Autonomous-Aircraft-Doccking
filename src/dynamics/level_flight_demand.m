function d = level_flight_demand(V,h,params)
% LEVEL_FLIGHT_DEMAND Compare required thrust with the selected propulsion model.

%% Preserve the Phase 1 output fields and engine limits
if isfield(params,'reference_only') && params.reference_only
    error('AAR:ReferenceOnly','Use level_flight_forces for unpowered reference data.');
end
s = level_flight_forces(V,h,params);
atm = atmosphere(h);
[~,~,available] = propulsion(1,params,atm,V/atm.a);
validateattributes(available,{'numeric'},{'real','scalar','finite','positive'});
d = struct('alpha',s.alpha,'required',s.required,'available',available, ...
    'margin',NaN,'fraction',NaN,'aero',s.aero,'status','angle_limit');
if strcmp(s.status,'angle_limit')
    return;
end

%% Report demand even when the engine cannot supply it
d.margin = d.available - d.required;
d.fraction = d.required/d.available;
if d.fraction < 0 || d.fraction > 1
    d.status = 'thrust_limit';
else
    d.status = 'within_limits';
end
end
