function s = level_flight_forces(V,h,params)
% LEVEL_FLIGHT_FORCES Level force balance independent of engine availability.
% V is true airspeed [m/s]. h is geometric altitude [m].

%% Retain the existing trim interval and expose endpoint force residuals
validateattributes(V,{'numeric'},{'real','scalar','finite','positive'});
atm = atmosphere(h);
bounds = deg2rad([-5,10]);
residual = @(a) vertical_balance(a,V,atm.rho,params);
s.alpha = NaN;
s.required = NaN;
s.aero = [];
s.status = 'angle_limit';
s.lower_balance_N = residual(bounds(1));
s.upper_balance_N = residual(bounds(2));
if s.lower_balance_N*s.upper_balance_N > 0
    return;
end

%% Calculate required thrust without constructing a flight state
[s.alpha,err,exitflag] = fzero(residual,bounds);
if exitflag <= 0 || ~isfinite(err) || abs(err) > 1e-9*params.weight
    error('AAR:ForceBalance','Level-flight force balance did not converge.');
end
[~,s.aero] = vertical_balance(s.alpha,V,atm.rho,params);
s.required = s.aero.D/cos(s.alpha);
s.status = 'force_solution';
end

function [balance,aero] = vertical_balance(alpha,V,rho,params)
%% Positive residual means excess upward force when drag is balanced
velocity = V*[cos(alpha);0;sin(alpha)];
[~,aero] = aerodynamics(velocity,rho,params);
balance = aero.L + aero.D*tan(alpha) - params.weight;
end
