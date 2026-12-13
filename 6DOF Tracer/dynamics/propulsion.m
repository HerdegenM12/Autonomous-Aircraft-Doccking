function [F,M,T] = propulsion(throttle,params)
% PROPULSION Simplified axial thrust model.
% throttle: Normalized throttle command [0,1]
% params: Aircraft parameter structure
% F: Propulsion force vector [N]
% M: Propulsion moment vector [N*m]
% T: Generated thrust [N]

%% Validate throttle
if ~isscalar(throttle) || ~isfinite(throttle)
    error('Throttle must be a finite scalar.');
end

%% Limit throttle input
throttle = max(0,min(1,throttle));

%% Calculate thrust
T = throttle*params.Tmax;

%% Body-frame forces and moments
F = [T;0;0];
M = zeros(3,1);
end
