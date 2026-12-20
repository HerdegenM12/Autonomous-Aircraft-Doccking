function [ref,rate,accel] = tanker_reference(t,segment)
% TANKER_REFERENCE Smooth course [rad] and TAS [m/s] in the current interval.

%% Interpolate the two setpoints with zero slope and curvature at both ends
s = min(1,max(0,(t - segment.start_s)/segment.duration_s));
delta = segment.goal - segment.initial;
blend = s^3*(10 + s*(-15 + 6*s));
ref = segment.initial + delta*blend;
if nargout > 1
    rate = delta*(30*s^2*(1-s)^2/segment.duration_s);
    accel = delta*(60*s*(1-s)*(1-2*s)/segment.duration_s^2);
end
end
