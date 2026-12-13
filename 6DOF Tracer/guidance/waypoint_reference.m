function position = waypoint_reference(t,waypoints,waypoint_times)
% Generates predefined reference positions.
% t: Requested reference times [s]
% waypoints: Nx3 waypoint matrix in NED coordinates [m]
% waypoint_times: Nx1 waypoint times [s]

%% Validate waypoint dimensions
if size(waypoints,2) ~= 3 || size(waypoints,1) < 2
    error('Waypoints must be an Nx3 matrix with at least two rows.');
end

waypoint_times = waypoint_times(:);
t = t(:);

if size(waypoints,1) ~= length(waypoint_times)
    error('Each waypoint must have an associated time.');
end

%% Validate reference data
if any(~isfinite(waypoints(:))) || any(~isfinite(waypoint_times))
    error('Waypoint data must be finite.');
end

if any(diff(waypoint_times) <= 0)
    error('Waypoint times must be strictly increasing.');
end

if any(~isfinite(t)) || any(t < waypoint_times(1)) || ...
        any(t > waypoint_times(end))
    error('Reference time is outside the planned trajectory.');
end

%% Interpolate reference positions
position = interp1(waypoint_times,waypoints,t,'linear');
end
