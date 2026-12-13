function report = separation_monitor(t,separation,caution_limit,warning_limit)
% Offline separation safety analysis.
% t: Recorded simulation time [s]
% separation: Recorded separation measurements [m]

%% Format inputs
t = t(:);
separation = separation(:);

%% Validate inputs
if isempty(t) || length(t) ~= length(separation)
    error('Invalid time or separation dimensions.');
end

if any(~isfinite(t)) || any(~isfinite(separation))
    error('Inputs must be finite.');
end

if any(diff(t) <= 0) || any(separation < 0)
    error('Invalid time or separation values.');
end

if ~isscalar(caution_limit) || ~isscalar(warning_limit) || ...
        ~isfinite(caution_limit) || ~isfinite(warning_limit) || ...
        warning_limit <= 0 || caution_limit <= warning_limit
    error('Invalid safety thresholds.');
end

%% Classify separation measurements
status = zeros(size(separation));
status(separation <= caution_limit) = 1;
status(separation <= warning_limit) = 2;

%% Identify safety status changes
event_idx = find(diff(status) ~= 0) + 1;
previous_status = status(event_idx-1);
new_status = status(event_idx);

%% Generate event log
labels = ["Normal";"Caution";"Warning"];

events = table(t(event_idx), ...
    labels(previous_status+1), ...
    labels(new_status+1), ...
    'VariableNames',{'Time','PreviousStatus','NewStatus'});

%% Store analysis results
report.status = status;
report.events = events;
report.initial_status = status(1);
report.final_status = status(end);
report.normal_samples = sum(status == 0);
report.caution_samples = sum(status == 1);
report.warning_samples = sum(status == 2);
report.minimum = min(separation);
report.maximum = max(separation);
report.mean = mean(separation);
report.event_count = height(events);
end
