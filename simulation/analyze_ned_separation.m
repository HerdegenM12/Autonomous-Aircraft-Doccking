function report = analyze_ned_separation(tA,pA,tB,pB,caution_m,warning_m,max_gap_s)
% ANALYZE_NED_SEPARATION Offline CG separation on overlapping NED position logs.
% pA and pB are N-by-3 arrays [m] in the same frame. Time is in seconds.

%% Check clocks and reject gaps spanning the common observation period
validateattributes(max_gap_s,{'double'},{'real','scalar','positive','finite'});
validateattributes(caution_m,{'double'},{'real','scalar','positive','finite'});
validateattributes(warning_m,{'double'},{'real','scalar','positive','finite','<',caution_m});
tA = check_input(tA,pA);
tB = check_input(tB,pB);
lo = max(tA(1),tB(1));
hi = min(tA(end),tB(end));
if hi <= lo
    error('AAR:NoOverlap','A positive common time interval is required.');
end
check_gaps(tA,lo,hi,max_gap_s);
check_gaps(tB,lo,hi,max_gap_s);

%% Interpolate positions at the union of native sample times within overlap
t = union(tA(tA >= lo & tA <= hi),tB(tB >= lo & tB <= hi));
t = t(:);
a = interp1(tA,pA,t,'linear');
b = interp1(tB,pB,t,'linear');
relative = b-a;
horizontal = hypot(relative(:,1),relative(:,2));
vertical = abs(relative(:,3));
distance = hypot(horizontal,vertical);
sampled = separation_monitor(t,distance,caution_m,warning_m);
history = array2table([t,a,b,horizontal,vertical,distance,sampled.status], ...
    'VariableNames',{'Time_s','NorthA_m','EastA_m','DownA_m','NorthB_m', ...
    'EastB_m','DownB_m','Horizontal_m','Vertical_m','Distance_m','Status'});

%% Minimize distance on each recorded interval without extrapolation
start = relative(1:end-1,:);
step = diff(relative,1,1);
step2 = sum(step.^2,2);
moving = step2 > 0;
center = zeros(size(step2));
center(moving) = -sum(start(moving,:).*step(moving,:),2)./step2(moving);
fraction = max(0,min(1,center));
nearest = start+fraction.*step;
ranges = sqrt(sum(nearest.^2,2));
[minimum_m,i] = min(ranges);
dt = diff(t);
minimum_s = t(i)+fraction(i)*dt(i);
intervals = table(t(1:end-1),t(2:end),t(1:end-1)+fraction.*dt,ranges, ...
    'VariableNames',{'Start_s','End_s','MinTime_s','MinDistance_m'});

%% Report nested threshold windows and mutually exclusive durations
caution = windows(t,start,step,step2,center,ranges,caution_m);
warning = windows(t,start,step,step2,center,ranges,warning_m);
inside_s = sum(caution.Duration_s);
warning_s = sum(warning.Duration_s);
duration_s = hi-lo;
metrics = table(duration_s,minimum_m,minimum_s,distance(end), ...
    max(0,duration_s-inside_s),max(0,inside_s-warning_s),warning_s, ...
    'VariableNames',{'Duration_s','Minimum_m','MinTime_s','Final_m', ...
    'Normal_s','CautionOnly_s','Warning_s'});
report.history = history;
report.sampled = sampled;
report.intervals = intervals;
report.caution = caution;
report.warning = warning;
report.metrics = metrics;
report.limits_m = [caution_m,warning_m];
report.max_gap_s = max_gap_s;
report.coincident = minimum_m == 0;
end

function t = check_input(t,p)
%% Require finite positions and strictly increasing timestamps
if ~isa(t,'double') || ~isvector(t) || ~isreal(t) || numel(t) < 2 || ...
        any(~isfinite(t)) || any(diff(t) <= 0)
    error('AAR:SeparationTime','Expected two or more finite, strictly increasing times.');
end
t = t(:);
if ~isa(p,'double') || ~isreal(p) || ~isequal(size(p),[numel(t),3]) || any(~isfinite(p(:)))
    error('AAR:SeparationPosition','Expected one finite NED position per timestamp.');
end
end

function check_gaps(t,lo,hi,limit)
%% Check each source clock before combining samples
use = t(1:end-1) < hi & t(2:end) > lo;
if any(use & diff(t) > limit+16*eps(max(1,max(abs(t)))))
    error('AAR:SeparationGap','An input gap exceeds the configured interpolation limit.');
end
end

function events = windows(t,start,step,step2,center,ranges,radius)
%% Intersect each line segment with a closed sphere and merge adjacent spans
active = find(ranges <= radius);
spans = zeros(numel(active),2);
count = 0;
for j = 1:numel(active)
    i = active(j);
    left = t(i);
    right = t(i+1);
    if step2(i) > 0
        closest = start(i,:)+center(i)*step(i,:);
        half = sqrt(max(0,radius^2-dot(closest,closest))/step2(i));
        dt = t(i+1)-t(i);
        if norm(start(i,:)) > radius
            left = t(i)+dt*max(0,min(1,center(i)-half));
        end
        if norm(start(i,:)+step(i,:)) > radius
            right = t(i)+dt*max(0,min(1,center(i)+half));
        end
    end
    if count > 0 && left <= spans(count,2)+16*eps(max(1,abs(left)))
        spans(count,2) = max(spans(count,2),right);
    else
        count = count+1;
        spans(count,:) = [left,right];
    end
end
spans = spans(1:count,:);
events = table(spans(:,1),spans(:,2),spans(:,2)-spans(:,1), ...
    'VariableNames',{'Start_s','End_s','Duration_s'});
end
