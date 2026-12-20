function result = assess_separation_hold(pair,offset_m,hold_s)
% ASSESS_SEPARATION_HOLD Score finished logs only. No commands are returned.

%% Require the complete registered timeline and velocity records
validateattributes(offset_m,{'double'},{'real','finite','size',[1,3]});
validateattributes(hold_s,{'double'},{'real','finite','positive','scalar'});
t = pair.scene.t;
A = pair.tanker.history;
B = pair.receiver.truth;
H = pair.report.history;
if ~isequal(t,H.Time_s) || size(B,1) ~= numel(t) || height(A) ~= numel(t) || ...
        numel(t) < 2 || any(~isfinite(t)) || max(abs(diff(t)-0.2)) > 1e-9
    error('AAR:HoldClock','A complete 5 Hz replay is required.');
end
position = [H.NorthA_m-H.NorthB_m,H.EastA_m-H.EastB_m,H.DownA_m-H.DownB_m];
velocity = [A.VN_ms,A.VE_ms,A.VD_ms]-B(:,4:6);
if any(~isfinite([position,velocity]),'all') || ...
        max(abs(vecnorm(position,2,2)-H.Distance_m)) > 1e-6
    error('AAR:HoldHistory','Invalid paired position or velocity records.');
end

%% Compare the signed NED offset and full relative velocity at each sample
delta = position-offset_m;
error_m = vecnorm(delta,2,2);
relative_ms = vecnorm(velocity,2,2);
rangeError_m = abs(H.Distance_m-norm(offset_m));
inside = rangeError_m <= 5 & error_m <= 15 & abs(delta(:,3)) <= 2 & relative_ms <= 0.2;
edges = diff([false;inside;false]);
first = find(edges == 1);
last = find(edges == -1)-1;
duration = t(last)-t(first);
elapsed = zeros(size(t));
for j = 1:numel(first)
    rows = first(j):last(j);
    elapsed(rows) = t(rows)-t(first(j));
end
result.windows = table(t(first),t(last),duration, ...
    'VariableNames',{'Start_s','End_s','Duration_s'});
result.longest_s = max([0;duration]);
result.noAlerts = isempty(pair.report.caution) && isempty(pair.report.warning);
result.held = result.longest_s+1e-9 >= hold_s;
result.holdWithoutAlerts = result.held && result.noAlerts;
result.offset_m = offset_m;
result.required_s = hold_s;
result.history = table(t,rangeError_m,error_m,relative_ms,inside,elapsed, ...
    'VariableNames',{'Time_s','RangeError_m','OffsetError_m','RelativeSpeed_ms','Inside','Elapsed_s'});
end
