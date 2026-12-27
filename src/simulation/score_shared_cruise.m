function study = score_shared_cruise(A,B)
% SCORE_SHARED_CRUISE Compare completed independent flights in one NED frame.
original = research_jet_parameters();
study.baseline = level_flight_demand(300*1852/3600,9000,original);

%% Register each original NED log once and evaluate separation after flight
duration_s = B.cfg.duration_s;
t = (0:5*duration_s).'/5;
if ~isequal(size(A.t),size(t)) || ~isequal(size(B.t),size(t)) || ...
        max(abs(A.t-t)) > 1e-9 || max(abs(B.t-t)) > 1e-9
    error('AAR:SharedClock','Both flights must span the entire trial at 5 Hz.');
end
replay.A = struct('t',A.t,'X',A.X,'origin_m',[0,0,0],'source','Independent tanker');
replay.B = struct('t',B.t,'X',B.X,'origin_m',[0,1000,0],'source','Comparison receiver');
posA = A.X(:,1:3)+replay.A.origin_m;
posB = B.X(:,1:3)+replay.B.origin_m;
replay.report = analyze_ned_separation(t,posA,t,posB,1000,750,0.2);
study.scene = prepare_shared_scene(replay,duration_s);
study.report = replay.report;
study.tanker = A;
study.receiver = B;

%% Score the fixed references and actual motion separately
H = B.history;
M = replay.report.metrics;
last = t >= duration_s-300;
stable = abs(H.Altitude_m-B.cfg.target_m) <= 1 & abs(H.Climb_ms) <= 0.1;
altHold = sustained_time(t,stable);
cruiseHold = sustained_time(t,stable & t >= B.cfg.cruise_start_s & ...
    abs(H.TAS_ms-B.cfg.cruise_ms) <= 0.1);
[peak,idx] = max(study.scene.distance_m);
study.summary = table(altHold,cruiseHold,peak/1000,t(idx),M.Minimum_m/1000,M.MinTime_s, ...
    M.Final_m/1000,mean(A.history.TAS_ms(last)),mean(H.TAS_ms(last)), ...
    'VariableNames',{'AltitudeHold_s','CruiseHold_s','Peak_km','PeakTime_s', ...
    'Closest_km','ClosestTime_s','Final_km','MeanTanker_ms','MeanReceiver_ms'});

%% Resolve the observed gap at key events in the common NED frame
event = ["Start";"Largest gap";"Closest";"Altitude hold";"Cruise hold";"End"];
times = [t(1);t(idx);M.MinTime_s;altHold;cruiseHold;t(end)];
delta = interp1(t,posA-posB,times,'linear');
study.events = table(event,times,delta(:,1),delta(:,2),delta(:,3),vecnorm(delta,2,2), ...
    'VariableNames',{'Event','Time_s','North_m','East_m','Down_m','Range_m'});
end

function stamp = sustained_time(t,inside)
%% First time after the final violation, including the no-capture case
last = find(~inside,1,'last');
stamp = NaN;
if isempty(last)
    stamp = t(1);
elseif last < numel(t)
    stamp = t(last+1);
end
end
