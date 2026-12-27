function scene = prepare_shared_scene(replay,duration_s)
% PREPARE_SHARED_SCENE Associate existing poses with the Phase 10 common clock.

%% Retain the 600 s legacy clock unless a specific duration is requested
if nargin < 2
    duration_s = 600;
end
validateattributes(duration_s,{'double'},{'real','scalar','finite','integer','positive'});
expected = (0:5*duration_s).'/5;
H = replay.report.history;
t = H.Time_s;
if ~isequal(size(t),size(expected)) || any(~isfinite(t)) || any(abs(t-expected) > 1e-9)
    error('AAR:ReplayClock','Expected the complete requested interval at 5 Hz.');
end
scene.t = t;
scene.A = poses(replay.A,t,[H.NorthA_m,H.EastA_m,H.DownA_m]);
scene.B = poses(replay.B,t,[H.NorthB_m,H.EastB_m,H.DownB_m]);

%% Preserve the verified separation and remember alerts even across skipped frames
distance = vecnorm(scene.A.enu_m-scene.B.enu_m,2,2);
if any(~isfinite(H.Distance_m)) || max(abs(H.Distance_m-distance)) > 1e-6
    error('AAR:ReplayDistance','Recorded separation disagrees with registered positions.');
end
scene.distance_m = H.Distance_m;
scene.status = H.Status;
scene.limits_m = replay.report.limits_m;
if ~all(ismember(scene.status,[0,1,2]))
    error('AAR:ReplayStatus','Unknown status code.');
end
scene.peak_status = cummax(scene.status);
events = {replay.report.caution,replay.report.warning};
for j = 1:2
    if ~isempty(events{j})
        seen = t >= min(events{j}.Start_s);
        scene.peak_status(seen) = max(scene.peak_status(seen),j);
    end
end
end

function pose = poses(log,t,registered)
%% Only transform the plotting origin. Body velocities and Euler angles stay native
n = numel(t);
if numel(log.t) < n || size(log.X,2) ~= 12 || size(log.X,1) ~= numel(log.t) || ...
        ~isequal(size(log.origin_m),[1,3]) || any(~isfinite(log.origin_m))
    error('AAR:ReplayLog','Expected an intact local state history and NED origin.');
end
time = log.t(:);
if any(~isfinite(time)) || any(diff(time) <= 0) || max(abs(time(1:n)-t)) > 1e-9
    error('AAR:ReplayClock','Native samples do not match the shared time grid.');
end
pose.X = log.X(1:n,:);
pos = pose.X(:,1:3)+log.origin_m;
if any(~isfinite(pose.X(:))) || any(~isfinite(registered(:))) || ...
        max(abs(pos(:)-registered(:))) > 1e-6
    error('AAR:ReplayPose','Recorded pose and registered CG disagree.');
end
pose.shift_m = [log.origin_m(2),log.origin_m(1),-log.origin_m(3)];
pose.enu_m = [pos(:,2),pos(:,1),-pos(:,3)];
pose.tas_ms = vecnorm(pose.X(:,4:6),2,2);
end
