function [view,event] = inspect_probe_replay(pair)
% INSPECT_PROBE_REPLAY Evaluate completed logs. Truncate the display only.

%% Set fixed dimensions using the original mesh centerline lengths
receiver = research_jet_parameters();
scene = pair.scene;
g.scales = [pair.tanker.params.length/14.4,receiver.length/8];
g.probe_m = 2;
g.radius_m = 0.48;
g.hose_m = 6*g.scales(1);
scene.equipment25 = g;

%% Exclude intervals beyond the maximum possible combined reach
reach = 7.2*g.scales(1)+g.hose_m+4*g.scales(2)+g.probe_m+2*g.radius_m;
near = find(pair.report.intervals.MinDistance_m <= reach);
event = struct('entry_s',NaN,'time_s',NaN,'kind',"miss",'local_m',[NaN,NaN,NaN]);
if ~isempty(near)
    rows = near(1):(near(end)+1);
    q = zeros(numel(rows),3);
    for k = 1:numel(rows)
        frame = shared_replay_frame(scene,rows(k),6,false);
        q(k,:) = frame.local_m;
    end
    event = probe_contact(scene.t(rows),q,g.radius_m);
end

%% Interpolate the last display pose at first touch without changing flight logs
view = scene;
view.contact25 = event;
if isnan(event.time_s)
    return
end
j = find(scene.t >= event.time_s,1);
w = (event.time_s-scene.t(j-1))/(scene.t(j)-scene.t(j-1));
for key = {'A','B'}
    name = key{1};
    for field = {'X','enu_m','tas_ms'}
        id = field{1};
        data = scene.(name).(id);
        view.(name).(id) = [data(1:j-1,:);data(j-1,:)+w*(data(j,:)-data(j-1,:))];
    end
end
view.t = [scene.t(1:j-1);event.time_s];
view.distance_m = vecnorm(view.A.enu_m-view.B.enu_m,2,2);
view.status = double(view.distance_m <= scene.limits_m(1))+double(view.distance_m <= scene.limits_m(2));
view.peak_status = scene.peak_status(1:j);
view.peak_status(end) = max(view.status(end),view.peak_status(end-1));
end
