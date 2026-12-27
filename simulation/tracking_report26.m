function study=tracking_report26(A,B)
cfg=B.cfg; t=B.t;
idx=1:numel(t);
A.t=A.t(idx); A.X=A.X(idx,:); A.broadcast=A.broadcast(idx,:);
replay.A=struct('t',t,'X',A.X,'origin_m',[0 0 0],'source','Predetermined tanker');
replay.B=struct('t',t,'X',B.X,'origin_m',[0 0 0],'source','Tracking receiver');
replay.report=analyze_ned_separation(t,A.X(:,1:3),t,B.X(:,1:3),1000,750,0.2);
study.scene=prepare_shared_scene(replay,t(end));
study.report=replay.report;
study.tanker=A; study.receiver=B;
[inside,err,rel,rerr]=tracking_gate26(B.truth,A.broadcast,B.slot);
edges=diff([false;inside;false]);
first=find(edges==1); last=find(edges==-1)-1;
dur=t(last)-t(first);
study.windows=table(t(first),t(last),dur,'VariableNames',{'Start_s','End_s','Duration_s'});
longest=max([0;dur]);
j=find(dur>=cfg.hold_s-1e-8,1);
completion=NaN;
if ~isempty(j), completion=t(first(j))+cfg.hold_s; end
clearOfAlerts=isempty(study.report.caution) && isempty(study.report.warning);
pass=~isempty(j) && clearOfAlerts;
status="Timeout";
if pass, status="Held"; elseif ~clearOfAlerts, status="Separation alert"; end
study.history=table(t,err,rel,rerr,inside,'VariableNames', ...
    {'Time_s','StationError_m','RelativeSpeed_ms','RangeError_m','Inside'});
study.summary=table(cfg.start_m,cfg.heading_deg,cfg.seed,status,completion,longest, ...
    err(end),study.report.metrics.Minimum_m,max(B.history.TAS_ms),pass, ...
    'VariableNames',{'Start_m','Heading_deg','Seed','Result','Completed_s','LongestHold_s', ...
    'FinalError_m','MinRange_m','PeakTAS_ms','Pass'});
end
