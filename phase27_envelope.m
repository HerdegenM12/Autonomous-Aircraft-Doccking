function out = phase27_envelope(study26,showPlots)
% PHASE27_ENVELOPE   Read-only performance diagnostics for Phase 26.
% Put this file beside main_phase26.m. Run from that folder.
%   env27 = phase27_envelope(study26);  % overlay an existing receiver log
%   env27 = phase27_envelope();         % steady-state survey alone
%   env27 = phase27_envelope([],false); % no graphics
% No integration, change of controller or edit to study26 occurs here.
% Units are SI. Speeds are true airspeeds. Angles in output tables are degrees.
if nargin<1, study26=[]; end
if nargin<2, showPlots=true; end
root=fileparts(mfilename('fullpath'));
oldPath=path;
guard=onCleanup(@()path(oldPath)); 
for folder={'vehicles','dynamics','environment','utilities','control'}
    addpath(fullfile(root,folder{1}));
end
[A,B]=aircraft_flight_requirements();
cfg=receiver_climb_settings(1,8900);
% Mirror the clean polar in receiver_track26, not the default polar.
p=research_jet_parameters();
p.flaps.clean_CD0=0.020; p.k=0.057;
p=research_jet_flaps(p,0);
vMatch=A.initial_airspeed;
vCommand=156; vFloor=65; vStart=110;
hStation=A.initial_altitude-100;
bank=20;
if ~isempty(study26)
    cfg=study26.receiver.cfg;
    hStation=A.initial_altitude-cfg.below_m;
    vStart=cfg.start_ms;
    bank=rad2deg(cfg.bank_limit);
end
% The altitude and speed caps are model restrictions, not measured limits.
H=unique([50 100 250:250:9000 hStation 9100 B.max_altitude]).';
V=unique([vFloor:1:floor(B.max_airspeed) vStart vMatch vCommand B.max_airspeed]);
banks=[0 bank];
shape=[numel(H),numel(V),numel(banks)];
alpha=nan(shape); available=nan(shape); required=nan(shape);
margin=nan(shape); throttle=nan(shape); ps=nan(shape);
feasible=false(shape); angleFloor=nan(numel(H),2);
% For a coordinated steady bank use equivalent normal load W/cos(phi).
% level_flight_demand uses weight only for the lift balance. Aircraft
% mass, engine and the true weight in the energy equation stay unchanged.
for k=1:2
    loadCase=p;
    loadCase.weight=p.weight/cosd(banks(k));
    for j=1:numel(H)
        atm=atmosphere(H(j));
        a=deg2rad(10);
        cl=p.CL0+p.CLalpha*a;
        cd=p.CD0+p.k*cl^2;
        angleFloor(j,k)=sqrt(2*loadCase.weight/(atm.rho*p.S*(cl+cd*tan(a))));
        for i=1:numel(V)
            d=level_flight_demand(V(i),H(j),loadCase);
            available(j,i,k)=d.available;
            if strcmp(d.status,'angle_limit'), continue; end
            alpha(j,i,k)=rad2deg(d.alpha);
            required(j,i,k)=d.required;
            margin(j,i,k)=d.margin;
            throttle(j,i,k)=100*d.fraction;
            ps(j,i,k)=V(i)*d.margin*cos(d.alpha)/p.weight;
            feasible(j,i,k)=strcmp(d.status,'within_limits');
        end
    end
end
% Calculate the exact lower boundary from the angle bound when the
% entire band above it is supported. Fall back to grid data if needed.
lower=max(vFloor,angleFloor);
upper=nan(size(lower));
for k=1:2
    for j=1:numel(H)
        ok=find(feasible(j,:,k));
        if isempty(ok)
            lower(j,k)=NaN;
            continue
        end
        upper(j,k)=V(ok(end));
        if any(diff(ok)>1)
            error('AAR:DisjointBand','Feasible grid has a gap. Inspect the model before reporting a continuous band.');
        end
        first=find(V>=lower(j,k)-1e-8,1);
        if first~=ok(1), lower(j,k)=V(ok(1)); end
    end
end
out.bounds=table(H,lower(:,1),lower(:,2),upper(:,1),upper(:,2), ...
    'VariableNames',{'Altitude_m','MinLevel_ms','MinBank_ms','MaxLevelGrid_ms','MaxBankGrid_ms'});
[alt,vel,phi]=ndgrid(H,V,banks);
out.grid=table(alt(:),vel(:),phi(:),alpha(:),available(:),required(:), ...
    margin(:),throttle(:),ps(:),feasible(:),'VariableNames', ...
    {'Altitude_m','TAS_ms','Bank_deg','Alpha_deg','Available_N','Required_N', ...
    'Margin_N','Throttle_pct','SpecificExcessPower_ms','Feasible'});
out.station=out.grid(out.grid.Altitude_m==hStation & ...
    ismember(out.grid.TAS_ms,[vStart,vMatch,vCommand,B.max_airspeed]),:);
out.limits=struct('minTAS_ms',vFloor,'command_ms',vCommand,'maxTAS_ms',B.max_airspeed, ...
    'ceiling_m',B.max_altitude,'bankCommand_deg',bank,'climbCommand_ms',cfg.rate_limit_ms, ...
    'powerFraction',cfg.power_fraction,'match_ms',vMatch,'station_m',hStation);
% Independent checks for the archived Phase 26 polar and engine model.
if abs(hStation-8900)<1e-8 && abs(bank-20)<1e-8 && abs(vMatch-154.3333333333)<1e-6
    j=find(H==hStation,1); i=find(V==vMatch,1);
    actual=[margin(j,i,1),margin(j,i,2),lower(j,1),lower(j,2),ps(j,i,1)];
    expected=[686.107 638.775 76.35259 78.76456 4.305];
    tol=[0.1 0.1 0.002 0.002 0.002];
    out.reference=table(actual.',expected.',tol.',(abs(actual-expected)<=tol).', ...
        'VariableNames',{'Computed','Reference','Tolerance','Pass'},'RowNames', ...
        {'LevelMargin_N','BankMargin_N','LevelFloor_ms','BankFloor_ms','LevelPs_ms'});
    if ~all(out.reference.Pass)
        warning('AAR:EnvelopeBaseline','Reference mismatch. Inspect env27.reference and the model parameters.');
    end
end
fprintf('\nPhase 27 | Steady flight | %.0f deg bank comparison\n',bank);
disp(out.bounds(ismember(H,[100 1000 4500 6000 7500 hStation 9000 B.max_altitude]),:));
fprintf('Station altitude %.0f m | Force and energy checks\n',hStation);
disp(out.station);
out.flight=[]; out.summary=[];
if ~isempty(study26)
    [out.flight,out.summary]=inspect_log(study26.receiver,p,B,cfg,vCommand);
    fprintf('Logged flight | %.0f m start | %.1f deg | seed %d\n',cfg.start_m,cfg.heading_deg,cfg.seed);
    disp(out.summary);
end
if showPlots
    out.figure=draw_envelope(out,H,V,margin,available,required,ps,cfg);
end
end

function [log,summary]=inspect_log(R,p,req,cfg,vCommand)
% Reconstruct the Phase 26 pitch-loop constraints from recorded estimates.
% Exact logged states are used only for the separate realized-flight metrics.
t=R.t(:); x=R.X; n=numel(t); dt=[diff(t);0];
assert(n>=2 && all(diff(t)>0) && size(x,1)==n && size(R.estimate,1)==n, ...
    'Expected the original Phase 26 receiver time, state and estimate arrays.');
hist=R.history;
rateCap=repmat(cfg.rate_limit_ms,n,1);
if ismember('RateLimit_ms',hist.Properties.VariableNames)
    rateCap=hist.RateLimit_ms;
end
powerBound=zeros(n,1); request=zeros(n,1); reserve=zeros(n,1);
for i=1:n
    rot=rotation_matrix(x(i,7),x(i,8),x(i,9));
    est=R.estimate(i,:).';
    sensed=[est(1:3);rot.'*est(4:6);x(i,7:12).'];
    cfg.rate_limit_ms=rateCap(i);
    cfg.speed_ms=hist.SpeedRef_ms(i);
    cfg.target_m=hist.AltitudeRef_m(i);
    [cmd,state]=receiver_climb_control(sensed,p,cfg);
    request(i)=cmd.rate_ms;
    a=state.aero;
    powerBound(i)=cfg.power_fraction*max(0,a.V*(state.available*cos(a.alpha)-a.D))/p.weight;
    atm=atmosphere(hist.Altitude_m(i));
    [~,~,full]=propulsion(1,p,atm,hist.TAS_ms(i)/atm.a);
    reserve(i)=full*(1-hist.Throttle(i));
end
cap=request>=rateCap-1e-7;
speedCap=hist.SpeedRef_ms>=vCommand-1e-7;
limit=hist.Throttle>=1-1e-7;
log=table(t,hist.Altitude_m,hist.TAS_ms,hist.SpeedRef_ms,rad2deg(x(:,7)), ...
    hist.Climb_ms,request,powerBound,hist.Throttle*100,reserve,cap,speedCap,limit, ...
    'VariableNames',{'Time_s','Altitude_m','TAS_ms','SpeedRef_ms','Bank_deg','Climb_ms', ...
    'ClimbRequest_ms','PowerBound_ms','Throttle_pct','UnusedThrust_N', ...
    'AtClimbCommandCap','AtSpeedCommandCap','AtFullThrottle'});
summary=table(t(end)-t(1),max(hist.TAS_ms),req.max_airspeed-max(hist.TAS_ms), ...
    max(hist.Throttle)*100,min(reserve),sum(dt(cap)),sum(dt(speedCap)),sum(dt(limit)), ...
    'VariableNames',{'Duration_s','PeakTAS_ms','SpeedHeadroom_ms','PeakThrottle_pct', ...
    'MinUnusedThrust_N','ClimbCap_s','SpeedCap_s','FullThrottle_s'});
end

function fig=draw_envelope(out,H,V,margin,available,required,ps,cfg)
lim=out.limits; j=find(H==lim.station_m,1); i=find(V==lim.match_ms,1);
fig=figure('Name','Phase 27 | Receiver performance','NumberTitle','off', ...
    'Units','normalized','Position',[.07 .08 .85 .82]);
tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
nexttile
[~,fillMap]=contourf(V,H/1000,margin(:,:,1)/1000,20,'LineStyle','none');
set(fillMap,'HandleVisibility','off'); hold on
cb=colorbar; cb.Label.String='Level thrust margin (kN)';
colormap(gca,parula(128));
p1=plot(out.bounds.MinLevel_ms,H/1000,'k-','LineWidth',1.6);
p2=plot(out.bounds.MinBank_ms,H/1000,'--','Color',[0.86 .24 .13],'LineWidth',1.8);
handles=[p1 p2]; labels={'Level lower bound',sprintf('%.0f deg lower bound',lim.bankCommand_deg)};
if ~isempty(out.flight)
    handles(end+1)=plot(out.flight.TAS_ms,out.flight.Altitude_m/1000,'w-','LineWidth',2);
    labels{end+1}='Logged receiver';
end
legend(handles,labels,'Location','southwest');
xlim([60 160]); ylim([0 9.3]); grid on
xlabel('True airspeed (m/s)'); ylabel('Altitude (km)'); title('Steady flight envelope');
nexttile
plot(V,[available(j,:,1);required(j,:,1);required(j,:,2)].'/1000,'LineWidth',1.6);
grid on; hold on
xline(lim.match_ms,'--','HandleVisibility','off');
xlabel('True airspeed (m/s)'); ylabel('Thrust (kN)');
title(sprintf('Thrust at %.0f m',lim.station_m));
legend({'Available','Required, level','Required, banked'},'Location','best');
nexttile
est=ps(:,i,1); budget=cfg.power_fraction*max(0,est);
plot(H/1000,[est budget min(cfg.rate_limit_ms,budget)],'LineWidth',1.7);
grid on; xlabel('Altitude (km)'); ylabel('Specific power or rate (m/s)');
title(sprintf('Steady reference at %.2f m/s',lim.match_ms));
legend({'Specific excess power','Power allowance','Climb cap after allowance'},'Location','best');
nexttile
if ~isempty(out.flight)
    f=out.flight;
    plot(f.Time_s/60,[f.PowerBound_ms f.ClimbRequest_ms f.Climb_ms],'LineWidth',1.3);
    legend({'Power allowance','Requested climb','Actual climb'},'Location','best');
    xlabel('Elapsed time (min)'); ylabel('Rate (m/s)'); title('Logged flight and reconstructed command');
else
    plot(H/1000,[margin(:,i,1) margin(:,i,2)]/1000,'LineWidth',1.7);
    xlabel('Altitude (km)'); ylabel('Thrust margin (kN)'); title('Margin at tanker cruise speed');
    legend({'Level','Banked'},'Location','best');
end
grid on
end
