function B = receiver_track26(cfg,broadcast,progress)
% Closed-loop receiver. Shared NED coordinates already include the initial offset.
if nargin<3, progress=[]; end
[~,req]=aircraft_flight_requirements();
p=research_jet_parameters();
p.flaps.clean_CD0=0.020;
p.k=0.057;
p=research_jet_flaps(p,0);
x=aircraft_trim(cfg.start_ms,cfg.start_m,p);
x(1:2)=cfg.start_NE_m;
x(9)=deg2rad(cfg.heading_deg);
t=(0:cfg.limit_s*5)'/5;
n=numel(t);
assert(isequal(size(broadcast),[n,6]) && cfg.sample_s==0.2);
stream=RandStream('mt19937ar','Seed',cfg.seed);
bias=[8 -6 4];
cal=bias+cfg.sigma(1)*normal26(stream,500,3);
biasHat=estimate_sensor_bias(cal,cfg.sigma(1));
noise=normal26(stream,n,6).*cfg.sigma.';
noise(:,1:3)=noise(:,1:3)+bias-biasHat;
lost=t>=cfg.outage_s(1) & t<cfg.outage_s(2);
noise(lost,:)=NaN;
X=zeros(n,12); truth=zeros(n,6); estimate=zeros(n,6);
slot=zeros(n,3); values=zeros(n,10);
% Only Phase 28 opts into a different vertical command limit.
adaptive=isfield(cfg,'strategy28') && strcmp(cfg.strategy28,'adaptive');
if adaptive
    cap=3;
    timing=zeros(n,3);
end
energy=zeros(n,3);
nav=[]; count=0;
for i=1:n
    if ~isempty(progress) && mod(i-1,100)==0
        if ~progress(t(i),cfg.limit_s,-x(3))
            error('AAR:Cancelled33','Run stopped. The last completed result is unchanged.');
        end
    end
    X(i,:)=x.';
    R=rotation_matrix(x(7),x(8),x(9));
    truth(i,:)=[x(1:3);R*x(4:6)].';
    nav=receiver_navigation_step(nav,(truth(i,:)+noise(i,:)).',cfg.sample_s,cfg.sigma,cfg.q);
    estimate(i,:)=nav.x.';
    sensed=[nav.x(1:3);R.'*nav.x(4:6);x(7:12)];
    packet=broadcast(i,:).';
    [ref,point]=tracking_command26(nav.x,packet,cfg);
    slot(i,:)=point.';
    cfg.speed_ms=ref.speed_ms;
    cfg.course_rad=ref.course_rad;
    cfg.target_m=ref.target_m;
    if adaptive
        [cap,tc,tx,ps]=energy_limit28(sensed,nav.x,packet,point,p,cfg,cap);
        cfg.rate_limit_ms=cap;
        timing(i,:)=[tc tx ps];
    end
    cmd=receiver_turn_control(sensed,p,cfg);
    [k1,data]=controlled_aircraft_model(t(i),x,cmd.throttle,cmd.attitude,p,cmd.omega_ref);
    if any(~isfinite([x;k1])) || data.aero.V>req.max_airspeed || data.aero.V<65 || ...
            -x(3)>req.max_altitude || x(3)>=0 || data.aero.alpha<deg2rad(-5) || ...
            data.aero.alpha>deg2rad(10) || abs(data.aero.beta)>=deg2rad(10) || abs(x(7))>=deg2rad(45)
        error('AAR:TrackingEnvelope','Receiver left the model envelope at %.1f s.',t(i));
    end
    energy(i,:)=[cfg.rate_limit_ms cmd.rate_ms data.available_thrust*(1-cmd.throttle)];
    values(i,:)=[data.aero.V,ref.speed_ms,cmd.course,ref.course_rad,ref.target_m, ...
        cmd.attitude(1),cmd.throttle,data.aero.alpha,data.aero.beta,-k1(3)];
    % Truth only scores the trial and ends the run. Never used to set references.
    inside=tracking_gate26(truth(i,:),broadcast(i,:),slot(i,:));
    if inside, count=count+1; else, count=0; end
    if (count>=1+5*cfg.hold_s && mod(i-1,5)==0) || i==n
        break
    end
    if mod(i-1,3000)==0 && i>1
        fprintf('  %5.0f s | altitude %6.0f m | station error %7.1f m\n',t(i),-x(3),norm(point-x(1:3)));
    end
    x=step26(t(i),x,p,cmd,k1,cfg.sample_s);
end
idx=1:i;
B.t=t(idx); B.X=X(idx,:); B.truth=truth(idx,:); B.estimate=estimate(idx,:);
B.measurement=B.truth+noise(idx,:); B.cfg=cfg; B.slot=slot(idx,:);
B.history=array2table(values(idx,:),'VariableNames',{'TAS_ms','SpeedRef_ms','Course_rad', ...
    'CourseRef_rad','AltitudeRef_m','BankRef_rad','Throttle','Alpha_rad','Beta_rad','Climb_ms'});
B.history.Time_s=B.t;
B.history.Altitude_m=-B.X(:,3);
B.history.Fix=~lost(idx);
B.history.RateLimit_ms=energy(idx,1);
B.history.ClimbRequest_ms=energy(idx,2);
B.history.UnusedThrust_N=energy(idx,3);
if adaptive
    B.history.BaseClimbTime_s=timing(idx,1);
    B.history.MinCloseTime_s=timing(idx,2);
    B.history.ExcessPower_ms=timing(idx,3);
    B.cfg.rate_limit_ms=5; % upper bound for the steady Phase 27 survey
end
end

function z=normal26(stream,n,k)
u=rand(stream,k,n).';
z=sqrt(2)*erfinv(2*max(eps,min(1-eps,u))-1);
end

function x=step26(t,x,p,cmd,k1,dt)
% Two 0.1 s RK4 steps for each 0.2 s held command, including body-rate reference.
h=dt/2;
u=cmd.throttle; a=cmd.attitude; w=cmd.omega_ref;
for j=1:2
    if j==2, k1=controlled_aircraft_model(t,x,u,a,p,w); end
    k2=controlled_aircraft_model(t+h/2,x+h*k1/2,u,a,p,w);
    k3=controlled_aircraft_model(t+h/2,x+h*k2/2,u,a,p,w);
    k4=controlled_aircraft_model(t+h,x+h*k3,u,a,p,w);
    x=x+(h/6)*(k1+2*k2+2*k3+k4);
    t=t+h;
end
end
