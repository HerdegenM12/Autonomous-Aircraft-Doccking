function flight = simulate_tanker_random(seed,retained,profile,segmentCount,plan)
% SIMULATE_TANKER_RANDOM Independent transport in still air at the Phase 6 loading.
% Omit seed for a clock-based run. Supply an integer for repeatable research.

%% Preserve the independent default unless the optional plan is requested
if nargin < 5
    plan = 'random';
end
if ~any(strcmp(plan,{'random','scheduled','trailing'}))
    error('AAR:TankerPlan','Use random, scheduled or trailing.');
end
if nargin < 3
    profile = 'current';
end
if nargin < 4
    segmentCount = 10;
end
validateattributes(segmentCount,{'double'},{'scalar','real','finite','integer','positive'});

%% Initialize an isolated stream and reject infeasible starting trim
if nargin < 1 || isempty(seed)
    seed = mod(floor(1000*posixtime(datetime('now','TimeZone','UTC'))),2^32);
end
if nargin < 2
    retained = 1;
end
validateattributes(seed,{'numeric'},{'integer','scalar','real','finite','>=',0,'<',2^32});
stream = RandStream('mt19937ar','Seed',double(seed));
[A,~] = aircraft_flight_requirements(profile);
p = tanker_loading(217000,retained);
[x0,~,trim] = aircraft_trim(A.initial_airspeed,A.initial_altitude,p);

%% Keep the Phase 6 longitudinal gains and request small changes of course
cfg.target_m = A.initial_altitude;
cfg.center = [0;A.initial_airspeed];
cfg.span = [deg2rad(6);1.4];
cfg.memory = 0.25;
cfg.bank_limit = deg2rad(5);
cfg.track_gain = 1.6;
cfg.speed_gain = 0.2;
cfg.altitude_gain = 0.07;
cfg.accel_limit = 0.55;
cfg.path_gain = 0.25;
cfg.power_fraction = 0.8;
cfg.rate_limit_ms = 1;
cfg.sample_s = 0.2;
cfg.segment_s = 60;
cfg.count = segmentCount;
steps = round(cfg.segment_s/cfg.sample_s);
t = (0:cfg.count*steps).'*cfg.sample_s;
X = zeros(numel(t),12);
values = zeros(numel(t),18);
options = odeset('RelTol',1e-9,'AbsTol',1e-11,'MaxStep',0.5);

%% Select the current reference before each adaptive solve
segment.duration_s = cfg.segment_s;
segment.initial = cfg.center;
for k = 1:cfg.count
    segment.start_s = (k-1)*cfg.segment_s;
    if ~strcmp(plan,'random') && segment.start_s >= 3600
        % Return to the tanker's assigned northbound track and clock.
        v0 = cfg.center(2);
        northError = v0*segment.start_s-x0(1);
        east_m = 850;
        if strcmp(plan,'trailing')
            east_m = 1000;
        end
        correction = [(east_m-x0(2))/(250*v0);northError/250];
        bound = [deg2rad(5);cfg.span(2)];
        segment.goal = cfg.center+min(bound,max(-bound,correction));
    else
        draw = cfg.center + cfg.span.*(2*rand(stream,2,1)-1);
        segment.goal = cfg.memory*segment.initial + (1-cfg.memory)*draw;
    end
    idx = (k-1)*steps + (1:steps+1);
    [ts,xs] = ode45(@(s,x) tanker_model(s,x,p,cfg,segment),t(idx),x0,options);
    if numel(ts) ~= steps+1 || any(~isfinite(xs(:))) || ts(end) ~= t(idx(end))
        error('AAR:TankerIntegration','Incomplete history in interval %d.',k);
    end
    if k > 1 && ~isequal(xs(1,:),X(idx(1),:))
        error('AAR:TankerContinuity','State discontinuity in interval %d.',k);
    end
    first = 1 + (k > 1);
    X(idx(first:end),:) = xs(first:end,:);
    for j = first:steps+1
        x = xs(j,:).';
        [dx,data,cmd,ref] = tanker_model(ts(j),x,p,cfg,segment);
        normal = data.aero.L + data.thrust*sin(data.aero.alpha);
        values(idx(j),:) = [ref.',dx(1:3).',data.aero.V,cmd.course, ...
            data.aero.alpha,data.aero.beta,cmd.attitude(1),cmd.raw_throttle, ...
            cmd.throttle,data.thrust,data.available_thrust, ...
            dot(data.F_total,x(4:6)),normal/p.weight,dx(7),dx(9)];
    end
    segments(k) = segment; %#ok<AGROW>
    x0 = xs(end,:).';
    segment.initial = segment.goal;
end

%% Separate recorded NED positions from controller and simulation diagnostics
record = array2table([t,X(:,1:3)],'VariableNames',{'Time_s','North_m','East_m','Down_m'});
H = array2table([t,values],'VariableNames',{'Time_s','CourseRef_rad','SpeedRef_ms', ...
    'VN_ms','VE_ms','VD_ms','TAS_ms','Course_rad','Alpha_rad','Beta_rad','BankRef_rad', ...
    'RawThrottle','Throttle','Thrust_N','Available_N','Power_W','NormalLoad_g', ...
    'RollRate_rads','YawRate_rads'});
H.Altitude_m = -X(:,3);
H.Bank_rad = X(:,7);
H.Pitch_rad = X(:,8);
H.Heading_rad = X(:,9);
H.SpeedError_ms = H.SpeedRef_ms - H.TAS_ms;
H.Work_J = cumtrapz(t,H.Power_W);
H.EnergyGain_J = p.weight*(H.Altitude_m - cfg.target_m) + ...
    0.5*p.mass*(H.TAS_ms.^2 - A.initial_airspeed^2);
metrics.seed = seed;
metrics.retained = retained;
metrics.peak_bank_deg = rad2deg(max(abs(H.Bank_rad)));
metrics.peak_h_error_m = max(abs(H.Altitude_m - cfg.target_m));
metrics.peak_speed_error_ms = max(abs(H.SpeedError_ms));
metrics.peak_throttle_pct = 100*max(H.Throttle);
metrics.saturation_s = trapz(t,double(H.RawThrottle > 1 | H.RawThrottle < 0));
metrics.peak_work_error_J = max(abs(H.Work_J - H.EnergyGain_J));
flight = struct('t',t,'X',X,'record',record,'history',H,'metrics',metrics, ...
    'params',p,'cfg',cfg,'segments',segments,'initial_trim',trim);
end

function [dx,data,cmd,ref] = tanker_model(t,x,p,cfg,segment)
%% Supply current scalar references and the transport's own state only
ref = tanker_reference(t,segment);
cfg.course_rad = ref(1);
cfg.speed_ms = ref(2);
cmd = receiver_turn_control(x,p,cfg);
[dx,data] = controlled_aircraft_model(t,x,cmd.throttle,cmd.attitude,p,cmd.omega_ref);
end
