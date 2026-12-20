function flight = simulate_receiver_navigation(speed_ms,seed,profile,retained)
% SIMULATE_RECEIVER_NAVIGATION Independent 5 Hz outer loop in still air.
% No other aircraft data, future states or forecasts are inputs.

%% Preserve the original two-input study
if nargin < 3
    profile = 'baseline';
end
if nargin < 4
    retained = 1;
elseif ~strcmp(profile,'level')
    error('AAR:ReceiverProfile','Retained thrust input is for the level experiment only.');
end
[~,req] = aircraft_flight_requirements();
initial_speed = req.initial_airspeed;
initial_altitude = req.initial_altitude;
level = strcmp(profile,'level');
comparison = any(strcmp(profile,{'comparison','extended','sustained','scheduled','trailing'}));
switch profile
    case 'baseline'
        [~,p] = aircraft_screening_parameters();
        cfg = receiver_climb_settings(1,3000);
        start = p;
        research = false;
    case 'research'
        p = research_jet_parameters();
        cfg = receiver_climb_settings(1,9000);
        cfg.duration_s = 3200;
        start = research_jet_flaps(p,1);
        research = true;
    case {'comparison','extended','sustained','scheduled','trailing'}
        % Independent provisional aircraft using the complete Phase 20 example polar.
        p = research_jet_parameters();
        p.flaps.clean_CD0 = 0.020;
        p.k = 0.057;
        p = research_jet_flaps(p,0);
        start = research_jet_flaps(p,1);
        research = true;
        cfg = receiver_climb_settings(1,9000);
        cfg.duration_s = 3600;
        cfg.cruise_start_s = 3000;
        cfg.cruise_ms = 300*1852/3600;
        if ~strcmp(profile,'comparison')
            cfg.duration_s = 7200;
        end
        if strcmp(profile,'sustained')
            cfg.cruise_start_s = 0;
            cfg.cruise_ms = speed_ms;
        elseif strcmp(profile,'scheduled')
            % Fixed dispatch time. No state or command from the tanker.
            cfg.cruise_start_s = 6854;
        elseif strcmp(profile,'trailing')
            cfg.target_m = 8990.25;
            cfg.cruise_start_s = 6764;
        end
        cfg.polar = [p.CD0,p.k];
    case 'level'
        validateattributes(retained,{'double'},{'scalar','real','finite'});
        if retained <= 0 || retained > 1
            error('AAR:RetainedFraction','Retained thrust must be greater than 0 and at most 1.');
        end
        p = research_jet_parameters();
        p.engine.retained = retained;
        start = p;
        research = false;
        initial_speed = 85;
        initial_altitude = 9000;
        cfg = receiver_climb_settings(retained,initial_altitude);
        cfg.full_power_s = 720;
        cfg.duration_s = 1920;
    otherwise
        error('AAR:ReceiverProfile','Use baseline, research, level, comparison, extended, sustained, scheduled or trailing.');
end

%% Check clean endpoint demand and initialize from the selected start polar
validateattributes(speed_ms,{'double'},{'scalar','real','finite','>',req.initial_airspeed, ...
    '<=',req.max_airspeed});
validateattributes(seed,{'double'},{'scalar','positive','integer','<',2^32});
cfg.speed_ms = speed_ms;
cfg.seed = seed;
cfg.sigma = [3;3;3;0.15;0.15;0.15];
cfg.q = 0.035;
cfg.outage_s = [300,302];
x0 = aircraft_trim(initial_speed,initial_altitude,start);
d = level_flight_demand(speed_ms,cfg.target_m,p);
if ~strcmp(d.status,'within_limits') || d.margin <= 0
    error('AAR:ReceiverTrim','Requested speed cannot be sustained at the selected altitude.');
end
if comparison
    cruise = level_flight_demand(cfg.cruise_ms,cfg.target_m,p);
    if cfg.cruise_ms > req.max_airspeed || ~strcmp(cruise.status,'within_limits') || cruise.margin <= 0
        error('AAR:ReceiverTrim','Invalid independent cruise request.');
    end
end
t = (0:round(cfg.duration_s/cfg.sample_s)).'*cfg.sample_s;
speedRef = repmat(speed_ms,size(t));
if comparison
    speedRef(t >= cfg.cruise_start_s) = cfg.cruise_ms;
end
if strcmp(profile,'trailing')
    speedRef(t >= 6920 & t < 7080) = cfg.cruise_ms+0.5;
    if max(speedRef) > req.max_airspeed
        error('AAR:SpeedCap','Scheduled reference exceeds the speed cap.');
    end
end
n = numel(t);

%% Calibrate on separate stationary residuals using a local stream
stream = RandStream('mt19937ar','Seed',seed);
bias = [8,-6,4];
cal = bias+cfg.sigma(1)*gaussian(stream,500,3);
bias_hat = estimate_sensor_bias(cal,cfg.sigma(1));
noise = gaussian(stream,n,6).*cfg.sigma.';
noise(:,1:3) = noise(:,1:3)+bias-bias_hat;
lost = t >= cfg.outage_s(1) & t < cfg.outage_s(2);
noise(lost,:) = NaN;

%% Feed the sampled estimate to the existing outer loop only
X = zeros(n,12);
X(1,:) = x0.';
truth = zeros(n,6);
estimate = zeros(n,6);
covariance = zeros(6,6,n);
history = zeros(n,9);
work = zeros(n,1);
nav = [];
active = start;
if research
    flap_history = zeros(n,1);
end
for i = 1:n
    x = X(i,:).';
    R = rotation_matrix(x(7),x(8),x(9));
    truth(i,:) = [x(1:3);R*x(4:6)].';
    z = (truth(i,:)+noise(i,:)).';
    nav = receiver_navigation_step(nav,z,cfg.sample_s,cfg.sigma,cfg.q);
    estimate(i,:) = nav.x.';
    covariance(:,:,i) = nav.P;
    sensed = [nav.x(1:3);R.'*nav.x(4:6);x(7:12)];
    if research
        bounds = p.flaps.retract_ms;
        u = min(1,max(0,(norm(nav.x(4:6))-bounds(1))/diff(bounds)));
        demand = 1-u^2*(3-2*u);
        limit = p.flaps.rate_per_s*cfg.sample_s;
        f = active.flaps.fraction;
        if i > 1
            f = f+min(limit,max(-limit,demand-f));
        end
        active = research_jet_flaps(p,f);
        flap_history(i) = f;
    end
    if level
        cfg.full_power = t(i) >= cfg.full_power_s;
    end
    current = cfg;
    current.speed_ms = speedRef(i);
    cmd = receiver_climb_control(sensed,active,current);
    [k1,data] = derivative(t(i),x,cmd,active);
    history(i,:) = [-x(3),data.aero.V,-k1(3),data.aero.alpha,cmd.throttle, ...
        cmd.raw_throttle,data.thrust,data.available_thrust,cmd.attitude(2)];
    if i < n
        [X(i+1,:),delta] = advance(t(i),x,cmd,active,cfg.sample_s,k1);
        work(i+1) = work(i)+delta;
    end
end

%% Score truth after flight and retain the actual controller inputs
H = array2table([t,history],'VariableNames',{'Time_s','Altitude_m','TAS_ms','Climb_ms', ...
    'Alpha_rad','Throttle','RawThrottle','Thrust_N','Available_N','PitchRef_rad'});
if research
    H.FlapFraction = flap_history;
end
if level
    H.FullPower = t >= cfg.full_power_s;
    cfg = rmfield(cfg,'full_power');
end
if comparison
    H.SpeedRef_ms = speedRef;
end
H.Fix = ~lost;
H.PositionError_m = vecnorm(estimate(:,1:3)-truth(:,1:3),2,2);
H.VelocityError_ms = vecnorm(estimate(:,4:6)-truth(:,4:6),2,2);
H.PositionVariance_m2 = reshape(covariance(1,1,:)+covariance(2,2,:)+covariance(3,3,:),[],1);
energy = p.weight*(H.Altitude_m-H.Altitude_m(1))+0.5*p.mass*(H.TAS_ms.^2-H.TAS_ms(1)^2);
H.WorkResidual_J = work-energy;
flight = struct('t',t,'X',X,'cfg',cfg,'history',H,'estimate',estimate, ...
    'measurement',truth+noise,'truth',truth,'P',covariance,'bias_estimate_m',bias_hat);
end

function z = gaussian(stream,n,k)
%% Consume draws in timestamp order even across the outage
u = rand(stream,k,n).';
z = sqrt(2)*erfinv(2*max(eps,min(1-eps,u))-1);
end

function [next,delta] = advance(t,x,cmd,p,dt,k1)
%% Two fourth-order steps per held command, including mechanical work
h = dt/2;
delta = 0;
for j = 1:2
    if j == 2
        k1 = derivative(t,x,cmd,p);
    end
    k2 = derivative(t+h/2,x+h/2*k1(1:12),cmd,p);
    k3 = derivative(t+h/2,x+h/2*k2(1:12),cmd,p);
    k4 = derivative(t+h,x+h*k3(1:12),cmd,p);
    change = h/6*(k1+2*k2+2*k3+k4);
    x = x+change(1:12);
    delta = delta+change(13);
    t = t+h;
end
next = x.';
end

function [k,data] = derivative(t,x,cmd,p)
%% The plant and ideal inner moment loop always see the integrated state
[dx,data] = controlled_aircraft_model(t,x,cmd.throttle,cmd.attitude,p);
k = [dx;dot(data.F_total,x(4:6))];
end
