function study = trailing_flight_test(fullSuite)
% TRAILING_FLIGHT_TEST Fly the same schedule, then inspect the free geometry.

%% Run the original eight cases and seven additional receiver noise histories
if nargin < 1
    fullSuite = false;
end
cases = [18,14001];
if fullSuite
    cases = [(17:21).',14001*ones(5,1);(24:26).',(24024:24026).'; ...
        18*ones(7,1),(14002:14008).'];
end
rows = cell(size(cases,1),1);
lastSensor = NaN;
[~,req] = aircraft_flight_requirements();
for k = 1:size(cases,1)
    seed = cases(k,1);
    sensor = cases(k,2);
    fprintf('Trailing flight %d of %d. Tanker %d, sensor %d.\n',k,size(cases,1),seed,sensor);
    if sensor ~= lastSensor
        B = simulate_receiver_navigation(156,sensor,'trailing');
        lastSensor = sensor;
    end
    if seed == 18 && exist('tanker18','var')
        A = tanker18;
    else
        A = simulate_tanker_random(seed,1,'current',120,'trailing');
        if seed == 18
            tanker18 = A;
        end
    end

    %% Compute the pre-approach hold independently of tip contact
    pair = score_shared_cruise(A,B);
    check = assess_separation_hold(pair,[sqrt(150^2-9.75^2),0,-9.75],120);
    hold_s = max([0;check.history.Elapsed_s(pair.scene.t<=6920)]);
    [view,event] = inspect_probe_replay(pair);
    H = B.history;
    V = [A.history.VN_ms,A.history.VE_ms,A.history.VD_ms];
    driftA = cumtrapz(A.t,V)-(A.X(:,1:3)-A.X(1,1:3));
    driftB = cumtrapz(B.t,B.truth(:,4:6))-(B.X(:,1:3)-B.X(1,1:3));
    assert(max(vecnorm(driftA,2,2))<0.01 && max(vecnorm(driftB,2,2))<0.05);
    assert(isequal(A.X(1,1:3),[0,0,-9000]) && isequal(B.X(1,1:3),[0,0,-1000]));
    assert(abs(H.TAS_ms(1)-44.704)<1e-8 && nnz(~H.Fix)==10);
    assert(all(H.TAS_ms > 0 & H.TAS_ms <= req.max_airspeed));
    assert(all(H.Altitude_m > 0 & H.Altitude_m <= req.max_altitude));
    assert(all(H.Throttle>=0 & H.Throttle<=1) && all(A.history.Throttle>=0 & A.history.Throttle<=1));
    assert(max(abs(H.WorkResidual_J))<1 && A.metrics.peak_work_error_J<1000);
    assert(all(H.Alpha_rad>=deg2rad(-5) & H.Alpha_rad<=deg2rad(10)));
    assert(max(abs(A.history.Altitude_m-9000))<0.5);
    rows{k} = table(seed,sensor,hold_s,hold_s>=120,event.entry_s,event.time_s,event.kind, ...
        norm(event.local_m(2:3)),view.peak_status(end)==2, ...
        'VariableNames',{'TankerSeed','SensorSeed','Hold_s','HoldMet','Entry_s', ...
        'Touch_s','Outcome','Radial_m','Warning'});
    if seed == 18 && sensor == 14001
        study.scene = view;
        study.event = event;
        study.hold = check;
    end
end
study.summary = vertcat(rows{:});
end
