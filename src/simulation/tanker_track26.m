function A = tanker_track26(cfg)
% Predetermined path. Neither mode accepts receiver measurements or commands.
t=(0:cfg.limit_s*5)'/5;
if strcmp(cfg.route,'flight18')
    log=simulate_tanker_random(18,1,'current',ceil(cfg.limit_s/60),'trailing');
    rows=1:numel(t);
    assert(max(abs(t-log.t(rows)))<1e-8);
    X=log.X(rows,:);
    V=[log.history.VN_ms(rows),log.history.VE_ms(rows),log.history.VD_ms(rows)];
else
    % Exact constant-velocity translation of the straight, level trim state.
    [req,~]=aircraft_flight_requirements();
    [x,~,trim]=aircraft_trim(req.initial_airspeed,req.initial_altitude,tanker_loading(217000,1));
    assert(trim.residual_norm<1e-7,'Tanker is not in equilibrium.');
    X=repmat(x.',numel(t),1);
    X(:,1)=t*req.initial_airspeed;
    V=repmat([req.initial_airspeed,0,0],numel(t),1);
end
A=struct('t',t,'X',X,'broadcast',[X(:,1:3),V]);
end
