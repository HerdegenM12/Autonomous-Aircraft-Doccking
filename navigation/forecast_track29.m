function s=forecast_track29(reports,delay_s,horizons,sigma,q)
% Collective offline driver for a causal 5 Hz predictor. Row k is a report
% stamped (k-1)/5 seconds. No track truth or route schedule is accepted.
dt=0.2;
validateattributes(reports,{'double'},{'real','2d','nonempty'});
assert(size(reports,2)==6,'Expected N, E, D and three velocity components.');
validateattributes(delay_s,{'double'},{'real','scalar','nonnegative','finite'});
validateattributes(horizons,{'double'},{'real','finite','vector','nonempty','nonnegative'});
lag=round(delay_s/dt);
assert(abs(lag*dt-delay_s)<1e-8,'Report delay must be a multiple of 0.2 s.');
n=size(reports,1); m=numel(horizons);
s.delay_s=delay_s; s.age_s=nan(n,1); s.received=false(n,1);
s.raw=nan(n,3,m); s.filtered=nan(n,3,m);
s.state=nan(n,6);
% Phase 31 retains the three marginal 2-by-2 position/velocity covariance
% blocks at packet time. Each axis is independent in this measurement model.
s.packetCov=nan(n,9);
nav=[]; last=0;
for i=lag+1:n
    k=i-lag;
    z=reports(k,:).';
    if all(isnan(z)) && isempty(nav), continue; end
    % This state is at the source timestamp. Missing rows advance it one
    % step with no measurement update. It is independent of receiver nav.
    nav=receiver_navigation_step(nav,z,dt,sigma,q);
    if nav.updated
        last=k;
        s.received(i)=true;
    end
    s.age_s(i)=(i-last)*dt;
    s.state(i,:)=[nav.x(1:3)+delay_s*nav.x(4:6);nav.x(4:6)].';
    s.packetCov(i,:)=nav.P([1 8 15 19 26 33 22 29 36]);
    for j=1:m
        % The latest raw report ages during outages. The filtered state
        % already includes each missed step, so add the fixed delay once.
        s.raw(i,:,j)=reports(last,1:3)+(s.age_s(i)+horizons(j))*reports(last,4:6);
        s.filtered(i,:,j)=s.state(i,1:3)+horizons(j)*s.state(i,4:6);
    end
end
end
