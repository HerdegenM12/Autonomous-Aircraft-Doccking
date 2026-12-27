function out=validate_navigation34(s,name)
% Audit accepts completed logs only. Scoring cannot change either aircraft.
if nargin<2, name="Saved"; end
B=s.receiver; A=s.tanker; t=B.t(:); n=numel(t); dt=B.cfg.sample_s;
truth=B.truth; est=B.estimate; z=B.measurement; fix=B.history.Fix(:);
assert(n>=2 && dt==0.2 && isequal(t,A.t(:),s.history.Time_s(:)) && ...
    max(abs(t-(0:n-1)'*dt))<1e-8,'AAR:Time34','Inconsistent 5 Hz clocks.');
assert(isequal(size(truth),[n 6],size(est),size(z),size(A.broadcast)) && ...
    isequal(size(B.X),[n 12],size(A.X)) && isequal(size(B.slot),[n 3]) && ...
    all(isfinite([truth est A.broadcast B.X A.X B.slot]),'all'), ...
    'AAR:State34','Incomplete or nonfinite state history.');
lost=t>=B.cfg.outage_s(1) & t<B.cfg.outage_s(2);
assert(islogical(fix) && fix(1) && isequal(~fix,lost) && all(isfinite(z(fix,:)),'all') && ...
    all(isnan(z(~fix,:)),'all'),'AAR:Fix34','Invalid fixes or inconsistent outage timing.');
frameError=max([max(abs(ned34(B.X)-truth),[],'all'), ...
    max(abs(ned34(A.X)-A.broadcast),[],'all')]);
assert(frameError<1e-7,'AAR:Frame34','Check body to NED conversion or tanker broadcast.');
% Independent station geometry from the selected heading, without reading a
% future broadcast or using truth as a measurement.
h=s.mission33.tankerHeading_deg;
offset=[-B.cfg.trail_m*cosd(h) -B.cfg.trail_m*sind(h) B.cfg.below_m];
slot=A.broadcast(:,1:3)+offset;
assert(max(abs(slot-B.slot),[],'all')<1e-7,'AAR:Slot34','Station geometry mismatch.');
% Independently replay logged measurement updates with one 2-state recursion
% per axis. No truth input is available to this calculation.
replayed=replayAxes34(z,fix,dt,B.cfg.sigma,B.cfg.q);
delta=max(abs(replayed-est),[],'all');
assert(delta<1e-6,'AAR:Estimate34','Estimate does not match causal measurement replay.');
[inside,dist,rel,range]=tracking_gate26(truth,A.broadcast,B.slot);
assert(isequal(inside,s.history.Inside) && ...
    max(abs([dist rel range]-[s.history.StationError_m s.history.RelativeSpeed_ms ...
    s.history.RangeError_m]),[],'all')<1e-7,'AAR:History34','Recorded truth gate mismatch.');
[apparent,de,re,rr]=tracking_gate26(est,A.broadcast,B.slot);
% Resolve failures using the exact four existing Phase 26 gate limits.
rules=[de<=15 abs(B.slot(:,3)-est(:,3))<=2 re<=.2 rr<=5];
assert(isequal(all(rules,2),apparent),'AAR:Gate34','Station rule definitions changed.');
failed=inside & ~rules;
truthHold=longest34(inside,t); estHold=longest34(apparent,t);
assert(abs(truthHold-s.summary.LongestHold_s)<1e-7,'AAR:Hold34','Truth hold mismatch.');
falseOut=inside & ~apparent; falseIn=~inside & apparent;
e=est-truth; em=z-truth;
pe=vecnorm(e(:,1:3),2,2); ve=vecnorm(e(:,4:6),2,2);
pm=vecnorm(em(:,1:3),2,2); vm=vecnorm(em(:,4:6),2,2);
a=atan2(est(:,5),est(:,4))-atan2(truth(:,5),truth(:,4));
course=rad2deg(atan2(sin(a),cos(a)));
recovery=NaN;
if any(lost)
    first=find(lost,1,'last')+1;
    if n-first+1>=11
        good=fix(first:end) & pe(first:end)<=5;
        j=find(conv(double(good),ones(11,1),'valid')==11,1);
        if ~isempty(j), recovery=(j-1)*dt; end
    end
end
out.mission=s.mission33;
out.flightResult=s.summary.Result;
out.holdStatus="NO TRUTH HOLD";
if truthHold>=B.cfg.hold_s-1e-8
    out.holdStatus="NOT CONFIRMED";
    if longest34(inside & apparent,t)>=B.cfg.hold_s-1e-8
        out.holdStatus="CONFIRMED";
    end
elseif estHold>=B.cfg.hold_s-1e-8
    out.holdStatus="ESTIMATE ONLY";
end
out.summary=table(name,n,nnz(lost),rms34(pm(fix)),rms34(pe(fix)),rms34(vm(fix)), ...
    rms34(ve(fix)),p9534(pe),max(pe),max(ve),rms34(course),mx34(pe(lost)), ...
    mx34(ve(lost)),recovery,truthHold,estHold,nnz(falseOut),nnz(falseIn), ...
    nnz(failed(:,1)),nnz(failed(:,2)),nnz(failed(:,3)),nnz(failed(:,4)), ...
    'VariableNames',{'Case','Samples','Missed','FixMeasPos_m','FixEstPos_m', ...
    'FixMeasVel_ms','FixEstVel_ms','PosP95_m','PosMax_m','VelMax_ms', ...
    'CourseRMS_deg','GapPosMax_m','GapVelMax_ms','Recovery_s','TruthHold_s', ...
    'EstHold_s','FalseOut','FalseIn','PosReject','VerticalReject','SpeedReject','RangeReject'});
labels=["All","Fix","Turn","Climb","Outage","Hold"];
masks=[true(n,1),fix,abs(rad2deg(B.X(:,7)))>=5,-truth(:,6)>1,lost,inside];
rows=cell(numel(labels),1);
for j=1:numel(labels)
    k=masks(:,j);
    rows{j}=table(name,labels(j),nnz(k),rms34(pe(k)),p9534(pe(k)),mx34(pe(k)), ...
        rms34(ve(k)),p9534(ve(k)),mx34(ve(k)),rms34(e(k,3)),rms34(course(k)), ...
        'VariableNames',{'Case','Segment','Samples','PosRMS_m','PosP95_m','PosMax_m', ...
        'VelRMS_ms','VelP95_ms','VelMax_ms','AltRMS_m','CourseRMS_deg'});
end
out.segments=vertcat(rows{:});
out.checks=table(frameError,delta,nnz(inside),nnz(apparent),longest34(inside & apparent,t), ...
    'VariableNames',{'FrameMaxDelta','ReplayMaxDelta','TruthInside','EstimateInside','JointHold_s'});
out.history=table(t,fix,pm,pe,vm,ve,-e(:,3),course,rel,re,inside,apparent,falseOut,falseIn, ...
    'VariableNames',{'Time_s','Fix','MeasuredPosError_m','EstimatedPosError_m', ...
    'MeasuredVelError_ms','EstimatedVelError_ms','AltitudeError_m','CourseError_deg', ...
    'TrueRelativeSpeed_ms','EstimatedRelativeSpeed_ms','TruthInside','EstimateInside', ...
    'FalseOut','FalseIn'});
end

function y=ned34(x)
% Explicit direction cosines provide a separate check of rotation_matrix.
p=x(:,7); a=x(:,8); h=x(:,9);
down=sin(p).*x(:,5)+cos(p).*x(:,6);
right=cos(p).*x(:,5)-sin(p).*x(:,6);
fwd=cos(a).*x(:,4)+sin(a).*down;
y=[x(:,1:3),cos(h).*fwd-sin(h).*right,sin(h).*fwd+cos(h).*right, ...
   -sin(a).*x(:,4)+cos(a).*down];
end

function y=replayAxes34(z,fix,dt,sigma,q)
% Columns carry independent N/E/D variances. Solve the 2-by-2 update
% explicitly rather than invoking the production navigation routine.
y=nan(size(z)); y(1,:)=z(1,:);
rp=reshape(sigma(1:3).^2,1,3); rv=reshape(sigma(4:6).^2,1,3);
a=rp; b=zeros(1,3); c=rv;
for i=2:size(z,1)
    x=y(i-1,1:3)+dt*y(i-1,4:6); v=y(i-1,4:6);
    a=a+2*dt*b+dt^2*c+q*dt^3/3;
    b=b+dt*c+q*dt^2/2;
    c=c+q*dt;
    if fix(i)
        d=(a+rp).*(c+rv)-b.^2;
        assert(all(d>0),'AAR:Cov34','Nonpositive innovation covariance.');
        k11=(a.*(c+rv)-b.^2)./d; k12=rp.*b./d;
        k21=rv.*b./d; k22=((a+rp).*c-b.^2)./d;
        dx=z(i,1:3)-x; dv=z(i,4:6)-v;
        x=x+k11.*dx+k12.*dv; v=v+k21.*dx+k22.*dv;
        a=k11.*rp; b=k12.*rv; c=k22.*rv;
    end
    y(i,:)=[x v];
end
end

function s=longest34(mask,t)
edges=diff([false;mask;false]);
s=max([0;t(find(edges==-1)-1)-t(find(edges==1))]);
end
function r=rms34(a)
r=sqrt(mean(a.^2));
end
function r=p9534(a)
r=NaN;
if ~isempty(a), a=sort(a); r=a(ceil(.95*numel(a))); end
end
function r=mx34(a)
r=NaN;
if ~isempty(a), r=max(a); end
end
