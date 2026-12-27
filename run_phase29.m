function out=run_phase29(source,duration_s,seed,horizons)
% RUN_PHASE29 Score future tanker positions without changing any flight.
% run_phase29() or run_phase29(study28.tanker,600,14001,[0 10 30 60])
if nargin<1, source='straight'; end
if nargin<2, duration_s=600; end
if nargin<3, seed=14001; end
if nargin<4, horizons=[0 5 10 30 60]; end
validateattributes(duration_s,{'double'},{'integer','scalar','>=',1,'<=',7200});
validateattributes(seed,{'double'},{'integer','scalar','positive','<',2^32});
validateattributes(horizons,{'double'},{'real','vector','nonempty','finite','nonnegative','increasing'});
horizons=horizons(:).';
assert(all(abs(5*horizons-round(5*horizons))<1e-8) && max(horizons)<=duration_s-1, ...
    'Use increasing horizons spaced on the 0.2 s grid, ending at least 1 s before duration.');
root=fileparts(mfilename('fullpath'));
for part={'control','dynamics','environment','navigation','simulation','utilities','vehicles'}
    addpath(fullfile(root,part{1}),'-begin');
end
n=5*duration_s+1;
if isstruct(source)
    A=source;
    route='saved tanker';
else
    route=validatestring(source,{'straight','flight18'});
    A=tanker_track26(struct('route',route,'limit_s',duration_s));
end
t=(0:n-1)'/5;
assert(numel(A.t)>=n && max(abs(reshape(A.t(1:n),[],1)-t))<1e-7 && ...
    size(A.broadcast,1)>=n && size(A.broadcast,2)==6, ...
    'Expected a complete 5 Hz tanker log starting at zero. Check the requested duration.');
truth=A.broadcast(1:n,:);
assert(isreal(truth) && all(isfinite(truth(:))),'Invalid tanker states.');
% Separate simulated reporting channel. The original tanker is untouched.
sigma=[3;3;3;0.15;0.15;0.15];
q=0.035;
stream=RandStream('mt19937ar','Seed',seed);
u=rand(stream,6,n).';
noise=sqrt(2)*erfinv(2*min(1-eps,max(eps,u))-1).*sigma.';
reports=truth+noise;
reports(t>=300 & t<302,:)=NaN;
out.route=route; out.seed=seed; out.horizons_s=horizons;
out.t=t; out.truth=truth; out.sigma=sigma; out.q=q;
out.ideal=forecast_track29(truth,0,horizons,sigma,q);
out.noisy=forecast_track29(reports,0.4,horizons,sigma,q);
% Only scoring below this line reads future samples.
[idealScore,out.ideal]=score29(out.ideal,truth,horizons,"Clean");
[noisyScore,out.noisy]=score29(out.noisy,truth,horizons,"Degraded");
out.summary=[idealScore;noisyScore];
fprintf('Phase 29 | %s | %g s | seed %d | 3-D position error in metres\n',route,duration_s,seed);
end

function [summary,s]=score29(s,truth,horizons,channel)
n=size(truth,1); m=numel(horizons);
s.actual=nan(n,3,m); s.rawError_m=nan(n,m); s.filteredError_m=nan(n,m);
rows=cell(m,1);
for j=1:m
    shift=round(5*horizons(j));
    idx=(1:n-shift).';
    s.actual(idx,:,j)=truth(idx+shift,1:3);
    s.rawError_m(:,j)=vecnorm(s.raw(:,:,j)-s.actual(:,:,j),2,2);
    s.filteredError_m(:,j)=vecnorm(s.filtered(:,:,j)-s.actual(:,:,j),2,2);
    good=isfinite(s.rawError_m(:,j)) & isfinite(s.filteredError_m(:,j));
    a=sort(s.rawError_m(good,j)); b=sort(s.filteredError_m(good,j));
    k=ceil(0.95*numel(a));
    rows{j}=table(channel,horizons(j),numel(a),sqrt(mean(a.^2)),sqrt(mean(b.^2)), ...
        a(k),b(k),max(b),'VariableNames',{'Channel','Ahead_s','Samples', ...
        'RawRMSE_m','FilteredRMSE_m','RawP95_m','FilteredP95_m','FilteredMax_m'});
end
summary=vertcat(rows{:});
end
