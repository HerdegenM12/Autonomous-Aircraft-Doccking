%% Run from the project root with run(fullfile('tests','test_phase29.m'))
rootTest29=fileparts(fileparts(mfilename('fullpath')));
addpath(rootTest29,'-begin');
rngTest29=rng;
a29=run_phase29('straight',365,14001,[0 5 10 30 60]);
assert(isequal(rngTest29,rng));
assert(max(a29.summary.FilteredMax_m(1:5))<1e-6);
assert(max(a29.summary.RawRMSE_m(1:5))<1e-6);
assert(all(a29.summary.Samples(6:end)==a29.summary.Samples(1:5)-2));
assert(sum(~a29.noisy.received)==12 && abs(max(a29.noisy.age_s)-2.4)<1e-8);
assert(all(a29.summary.FilteredRMSE_m(6:end)<a29.summary.RawRMSE_m(6:end)));
assert(isnan(a29.noisy.filteredError_m(end,5)) && isfinite(a29.noisy.filteredError_m(end-300,5)));
% Delayed noiseless track, missing initial fixes, moving on all three axes.
t29=(0:100)'/5;
z29=[10+3*t29,20-5*t29,-1000-2*t29,repmat([3 -5 -2],101,1)];
missing29=z29; missing29([1:2 20:29],:)=NaN;
f29=forecast_track29(missing29,0.4,[0 5],a29.sigma,a29.q);
assert(all(isnan(f29.age_s(1:4))));
assert(max(abs(f29.filtered(5:76,:,2)-z29(30:101,1:3)),[],'all')<1e-8);
assert(max(abs(f29.raw(5:76,:,2)-z29(30:101,1:3)),[],'all')<1e-8);
% The changed report at row 51 first arrives at decision row 53.
missing29(51:end,2)=missing29(51:end,2)+100;
g29=forecast_track29(missing29,0.4,[0 5],a29.sigma,a29.q);
assert(isequaln(f29.filtered(1:52,:,:),g29.filtered(1:52,:,:)));
assert(isequaln(f29.raw(1:52,:,:),g29.raw(1:52,:,:)));
assert(g29.filtered(53,2,1)>f29.filtered(53,2,1));
disp('PASS | Straight track, outages, time alignment, causal forecasts and scoring.')
