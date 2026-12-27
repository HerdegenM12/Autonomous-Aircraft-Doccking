function [study,comparison,baseline,fixed] = run_phase28(h,heading,seed,includeFixed,limit_s)
% RUN_PHASE28  Compare matched straight-track runs without opening graphics.
% [study28,comparison28] = run_phase28(100,340,14001);
% Fourth input false omits the fixed 5 m/s comparison. Fifth is timeout [s].
if nargin<1, h=100; end
if nargin<2, heading=340; end
if nargin<3, seed=14001; end
if nargin<4, includeFixed=true; end
if nargin<5, limit_s=14400; end
validateattributes(includeFixed,{'logical'},{'scalar'});
root=fileparts(mfilename('fullpath'));
addpath(root,'-begin');
fprintf('Phase 28 | Baseline, 3 m/s climb limit\n');
baseline=run_phase26(h,heading,seed,'straight',limit_s);
cfg=baseline.receiver.cfg;
assert(cfg.rate_limit_ms==3,'Phase 28 expects the original 3 m/s climb limit.');
% Regenerate the full broadcast since Phase 26 trims it to the stop time.
% Each new run reinitializes the aircraft, sensor stream and navigation.
% The first update overwrites course, speed and height references.
A=tanker_track26(cfg);
comparison=metrics28(baseline,"Baseline");
fixed=[];
if includeFixed
    fprintf('Phase 28 | Fixed 5 m/s climb limit\n');
    fixedCfg=cfg;
    fixedCfg.rate_limit_ms=5;
    fixedCfg.strategy28='fixed5';
    fixed=tracking_report26(A,receiver_track26(fixedCfg,A.broadcast));
    comparison=[comparison;metrics28(fixed,"Fixed 5")];
end
fprintf('Phase 28 | Adaptive 3 to 5 m/s climb limit\n');
cfg.strategy28='adaptive';
study=tracking_report26(A,receiver_track26(cfg,A.broadcast));
comparison=[comparison;metrics28(study,"Adaptive")];
saved=comparison.Completed_s(1)-comparison.Completed_s;
saved(~comparison.Pass | ~comparison.Pass(1))=NaN;
comparison.Saved_s=saved;
study.comparison=comparison;
end

function row=metrics28(s,name)
b=s.receiver;
hist=b.history;
dt=[diff(b.t);0];
row=s.summary(:,{'Result','Completed_s','LongestHold_s','PeakTAS_ms','MinRange_m','FinalError_m','Pass'});
row=[table(name,'VariableNames',{'Strategy'}) row];
row.PeakThrottle_pct=100*max(hist.Throttle);
row.MinUnusedThrust_N=min(hist.UnusedThrust_N);
row.FullThrottle_s=sum(dt(hist.Throttle>=1-1e-7));
row.AboveBaseCap_s=sum(dt(hist.RateLimit_ms>3+1e-7));
end
