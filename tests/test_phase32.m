%% Regression test for Phases 29-32. Run from the extracted project root.
testRoot32=fileparts(fileparts(mfilename('fullpath')));
addpath(testRoot32,'-begin');
run(fullfile(testRoot32,'tests','test_phase29.m'))
savedRng32=rng;
trial32=run_phase32();
assert(isequal(rng,savedRng32));
assert(height(trial32.phase30.summary)==25);
assert(height(trial32.phase31.summary)==10);
assert(height(trial32.phase32.summary)==90);
g32=trial32.phase32.outages;
assert(height(g32)==8 && all(abs(g32.OldestReport_s-g32.Delay_s-g32.Loss_s)<1e-8));
assert(all(g32.Recovery_s>=0 & isfinite(g32.Recovery_s)));
assert(all(trial32.phase31.summary.CalibrationN>0 & trial32.phase31.summary.TestN>0));
for k32=1:2
    rad32=trial32.phase31.radius95_m{k32};
    assert(all(isnan(rad32(1:2,:)),'all'));
    assert(all(diff(rad32(3:end,:),1,2)>0,'all'));
    assert(all(diff(rad32(1502:1512,1))>0));
    assert(rad32(1513,1)<rad32(1512,1));
end
% Compare each row to a separately integrated reference, allowing small
% cross-solver differences. Group labels and horizons are separate keys.
files32={'phase30','phase31','phase32_links','phase32_outages'};
actual32={trial32.phase30.summary,trial32.phase31.summary,trial32.phase32.summary,g32};
keys32={{'Route','Group','Ahead_s'},{'Route','Ahead_s'}, ...
    {'Route','Delay_s','Loss_s','Ahead_s'},{'Route','Delay_s','Loss_s'}};
for k32=1:4
    reference32=readtable(fullfile(testRoot32,'validation','reference',[files32{k32} '.csv']), ...
        'TextType','string');
    reference32=sortrows(reference32,keys32{k32});
    candidate32=sortrows(actual32{k32},keys32{k32});
    for key32=keys32{k32}
        assert(isequal(candidate32.(key32{1}),reference32.(key32{1})));
    end
    cols32=setdiff(reference32.Properties.VariableNames,keys32{k32},'stable');
    err32=abs(candidate32{:,cols32}-reference32{:,cols32});
    assert(all(err32<0.02,'all'),'Check Phase 32 numerical parity.');
end
held32=readtable(fullfile(testRoot32,'validation','reference','heldout.csv'),'TextType','string');
held32=held32(held32.Trial==18,:);
held32.TrackClass(held32.TrackClass=="Maneuver")="Flight18";
held32=sortrows(held32,{'TrackClass','Ahead_s'});
pooled32=trial32.phase31.pooled;
assert(isequal(held32.TrackClass,pooled32.Route) && isequal(held32.Ahead_s,pooled32.Ahead_s));
assert(max(abs(held32.Coverage_pct-pooled32.ObservedCoverage_pct))<0.05);
disp('PASS | Matched tracks, forecast scores, covariance, delay and outage recovery.')
