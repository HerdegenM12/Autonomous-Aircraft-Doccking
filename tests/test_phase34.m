function test_phase34()
% Quick hold, a turn and scheduled outage, with intentional faulty log tests.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root,'-begin');
old=rng;
s=run_phase33(fullfile(root,'scenarios','QuickCheck.json'));
q=run_phase34(s);
assert(q.summary.TruthHold_s>=120 && q.summary.Missed==0);
assert(isnan(q.summary.GapPosMax_m) && isnan(q.summary.Recovery_s));
assert(q.summary.EstHold_s<120 && q.holdStatus=="NOT CONFIRMED");
assert(q.summary.FalseOut>0 && q.summary.SpeedReject>0);
assert(q.checks.ReplayMaxDelta<1e-6 && q.checks.FrameMaxDelta<1e-7);
assert(q.summary.FixEstPos_m<q.summary.FixMeasPos_m);
bad=s; bad.receiver.estimate(6,2)=bad.receiver.estimate(6,2)+10;
reject(@()run_phase34(bad),'AAR:Estimate34');
bad=s; bad.receiver.truth(1,6)=bad.receiver.truth(1,6)+0.3;
reject(@()run_phase34(bad),'AAR:Frame34');
bad=s; bad.receiver.measurement(5,1)=NaN;
reject(@()run_phase34(bad),'AAR:Fix34');
bad=s; bad.history.Inside(1)=~bad.history.Inside(1);
reject(@()run_phase34(bad),'AAR:History34');
m=defaults33(); m.limit_s=310;
a=run_phase33(m); r=run_phase34(a);
assert(isequal(old,rng) && r.summary.Missed==10);
assert(r.summary.TruthHold_s==0 && r.holdStatus=="NO TRUTH HOLD");
assert(all(isfinite(r.history.EstimatedPosError_m)));
assert(nnz(isnan(r.history.MeasuredPosError_m))==10);
assert(r.segments.Samples(r.segments.Segment=="Turn")>0);
assert(r.summary.GapPosMax_m>0 && r.summary.Recovery_s==0);
m.limit_s=301;
b=run_phase33(m); short=run_phase34(b);
assert(short.summary.Missed==6 && isnan(short.summary.Recovery_s));
assert(isequal(a.receiver.estimate(1:numel(b.receiver.t),:),b.receiver.estimate));
disp('PASS | Log checks, corrupted inputs, causal prefix, hold mismatch and dropout.')
end

function reject(fn,id)
try
    fn();
catch err
    assert(strcmp(err.identifier,id),'Unexpected error: %s',err.message);
    return
end
error('Corrupted log passed. Expected %s.',id);
end
