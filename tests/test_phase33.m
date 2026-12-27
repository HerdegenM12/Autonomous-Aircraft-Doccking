function test_phase33()
% Headless checks, including the quick station case and a deliberate timeout.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root,'-begin');
saved=rng;
m=defaults33();
[m,p]=validate33(m);
assert(isequal(p.startNE,[-2500;1000]) && p.target_m==8900);
v=random33(m,false);
assert(isequal(v,random33(m,false)) && v.tankerAltitude_m==m.tankerAltitude_m);
assert(v.receiverHeading_deg==264 && v.aft_m==3425 && v.right_m==-594);
w=random33(m,true);
assert(isequal(w,random33(m,true)) && w.tankerHeading_deg==127);
fail=m; fail.tankerTAS_ms=159;
reject33(@()validate33(fail),'AAR:Bounds33');
fail=m; fail.receiverTAS_ms=65; fail.receiverAltitude_m=9100;
reject33(@()validate33(fail),'AAR:Trim33');
reject33(@()validate33(rmfield(m,'seed')),'AAR:Schema33');
file=[tempname '.json'];
guard=onCleanup(@()cleanup33(file));
scenario33(file,w);
assert(isequal(scenario33(file),w));
east=scenario33(fullfile(root,'scenarios','Eastbound.json'));
east.limit_s=12; east.receiverHeading_deg=-290;
s=run_phase33(east);
assert(s.mission33.receiverHeading_deg==70);
assert(isequal(s.receiver.X(1,1:3),[700 -3100 -4500]));
assert(isequal(s.tanker.broadcast(1,:),[0 0 -8100 0 150 0]));
assert(isequal(s.tanker.X(end,1:3),[0 1800 -8100]));
assert(isequal(s.receiver.slot(1,:),[0 -1500 -8000]));
assert(abs(s.receiver.history.TAS_ms(1)-123)<1e-8);
assert(s.summary.Result=="Timeout" && ~s.summary.Pass);
assert(s.scene.speedup33==30);
reject33(@()run_phase33(east,@(t,limit,h)false),'AAR:Cancelled33');
q=run_phase33(fullfile(root,'scenarios','QuickCheck.json'));
assert(q.summary.Pass && q.summary.LongestHold_s>=120 && abs(q.summary.Completed_s-120)<1);
assert(all(q.receiver.history.SpeedRef_ms<=156+1e-8));
assert(isequal(saved,rng));
disp('PASS | Geometry, limits, deterministic starts, JSON, timeout, stop and hold.')
end

function reject33(call,id)
try
    call();
catch err
    assert(strcmp(err.identifier,id),'Unexpected failure: %s',err.message);
    return
end
error('Expected a rejection with identifier %s.',id);
end

function cleanup33(file)
if isfile(file), delete(file); end
end
