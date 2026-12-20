%% Initialize paths and select the demo or the full set
root25 = fileparts(fileparts(mfilename('fullpath')));
for dir25 = {'control','dynamics','environment','navigation','refueling','simulation', ...
        'utilities','vehicles','visualization'}
    addpath(fullfile(root25,dir25{1}));
end
if ~exist('quick25','var')
    quick25 = false;
end
full25 = ~quick25;
clear quick25
study25 = [];

%% Known point paths through and around a stationary basket
t25 = [0;1];
center25 = probe_contact(t25,[-0.6,0,0;0.2,0,0],0.48);
side25 = probe_contact(t25,[-0.6,0,0.2;0.2,0,0.2],0.48);
wide25 = probe_contact(t25,[-0.6,0.6,0;0.2,0.6,0],0.48);
short25 = probe_contact(t25,[-0.6,0,0;-0.1,0,0],0.48);
assert(center25.kind=="throat" && abs(center25.time_s-0.75)<1e-10);
assert(abs(center25.entry_s-0.27)<1e-10 && side25.kind=="cone");
assert(wide25.kind=="miss" && isnan(wide25.entry_s));
assert(isfinite(short25.entry_s) && short25.kind=="miss");
fprintf('PASS 1  Mouth entry, cone, throat and miss distinguished between samples.\n');

%% Check the integrated demonstration and preserve the separation warning
rng25 = rng;
out25 = trailing_flight_test(full25);
assert(isequal(rng25,rng));
S25 = out25.summary;
disp(S25);
assert(all(S25.Warning) && isequal(out25.scene.limits_m,[1000,750]));
assert(abs(out25.event.entry_s-7079.171)<0.1 && abs(out25.event.time_s-7079.673)<0.1);
assert(out25.event.kind=="cone" && out25.event.time_s>out25.event.entry_s);
assert(abs(out25.event.local_m(1)+0.137)<0.02);
idx25 = S25.TankerSeed==18 & S25.SensorSeed==14001;
assert(abs(S25.Hold_s(idx25)-146.6)<1);
fprintf('PASS 2  Trailing hold and first cone touch agree with the numerical reference.\n');

%% Check fixed length, probe anchoring and immunity to display enlargement
scene25 = out25.scene;
for j25 = [1,18001,34001,numel(scene25.t)]
    f25 = shared_replay_frame(scene25,j25,6,false);
    g25 = shared_replay_frame(scene25,j25,5,true);
    assert(norm(f25.local_m-g25.local_m)<1e-8);
    assert(abs(sum(vecnorm(diff(f25.rig.path_m),2,2))-scene25.equipment25.hose_m)<1e-7);
    assert(abs(norm(diff(f25.probe_m))-2)<1e-8);
    assert(norm(f25.probe_m(1,:)-f25.vb_m(1,:))<1e-8);
end
assert(f25.status==2 && abs(f25.time_s-out25.event.time_s)<1e-9);
assert(norm(f25.local_m-out25.event.local_m)<0.002);
assert(f25.distance_m>70 && f25.distance_m<72);
fprintf('PASS 3  Fixed geometry and interpolated final pose checked.\n');

%% Outcomes describe geometry, never a latch or fuel transfer
if full25
    assert(height(S25)==15 && nnz(S25.Outcome=="cone")==9);
    assert(nnz(S25.Outcome=="miss")==6 && ~any(S25.Outcome=="throat"));
    assert(nnz(S25.HoldMet)==11 && nnz(S25.HoldMet & S25.Outcome=="cone")==7);
    fprintf('PASS 4  All 15 outcomes retained, including failed holds and misses.\n');
end
study25 = out25;
fprintf('Geometric test only. Warning active. No mechanical connection modeled.\n');
clear out25 scene25 f25 g25
