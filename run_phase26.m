function study = run_phase26(altitude_m,heading_deg,seed,route,limit_s)
% RUN_PHASE26 Simulate without graphics. Run from the extracted project root.
% Example: s = run_phase26(4500,270,14001,'straight',7200);
if nargin<1, altitude_m=1000; end
if nargin<2, heading_deg=90; end
if nargin<3, seed=14001; end
if nargin<4, route='straight'; end
route = validatestring(route,{'straight','flight18'});
if nargin<5
    limit_s = 14400;
    if strcmp(route,'flight18'), limit_s=7200; end
end
validateattributes(altitude_m,{'double'},{'scalar','real','finite','>=',50,'<=',9100});
validateattributes(heading_deg,{'double'},{'scalar','real','finite'});
validateattributes(seed,{'double'},{'scalar','real','integer','positive','<',2^32});
validateattributes(limit_s,{'double'},{'scalar','real','integer','>=',1,'<=',14400});
if strcmp(route,'flight18') && limit_s>7200
    error('AAR:EndOfTrack','Flight 18 ends at 7200 s.');
end
root=fileparts(mfilename('fullpath'));
for part={'control','dynamics','environment','navigation','simulation','utilities','vehicles','visualization'}
    addpath(fullfile(root,part{1}));
end
cfg = receiver_climb_settings(1,8900);
cfg.start_m=altitude_m;
cfg.heading_deg=mod(heading_deg,360);
cfg.start_ms=110;
cfg.start_NE_m=[-2500;1000];
cfg.seed=seed;
cfg.route=route;
cfg.limit_s=limit_s;
cfg.bank_limit=deg2rad(20);
cfg.track_gain=1.6;
cfg.trail_m=1500;
cfg.below_m=100;
cfg.hold_s=120;
cfg.sigma=[3;3;3;0.15;0.15;0.15];
cfg.q=0.035;
cfg.outage_s=[300 302];
fprintf('Phase 26 | %s | %.1f m | %.2f deg | seed %d\n',route,altitude_m,cfg.heading_deg,seed);
A = tanker_track26(cfg);
B = receiver_track26(cfg,A.broadcast);
study = tracking_report26(A,B);
end
