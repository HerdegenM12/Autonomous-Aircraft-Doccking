function study=run_phase33(m,progress)
% Simulate one validated mission. No viewer or workspace side effects.
% s=run_phase33(); s=run_phase33('scenarios/Eastbound.json');
if nargin<1, m=defaults33(); end
if ischar(m) || isstring(m), m=scenario33(m); end
[m,p]=validate33(m);
if nargin<2, progress=[]; end
for i=1:numel(p.notes), fprintf('Note: %s\n',p.notes{i}); end
cfg=receiver_climb_settings(1,p.target_m);
cfg.start_m=m.receiverAltitude_m;
cfg.heading_deg=m.receiverHeading_deg;
cfg.start_ms=m.receiverTAS_ms;
cfg.start_NE_m=p.startNE;
cfg.seed=m.seed;
cfg.route='straight';
cfg.limit_s=m.limit_s;
cfg.bank_limit=deg2rad(20);
cfg.track_gain=1.6;
cfg.trail_m=1500;
cfg.below_m=100;
cfg.hold_s=120;
cfg.sigma=[3;3;3;0.15;0.15;0.15];
cfg.q=0.035;
cfg.outage_s=[300 302];
cfg.strategy28='adaptive';
% Exact translation at custom heading. Body-frame trim stays unchanged.
t=(0:5*m.limit_s)'/5;
v=m.tankerTAS_ms*p.forward;
x=p.tankerTrim; x(9)=deg2rad(m.tankerHeading_deg);
X=repmat(x.',numel(t),1);
X(:,1:2)=t*v.';
A=struct('t',t,'X',X,'broadcast',[X(:,1:3) repmat([v.' 0],numel(t),1)]);
fprintf('Phase 33 | tanker %.1f deg | receiver %.1f deg | seed %d\n', ...
    m.tankerHeading_deg,m.receiverHeading_deg,m.seed);
B=receiver_track26(cfg,A.broadcast,progress);
study=tracking_report26(A,B);
study.mission33=m;
study.scene.speedup33=m.speedup;
study.start33=p;
end
