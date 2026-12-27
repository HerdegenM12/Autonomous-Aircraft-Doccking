function [cap,climbTime,closeTime,ps] = energy_limit28(sensed,nav,packet,point,p,cfg,previous)
% Set the climb command ceiling using only the current estimates and report.
% This is a straight-track timing heuristic, not a predicted intercept time.
base=3; upper=5;
v=packet(4:5);
vt=norm(v);
along=(v/vt).'*(point(1:2)-nav(1:2));
climbTime=max(0,cfg.target_m+nav(3))/base;
% Match the horizontal reference ceiling in tracking_command26.
if vt<156
    closeTime=max(0,along)/(156-vt);
else
    closeTime=Inf;
end
blend=min(1,max(0,(climbTime-closeTime-120)/240));
atm=atmosphere(-sensed(3));
[~,a]=aerodynamics(sensed(4:6),atm.rho,p);
[~,~,available]=propulsion(1,p,atm,a.V/atm.a);
ps=max(0,a.V*(available*cos(a.alpha)-a.D)/p.weight);
% Only the extra allowance uses a 60 percent power budget. The original
% controller applies its 80 percent power bound to the entire command.
wanted=min(base+(upper-base)*blend,max(base,0.60*ps));
delta=cfg.course_rad-atan2(nav(5),nav(4));
if a.V<cfg.speed_ms-3 || abs(atan2(sin(delta),cos(delta)))>deg2rad(10)
    wanted=base;
end
step=0.05*cfg.sample_s;
cap=previous+max(-step,min(step,wanted-previous));
end
