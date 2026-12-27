function [ref,slot] = tracking_command26(own,packet,cfg)
% One simultaneous cooperative NED packet and the receiver's current estimate.
% Each is a 6-by-1 column [N E D VN VE VD]'. No clock or future samples.
v=packet(4:5);
speed=norm(v);
if ~isfinite(speed) || speed<1 || any(~isfinite([own;packet]))
    error('AAR:TrackPacket','Expected finite states and a moving tanker.');
end
forward=v/speed;
right=[-forward(2);forward(1)];
slot=packet(1:3)+[-cfg.trail_m*forward;cfg.below_m];
delta=slot-own(1:3);
% Match tanker velocity at zero error. Bound the horizontal corrections.
along=min(156,max(140,speed+forward.'*delta(1:2)/60));
side=min(40,max(-40,right.'*delta(1:2)/95));
desired=forward*along+right*side;
ref.speed_ms=min(156,norm(desired));
ref.course_rad=atan2(desired(2),desired(1));
ref.target_m=-slot(3);
% Commit to a right turn in the nearly reciprocal sector to avoid noisy flips.
chi=atan2(own(5),own(4));
a=ref.course_rad-chi;
if abs(atan2(sin(a),cos(a)))>deg2rad(175)
    ref.course_rad=chi+deg2rad(179);
end
end
