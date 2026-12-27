%% Run from project root with run(fullfile('tests','test_phase26_tracking.m'))
root26=fileparts(fileparts(mfilename('fullpath')));
addpath(root26);
saved26=rng;
trial26=run_phase26(1000,90,14001,'straight',12);
assert(isequal(saved26,rng));
assert(~trial26.summary.Pass && trial26.summary.Result=="Timeout");
assert(max(abs(trial26.receiver.X(1,1:3)-[-2500 1000 -1000]))<1e-8);
assert(abs(trial26.receiver.X(1,9)-pi/2)<1e-10);
assert(all(isfinite(trial26.receiver.X),'all'));
assert(abs(trial26.receiver.X(end,7))>deg2rad(5));
assert(all(trial26.tanker.X(:,2)==0) && all(trial26.tanker.X(:,3)==-9000));
assert(max(abs(trial26.scene.B.enu_m(:,1)-trial26.receiver.X(:,2)))<1e-8);
assert(all(trial26.receiver.history.SpeedRef_ms<=156));
disp('PASS: short run, turn, common frame, timeout, isolated random stream.');

% Opposite shifts require opposite corrections. At station the speeds match.
cfg26=trial26.receiver.cfg;
packet26=trial26.tanker.broadcast(1,:).';
own26=packet26+[-1500;0;100;0;0;0];
ref26=tracking_command26(own26,packet26,cfg26);
assert(abs(ref26.speed_ms-packet26(4))<1e-9 && abs(ref26.course_rad)<1e-9);
right26=tracking_command26(own26,packet26+[0;300;0;0;0;0],cfg26);
left26=tracking_command26(own26,packet26-[0;300;0;0;0;0],cfg26);
ahead26=tracking_command26(own26,packet26+[60;0;0;0;0;0],cfg26);
below26=tracking_command26(own26,packet26+[0;0;30;0;0;0],cfg26);
assert(right26.course_rad>0 && left26.course_rad<0);
assert(ahead26.speed_ms>ref26.speed_ms && below26.target_m==8870);
assert(tracking_gate26(own26.',packet26.',own26(1:3).'));
assert(~tracking_gate26(own26.'+[0 0 0 0 0.21 0],packet26.',own26(1:3).'));
disp('PASS: current packet changes course, speed and altitude. Velocity gate rejects drift.');

% Perturb only the last part of the received packet stream. The past must match.
north26=run_phase26(1000,0,14001,'straight',12);
cfg26=north26.receiver.cfg;
changed26=north26.tanker.broadcast;
changed26(31:end,2)=changed26(31:end,2)+2000;
other26=receiver_track26(cfg26,changed26);
assert(isequal(other26.X(1:31,:),north26.receiver.X(1:31,:)));
assert(isequal(other26.history.CourseRef_rad(1:30),north26.receiver.history.CourseRef_rad(1:30)));
assert(other26.history.CourseRef_rad(31)>north26.receiver.history.CourseRef_rad(31));
assert(norm(other26.X(end,:)-north26.receiver.X(end,:))>1e-6);
west26=run_phase26(9100,-90,14001,'straight',12);
assert(west26.summary.Heading_deg==270);
assert(isequal(west26.tanker.X,trial26.tanker.X));
assert(isequal(saved26,rng));
disp('PASS: causal feedback, changed trajectory, wrapped heading, unchanged tanker.');
