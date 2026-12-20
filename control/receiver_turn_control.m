function cmd = receiver_turn_control(x,p,cfg)
% RECEIVER_TURN_CONTROL Independent level turn in still air.
% The only directional input is a fixed desired course in radians.

%% Reuse speed and altitude regulation, then resolve actual ground track
[cmd,state] = receiver_climb_control(x,p,cfg);
a = state.aero;
phi = x(7);
theta = x(8);
chi = atan2(state.v_ned(2),state.v_ned(1));
delta = cfg.course_rad - chi;
course_error = atan2(sin(delta),cos(delta));
bank_ref = max(-cfg.bank_limit,min(cfg.bank_limit,cfg.track_gain*course_error));
if abs(phi) >= deg2rad(45) || abs(a.beta) >= deg2rad(10)
    error('AAR:TurnDomain','Outside the small-bank or sideslip study range.');
end

%% Compensate for the thrust projection and loss of vertical lift in bank
cmd.raw_throttle = cmd.raw_throttle/cos(a.beta);
cmd.throttle = min(1,max(0,cmd.raw_throttle));
thrust = state.available*cmd.throttle;
lift_ref = p.weight*cos(state.gamma)/cos(phi) - thrust*sin(a.alpha);
alpha_ref = (lift_ref/(a.qbar*p.S) - p.CL0)/p.CLalpha;
path_term = cmd.attitude(2) - state.alpha_ref;
pitch_ref = atan(cos(phi)*tan(alpha_ref)) + path_term;

%% Align the fuselage with the zero-sideslip velocity geometry
forward = cos(theta)*cos(a.alpha) + sin(theta)*cos(phi)*sin(a.alpha);
yaw_ref = chi + atan2(sin(phi)*sin(a.alpha),forward);
yaw_delta = yaw_ref - x(9);
yaw_ref = x(9) + atan2(sin(yaw_delta),cos(yaw_delta));
cmd.attitude = [bank_ref;pitch_ref;yaw_ref];

%% Supply a coordinated rate reference to the moment loop only
yaw_rate = p.gravity*tan(phi)/a.V;
cmd.omega_ref = euler_rate_matrix(phi,theta) \ [0;0;yaw_rate];
cmd.course = chi;
cmd.course_error = course_error;
end
