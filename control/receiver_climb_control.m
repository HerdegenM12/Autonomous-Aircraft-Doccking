function [cmd,state] = receiver_climb_control(x,p,cfg)
% RECEIVER_CLIMB_CONTROL Longitudinal feedback for a single northbound jet.
% Input can use estimated position and velocity in still air.

%% Resolve the flight path in NED
h = -x(3);
atm = atmosphere(h);
[~,aero] = aerodynamics(x(4:6),atm.rho,p);
V = aero.V;
alpha = aero.alpha;
if V < 1 || alpha < deg2rad(-5) || alpha > deg2rad(10)
    error('AAR:ClimbEnvelope','State outside the climb study airspeed or angle domain.');
end
R = rotation_matrix(x(7),x(8),x(9));
v_ned = R*x(4:6);
gamma = atan2(-v_ned(3),hypot(v_ned(1),v_ned(2)));
[~,~,available] = propulsion(1,p,atm,V/atm.a);

%% Request axial force from airspeed error and measured flight path
accel = cfg.speed_gain*(cfg.speed_ms - V);
accel = min(cfg.accel_limit,max(-cfg.accel_limit,accel));
thrust_request = (aero.D + p.mass*accel + p.weight*sin(gamma))/cos(alpha);
level = isfield(cfg,'full_power_s');
if level && isfield(cfg,'full_power') && cfg.full_power
    cmd.raw_throttle = 1;
else
    cmd.raw_throttle = thrust_request/available;
end
cmd.throttle = min(1,max(0,cmd.raw_throttle));
thrust = cmd.throttle*available;

%% Blend into climb as speed builds and taper the rate near the target
z = (V - (cfg.speed_ms - 3))/2.5;
z = min(1,max(0,z));
blend = z^2*(3 - 2*z);
excess_power = V*(available*cos(alpha) - aero.D);
power_limit = cfg.power_fraction*max(0,excess_power)/p.weight;
capture_rate = cfg.altitude_gain*(cfg.target_m - h);
if level
    % Keep height feedback active during acceleration, even at full power.
    cmd.rate_ms = max(-1,min(1,capture_rate));
else
    cmd.rate_ms = blend*max(-1,min([cfg.rate_limit_ms,power_limit,capture_rate]));
end
gamma_ref = asin(cmd.rate_ms/V);

%% Estimate lift demand and command pitch through the existing moment loop
lift_ref = p.weight*cos(gamma) - thrust*sin(alpha);
alpha_ref = (lift_ref/(aero.qbar*p.S) - p.CL0)/p.CLalpha;
pitch_ref = alpha_ref + gamma_ref + cfg.path_gain*(gamma_ref - gamma);
cmd.attitude = [0;pitch_ref;0];

%% Share the longitudinal calculation with the banked-flight controller
if nargout > 1
    state.aero = aero;
    state.v_ned = v_ned;
    state.gamma = gamma;
    state.available = available;
    state.alpha_ref = alpha_ref;
end
end
