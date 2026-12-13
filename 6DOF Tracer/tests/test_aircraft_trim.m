%%  Aircraft Trim Verification
clear;
clc;
close all;

%% Initialize project
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(project_root));
params = aircraft_parameters();
tol = 1e-7;

%% Desired flight conditions
V = 50;
h = 1000;

%% Calculate trim solution
[x_trim,throttle_trim,trim] = aircraft_trim(V,h,params);

%% Calculate state derivatives
dx = aircraft_model(0,x_trim,throttle_trim,params);

%% Test 1: Airspeed
assert(abs(norm(x_trim(4:6)) - V) < tol);
fprintf('Test 1 PASSED: Trim airspeed\n');

%% Test 2: Altitude
assert(abs(-x_trim(3) - h) < tol);
fprintf('Test 2 PASSED: Trim altitude\n');

%% Test 3: Throttle limits
assert(throttle_trim >= 0 && throttle_trim <= 1);
fprintf('Test 3 PASSED: Throttle limits\n');

%% Test 4: Vertical velocity
assert(abs(dx(3)) < tol);
fprintf('Test 4 PASSED: Zero vertical velocity\n');

%% Test 5: Translational equilibrium
assert(norm(dx(4:6)) < tol);
fprintf('Test 5 PASSED: Translational equilibrium\n');

%% Test 6: Rotational equilibrium
assert(norm(dx(7:12)) < tol);
fprintf('Test 6 PASSED: Rotational equilibrium\n');

%% Test 7: Horizontal velocity
assert(norm(dx(1:3) - [V;0;0]) < tol);
fprintf('Test 7 PASSED: Horizontal velocity\n');

%% Run trimmed flight simulation
tspan = 0:0.05:10;
options = odeset('RelTol',1e-9,'AbsTol',1e-10);

[t,X] = ode45(@(t,x) aircraft_model(t,x,throttle_trim,params), ...
    tspan,x_trim,options);

%% Test 8: Constant altitude
assert(max(abs(-X(:,3) - h)) < 1e-5);
fprintf('Test 8 PASSED: Constant altitude\n');

%% Test 9: Constant airspeed
airspeed = sqrt(sum(X(:,4:6).^2,2));
assert(max(abs(airspeed - V)) < 1e-5);
fprintf('Test 9 PASSED: Constant airspeed\n');

%% Test 10: Expected displacement
expected_distance = V*t(end);
assert(abs(X(end,1) - expected_distance) < 1e-5);
fprintf('Test 10 PASSED: Expected displacement\n');

%% Display trim results
fprintf('\nAIRCRAFT TRIM RESULTS\n');
fprintf('Altitude: %.2f m\n',trim.altitude);
fprintf('Airspeed: %.2f m/s\n',trim.V);
fprintf('Angle of attack: %.4f deg\n',rad2deg(trim.alpha));
fprintf('Pitch angle: %.4f deg\n',rad2deg(trim.theta));
fprintf('Throttle: %.4f%%\n',100*trim.throttle);
fprintf('Thrust: %.2f N\n',trim.thrust);
fprintf('Lift: %.2f N\n',trim.lift);
fprintf('Drag: %.2f N\n',trim.drag);
fprintf('Weight: %.2f N\n',params.weight);
fprintf('Lift coefficient: %.4f\n',trim.CL);
fprintf('Drag coefficient: %.4f\n',trim.CD);
fprintf('Residual norm: %.4e\n',trim.residual_norm);
fprintf('\nAll aircraft trim tests passed.\n');

%% Save trimmed simulation
results_file = fullfile(project_root,'results','trimmed_flight.mat');
save(results_file,'t','X','params','x_trim','throttle_trim','trim');

%% Visualize trimmed flight
plot_flight_results(t,X,params,throttle_trim);
