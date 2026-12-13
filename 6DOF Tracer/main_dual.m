%%  Dual Aircraft 6DOF Simulation
clear;
clc;
close all;

%% Initialize project
project_root = fileparts(mfilename('fullpath'));
addpath(genpath(project_root));

%% Aircraft parameters
paramsA = aircraft_parameters();
paramsB = aircraft_parameters();
paramsA.name = 'Aircraft A';
paramsB.name = 'Aircraft B';

%% Aircraft A initial conditions
VA = 50;
hA = 1000;
[xA0,throttleA,trimA] = aircraft_trim(VA,hA,paramsA);

%% Aircraft B initial conditions
VB = 50;
hB = 1500;
[xB0,throttleB,trimB] = aircraft_trim(VB,hB,paramsB);
xB0(2) = 1000;

%% Aircraft A configuration
configA.params = paramsA;
configA.throttle = throttleA;
configA.reference = xA0(7:9);

%% Aircraft B configuration
configB.params = paramsB;
configB.throttle = throttleB;
configB.reference = xB0(7:9);

%% Assemble combined initial state
X0 = [xA0;xB0];

%% Simulation settings
t_start = 0;
t_end = 10;
dt = 0.05;
tspan = t_start:dt:t_end;
options = odeset('RelTol',1e-9,'AbsTol',1e-10);

%% Run dual aircraft simulation
fprintf('Starting dual aircraft simulation...\n');
tic;
[t,X] = ode45(@(t,X) ...
    dual_aircraft_model(t,X,configA,configB), ...
    tspan,X0,options);
runtime = toc;
fprintf('Dual aircraft simulation completed successfully.\n');

%% Extract individual aircraft states
XA = X(:,1:12);
XB = X(:,13:24);

%% Calculate flight histories
airspeedA = sqrt(sum(XA(:,4:6).^2,2));
airspeedB = sqrt(sum(XB(:,4:6).^2,2));
altitudeA = -XA(:,3);
altitudeB = -XB(:,3);
separation = sqrt(sum((XA(:,1:3)-XB(:,1:3)).^2,2));

%% Test 1: Combined state dimensions
assert(size(X,2) == 24);
fprintf('Test 1 PASSED: Combined state dimensions\n');

%% Test 2: Finite simulation states
assert(all(isfinite(X(:))));
fprintf('Test 2 PASSED: Finite simulation states\n');

%% Test 3: Complete simulation duration
assert(abs(t(end)-t_end) < 1e-8);
fprintf('Test 3 PASSED: Simulation duration\n');

%% Test 4: Aircraft A altitude
assert(max(abs(altitudeA-hA)) < 1e-5);
fprintf('Test 4 PASSED: Aircraft A altitude\n');

%% Test 5: Aircraft B altitude
assert(max(abs(altitudeB-hB)) < 1e-5);
fprintf('Test 5 PASSED: Aircraft B altitude\n');

%% Test 6: Aircraft A airspeed
assert(max(abs(airspeedA-VA)) < 1e-5);
fprintf('Test 6 PASSED: Aircraft A airspeed\n');

%% Test 7: Aircraft B airspeed
assert(max(abs(airspeedB-VB)) < 1e-5);
fprintf('Test 7 PASSED: Aircraft B airspeed\n');

%% Test 8: Independent dynamics
dX_original = dual_aircraft_model(0,X0,configA,configB);

X_test = X0;
X_test(7) = X_test(7)+deg2rad(1);
dX_test = dual_aircraft_model(0,X_test,configA,configB);

assert(norm(dX_original(13:24)-dX_test(13:24)) < 1e-10);
assert(norm(dX_original(1:12)-dX_test(1:12)) > 1e-6);
fprintf('Test 8 PASSED: Independent aircraft dynamics\n');

%% Test 9: Constant aircraft separation
expected_separation = norm(xA0(1:3)-xB0(1:3));
assert(max(abs(separation-expected_separation)) < 1e-5);
fprintf('Test 9 PASSED: Constant aircraft separation\n');

%% Test 10: Expected displacement
assert(abs(XA(end,1)-XA(1,1)-VA*t_end) < 1e-5);
assert(abs(XB(end,1)-XB(1,1)-VB*t_end) < 1e-5);
fprintf('Test 10 PASSED: Expected aircraft displacement\n');

%% Display simulation results
fprintf('\nDUAL AIRCRAFT SIMULATION RESULTS\n');
fprintf('Simulation duration: %.2f s\n',t(end));
fprintf('Computational runtime: %.4f s\n',runtime);
fprintf('Combined states: %d\n',size(X,2));

fprintf('\nAIRCRAFT A\n');
fprintf('Final altitude: %.2f m\n',altitudeA(end));
fprintf('Final airspeed: %.2f m/s\n',airspeedA(end));
fprintf('North displacement: %.2f m\n',XA(end,1)-XA(1,1));
fprintf('Trim throttle: %.4f%%\n',100*throttleA);

fprintf('\nAIRCRAFT B\n');
fprintf('Final altitude: %.2f m\n',altitudeB(end));
fprintf('Final airspeed: %.2f m/s\n',airspeedB(end));
fprintf('North displacement: %.2f m\n',XB(end,1)-XB(1,1));
fprintf('Trim throttle: %.4f%%\n',100*throttleB);

fprintf('\nSEPARATION RESULTS\n');
fprintf('Initial separation: %.4f m\n',separation(1));
fprintf('Final separation: %.4f m\n',separation(end));
fprintf('Minimum separation: %.4f m\n',min(separation));
fprintf('\nAll dual aircraft tests passed.\n');

%% Save simulation results
results_file = fullfile(project_root,'results','dual_flight.mat');
save(results_file,'t','X','XA','XB','configA','configB', ...
    'trimA','trimB','separation');
fprintf('Simulation data saved successfully.\n');

%% Visualize results
plot_dual_flight_results(t,XA,XB);
