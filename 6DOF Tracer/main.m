%% Dual-Vehicle 6DOF GNC Simulation
% Single-aircraft flight simulation
clear;
clc;
close all;

%% Initialize project
addpath(genpath(fileparts(mfilename('fullpath'))));
params = aircraft_parameters();

%% Initial position [m]
north0 = 0;
east0 = 0;
altitude0 = 1000;

%% Initial body velocity [m/s]
u0 = 50;
v0 = 0;
w0 = 0;

%% Initial Euler angles [rad]
phi0 = deg2rad(0);
theta0 = deg2rad(0);
psi0 = deg2rad(0);

%% Initial angular rates [rad/s]
p0 = 0;
q0 = 0;
r0 = 0;

%% Assemble initial state vector
x0 = [north0;
      east0;
      -altitude0;
      u0;
      v0;
      w0;
      phi0;
      theta0;
      psi0;
      p0;
      q0;
      r0];

%% Simulation settings
throttle = 0.5;
t_start = 0;
t_end = 10;
dt = 0.05;
tspan = t_start:dt:t_end;

%% Numerical solver settings
options = odeset('RelTol',1e-8,'AbsTol',1e-9);

%% Run nonlinear simulation
fprintf('Starting aircraft simulation...\n');

tic;

[t,X] = ode45(@(t,x) ...
    aircraft_model(t,x,throttle,params), ...
    tspan,x0,options);

runtime = toc;

fprintf('Simulation completed successfully.\n');

%% Extract final flight data
[~,initial] = aircraft_model(t(1),X(1,:).',throttle,params);
[~,final] = aircraft_model(t(end),X(end,:).',throttle,params);

%% Verify simulation results
assert(all(isfinite(X(:))));
fprintf('Test 1 PASSED: Finite simulation states\n');

assert(size(X,2) == 12);
fprintf('Test 2 PASSED: State vector dimensions\n');

assert(abs(t(end) - t_end) < 1e-8);
fprintf('Test 3 PASSED: Simulation duration\n');

assert(max(abs(X(:,2))) < 1e-8);
fprintf('Test 4 PASSED: Lateral symmetry\n');

assert(max(abs(X(:,10:12)),[],'all') < 1e-8);
fprintf('Test 5 PASSED: Zero-moment rotational behavior\n');

assert(all(-X(:,3) > 0));
fprintf('Test 6 PASSED: Positive altitude\n');

%% Display simulation summary
fprintf('\nAIRCRAFT SIMULATION RESULTS\n');
fprintf('Simulation duration: %.2f s\n',t(end));
fprintf('Computational runtime: %.4f s\n',runtime);
fprintf('Initial altitude: %.2f m\n',initial.altitude);
fprintf('Final altitude: %.2f m\n',final.altitude);
fprintf('Initial airspeed: %.2f m/s\n',initial.aero.V);
fprintf('Final airspeed: %.2f m/s\n',final.aero.V);
fprintf('North displacement: %.2f m\n',X(end,1)-X(1,1));
fprintf('East displacement: %.2f m\n',X(end,2)-X(1,2));
fprintf('Final angle of attack: %.2f deg\n',rad2deg(final.aero.alpha));
fprintf('Final Mach number: %.4f\n',final.Mach);
fprintf('Throttle: %.1f%%\n',100*throttle);

%% Save simulation results
project_root = fileparts(mfilename('fullpath'));
results_file = fullfile(project_root,'results','flight_simulation.mat');
save(results_file,'t','X','params','throttle');
fprintf('\nSimulation data saved successfully.\n');

%% Visualize results
plot_flight_results(t,X,params,throttle);
