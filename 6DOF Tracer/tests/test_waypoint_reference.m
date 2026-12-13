%% Waypoint Reference Verification
clear;
clc;
close all;

%% Initialize project
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(project_root));
tol = 1e-8;

%% Define flight plan
waypoints = [0,0,-1000;
             250,0,-1000;
             500,0,-1000];

waypoint_times = [0;5;10];

%% Test 1: Initial waypoint
P = waypoint_reference(0,waypoints,waypoint_times);
assert(norm(P - waypoints(1,:)) < tol);
fprintf('Test 1 PASSED: Initial waypoint\n');

%% Test 2: Intermediate waypoint
P = waypoint_reference(5,waypoints,waypoint_times);
assert(norm(P - waypoints(2,:)) < tol);
fprintf('Test 2 PASSED: Intermediate waypoint\n');

%% Test 3: Final waypoint
P = waypoint_reference(10,waypoints,waypoint_times);
assert(norm(P - waypoints(end,:)) < tol);
fprintf('Test 3 PASSED: Final waypoint\n');

%% Test 4: Linear interpolation
P = waypoint_reference(2.5,waypoints,waypoint_times);
assert(norm(P - [125,0,-1000]) < tol);
fprintf('Test 4 PASSED: Linear interpolation\n');

%% Test 5: Multiple reference times
t_reference = (0:0.05:10).';
P_reference = waypoint_reference(t_reference,waypoints,waypoint_times);
assert(size(P_reference,1) == length(t_reference));
assert(size(P_reference,2) == 3);
fprintf('Test 5 PASSED: Reference dimensions\n');

%% Test 6: Constant reference altitude
assert(max(abs(P_reference(:,3) + 1000)) < tol);
fprintf('Test 6 PASSED: Constant reference altitude\n');

%% Test 7: Finite reference positions
assert(all(isfinite(P_reference(:))));
fprintf('Test 7 PASSED: Finite reference positions\n');

%% Load Phase 8 simulation results
results_file = fullfile(project_root,'results','trimmed_flight.mat');
flight = load(results_file);

t = flight.t;
P_actual = flight.X(:,1:3);
P_reference = waypoint_reference(t,waypoints,waypoint_times);

%% Calculate trajectory error
position_error = P_reference - P_actual;
error_norm = sqrt(sum(position_error.^2,2));

rmse = sqrt(mean(error_norm.^2));
max_error = max(error_norm);
final_error = error_norm(end);

%% Test 8: Reference compatibility
assert(isequal(size(P_actual),size(P_reference)));
fprintf('Test 8 PASSED: Reference compatibility\n');

%% Test 9: Trimmed trajectory agreement
assert(max_error < 1e-5);
fprintf('Test 9 PASSED: Trimmed trajectory agreement\n');

%% Display trajectory results
fprintf('\nWAYPOINT REFERENCE RESULTS\n');
fprintf('Number of waypoints: %d\n',size(waypoints,1));
fprintf('Flight duration: %.2f s\n',t(end));
fprintf('Reference altitude: %.2f m\n',-waypoints(1,3));
fprintf('Reference distance: %.2f m\n',waypoints(end,1));
fprintf('Actual distance: %.2f m\n',P_actual(end,1));
fprintf('Maximum position error: %.6e m\n',max_error);
fprintf('Final position error: %.6e m\n',final_error);
fprintf('Position RMSE: %.6e m\n',rmse);
fprintf('\nAll waypoint reference tests passed.\n');

%% Plot reference and actual trajectories
figure('Name','Waypoint Reference Verification');

subplot(2,2,1);
plot3(P_reference(:,2),P_reference(:,1),-P_reference(:,3), ...
    '--','LineWidth',2);
hold on;
plot3(P_actual(:,2),P_actual(:,1),-P_actual(:,3),'LineWidth',1.5);
plot3(waypoints(:,2),waypoints(:,1),-waypoints(:,3), ...
    'ko','MarkerSize',7);
grid on;
xlabel('East [m]');
ylabel('North [m]');
zlabel('Altitude [m]');
title('3D Trajectory');
legend('Reference','Actual','Waypoints','Location','best');
view(45,25);

subplot(2,2,2);
plot(t,P_reference(:,1),'--','LineWidth',2);
hold on;
plot(t,P_actual(:,1),'LineWidth',1.5);
grid on;
xlabel('Time [s]');
ylabel('North position [m]');
title('North Position');
legend('Reference','Actual','Location','best');

subplot(2,2,3);
plot(t,-P_reference(:,3),'--','LineWidth',2);
hold on;
plot(t,-P_actual(:,3),'LineWidth',1.5);
grid on;
xlabel('Time [s]');
ylabel('Altitude [m]');
title('Altitude');
legend('Reference','Actual','Location','best');
ylim([999,1001]);

subplot(2,2,4);
plot(t,error_norm,'LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('Position error [m]');
title('Trajectory Error');
ylim([0,1e-5]);

%% Save reference trajectory results
results_file = fullfile(project_root,'results','waypoint_reference.mat');
save(results_file,'t','waypoints','waypoint_times', ...
    'P_reference','P_actual','position_error','error_norm','rmse');
