%%  Attitude Control Verification
clear;
clc;
close all;

%% Initialize project
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(project_root));
params = aircraft_parameters();
tol = 1e-8;

%% Calculate trimmed flight condition
[x_trim,throttle,trim] = aircraft_trim(50,1000,params);
reference = x_trim(7:9);

%% Test 1: Zero control moment at trim
M = attitude_hold(x_trim,reference,params);
assert(norm(M) < tol);
fprintf('Test 1 PASSED: Zero moment at trim\n');

%% Test 2: Corrective moment direction
x = x_trim;
x(7) = x(7) + deg2rad(5);
M = attitude_hold(x,reference,params);
assert(M(1) < 0);
fprintf('Test 2 PASSED: Corrective moment direction\n');

%% Test 3: Angular rate damping
x = x_trim;
x(10) = deg2rad(5);
M = attitude_hold(x,reference,params);
assert(M(1) < 0);
fprintf('Test 3 PASSED: Angular rate damping\n');

%% Test 4: Trim compatibility
dx = controlled_aircraft_model(0,x_trim,throttle,reference,params);
assert(norm(dx(4:12)) < tol);
fprintf('Test 4 PASSED: Trim compatibility\n');

%% Introduce initial attitude disturbance
x0 = x_trim;
x0(7:9) = x0(7:9) + deg2rad([5;3;-8]);

%% Simulation settings
tspan = 0:0.05:12;
options = odeset('RelTol',1e-8,'AbsTol',1e-9);

%% Run open-loop simulation
[t,X_open] = ode45(@(t,x) ...
    aircraft_model(t,x,throttle,params), ...
    tspan,x0,options);

%% Run closed-loop simulation
[~,X_closed] = ode45(@(t,x) ...
    controlled_aircraft_model(t,x,throttle,reference,params), ...
    tspan,x0,options);

%% Calculate attitude errors
error_open = X_open(:,7:9) - reference.';
error_closed = X_closed(:,7:9) - reference.';

error_norm_open = rad2deg(sqrt(sum(error_open.^2,2)));
error_norm_closed = rad2deg(sqrt(sum(error_closed.^2,2)));

%% Test 5: Attitude recovery
assert(error_norm_closed(end) < 0.001);
fprintf('Test 5 PASSED: Attitude recovery\n');

%% Test 6: Angular rate recovery
final_rates = rad2deg(X_closed(end,10:12));
assert(norm(final_rates) < 0.001);
fprintf('Test 6 PASSED: Angular rate recovery\n');

%% Test 7: Finite simulation states
assert(all(isfinite(X_closed(:))));
fprintf('Test 7 PASSED: Finite simulation states\n');

%% Test 8: Valid altitude
assert(all(-X_closed(:,3) > 0));
assert(all(-X_closed(:,3) < 11000));
fprintf('Test 8 PASSED: Valid altitude\n');

%% Test 9: Closed-loop improvement
assert(error_norm_closed(end) < error_norm_open(end));
fprintf('Test 9 PASSED: Closed-loop improvement\n');

%% Calculate control moment history
M_history = zeros(length(t),3);
for i = 1:length(t)
    M_history(i,:) = attitude_hold( ...
        X_closed(i,:).',reference,params).';
end

%% Display results
fprintf('\nATTITUDE CONTROL RESULTS\n');
fprintf('Initial attitude error: %.6f deg\n',error_norm_closed(1));
fprintf('Open-loop final error: %.6f deg\n',error_norm_open(end));
fprintf('Closed-loop final error: %.6f deg\n',error_norm_closed(end));
fprintf('Final roll: %.6f deg\n',rad2deg(X_closed(end,7)));
fprintf('Final pitch: %.6f deg\n',rad2deg(X_closed(end,8)));
fprintf('Final yaw: %.6f deg\n',rad2deg(X_closed(end,9)));
fprintf('Final altitude: %.2f m\n',-X_closed(end,3));
fprintf('Final airspeed: %.2f m/s\n',norm(X_closed(end,4:6)));
fprintf('\nAll attitude control tests passed.\n');

%% Plot attitude response
figure('Name','Attitude Control Verification');

subplot(2,2,1);
plot(t,rad2deg(X_open(:,7)),'--','LineWidth',1.5);
hold on;
plot(t,rad2deg(X_closed(:,7)),'LineWidth',2);
yline(rad2deg(reference(1)),':');
grid on;
xlabel('Time [s]');
ylabel('Roll [deg]');
title('Roll Response');
legend('Open loop','Closed loop','Reference');

subplot(2,2,2);
plot(t,rad2deg(X_open(:,8)),'--','LineWidth',1.5);
hold on;
plot(t,rad2deg(X_closed(:,8)),'LineWidth',2);
yline(rad2deg(reference(2)),':');
grid on;
xlabel('Time [s]');
ylabel('Pitch [deg]');
title('Pitch Response');

subplot(2,2,3);
plot(t,rad2deg(X_open(:,9)),'--','LineWidth',1.5);
hold on;
plot(t,rad2deg(X_closed(:,9)),'LineWidth',2);
yline(rad2deg(reference(3)),':');
grid on;
xlabel('Time [s]');
ylabel('Yaw [deg]');
title('Yaw Response');

subplot(2,2,4);
plot(t,error_norm_open,'--','LineWidth',1.5);
hold on;
plot(t,error_norm_closed,'LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('Error [deg]');
title('Total Attitude Error');

%% Plot angular rates and control moments
figure('Name','Control System Performance');

subplot(2,2,1);
plot(t,rad2deg(X_closed(:,10:12)),'LineWidth',1.5);
grid on;
xlabel('Time [s]');
ylabel('Angular rates [deg/s]');
title('Angular Rate Response');
legend('p','q','r');

subplot(2,2,2);
plot(t,M_history,'LineWidth',1.5);
grid on;
xlabel('Time [s]');
ylabel('Moment [N*m]');
title('Control Moments');
legend('Roll','Pitch','Yaw');

subplot(2,2,3);
plot(t,-X_closed(:,3),'LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('Altitude [m]');
title('Altitude Response');

subplot(2,2,4);
plot(t,sqrt(sum(X_closed(:,4:6).^2,2)),'LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('Airspeed [m/s]');
title('Airspeed Response');

%% Save simulation data
results_file = fullfile(project_root,'results','attitude_control.mat');
save(results_file,'t','X_open','X_closed','reference', ...
    'params','throttle','M_history');
