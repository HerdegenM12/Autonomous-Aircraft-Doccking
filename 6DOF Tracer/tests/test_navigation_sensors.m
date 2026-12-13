%% Navigation Sensor Verification
clear;
clc;
close all;

%% Initialize project
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(project_root));
rng(12,'twister');

%% Sensor parameters
sigma = 3; % Position noise [m]
bias_true = [8,-5,4]; % Sensor bias [m]
n_cal = 400;

%% Generate stationary calibration measurements
P_cal = zeros(n_cal,3);
noise_cal = sigma*randn(n_cal,3);
Z_cal = P_cal + bias_true + noise_cal;
residuals = Z_cal - P_cal;

%% Estimate sensor bias
[bias_hat,bias_history,P_history] = ...
    estimate_sensor_bias(residuals,sigma);

%% Test 1: Estimate dimensions
assert(isequal(size(bias_hat),[1,3]));
fprintf('Test 1 PASSED: Estimate dimensions\n');

%% Test 2: Finite filter estimates
assert(all(isfinite(bias_history(:))));
fprintf('Test 2 PASSED: Finite filter estimates\n');

%% Test 3: Positive covariance
assert(all(P_history > 0));
fprintf('Test 3 PASSED: Positive covariance\n');

%% Test 4: Decreasing uncertainty
assert(all(diff(P_history) <= 0));
fprintf('Test 4 PASSED: Decreasing uncertainty\n');

%% Test 5: Bias estimation accuracy
assert(norm(bias_hat-bias_true) < 1.5);
fprintf('Test 5 PASSED: Bias estimation accuracy\n');

%% Load Aircraft A flight data
flight = load(fullfile(project_root,'results','dual_flight.mat'));
t = flight.t;
P_true = flight.XA(:,1:3);
n = length(t);

%% Generate simulated navigation measurements
noise = sigma*randn(n,3);
Z = P_true + bias_true + noise;

%% Apply calibration correction
Z_corrected = Z - bias_hat;

%% Calculate measurement errors
error_raw = Z - P_true;
error_corrected = Z_corrected - P_true;

rmse_raw = sqrt(mean(sum(error_raw.^2,2)));
rmse_corrected = sqrt(mean(sum(error_corrected.^2,2)));

bias_error = bias_hat - bias_true;
improvement = 100*(1-rmse_corrected/rmse_raw);

%% Test 6: Measurement dimensions
assert(isequal(size(Z),size(P_true)));
assert(isequal(size(Z_corrected),size(P_true)));
fprintf('Test 6 PASSED: Measurement dimensions\n');

%% Test 7: Calibration improvement
assert(rmse_corrected < rmse_raw);
fprintf('Test 7 PASSED: Calibration improvement\n');

%% Test 8: Finite corrected measurements
assert(all(isfinite(Z_corrected(:))));
fprintf('Test 8 PASSED: Finite corrected measurements\n');

%% Test 9: Analytical covariance agreement
P_expected = 1/(1/100+n_cal/sigma^2);
assert(abs(P_history(end)-P_expected) < 1e-10);
fprintf('Test 9 PASSED: Analytical covariance agreement\n');

%% Display navigation results
fprintf('\nNAVIGATION SENSOR RESULTS\n');
fprintf('Calibration samples: %d\n',n_cal);
fprintf('Noise standard deviation: %.2f m\n',sigma);

fprintf('\nTrue sensor bias [m]\n');
disp(bias_true);

fprintf('Estimated sensor bias [m]\n');
disp(bias_hat);

fprintf('Bias estimation error [m]\n');
disp(bias_error);

fprintf('Raw position RMSE: %.4f m\n',rmse_raw);
fprintf('Corrected position RMSE: %.4f m\n',rmse_corrected);
fprintf('RMSE improvement: %.2f%%\n',improvement);
fprintf('Final uncertainty variance: %.6f m^2\n',P_history(end));
fprintf('\nAll navigation sensor tests passed.\n');

%% Figure 1: Sensor calibration
figure('Name','Navigation Sensor Calibration');

subplot(2,2,1);
plot(bias_history,'LineWidth',1.5);
hold on;
yline(bias_true(1),'--');
yline(bias_true(2),'--');
yline(bias_true(3),'--');
grid on;
xlabel('Calibration sample');
ylabel('Estimated bias [m]');
title('Sensor Bias Estimation');
legend('North','East','Down','Location','best');

subplot(2,2,2);
plot(sqrt(P_history),'LineWidth',2);
grid on;
xlabel('Calibration sample');
ylabel('Standard deviation [m]');
title('Estimation Uncertainty');

subplot(2,2,3);
plot(t,error_raw,'LineWidth',1.2);
grid on;
xlabel('Time [s]');
ylabel('Position error [m]');
title('Raw Measurement Error');
legend('North','East','Down');

subplot(2,2,4);
plot(t,error_corrected,'LineWidth',1.2);
grid on;
xlabel('Time [s]');
ylabel('Position error [m]');
title('Corrected Measurement Error');
legend('North','East','Down');

%% Figure 2: Navigation accuracy
figure('Name','Navigation Measurement Accuracy');

subplot(2,2,1);
plot(t,P_true(:,1),'k','LineWidth',2);
hold on;
plot(t,Z(:,1),'.');
plot(t,Z_corrected(:,1),'.');
grid on;
xlabel('Time [s]');
ylabel('North position [m]');
title('North Position Measurements');
legend('Truth','Raw','Corrected','Location','best');

subplot(2,2,2);
plot(t,sqrt(sum(error_raw.^2,2)),'LineWidth',1.2);
hold on;
plot(t,sqrt(sum(error_corrected.^2,2)),'LineWidth',1.2);
grid on;
xlabel('Time [s]');
ylabel('Position error [m]');
title('Total Position Error');
legend('Raw','Corrected');

subplot(2,2,3);
bar([bias_true;bias_hat].');
grid on;
set(gca,'XTickLabel',{'North','East','Down'});
ylabel('Bias [m]');
title('Bias Estimation Accuracy');
legend('True','Estimated');

subplot(2,2,4);
bar([rmse_raw,rmse_corrected]);
grid on;
set(gca,'XTickLabel',{'Raw','Corrected'});
ylabel('RMSE [m]');
title('Navigation Accuracy');

%% Save navigation results
results_file = fullfile(project_root,'results','navigation_sensors.mat');
save(results_file,'t','P_true','Z','Z_corrected', ...
    'bias_true','bias_hat','bias_history','P_history', ...
    'error_raw','error_corrected','rmse_raw','rmse_corrected');
