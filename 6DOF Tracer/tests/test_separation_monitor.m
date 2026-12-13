%% Separation Monitoring Verification
clear;
clc;
close all;

%% Initialize project
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(genpath(project_root));

%% Safety thresholds
caution_limit = 1000; % m
warning_limit = 750; % m
tol = 1e-5;

%% Load recorded dual aircraft simulation
flight = load(fullfile(project_root,'results','dual_flight.mat'));
t = flight.t;
separation = flight.separation;

%% Analyze recorded separation
report = separation_monitor(t,separation,caution_limit,warning_limit);

%% Test 1: Status dimensions
assert(isequal(size(report.status),size(t(:))));
fprintf('Test 1 PASSED: Status dimensions\n');

%% Test 2: Normal flight classification
assert(all(report.status == 0));
fprintf('Test 2 PASSED: Normal flight classification\n');

%% Test 3: Recorded separation agreement
expected = sqrt(1000^2+500^2);
assert(abs(report.minimum-expected) < tol);
fprintf('Test 3 PASSED: Recorded separation agreement\n');

%% Test 4: No unexpected safety events
assert(report.event_count == 0);
fprintf('Test 4 PASSED: No unexpected safety events\n');

%% Test 5: Sample accounting
total_samples = report.normal_samples + ...
    report.caution_samples + report.warning_samples;

assert(total_samples == length(t));
fprintf('Test 5 PASSED: Sample accounting\n');

%% Generate synthetic classifier test data
t_test = (0:6).';
d_test = [1300;1000;900;750;700;1000;1300];

synthetic = separation_monitor(t_test,d_test, ...
    caution_limit,warning_limit);

%% Test 6: Safety classification
expected_status = [0;1;1;2;2;1;0];
assert(isequal(synthetic.status,expected_status));
fprintf('Test 6 PASSED: Safety classification\n');

%% Test 7: Threshold boundary behavior
assert(synthetic.status(2) == 1);
assert(synthetic.status(4) == 2);
fprintf('Test 7 PASSED: Threshold boundary behavior\n');

%% Test 8: Safety event count
assert(synthetic.event_count == 4);
fprintf('Test 8 PASSED: Safety event count\n');

%% Test 9: Event timestamps
expected_times = [1;3;5;6];
assert(isequal(synthetic.events.Time,expected_times));
fprintf('Test 9 PASSED: Event timestamps\n');

%% Test 10: Invalid input rejection
rejected = false;

try
    separation_monitor([0;1],[1000;-1], ...
        caution_limit,warning_limit);
catch
    rejected = true;
end

assert(rejected);
fprintf('Test 10 PASSED: Invalid input rejection\n');

%% Display recorded flight results
fprintf('\nSEPARATION MONITORING RESULTS\n');
fprintf('Simulation duration: %.2f s\n',t(end)-t(1));
fprintf('Total samples: %d\n',length(t));
fprintf('Minimum separation: %.4f m\n',report.minimum);
fprintf('Maximum separation: %.4f m\n',report.maximum);
fprintf('Mean separation: %.4f m\n',report.mean);
fprintf('Normal samples: %d\n',report.normal_samples);
fprintf('Caution samples: %d\n',report.caution_samples);
fprintf('Warning samples: %d\n',report.warning_samples);
fprintf('Safety events: %d\n',report.event_count);

%% Display synthetic event log
fprintf('\nSYNTHETIC CLASSIFIER EVENT LOG\n');
disp(synthetic.events);
fprintf('All separation monitoring tests passed.\n');

%% Plot recorded flight separation
figure('Name','Separation Safety Monitoring');

subplot(2,2,1);
plot(t,separation,'LineWidth',2);
hold on;
yline(caution_limit,'--','Caution');
yline(warning_limit,'--r','Warning');
grid on;
xlabel('Time [s]');
ylabel('Separation [m]');
title('Recorded Aircraft Separation');
ylim([0,1.2*max(separation)]);

subplot(2,2,2);
stairs(t,report.status,'LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('Safety status');
title('Recorded Flight Classification');
yticks([0,1,2]);
yticklabels({'Normal','Caution','Warning'});
ylim([-0.25,2.25]);

%% Plot synthetic classifier tests
subplot(2,2,3);
plot(t_test,d_test,'o-','LineWidth',2);
hold on;
yline(caution_limit,'--','Caution');
yline(warning_limit,'--r','Warning');
grid on;
xlabel('Test time [s]');
ylabel('Test measurement [m]');
title('Synthetic Measurements');

subplot(2,2,4);
stairs(t_test,synthetic.status,'LineWidth',2);
grid on;
xlabel('Test time [s]');
ylabel('Safety status');
title('Synthetic Classification');
yticks([0,1,2]);
yticklabels({'Normal','Caution','Warning'});
ylim([-0.25,2.25]);

%% Save monitoring results
results_file = fullfile(project_root,'results','separation_monitoring.mat');
save(results_file,'t','separation','report','synthetic', ...
    't_test','d_test','caution_limit','warning_limit');
