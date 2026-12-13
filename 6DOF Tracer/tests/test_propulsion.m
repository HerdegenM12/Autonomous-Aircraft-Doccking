%% Propulsion Model Verification
clear;
clc;
close all;
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(project_root,'vehicles'));
addpath(fullfile(project_root,'dynamics'));
params = aircraft_parameters();
tol = 1e-8;

%% Test 1: Valid maximum thrust
assert(isfinite(params.Tmax) && params.Tmax > 0);
fprintf('Test 1 PASSED: Valid maximum thrust\n');

%% Test 2: Zero throttle
[F,M,T] = propulsion(0,params);
assert(abs(T) < tol);
assert(norm(F) < tol);
assert(norm(M) < tol);
fprintf('Test 2 PASSED: Zero throttle\n');

%% Test 3: Half throttle
[F,M,T] = propulsion(0.5,params);
assert(abs(T-0.5*params.Tmax) < tol);
assert(norm(F-[T;0;0]) < tol);
assert(norm(M) < tol);
fprintf('Test 3 PASSED: Half throttle\n');

%% Test 4: Full throttle
[F,M,T] = propulsion(1,params);
assert(abs(T-params.Tmax) < tol);
assert(norm(F-[params.Tmax;0;0]) < tol);
assert(norm(M) < tol);
fprintf('Test 4 PASSED: Full throttle\n');

%% Test 5: Lower throttle saturation
[~,~,T] = propulsion(-0.5,params);
assert(abs(T) < tol);
fprintf('Test 5 PASSED: Lower throttle saturation\n');

%% Test 6: Upper throttle saturation
[~,~,T] = propulsion(1.5,params);
assert(abs(T-params.Tmax) < tol);
fprintf('Test 6 PASSED: Upper throttle saturation\n');

%% Generate propulsion data
throttle = 0:0.01:1;
thrust = zeros(size(throttle));
forces = zeros(3,length(throttle));
moments = zeros(3,length(throttle));
for i = 1:length(throttle)
    [forces(:,i),moments(:,i),thrust(i)] = ...
        propulsion(throttle(i),params);
end

%% Test 7: Thrust linearity
expected_thrust = throttle*params.Tmax;
assert(max(abs(thrust-expected_thrust)) < tol);
fprintf('Test 7 PASSED: Thrust linearity\n');

%% Test 8: Thrust monotonicity
assert(all(diff(thrust) > 0));
fprintf('Test 8 PASSED: Thrust monotonicity\n');

%% Test 9: Force and moment consistency
assert(max(abs(forces(1,:)-thrust)) < tol);
assert(all(all(abs(forces(2:3,:)) < tol)));
assert(all(all(abs(moments) < tol)));
fprintf('Test 9 PASSED: Force and moment consistency\n');

%% Test 10: Invalid throttle rejection
invalid_throttle = {NaN,Inf,-Inf,[0,1],[]};
for i = 1:length(invalid_throttle)
    rejected = false;
    try
        propulsion(invalid_throttle{i},params);
    catch
        rejected = true;
    end
    assert(rejected,'Invalid throttle was accepted.');
end
fprintf('Test 10 PASSED: Invalid throttle rejection\n');

%% Display propulsion results
fprintf('\nPROPULSION MODEL RESULTS\n');
fprintf('Maximum thrust: %.2f N\n',params.Tmax);
fprintf('Minimum thrust: %.2f N\n',min(thrust));
fprintf('Half throttle thrust: %.2f N\n',0.5*params.Tmax);
fprintf('Maximum generated thrust: %.2f N\n',max(thrust));

%% Plot propulsion results
figure('Name','Propulsion Model Verification');
subplot(2,2,1);
plot(throttle*100,thrust,'LineWidth',2);
grid on;
xlabel('Throttle [%]');
ylabel('Thrust [N]');
title('Thrust vs. Throttle');
subplot(2,2,2);
plot(throttle*100,forces,'LineWidth',2);
grid on;
xlabel('Throttle [%]');
ylabel('Force [N]');
legend('Fx','Fy','Fz','Location','best');
title('Body-Frame Forces');
subplot(2,2,3);
plot(throttle*100,moments,'LineWidth',2);
grid on;
xlabel('Throttle [%]');
ylabel('Moment [N*m]');
legend('Mx','My','Mz','Location','best');
title('Body-Frame Moments');
subplot(2,2,4);
plot(throttle*100,thrust-expected_thrust,'LineWidth',2);
grid on;
xlabel('Throttle [%]');
ylabel('Error [N]');
title('Thrust Model Error');
fprintf('\nAll propulsion model tests passed.\n');
