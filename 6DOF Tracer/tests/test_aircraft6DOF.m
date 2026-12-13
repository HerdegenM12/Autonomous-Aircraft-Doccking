
%% Nonlinear 6DOF Dynamics Verification
clear;
clc;
close all;
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(project_root,'vehicles'));
addpath(fullfile(project_root,'dynamics'));
addpath(fullfile(project_root,'utilities'));
params = aircraft_parameters();
tol = 1e-9;
F_balance = [0;0;-params.mass*params.gravity];
M_zero = zeros(3,1);
options = odeset('RelTol',1e-9,'AbsTol',1e-10);

%% Test 1: Static equilibrium
x = zeros(12,1);
dx = aircraft6DOF(0,x,F_balance,M_zero,params);
assert(isequal(size(dx),[12,1]));
assert(norm(dx) < tol);
fprintf('Test 1 PASSED: Static equilibrium\n');

%% Test 2: Constant forward velocity
x = zeros(12,1);
x(4) = 100;
dx = aircraft6DOF(0,x,F_balance,M_zero,params);
assert(norm(dx(1:3)-[100;0;0]) < tol);
assert(norm(dx(4:12)) < tol);
fprintf('Test 2 PASSED: Constant forward velocity\n');

%% Test 3: Gravity acceleration
x = zeros(12,1);
dx = aircraft6DOF(0,x,zeros(3,1),M_zero,params);
assert(norm(dx(4:6)-[0;0;params.gravity]) < tol);
fprintf('Test 3 PASSED: Gravity acceleration\n');

%% Test 4: Newton second law
x = zeros(12,1);
F = F_balance+[5000;2000;-1000];
dx = aircraft6DOF(0,x,F,M_zero,params);
assert(norm(dx(4:6)-[5000;2000;-1000]/params.mass) < tol);
fprintf('Test 4 PASSED: Newton second law\n');

%% Test 5: Applied body moments
x = zeros(12,1);
M = [1000;1500;2000];
dx = aircraft6DOF(0,x,F_balance,M,params);
assert(norm(dx(10:12)-[1;1;1]) < tol);
fprintf('Test 5 PASSED: Angular acceleration\n');

%% Test 6: Heading transformation
x = zeros(12,1);
x(4) = 100;
x(9) = pi/2;
dx = aircraft6DOF(0,x,F_balance,M_zero,params);
assert(norm(dx(1:3)-[0;100;0]) < tol);
fprintf('Test 6 PASSED: Heading transformation\n');

%% Test 7: Constant velocity integration
x0 = zeros(12,1);
x0(3) = -1000;
x0(4) = 100;
[t,X] = ode45(@(t,x) aircraft6DOF(t,x,F_balance,...
    M_zero,params),[0,10],x0,options);
assert(max(abs(X(:,1)-100*t)) < 1e-6);
assert(max(abs(X(:,3)+1000)) < 1e-6);
assert(max(abs(X(:,4)-100)) < 1e-6);
fprintf('Test 7 PASSED: Numerical integration\n');

%% Test 8: Gravity transformation
x = zeros(12,1);
x(7) = pi/2;
dx = aircraft6DOF(0,x,zeros(3,1),M_zero,params);
assert(norm(dx(4:6)-[0;params.gravity;0]) < tol);
x = zeros(12,1);
x(8) = pi/6;
dx = aircraft6DOF(0,x,zeros(3,1),M_zero,params);
expected = params.gravity*[-0.5;0;sqrt(3)/2];
assert(norm(dx(4:6)-expected) < tol);
fprintf('Test 8 PASSED: Gravity transformation\n');

%% Test 9: Translational coupling
x = zeros(12,1);
x(4:6) = [10;0;0];
x(10:12) = [0;0;2];
dx = aircraft6DOF(0,x,F_balance,M_zero,params);
assert(norm(dx(4:6)-[0;-20;0]) < tol);
fprintf('Test 9 PASSED: Translational coupling\n');

%% Test 10: Attitude kinematics
x = zeros(12,1);
x(10:12) = [0.1;0.2;0.3];
dx = aircraft6DOF(0,x,F_balance,M_zero,params);
assert(norm(dx(7:9)-[0.1;0.2;0.3]) < tol);
x = zeros(12,1);
x(7) = pi/2;
x(11) = 1;
dx = aircraft6DOF(0,x,zeros(3,1),M_zero,params);
assert(norm(dx(7:9)-[0;0;1]) < tol);
fprintf('Test 10 PASSED: Attitude kinematics\n');

%% Test 11: Nonlinear rotational coupling
x = zeros(12,1);
x(10:12) = [1;2;3];
dx = aircraft6DOF(0,x,F_balance,M_zero,params);
expected = [-3;2;-0.5];
assert(norm(dx(10:12)-expected) < tol);
omega = x(10:12);
energy_rate = omega.'*params.inertia*dx(10:12);
assert(abs(energy_rate) < tol);
fprintf('Test 11 PASSED: Rotational coupling and energy consistency\n');

%% Test 12: Analytical free-fall verification
x0 = zeros(12,1);
x0(3) = -1000;
[t_free,X_free] = ode45(@(t,x) aircraft6DOF(t,x,...
    zeros(3,1),M_zero,params),[0,10],x0,options);
altitude_exact = 1000-0.5*params.gravity*t_free.^2;
velocity_exact = params.gravity*t_free;
altitude_error = -X_free(:,3)-altitude_exact;
velocity_error = X_free(:,6)-velocity_exact;
assert(max(abs(altitude_error)) < 1e-6);
assert(max(abs(velocity_error)) < 1e-6);
fprintf('Test 12 PASSED: Analytical free-fall verification\n');

%% Test 13: Euler angle singularity handling
x = zeros(12,1);
x(8) = pi/2;
rejected = false;
try
    aircraft6DOF(0,x,F_balance,M_zero,params);
catch ME
    rejected = contains(ME.message,'Euler angle singularity');
end
assert(rejected,'Euler angle singularity was not detected.');
fprintf('Test 13 PASSED: Euler angle singularity handling\n');

%% Plot 6DOF verification results
figure('Name','6DOF Dynamics Verification');
subplot(2,3,1);
plot(t,X(:,1),'LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('North Position [m]');
title('Constant Forward Motion');
subplot(2,3,2);
plot(t,-X(:,3),'LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('Altitude [m]');
title('Constant Altitude');
subplot(2,3,3);
plot(t,X(:,4:6),'LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('Velocity [m/s]');
legend('u','v','w','Location','best');
title('Body Velocities');
subplot(2,3,4);
plot(t_free,-X_free(:,3),'LineWidth',2);
hold on;
plot(t_free,altitude_exact,'--','LineWidth',1.5);
grid on;
xlabel('Time [s]');
ylabel('Altitude [m]');
legend('Numerical','Analytical','Location','best');
title('Free-Fall Altitude');
subplot(2,3,5);
plot(t_free,X_free(:,6),'LineWidth',2);
hold on;
plot(t_free,velocity_exact,'--','LineWidth',1.5);
grid on;
xlabel('Time [s]');
ylabel('Velocity [m/s]');
legend('Numerical','Analytical','Location','best');
title('Free-Fall Velocity');
subplot(2,3,6);
plot(t_free,altitude_error,'LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('Error [m]');
title('Numerical Integration Error');

%% Display verification results
fprintf('\n6DOF DYNAMICS VERIFICATION RESULTS\n');
fprintf('State dimensions: %d\n',size(X,2));
fprintf('Forward distance: %.2f m\n',X(end,1));
fprintf('Final constant-flight altitude: %.2f m\n',-X(end,3));
fprintf('Final free-fall altitude: %.2f m\n',-X_free(end,3));
fprintf('Final free-fall velocity: %.2f m/s\n',X_free(end,6));
fprintf('Maximum altitude error: %.3e m\n',max(abs(altitude_error)));
fprintf('Maximum velocity error: %.3e m/s\n',max(abs(velocity_error)));
fprintf('\nAll 6DOF dynamics tests passed.\n');