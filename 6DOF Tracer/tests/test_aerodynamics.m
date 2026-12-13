
%% Aerodynamic Model Verification
clear;
clc;
close all;
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(project_root,'vehicles'));
addpath(fullfile(project_root,'dynamics'));
addpath(fullfile(project_root,'environment'));
params = aircraft_parameters();
rho = params.rho0;
tol = 1e-8;

%% Test 1: Zero airspeed
[F,aero] = aerodynamics([0;0;0],rho,params);
assert(norm(F) < tol);
assert(abs(aero.qbar) < tol);
fprintf('Test 1 PASSED: Zero airspeed\n');

%% Test 2: Airspeed calculation
[~,aero] = aerodynamics([30;0;40],rho,params);
assert(abs(aero.V-50) < tol);
fprintf('Test 2 PASSED: Airspeed calculation\n');

%% Test 3: Angle of attack
alpha_expected = deg2rad(5);
V_body = 50*[cos(alpha_expected);0;sin(alpha_expected)];
[~,aero] = aerodynamics(V_body,rho,params);
assert(abs(aero.alpha-alpha_expected) < tol);
fprintf('Test 3 PASSED: Angle of attack\n');

%% Test 4: Sideslip angle
beta_expected = deg2rad(5);
V_body = 50*[cos(beta_expected);sin(beta_expected);0];
[~,aero] = aerodynamics(V_body,rho,params);
assert(abs(aero.beta-beta_expected) < tol);
fprintf('Test 4 PASSED: Sideslip angle\n');

%% Test 5: Dynamic pressure
[~,aero] = aerodynamics([50;0;0],rho,params);
assert(abs(aero.qbar-1531.25) < tol);
fprintf('Test 5 PASSED: Dynamic pressure\n');

%% Test 6: Lift calculation
[F,aero] = aerodynamics([50;0;0],rho,params);
assert(abs(aero.L-6125) < tol);
assert(abs(F(3)+aero.L) < tol);
fprintf('Test 6 PASSED: Lift calculation\n');

%% Test 7: Drag calculation
assert(abs(aero.D-811.5625) < tol);
assert(abs(F(1)+aero.D) < tol);
fprintf('Test 7 PASSED: Drag calculation\n');

%% Test 8: Airspeed squared relationship
[~,aero1] = aerodynamics([50;0;0],rho,params);
[~,aero2] = aerodynamics([100;0;0],rho,params);
assert(abs(aero2.L-4*aero1.L) < tol);
assert(abs(aero2.D-4*aero1.D) < tol);
fprintf('Test 8 PASSED: Airspeed squared relationship\n');

%% Test 9: Aerodynamic force direction
V_body = [50;2;5];
[F,aero] = aerodynamics(V_body,rho,params);
assert(abs(dot(F,V_body)+aero.D*aero.V) < tol);
fprintf('Test 9 PASSED: Aerodynamic force direction\n');

%% Test 10: Aerodynamic coefficient consistency
alpha = deg2rad(5);
V_body = 50*[cos(alpha);0;sin(alpha)];
[~,aero] = aerodynamics(V_body,rho,params);
CL_expected = params.CL0+params.CLalpha*alpha;
CD_expected = params.CD0+params.k*CL_expected^2;
assert(abs(aero.CL-CL_expected) < tol);
assert(abs(aero.CD-CD_expected) < tol);
fprintf('Test 10 PASSED: Aerodynamic coefficients\n');

%% Test 11: Air density relationship
[~,aero1] = aerodynamics([50;0;0],rho,params);
[~,aero2] = aerodynamics([50;0;0],rho/2,params);
assert(abs(aero2.L-0.5*aero1.L) < tol);
assert(abs(aero2.D-0.5*aero1.D) < tol);
fprintf('Test 11 PASSED: Air density relationship\n');

%% Test 12: Zero lift condition
alpha_zero = -params.CL0/params.CLalpha;
V_body = 50*[cos(alpha_zero);0;sin(alpha_zero)];
[~,aero] = aerodynamics(V_body,rho,params);
assert(abs(aero.CL) < tol);
assert(abs(aero.L) < tol);
assert(abs(aero.CD-params.CD0) < tol);
fprintf('Test 12 PASSED: Zero lift condition\n');

%% Test 13: Negative lift condition
alpha = deg2rad(-5);
V_body = 50*[cos(alpha);0;sin(alpha)];
[~,aero] = aerodynamics(V_body,rho,params);
assert(aero.CL < 0);
assert(aero.L < 0);
assert(aero.D > 0);
fprintf('Test 13 PASSED: Negative lift condition\n');

%% Generate aerodynamic coefficient data
alpha_deg = -5:0.25:10;
CL = zeros(size(alpha_deg));
CD = zeros(size(alpha_deg));
for i = 1:length(alpha_deg)
    alpha = deg2rad(alpha_deg(i));
    V_body = 50*[cos(alpha);0;sin(alpha)];
    [~,aero] = aerodynamics(V_body,rho,params);
    CL(i) = aero.CL;
    CD(i) = aero.CD;
end

%% Plot aerodynamic coefficients
figure('Name','Aerodynamic Model Verification');
subplot(2,2,1);
plot(alpha_deg,CL,'LineWidth',2);
grid on;
xlabel('Angle of Attack [deg]');
ylabel('C_L');
title('Lift Curve');
subplot(2,2,2);
plot(alpha_deg,CD,'LineWidth',2);
grid on;
xlabel('Angle of Attack [deg]');
ylabel('C_D');
title('Drag Coefficient');
subplot(2,2,3);
plot(CD,CL,'LineWidth',2);
grid on;
xlabel('C_D');
ylabel('C_L');
title('Drag Polar');
subplot(2,2,4);
plot(alpha_deg,CL./CD,'LineWidth',2);
grid on;
xlabel('Angle of Attack [deg]');
ylabel('L/D');
title('Aerodynamic Efficiency');

%% Display reference results
[F,aero] = aerodynamics([50;0;0],rho,params);
fprintf('\nAERODYNAMIC MODEL RESULTS\n');
fprintf('Airspeed: %.2f m/s\n',aero.V);
fprintf('Angle of attack: %.2f deg\n',rad2deg(aero.alpha));
fprintf('Sideslip angle: %.2f deg\n',rad2deg(aero.beta));
fprintf('Dynamic pressure: %.2f Pa\n',aero.qbar);
fprintf('Lift coefficient: %.4f\n',aero.CL);
fprintf('Drag coefficient: %.4f\n',aero.CD);
fprintf('Lift: %.2f N\n',aero.L);
fprintf('Drag: %.2f N\n',aero.D);
fprintf('Lift-to-drag ratio: %.2f\n',aero.L/aero.D);
fprintf('\nAerodynamic body forces [N]\n');
disp(F);
fprintf('All aerodynamic model tests passed.\n');