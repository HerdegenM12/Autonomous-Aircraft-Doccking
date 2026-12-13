%% Propulsion and Atmosphere Verification
clear;
clc;
close all;

%% Initialize parameters
params = aircraft_parameters();
tol = 1e-8;

%% Test 1: Sea-level atmosphere
atm = atmosphere(0);
assert(abs(atm.T - 288.15) < tol);
assert(abs(atm.P - 101325) < tol);
assert(abs(atm.rho - 1.225) < 1e-3);
fprintf('Test 1 PASSED: Sea-level atmosphere\n');

%% Test 2: Temperature lapse rate
atm = atmosphere(1000);
assert(abs(atm.T - 281.65) < tol);
fprintf('Test 2 PASSED: Temperature lapse rate\n');

%% Test 3: Density at altitude
assert(abs(atm.rho - 1.11165) < 1e-4);
fprintf('Test 3 PASSED: Atmospheric density\n');

%% Test 4: Pressure reduction
atm0 = atmosphere(0);
atm5 = atmosphere(5000);
assert(atm5.P < atm0.P);
assert(atm5.rho < atm0.rho);
fprintf('Test 4 PASSED: Pressure and density reduction\n');

%% Test 5: Speed of sound
assert(abs(atm0.a - 340.29) < 0.02);
fprintf('Test 5 PASSED: Speed of sound\n');

%% Test 6: Zero throttle
[F,M,T] = propulsion(0,params);
assert(norm(F) < tol);
assert(norm(M) < tol);
assert(abs(T) < tol);
fprintf('Test 6 PASSED: Zero throttle\n');

%% Test 7: Half throttle
[F,~,T] = propulsion(0.5,params);
assert(abs(T - 0.5*params.Tmax) < tol);
assert(norm(F - [T;0;0]) < tol);
fprintf('Test 7 PASSED: Half throttle\n');

%% Test 8: Full throttle
[F,~,T] = propulsion(1,params);
assert(abs(T - params.Tmax) < tol);
assert(norm(F - [params.Tmax;0;0]) < tol);
fprintf('Test 8 PASSED: Full throttle\n');

%% Test 9: Throttle saturation
[~,~,Tlow] = propulsion(-0.5,params);
[~,~,Thigh] = propulsion(1.5,params);
assert(abs(Tlow) < tol);
assert(abs(Thigh - params.Tmax) < tol);
fprintf('Test 9 PASSED: Throttle saturation\n');

%% Test 10: Atmosphere and aerodynamic compatibility
[~,aero0] = aerodynamics([50;0;0],atm0.rho,params);
[~,aero5] = aerodynamics([50;0;0],atm5.rho,params);
assert(aero5.L < aero0.L);
assert(aero5.D < aero0.D);
fprintf('Test 10 PASSED: Aerodynamic compatibility\n');

%% Display atmospheric reference data
atm = atmosphere(1000);
fprintf('\nATMOSPHERIC REFERENCE RESULTS\n');
fprintf('Altitude: %.2f m\n',atm.h);
fprintf('Temperature: %.2f K\n',atm.T);
fprintf('Pressure: %.2f Pa\n',atm.P);
fprintf('Density: %.5f kg/m^3\n',atm.rho);
fprintf('Speed of sound: %.2f m/s\n',atm.a);

%% Display propulsion reference data
[F,M,T] = propulsion(0.5,params);
fprintf('\nPROPULSION REFERENCE RESULTS\n');
fprintf('Throttle: 50%%\n');
fprintf('Thrust: %.2f N\n',T);
fprintf('Propulsion force [N]\n');
disp(F);
fprintf('Propulsion moment [N*m]\n');
disp(M);

fprintf('All propulsion and atmosphere tests passed.\n');

%% Generate atmospheric data
altitude = 0:100:11000;
temperature = zeros(size(altitude));
pressure = zeros(size(altitude));
density = zeros(size(altitude));

for i = 1:length(altitude)
    atm = atmosphere(altitude(i));
    temperature(i) = atm.T;
    pressure(i) = atm.P;
    density(i) = atm.rho;
end

%% Generate propulsion data
throttle = 0:0.01:1;
thrust = zeros(size(throttle));

for i = 1:length(throttle)
    [~,~,thrust(i)] = propulsion(throttle(i),params);
end

%% Plot atmospheric and propulsion properties
figure('Name','Propulsion and Atmosphere Verification');

subplot(2,2,1);
plot(temperature,altitude,'LineWidth',2);
grid on;
xlabel('Temperature [K]');
ylabel('Altitude [m]');
title('Atmospheric Temperature');

subplot(2,2,2);
plot(pressure/1000,altitude,'LineWidth',2);
grid on;
xlabel('Pressure [kPa]');
ylabel('Altitude [m]');
title('Atmospheric Pressure');

subplot(2,2,3);
plot(density,altitude,'LineWidth',2);
grid on;
xlabel('Density [kg/m^3]');
ylabel('Altitude [m]');
title('Atmospheric Density');

subplot(2,2,4);
plot(throttle*100,thrust,'LineWidth',2);
grid on;
xlabel('Throttle [%]');
ylabel('Thrust [N]');
title('Propulsion Model');
