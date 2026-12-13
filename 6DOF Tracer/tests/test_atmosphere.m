%% Atmospheric Model Verification
clear;
clc;
close all;
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(project_root,'environment'));
tol = 1e-6;

%% Test 1: Sea-level conditions
atm = atmosphere(0);
assert(abs(atm.T-288.15) < tol);
assert(abs(atm.P-101325) < tol);
assert(abs(atm.rho-1.225) < 1e-3);
fprintf('Test 1 PASSED: Sea-level conditions\n');

%% Test 2: Temperature lapse rate
atm = atmosphere(1000);
assert(abs(atm.T-281.65) < tol);
fprintf('Test 2 PASSED: Temperature lapse rate\n');

%% Test 3: Atmospheric density
assert(abs(atm.rho-1.11165) < 1e-4);
fprintf('Test 3 PASSED: Atmospheric density\n');

%% Test 4: Atmospheric pressure
assert(abs(atm.P-89874.46) < 1);
fprintf('Test 4 PASSED: Atmospheric pressure\n');

%% Test 5: Speed of sound
atm = atmosphere(0);
assert(abs(atm.a-340.29) < 0.02);
fprintf('Test 5 PASSED: Speed of sound\n');

%% Test 6: Upper model boundary
atm = atmosphere(11000);
assert(abs(atm.T-216.65) < tol);
assert(abs(atm.P-22632) < 2);
assert(abs(atm.rho-0.36392) < 1e-4);
fprintf('Test 6 PASSED: Upper model boundary\n');

%% Generate atmospheric profiles
altitude = 0:100:11000;
temperature = zeros(size(altitude));
pressure = zeros(size(altitude));
density = zeros(size(altitude));
sound_speed = zeros(size(altitude));
for i = 1:length(altitude)
    atm = atmosphere(altitude(i));
    temperature(i) = atm.T;
    pressure(i) = atm.P;
    density(i) = atm.rho;
    sound_speed(i) = atm.a;
end

%% Test 7: Atmospheric monotonicity
assert(all(diff(temperature) < 0));
assert(all(diff(pressure) < 0));
assert(all(diff(density) < 0));
assert(all(diff(sound_speed) < 0));
fprintf('Test 7 PASSED: Atmospheric monotonicity\n');

%% Test 8: Physical consistency
assert(all(isfinite(temperature) & temperature > 0));
assert(all(isfinite(pressure) & pressure > 0));
assert(all(isfinite(density) & density > 0));
assert(all(isfinite(sound_speed) & sound_speed > 0));
fprintf('Test 8 PASSED: Physical consistency\n');

%% Test 9: Invalid altitude rejection
invalid_altitudes = {-1,11001,NaN,Inf,[0,1000]};
for i = 1:length(invalid_altitudes)
    rejected = false;
    try
        atmosphere(invalid_altitudes{i});
    catch
        rejected = true;
    end
    assert(rejected,'Invalid altitude was accepted.');
end
fprintf('Test 9 PASSED: Invalid altitude rejection\n');

%% Plot atmospheric properties
figure('Name','Atmospheric Model Verification');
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
plot(sound_speed,altitude,'LineWidth',2);
grid on;
xlabel('Speed of Sound [m/s]');
ylabel('Altitude [m]');
title('Speed of Sound');
fprintf('\nAll atmospheric model tests passed.\n');
