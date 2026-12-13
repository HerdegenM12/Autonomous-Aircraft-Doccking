%% Aircraft Flight Requirements Verification
clear;
clc;
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(project_root,'vehicles'));
[A,B] = aircraft_flight_requirements();
tol = 1e-6;

%% Test 1: Initial altitudes
assert(abs(A.initial_altitude - 7620) < tol);
assert(abs(B.initial_altitude - 304.8) < tol);
fprintf('Test 1 PASSED: Initial altitudes\n');

%% Test 2: Maximum altitudes
assert(abs(A.max_altitude - 9144) < tol);
assert(abs(B.max_altitude - 9144) < tol);
fprintf('Test 2 PASSED: Maximum altitudes\n');

%% Test 3: Initial airspeeds
assert(abs(A.initial_airspeed - 154.333333) < tol);
assert(abs(B.initial_airspeed - 44.704) < tol);
fprintf('Test 3 PASSED: Initial airspeeds\n');

%% Test 4: Maximum airspeeds
assert(abs(A.max_airspeed - 180.055556) < tol);
assert(abs(B.max_airspeed - 156.464) < tol);
fprintf('Test 4 PASSED: Maximum airspeeds\n');

%% Test 5: Altitude limits
assert(A.initial_altitude <= A.max_altitude);
assert(B.initial_altitude <= B.max_altitude);
fprintf('Test 5 PASSED: Altitude limits\n');

%% Test 6: Airspeed limits
assert(A.initial_airspeed <= A.max_airspeed);
assert(B.initial_airspeed <= B.max_airspeed);
fprintf('Test 6 PASSED: Airspeed limits\n');

%% Test 7: Propulsion classification
assert(strcmp(A.propulsion,'Jet'));
assert(strcmp(B.propulsion,'Jet'));
fprintf('Test 7 PASSED: Propulsion classification\n');

%% Display results
fprintf('\nAll aircraft flight requirement tests passed.\n');