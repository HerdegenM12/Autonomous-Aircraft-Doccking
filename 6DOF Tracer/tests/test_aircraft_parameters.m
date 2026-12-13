
%% Aircraft Parameter Verification
clear;
clc;
close all;
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(project_root,'vehicles'));
addpath(fullfile(project_root,'dynamics'));
addpath(fullfile(project_root,'utilities'));
params = aircraft_parameters();
tol = 1e-9;

%% Test 1: Positive mass
assert(isfinite(params.mass) && params.mass > 0);
fprintf('Test 1 PASSED: Positive mass\n');

%% Test 2: Valid aircraft geometry
assert(all(isfinite([params.S,params.b,params.c])));
assert(params.S > 0 && params.b > 0 && params.c > 0);
fprintf('Test 2 PASSED: Aircraft geometry\n');

%% Test 3: Symmetric inertia tensor
I = params.inertia;
assert(isequal(size(I),[3,3]));
assert(norm(I-I.','fro') < tol);
fprintf('Test 3 PASSED: Inertia symmetry\n');

%% Test 4: Positive definite inertia tensor
J = sort(eig(I));
assert(all(J > 0));
fprintf('Test 4 PASSED: Positive definite inertia\n');

%% Test 5: Physical inertia consistency
assert(J(3) <= J(1)+J(2)+tol);
fprintf('Test 5 PASSED: Physical inertia consistency\n');

%% Test 6: Aircraft weight
assert(abs(params.weight-params.mass*params.gravity) < tol);
fprintf('Test 6 PASSED: Aircraft weight\n');

%% Test 7: Aspect ratio
assert(abs(params.AR-params.b^2/params.S) < tol);
fprintf('Test 7 PASSED: Aspect ratio\n');

%% Test 8: Wing loading
assert(abs(params.wing_loading-params.weight/params.S) < tol);
fprintf('Test 8 PASSED: Wing loading\n');

%% Test 9: Compatibility with 6DOF dynamics
x = zeros(12,1);
x(3) = -1000;
x(4) = 100;
F = [0;0;-params.weight];
M = zeros(3,1);
dx = aircraft6DOF(0,x,F,M,params);
expected = zeros(12,1);
expected(1) = 100;
assert(norm(dx-expected) < tol);
fprintf('Test 9 PASSED: 6DOF compatibility\n');

%% Display results
display_aircraft_parameters(params);
fprintf('\nAll aircraft parameter tests passed.\n');
