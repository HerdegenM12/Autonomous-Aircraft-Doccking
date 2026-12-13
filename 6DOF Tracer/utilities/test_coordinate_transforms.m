%% Phase 2: Coordinate Transformation Tests

clear;
clc;

tol = 1e-10;

%% Test 1: Identity rotation

R = rotation_matrix(0, 0, 0);

assert(norm(R - eye(3), 'fro') < tol);

fprintf('Test 1 PASSED: Identity rotation\n');

%% Test 2: 90-degree yaw

V_body = [100; 0; 0];

V_ned = body_to_ned(V_body, 0, 0, pi/2);

expected = [0; 100; 0];

assert(norm(V_ned - expected) < tol);

fprintf('Test 2 PASSED: Yaw rotation\n');

%% Test 3: Orthogonality

phi   = deg2rad(20);
theta = deg2rad(15);
psi   = deg2rad(45);

R = rotation_matrix(phi, theta, psi);

assert(norm(R.' * R - eye(3), 'fro') < tol);

fprintf('Test 3 PASSED: Orthogonality\n');

%% Test 4: Inverse transformation

V_body = [100; 5; 10];

V_ned = body_to_ned(V_body, phi, theta, psi);

V_recovered = ned_to_body(V_ned, phi, theta, psi);

assert(norm(V_body - V_recovered) < tol);

fprintf('Test 4 PASSED: Inverse transformation\n');

%% Test 5: Determinant

assert(abs(det(R) - 1) < tol);

fprintf('Test 5 PASSED: Rotation determinant\n');

%% Test 6: Positive pitch

V_ned = body_to_ned([100; 0; 0], 0, pi/6, 0);

expected = [100*cos(pi/6); 0; -50];

assert(norm(V_ned - expected) < tol);

fprintf('Test 6 PASSED: Pitch rotation\n');

%% Final result

fprintf('\nAll coordinate transformation tests passed.\n');
