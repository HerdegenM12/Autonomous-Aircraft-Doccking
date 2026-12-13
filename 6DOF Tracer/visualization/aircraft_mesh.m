function [vertices,faces] = aircraft_mesh(x,scale)
% Generates transformed aircraft geometry.
% x: Aircraft state vector
% scale: Visualization scale factor

%% Define body-frame vertices [m]
vertices_body = [
    4,0,0;
    -4,0,0;
    -0.8,0.5,0;
    -0.8,-0.5,0;
    -0.8,0,-0.55;
    -0.8,0,0.55;
    -1.4,5,0;
    -1.4,-5,0;
    0.7,0,0;
    -2.6,1.8,0;
    -2.6,-1.8,0;
    -2.1,0,0;
    -3.6,0,-1.5;
    -3.6,0,0
    ];

%% Define triangular faces
faces = [
    1,3,5;
    1,5,4;
    1,4,6;
    1,6,3;
    2,5,3;
    2,4,5;
    2,6,4;
    2,3,6;
    9,7,3;
    9,4,8;
    12,10,14;
    12,14,11;
    12,13,14
    ];

%% Apply visualization scaling
vertices_body = scale*vertices_body;

%% Extract aircraft states
position = x(1:3);
phi = x(7);
theta = x(8);
psi = x(9);

%% Rotate aircraft geometry
R = rotation_matrix(phi,theta,psi);
vertices_ned = (R*vertices_body.').';

%% Translate aircraft geometry
vertices_ned = vertices_ned + position.';

%% Convert NED to plotting coordinates
vertices = [vertices_ned(:,2), ...
    vertices_ned(:,1), ...
    -vertices_ned(:,3)];
end
