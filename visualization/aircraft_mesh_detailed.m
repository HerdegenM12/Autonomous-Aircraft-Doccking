function [vertices,faces] = aircraft_mesh_detailed(x,scale)
% Improved 3D aircraft visualization.

%% Fuselage cross-sections
n = 12;
angles = (0:n-1)'*2*pi/n;

stations = [2.8;0.5;-2.8];
widths = [0.35;0.60;0.25];
heights = [0.40;0.65;0.30];

vertices_body = [4,0,0];
faces = [];

%% Generate fuselage vertices
for i = 1:length(stations)
    ring = [stations(i)*ones(n,1), ...
        widths(i)*cos(angles), ...
        heights(i)*sin(angles)];

    vertices_body = [vertices_body;ring];
end

vertices_body = [vertices_body;-4,0,0];
tail_idx = size(vertices_body,1);

%% Generate fuselage faces
for j = 1:n
    next = mod(j,n)+1;

    faces = [faces;1,1+j,1+next];

    for i = 1:length(stations)-1
        a = 1+(i-1)*n+j;
        b = 1+(i-1)*n+next;
        c = a+n;
        d = b+n;

        faces = [faces;a,c,b;b,c,d];
    end

    a = 1+(length(stations)-1)*n+j;
    b = 1+(length(stations)-1)*n+next;

    faces = [faces;a,tail_idx,b];
end

%% Main wing geometry
right_wing = [
     1.2,0.4,0;
    -0.2,5.0,0;
    -1.1,5.0,0;
    -1.4,0.4,0
];

left_wing = right_wing;
left_wing(:,2) = -left_wing(:,2);

%% Horizontal stabilizers
right_tail = [
    -2.5,0.2,0;
    -3.2,1.8,0;
    -3.8,1.8,0;
    -3.9,0.2,0
];

left_tail = right_tail;
left_tail(:,2) = -left_tail(:,2);

%% Vertical stabilizer
vertical_tail = [
    -2.4,0,-0.2;
    -3.3,0,-1.5;
    -3.8,0,-1.5;
    -3.9,0,0
];

%% Assemble aircraft surfaces
panels = {right_wing,left_wing,right_tail, ...
    left_tail,vertical_tail};

for i = 1:length(panels)
    offset = size(vertices_body,1);
    vertices_body = [vertices_body;panels{i}];

    faces = [faces;
        offset+1,offset+2,offset+3;
        offset+1,offset+3,offset+4];
end

%% Apply visualization scale
vertices_body = scale*vertices_body;

%% Extract aircraft attitude
phi = x(7);
theta = x(8);
psi = x(9);

%% Rotate aircraft geometry
R = rotation_matrix(phi,theta,psi);
vertices_ned = (R*vertices_body.').';

%% Translate aircraft geometry
vertices_ned = vertices_ned + x(1:3).';

%% Convert NED to plotting coordinates
vertices = [vertices_ned(:,2), ...
    vertices_ned(:,1),-vertices_ned(:,3)];
end