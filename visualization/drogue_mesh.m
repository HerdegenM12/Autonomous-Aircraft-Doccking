function [V,F] = drogue_mesh()
% DROGUE_MESH Illustrative refueling basket geometry.

%% Geometry settings (arbitrary visual units)
radius = 1;
depth = 0.8;
hub_radius = 0.15;
segments = 24;

%% Generate vertices
theta = (0:segments-1)'*2*pi/segments;
outer = [zeros(segments,1),...
    radius*cos(theta),radius*sin(theta)];
inner = [depth*ones(segments,1),...
    hub_radius*cos(theta),hub_radius*sin(theta)];
V = [outer;inner];

%% Generate triangular faces
F = zeros(2*segments,3);
for i = 1:segments
    j = mod(i,segments)+1;
    F(2*i-1,:) = [i,j,i+segments];
    F(2*i,:) = [j,j+segments,i+segments];
end
end
