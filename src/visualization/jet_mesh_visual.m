function [vertices,faces] = jet_mesh_visual(x,scale)
% Generic swept-wing jet visualization.

%% Generate base geometry
x_body = zeros(12,1);
[V,F] = aircraft_mesh_detailed(x_body,1);

%% Convert plotting coordinates to body coordinates
V_body = [V(:,2),V(:,1),-V(:,3)];

%% Modify visual proportions
V_body(:,1) = 1.8*V_body(:,1);
V_body(:,2) = 1.1*V_body(:,2);
V_body(:,3) = 1.2*V_body(:,3);

%% Apply wing sweep
V_body(:,1) = V_body(:,1)-0.35*abs(V_body(:,2));

%% Apply visualization scaling
V_body = scale*V_body;

%% Apply aircraft orientation
R = rotation_matrix(x(7),x(8),x(9));
V_ned = (R*V_body.').';

%% Apply aircraft position
V_ned = V_ned+x(1:3).';

%% Convert to plotting coordinates
vertices = [V_ned(:,2),V_ned(:,1),-V_ned(:,3)];
faces = F;
end