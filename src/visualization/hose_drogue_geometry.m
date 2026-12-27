function rig = hose_drogue_geometry(x,jet_vertices,scale,radius_m)
% HOSE_DROGUE_GEOMETRY Illustrative display geometry in East, North, up [m].
% The hose is a prescribed curve in mesh units with no forces or contact.

%% Locate the tail on the original jet and cache the unscaled basket
persistent tail_id basket faces
if isempty(tail_id)
    [base,~] = jet_mesh_visual(zeros(12,1),1);
    [basket,faces] = drogue_mesh();
    centerline = find(abs(base(:,1)) < 1e-10 & abs(base(:,3)) < 1e-10);
    [~,idx] = min(base(centerline,2));
    tail_id = centerline(idx);
end
validateattributes(scale,{'double'},{'scalar','positive','real','finite'});
anchor = jet_vertices(tail_id,:);
R = rotation_matrix(x(7),x(8),x(9));
v = R*reshape(x(4:6),3,1);
ground_speed = hypot(v(1),v(2));
if ~isfinite(ground_speed) || ground_speed < 1e-6
    error('AAR:HoseDirection','The display requires horizontal flight.');
end
forward = [v(2),v(1),0]/ground_speed;
right = [forward(2),-forward(1),0];
down = [0,0,-1];

%% Use equal length chords with a decreasing downward slope behind the jet
count = 48;
length_m = 6*scale;
if nargin < 4
    radius_m = 0.48*scale;
end
validateattributes(radius_m,{'double'},{'real','finite','scalar','positive'});
s = ((1:count).'-0.5)/count;
angle = atan2(-v(3),ground_speed)+deg2rad(3+21*(1-s).^2);
tangent = -cos(angle)*forward+sin(angle)*down;
path = anchor+[zeros(1,3);cumsum(tangent*(length_m/count),1)];
axis_x = -tangent(end,:);
axis_z = cross(axis_x,right);
hub = path(end,:);

%% Center the basket's small ring at the hose end and point its mouth aft
throat_x = max(basket(:,1));
local = radius_m*(basket-[throat_x,0,0]);
rig.basis = [axis_x;right;axis_z];
rig.vertices_m = hub+local*rig.basis;
rig.faces = faces;
nr = size(basket,1)/2;
rig.rim_m = rig.vertices_m([1:nr,1],:);

%% Sweep the hose cross section using the same ring as the basket throat
normal = cross(-[tangent(1,:);tangent],repmat(right,count+1,1),2);
ring = local([nr+1:2*nr,nr+1],2:3);
tube = zeros(count+1,nr+1,3);
for k = 1:3
    tube(:,:,k) = path(:,k)+right(k)*ring(:,1).'+normal(:,k)*ring(:,2).';
end
rig.tube_m = tube;
rig.path_m = path;
rig.tail_id = tail_id;
end
