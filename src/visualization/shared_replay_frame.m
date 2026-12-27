function frame = shared_replay_frame(scene,i,mode,enlarge)
% SHARED_REPLAY_FRAME Build a single display frame from one recorded sample.
% Modes are both, full history, tanker focus, receiver focus, hose detail and pair close-up.

%% Select elapsed history and camera bounds in East, North, altitude order
validateattributes(i,{'numeric'},{'scalar','integer','>=',1,'<=',numel(scene.t)});
validateattributes(mode,{'numeric'},{'scalar','integer','>=',1,'<=',6});
first = max(1,i-300);
if mode == 2
    first = 1;
end
frame.rows = first:i;
A = scene.A.enu_m;
B = scene.B.enu_m;
if mode <= 2
    points = [A(frame.rows,:);B(frame.rows,:)];
    lo = min(points,[],1);
    hi = max(points,[],1);
    span = max(hi-lo);
    if isfield(scene,'speedup33'), span=max(span,100); end
    pad = 0.16*span;
    frame.limits_m = [lo-pad;hi+pad];
    scale = max(1,span/115);
elseif mode == 6
    center = (A(i,:)+B(i,:))/2;
    radius = max(100,0.85*scene.distance_m(i));
    frame.limits_m = [center-radius;center+radius];
    scale = radius/45;
else
    centers = [A(i,:);B(i,:)];
    center = centers(1+(mode == 4),:);
    frame.limits_m = [center-110;center+110];
    scale = 7;
end
if isfield(scene,'equipment25')
    frame.scales = scene.equipment25.scales;
elseif enlarge
    frame.scales = [scale,0.6*scale];
else
    frame.scales = [1,1];
end

%% Rotate the original meshes with the recorded body attitudes
[va,frame.fa] = jet_mesh_visual(scene.A.X(i,:).',frame.scales(1));
[vb,frame.fb] = aircraft_mesh_detailed(scene.B.X(i,:).',frame.scales(2));
frame.va_m = va+scene.A.shift_m;
frame.vb_m = vb+scene.B.shift_m;
if isfield(scene,'equipment25')
    g = scene.equipment25;
    frame.rig = hose_drogue_geometry(scene.A.X(i,:).',frame.va_m,g.scales(1),g.radius_m);
    nose = frame.vb_m(1,:);
    direction = (nose-B(i,:))/norm(nose-B(i,:));
    frame.probe_m = [nose;nose+g.probe_m*direction];
    frame.local_m = (frame.probe_m(end,:)-frame.rig.path_m(end,:))*frame.rig.basis.';
else
    frame.rig = hose_drogue_geometry(scene.A.X(i,:).',frame.va_m,frame.scales(1));
end
if mode == 5
    detail = [frame.rig.vertices_m;frame.rig.path_m];
    margin = frame.scales(1);
    frame.limits_m = [min(detail,[],1)-margin;max(detail,[],1)+margin];
    if isfield(scene,'equipment25')
        center = frame.rig.path_m(end,:);
        frame.limits_m = [center-1.6;center+1.6];
    end
end
frame.index = i;
frame.time_s = scene.t(i);
frame.distance_m = scene.distance_m(i);
frame.status = scene.status(i);
frame.peak_status = scene.peak_status(i);
end
