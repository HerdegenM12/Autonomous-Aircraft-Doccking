function animate_dual_flight(t,XA,XB,scale,playback_speed)
% Replays recorded dual aircraft flight.
% t: Recorded simulation time [s]
% XA: Aircraft A state history
% XB: Aircraft B state history
% scale: Aircraft visualization scale
% playback_speed: Animation speed multiplier

%% Validate inputs
t = t(:);
n = length(t);

if n < 2 || size(XA,1) ~= n || size(XB,1) ~= n
    error('Invalid flight history dimensions.');
end

if size(XA,2) ~= 12 || size(XB,2) ~= 12
    error('Aircraft histories must contain 12 states.');
end

if any(~isfinite(t)) || any(diff(t) <= 0) || ...
        any(~isfinite(XA(:))) || any(~isfinite(XB(:)))
    error('Invalid recorded flight data.');
end

if ~isscalar(scale) || ~isfinite(scale) || scale <= 0 || ...
        ~isscalar(playback_speed) || ...
        ~isfinite(playback_speed) || playback_speed <= 0
    error('Scale and playback speed must be positive.');
end

%% Extract recorded positions
PA = [XA(:,2),XA(:,1),-XA(:,3)];
PB = [XB(:,2),XB(:,1),-XB(:,3)];

%% Initialize aircraft geometry
scaleA = scale;
scaleB = 0.5*scale;

[verticesA,facesA] = aircraft_mesh_detailed(XA(1,:).',scaleA);
[verticesB,facesB] = aircraft_mesh_detailed(XB(1,:).',scaleB);

%% Initialize figure
fig = figure('Name','Dual Aircraft 6DOF Animation', ...
    'NumberTitle','off','Color',[0.1,0.1,0.1]);

ax = axes('Parent',fig);
hold(ax,'on');
grid(ax,'on');
box(ax,'on');

set(ax,'Color',[0.12,0.12,0.12], ...
    'XColor','w','YColor','w','ZColor','w');

%% Plot recorded flight paths
plot3(ax,PA(:,1),PA(:,2),PA(:,3),'--', ...
    'Color',[0.2,0.6,1],'HandleVisibility','off');

plot3(ax,PB(:,1),PB(:,2),PB(:,3),'--', ...
    'Color',[1,0.4,0.2],'HandleVisibility','off');

%% Create aircraft patches
aircraftA = patch(ax,'Vertices',verticesA,'Faces',facesA, ...
    'FaceColor',[0.2,0.6,1], ...
    'EdgeColor','none','FaceLighting','gouraud', ...
    'BackFaceLighting','reverselit', ...
    'DisplayName','Aircraft A');

aircraftB = patch(ax,'Vertices',verticesB,'Faces',facesB, ...
    'FaceColor',[1,0.4,0.2], ...
    'EdgeColor','none','FaceLighting','gouraud', ...
    'BackFaceLighting','reverselit', ...
    'DisplayName','Aircraft B');

%% Initialize trajectory trails
trailA = plot3(ax,PA(1,1),PA(1,2),PA(1,3), ...
    'Color',[0.2,0.6,1],'LineWidth',2, ...
    'HandleVisibility','off');

trailB = plot3(ax,PB(1,1),PB(1,2),PB(1,3), ...
    'Color',[1,0.4,0.2],'LineWidth',2, ...
    'HandleVisibility','off');

%% Initialize aircraft labels
labelA = text(ax,PA(1,1),PA(1,2),PA(1,3)+25, ...
    'Aircraft A','Color',[0.2,0.6,1]);

labelB = text(ax,PB(1,1),PB(1,2),PB(1,3)+25, ...
    'Aircraft B','Color',[1,0.4,0.2]);

%% Configure plotting environment
all_positions = [PA;PB];
padding = max(100,6*scale);

xlabel(ax,'East [m]');
ylabel(ax,'North [m]');
zlabel(ax,'Altitude [m]');

axis(ax,'equal');

xlim(ax,[min(all_positions(:,1))-padding, ...
         max(all_positions(:,1))+padding]);

ylim(ax,[min(all_positions(:,2))-padding, ...
         max(all_positions(:,2))+padding]);

zlim(ax,[min(all_positions(:,3))-padding, ...
         max(all_positions(:,3))+padding]);

axis(ax,'vis3d');
view(ax,45,25);
legend(ax,[aircraftA,aircraftB],'Location','northeast');
rotate3d(fig,'on');

%% Configure lighting
camlight(ax,'headlight');
material(ax,'dull');

%% Replay recorded flight
for i = 1:n
    if ~isgraphics(fig)
        return;
    end

    frame_timer = tic;
    [verticesA,~] = aircraft_mesh_detailed(XA(i,:).',scaleA);
    [verticesB,~] = aircraft_mesh_detailed(XB(i,:).',scaleB);

    set(aircraftA,'Vertices',verticesA);
    set(aircraftB,'Vertices',verticesB);

    set(trailA,'XData',PA(1:i,1), ...
        'YData',PA(1:i,2),'ZData',PA(1:i,3));

    set(trailB,'XData',PB(1:i,1), ...
        'YData',PB(1:i,2),'ZData',PB(1:i,3));

    set(labelA,'Position',PA(i,:)+[0,0,25]);
    set(labelB,'Position',PB(i,:)+[0,0,25]);

    title(ax,sprintf(['Dual Aircraft 6DOF Animation\n' ...
        'Time: %.2f s | Geometry scale: %.1fx'], ...
        t(i),scale),'Color','w');

    drawnow;

    if i < n
        frame_duration = (t(i+1)-t(i))/playback_speed;
        pause(max(0,frame_duration-toc(frame_timer)));
    end
end

fprintf('Aircraft animation completed successfully.\n');
end
