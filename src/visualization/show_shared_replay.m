function fig = show_shared_replay(scene,autoplay,visibility,initial_mode)
% SHOW_SHARED_REPLAY Interactive 3D display of the synchronized Phase 10 logs.
if nargin < 2
    autoplay = true;
end
if nargin < 3
    visibility = 'on';
end

if nargin < 4
    initial_mode = 1;
end

%% Shared axes and original aircraft patches
bg = [0.036,0.081,0.135];
panel = [0.062,0.126,0.196];
ink = [0.90,0.95,1];
muted = [0.63,0.75,0.85];
cyan = [0.25,0.82,1];
amber = [1,0.64,0.23];
status_colors = [0.31,0.87,0.65;1,0.74,0.19;1,0.37,0.34];
names = {'NORMAL','CAUTION','WARNING'};
probeMode = isfield(scene,'equipment25');
rates = [1,2,4,8,10,20,40];
defaultRate = 5;
if scene.t(end) > 600
    rates = [rates,60,120];
    defaultRate = 8;
end
if probeMode
    rates = [0.25,0.5,rates];
    defaultRate = 1;
end
if isfield(scene,'speedup33')
    rates=unique([rates 30 60 120]);
    defaultRate=find(rates==scene.speedup33,1);
end
rateNames = arrayfun(@(r) sprintf('%gx',r),rates,'UniformOutput',false);
n = numel(scene.t);
index = 1;
anchor = 0;
clock_id = tic;
fig = figure('Name','AAR   /   Shared 6-DOF replay','NumberTitle','off', ...
    'Color',bg,'Units','normalized','Position',[0.10,0.15,0.80,0.70], ...
    'MenuBar','none','ToolBar','figure','Visible','off','Tag','SharedReplay');
ax = axes('Parent',fig,'Units','normalized','Position',[0.071,0.225,0.64,0.65], ...
    'Color',panel,'XColor',muted,'YColor',muted,'ZColor',muted, ...
    'GridColor',muted,'GridAlpha',0.22,'DataAspectRatio',[1,1,1], ...
    'Projection','orthographic','Tag','SharedAxes');
hold(ax,'on');
grid(ax,'on');
box(ax,'on');
xlabel(ax,'East [km]');
ylabel(ax,'North [km]');
zlabel(ax,'Altitude [km]');
view(ax,67,25);
start_frame = shared_replay_frame(scene,1,initial_mode,true);
trailA = plot3(ax,NaN,NaN,NaN,'Color',cyan,'LineWidth',1.8,'Tag','TrailA');
trailB = plot3(ax,NaN,NaN,NaN,'Color',amber,'LineWidth',1.8,'Tag','TrailB');
patchA = aircraft(start_frame.va_m,start_frame.fa,cyan,'TankerMesh');
patchB = aircraft(start_frame.vb_m,start_frame.fb,amber,'ReceiverMesh');
[hose,basket,rim] = create_hose_graphics(ax,start_frame.rig);
if probeMode
    probe = plot3(ax,NaN,NaN,NaN,'Color',amber,'LineWidth',2.5);
    tip = plot3(ax,NaN,NaN,NaN,'o','MarkerFaceColor',amber,'MarkerEdgeColor','w','MarkerSize',5);
    set(basket,'FaceAlpha',0.38);
end
pointA = plot3(ax,NaN,NaN,NaN,'o','Color',cyan,'MarkerSize',7);
pointB = plot3(ax,NaN,NaN,NaN,'o','Color',amber,'MarkerSize',7);
camlight(ax,'headlight');

%% Instrument readouts use unscaled source data
caption([.024,.922,.43,.055],'AAR    /    FLIGHT REPLAY',ink,13);
time_label = caption([.486,.92,.242,.055],'',ink,13);
caption([.748,.915,.244,.057],'A    TANKER',cyan,13);
readA = caption([.748,.72,.244,.19],'',ink,11);
caption([.748,.656,.244,.057],'B    RECEIVER',amber,13);
readB = caption([.748,.462,.244,.19],'',ink,11);
caption([.748,.404,.244,.05],'CG SEPARATION',muted,10);
distance_label = caption([.748,.335,.245,.067],'',ink,16);
status_label = caption([.748,.254,.245,.079],'',ink,10);
scale_label = caption([.748,.158,.245,.086],'',muted,9);

%% Playback controls and elapsed-time cursor
slider = widget('slider',[.03,.117,.94,.032],'','Timeline',@seek);
set(slider,'Max',n,'Value',1,'Min',1,'SliderStep',min(1,[1,50]/(n-1)));
play = widget('pushbutton',[.03,.03,.11,.058],'Play','PlayPause',@toggle);
widget('pushbutton',[.15,.03,.11,.058],'Restart','Restart',@restart);
rate_menu = widget('popupmenu',[.27,.03,.10,.058],rateNames, ...
    'Rate',@rebase);
set(rate_menu,'Value',defaultRate);
camera = widget('popupmenu',[.38,.03,.20,.058], ...
    {'Both / 60 s trails','Full history','Tanker close','Receiver close','Hose detail','Pair close-up'}, ...
    'Camera',@reset_view);
set(camera,'Value',initial_mode);
widget('pushbutton',[.59,.03,.13,.058],'Reset view','ResetView',@reset_view);
magnify = widget('checkbox',[.735,.03,.135,.058],'Enlarge','Magnify',@refresh);
equipment = widget('checkbox',[.873,.03,.125,.058],'Hose','HoseToggle',@toggle_hose);
set(equipment,'BackgroundColor',bg,'ForegroundColor',ink,'Value',1);
set(magnify,'BackgroundColor',bg,'ForegroundColor',ink,'Value',1);
if probeMode
    set(magnify,'Value',0,'Enable','off','String','Fixed size');
end
player = timer('Name','AAR dual flight replay','ExecutionMode','fixedSpacing', ...
    'Period',0.04,'TimerFcn',@tick,'ErrorFcn',@failed);
set(fig,'DeleteFcn',@dispose);
setappdata(fig,'ReplayTimer',player);
set(fig,'SizeChangedFcn',@fit_text);
fit_text([],[]);
reset_view([],[]);
set(fig,'Visible',visibility);
if autoplay
    toggle([],[]);
end

    function fit_text(~,~)
        sz = getpixelposition(slider);
        factor = min([1,sz(3)/(0.94*1060),sz(4)/(0.032*665)]);
        controls = findall(fig,'Type','uicontrol');
        for j = 1:numel(controls)
            item = controls(j);
            if ~isappdata(item,'BaseSize')
                setappdata(item,'BaseSize',get(item,'FontSize'));
            end
            set(item,'FontSize',max(7,getappdata(item,'BaseSize')*factor));
        end
    end

    function obj = aircraft(v,f,color,tag)
        obj = patch(ax,'Vertices',v/1000,'Faces',f,'FaceColor',color,'EdgeColor','none', ...
            'FaceLighting','gouraud','BackFaceLighting','reverselit', ...
            'AmbientStrength',0.52,'DiffuseStrength',0.64,'Tag',tag);
    end

    function obj = caption(pos,str,color,sz)
        obj = uicontrol(fig,'Style','text','Units','normalized','Position',pos, ...
            'String',str,'FontSize',sz,'FontWeight','bold','HorizontalAlignment','left', ...
            'BackgroundColor',bg,'ForegroundColor',color);
    end

    function obj = widget(style,pos,str,tag,callback)
        obj = uicontrol(fig,'Style',style,'Units','normalized','Position',pos, ...
            'String',str,'Tag',tag,'Callback',callback,'FontSize',10);
    end

    function str = readout(pose,k)
        str = sprintf('Altitude    %.1f m\nTAS          %.2f m/s\nBank        %+.2f deg\nPitch        %+.2f deg\nHeading   %.2f deg', ...
            pose.enu_m(k,3),pose.tas_ms(k),rad2deg(pose.X(k,7)), ...
            rad2deg(pose.X(k,8)),mod(rad2deg(pose.X(k,9)),360));
    end

    function update_path(line,marker,p,rows,k)
        q = p(rows,:)/1000;
        set(line,'XData',q(:,1),'YData',q(:,2),'ZData',q(:,3));
        set(marker,'XData',p(k,1)/1000,'YData',p(k,2)/1000,'ZData',p(k,3)/1000);
    end

%% Draw only elapsed samples and use the same clock for all instruments
    function render(k)
        index = k;
        mode = get(camera,'Value');
        enlarged = logical(get(magnify,'Value'));
        frame = shared_replay_frame(scene,k,mode,enlarged);
        bounds = frame.limits_m/1000;
        set(ax,'XLim',bounds(:,1).','YLim',bounds(:,2).','ZLim',bounds(:,3).');
        set(patchA,'Vertices',frame.va_m/1000);
        set(patchB,'Vertices',frame.vb_m/1000);
        if get(equipment,'Value') && mode ~= 4
            rig = frame.rig;
            tube = rig.tube_m/1000;
            set(hose,'XData',tube(:,:,1),'YData',tube(:,:,2),'ZData',tube(:,:,3),'Visible','on');
            set(basket,'Vertices',rig.vertices_m/1000,'Visible','on');
            ring = rig.rim_m/1000;
            set(rim,'XData',ring(:,1),'YData',ring(:,2),'ZData',ring(:,3),'Visible','on');
        else
            set(hose,'Visible','off');
            set(basket,'Visible','off');
            set(rim,'Visible','off');
        end
        update_path(trailA,pointA,scene.A.enu_m,frame.rows,k);
        update_path(trailB,pointB,scene.B.enu_m,frame.rows,k);
        if mode == 5
            set([trailA,trailB],'Visible','off');
        else
            set([trailA,trailB],'Visible','on');
        end
        if enlarged || mode == 5
            set([pointA,pointB],'Visible','off');
        else
            set([pointA,pointB],'Visible','on');
        end
        set(time_label,'String',sprintf('%6.1f / %.0f s',frame.time_s,scene.t(end)));
        set(readA,'String',readout(scene.A,k));
        set(readB,'String',readout(scene.B,k));
        if probeMode
            pts = frame.probe_m/1000;
            set(probe,'XData',pts(:,1),'YData',pts(:,2),'ZData',pts(:,3));
            set(tip,'XData',pts(2,1),'YData',pts(2,2),'ZData',pts(2,3));
            set(distance_label,'String',sprintf('%.2f m',frame.distance_m));
            set(time_label,'String',sprintf('%.3f s',frame.time_s));
        elseif isfield(scene,'hold_s')
            set(distance_label,'String',sprintf('%.2f m',frame.distance_m));
            set(fig,'Name',sprintf('Phase 24  /  Flight 18  /  Continuous hold %.1f s  /  Goal 120 s', ...
                scene.hold_s(k)));
        else
            set(distance_label,'String',sprintf('%.3f km',frame.distance_m/1000));
        end
        set(status_label,'String',sprintf('Now   %s\nPeak so far   %s', ...
            names{frame.status+1},names{frame.peak_status+1}), ...
            'ForegroundColor',status_colors(frame.peak_status+1,:));
        set(scale_label,'String',sprintf('Mesh scale only\nA  %.1fx     B  %.1fx', ...
            frame.scales(1),frame.scales(2)));
        if probeMode
            label = 'No contact';
            if frame.time_s >= scene.contact25.entry_s
                label = 'Mouth entered';
            end
            if k == n && scene.contact25.kind == "cone"
                label = 'Cone contact';
            elseif k == n && scene.contact25.kind == "throat"
                label = 'Throat plane';
            end
            set(scale_label,'String',sprintf('%s\nTip to hub %.3f m',label,norm(frame.local_m)));
        end
        set(slider,'Value',k);
        setappdata(fig,'FrameIndex',k);
    end

%% Timer callbacks use elapsed wall time to avoid accumulating render delays
    function rebase(~,~)
        anchor = scene.t(index);
        clock_id = tic;
    end

    function toggle(~,~)
        if strcmp(player.Running,'on')
            stop(player);
            set(play,'String','Play');
        else
            if index == n && probeMode
                render(find(scene.t <= scene.t(end)-3,1,'last'));
            elseif index == n
                render(1);
            end
            rebase([],[]);
            set(play,'String','Pause');
            start(player);
        end
    end

    function tick(~,~)
        if ~isgraphics(fig) || ~strcmp(player.Running,'on')
            return;
        end
        elapsed = anchor + toc(clock_id)*rates(get(rate_menu,'Value'));
        k = min(n,1+floor(elapsed/(scene.t(2)-scene.t(1))));
        if elapsed >= scene.t(end)
            k = n;
        end
        if k ~= index
            render(k);
        end
        if k == n
            stop(player);
            if probeMode
                set(play,'String','Last 3 s');
            else
                set(play,'String','Replay');
            end
        end
    end

    function seek(~,~)
        if strcmp(player.Running,'on')
            stop(player);
        end
        render(round(get(slider,'Value')));
        if probeMode && index == n
            set(play,'String','Last 3 s');
        else
            set(play,'String','Play');
        end
    end

    function restart(~,~)
        render(1);
        rebase([],[]);
        if strcmp(player.Running,'off')
            set(play,'String','Play');
        end
    end

    function reset_view(~,~)
        set(ax,'CameraViewAngleMode','auto','CameraPositionMode','auto', ...
            'CameraTargetMode','auto','CameraUpVectorMode','auto');
        if get(camera,'Value') == 5
            set(equipment,'Value',1);
            if probeMode
                view(ax,80,10);
            else
                view(ax,42,18);
            end
        elseif get(camera,'Value') == 6
            if probeMode
                view(ax,75,18);
            else
                view(ax,28,66);
            end
        else
            view(ax,67,25);
        end
        render(index);
    end

    function toggle_hose(~,~)
        if ~get(equipment,'Value') && get(camera,'Value') == 5
            set(camera,'Value',3);
            reset_view([],[]);
        else
            render(index);
        end
    end

    function refresh(~,~)
        render(index);
    end

    function failed(~,~)
        if isgraphics(fig)
            set(play,'String','Play');
            warning('AAR:ReplayTimer','Playback stopped after a timer error.');
        end
    end

    function dispose(~,~)
        if isvalid(player)
            stop(player);
            delete(player);
        end
    end
end

function [hose,basket,rim] = create_hose_graphics(ax,rig)
%% Create the flexible tube, alternating canopy panels and mouth ring once
xyz = rig.tube_m/1000;
colors = repmat(reshape([0.65,0.73,0.79],1,1,3),size(xyz,1),size(xyz,2),1);
bands = [1,2,13,25,37,46,47,48];
colors(bands,:,:) = repmat(reshape([1,0.62,0.12],1,1,3),numel(bands),size(xyz,2),1);
hose = surface(ax,xyz(:,:,1),xyz(:,:,2),xyz(:,:,3),colors, ...
    'FaceColor','flat','EdgeColor','none','FaceLighting','gouraud', ...
    'AmbientStrength',0.6,'Tag','HoseTube');
palette = [0.9,0.95,1;0.16,0.52,0.65];
panels = 1+mod(floor((0:size(rig.faces,1)-1).'/4),2);
basket = patch(ax,'Vertices',rig.vertices_m/1000,'Faces',rig.faces, ...
    'FaceVertexCData',palette(panels,:),'FaceColor','flat','FaceAlpha',0.86, ...
    'EdgeColor',[0.13,0.25,0.32],'LineWidth',0.5,'Tag','DrogueBasket');
r = rig.rim_m/1000;
rim = plot3(ax,r(:,1),r(:,2),r(:,3),'Color',[1,0.72,0.24],'LineWidth',1.4,'Tag','DrogueRim');
end
