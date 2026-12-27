function fig=mission_setup33(visibility)
% MATLAB mission editor. All inputs go through the same validator as run_phase33.
if nargin<1, visibility='on'; end
root=fileparts(mfilename('fullpath'));
folder=fullfile(root,'scenarios');
navy=[.055 .14 .22]; ink=[.09 .20 .29]; muted=[.29 .38 .45];
paper=[.94 .96 .975]; white=[1 1 1]; teal=[.01 .43 .42]; gold=[.70 .31 .03];
fig=uifigure('Name','AAR   /   Phase 33   /   Mission setup','Visible','off', ...
    'Color',paper,'Position',[40 50 1030 680],'Tag','Mission33');
try
    movegui(fig,'center');
catch
    % Retain explicit placement on clients with managed windows.
end
layout=uigridlayout(fig,[3 1],'RowHeight',{62,488,74},'RowSpacing',12, ...
    'Padding',[14 12 14 12],'BackgroundColor',paper,'Scrollable','on');
top=grid33(layout,1,1,{36},{'1x',92,88,88},navy,12);
caption(top,1,1,'PHASE 33    /    Mission setup',21,white,true);
button(top,1,2,'Load JSON',@loadMission,white,ink,'Load33');
button(top,1,3,'Save JSON',@saveMission,white,ink,'Save33');
button(top,1,4,'Reset',@(~,~)populate(defaults33()),white,ink,'Reset33');
body=grid33(layout,2,1,{'1x'},{488,'1x'},paper,0);
body.ColumnSpacing=12;
left=grid33(body,1,1,{25,31,31,31,24,31,31,22,31,31,31,31},{'1x',134,134},white,16);
left.RowSpacing=7;
caption(left,1,1,'STARTING CONDITIONS',12,muted,true);
caption(left,1,2,'Tanker',15,teal,true);
caption(left,1,3,'Receiver',15,gold,true);
ed=struct();
labels={'Altitude  /  m','Heading  /  deg','True airspeed  /  m/s'};
keys={'tankerAltitude_m','receiverAltitude_m';'tankerHeading_deg','receiverHeading_deg'; ...
    'tankerTAS_ms','receiverTAS_ms'};
for row=1:3
    caption(left,row+1,1,labels{row},13,ink,false);
    for col=1:2
        addNumber(keys{row,col},row+1,col+1);
    end
end
caption(left,5,[1 3],'RECEIVER OFFSET FROM TANKER',12,muted,true);
caption(left,6,1,'Along track  /  m',13,ink,false);
addNumber('aft_m',6,2);
caption(left,6,3,'+ aft    /    − ahead',12,muted,false);
caption(left,7,1,'Lateral  /  m',13,ink,false);
addNumber('right_m',7,2);
caption(left,7,3,'+ right    /    − left',12,muted,false);
caption(left,8,[1 3],'RUN SETTINGS',12,muted,true);
caption(left,9,1,'Seed',13,ink,false);
addNumber('seed',9,2);
button(left,9,3,'New seed',@newSeed,paper,ink,'Seed33');
caption(left,10,1,'Randomize by seed',13,ink,false);
button(left,10,2,'Receiver',@(~,~)shuffle(false),paper,teal,'RandomReceiver33');
button(left,10,3,'Both aircraft',@(~,~)shuffle(true),paper,teal,'RandomBoth33');
caption(left,11,1,'Time limit  /  s',13,ink,false);
addNumber('limit_s',11,2);
caption(left,11,3,'Max 14,400 s',12,muted,false);
caption(left,12,1,'Replay',13,ink,false);
viewer=uidropdown(left,'Items',{'Automatic','MATLAB','Browser','Off'}, ...
    'ItemsData',{'auto','matlab','browser','off'},'Tag','Viewer33');
place(viewer,12,2);
rate=uidropdown(left,'Items',{'1x','4x','10x','30x','60x','120x'}, ...
    'ItemsData',[1 4 10 30 60 120],'Tag','Speed33');
place(rate,12,3);
right=grid33(body,1,2,{24,235,22,25,25,25,48},{'1x','1x'},white,16);
right.RowSpacing=7;
caption(right,1,1,'STARTING GEOMETRY',12,muted,true);
caption(right,1,2,'North up   /   km',12,muted,false);
ax=[];
try
    ax=uiaxes(right,'Tag','Map33');
    place(ax,2,[1 2]);
    if ~isempty(ax.Toolbar), ax.Toolbar.Visible='off'; end
catch
    if ~isempty(ax) && isvalid(ax), delete(ax); end
    ax=[];
    caption(right,2,[1 2],'Map unavailable. Numeric offsets remain active.',13,muted,false);
end
caption(right,3,[1 2],'Diamond = hold station     /     Aircraft symbols show heading',12,muted,false);
rangeText=caption(right,4,[1 2],'',14,ink,true);
startText=caption(right,5,[1 2],'',13,ink,false);
stationText=caption(right,6,[1 2],'',13,ink,false);
checkText=caption(right,7,[1 2],'',13,teal,true);
checkText.WordWrap='on';
foot=grid33(layout,3,1,{46},{'1x',128,148},white,14);
status=caption(foot,1,1,'',13,ink,false);
status.WordWrap='on';
last=[];
playBtn=button(foot,1,2,'Replay last',@playLast,paper,ink,'Replay33');
playBtn.Enable='off';
runBtn=button(foot,1,3,'Run flight',@execute,teal,white,'Run33');
progress=[];
populate(defaults33());
fig.Visible=visibility;

    function addNumber(key,r,c)
        obj=uieditfield(left,'numeric','Tag',key,'ValueChangedFcn',@refresh, ...
            'FontSize',14,'FontColor',ink,'BackgroundColor',paper, ...
            'ValueDisplayFormat','%.10g');
        place(obj,r,c);
        ed.(key)=obj;
    end
    function m=current()
        m=defaults33();
        names=fieldnames(ed);
        for j=1:numel(names)
            m.(names{j})=ed.(names{j}).Value;
        end
        m.viewer=viewer.Value;
        m.speedup=rate.Value;
    end
    function populate(m)
        names=fieldnames(ed);
        for j=1:numel(names)
            ed.(names{j}).Value=m.(names{j});
        end
        viewer.Value=m.viewer;
        rate.Value=m.speedup;
        refresh();
    end
    function refresh(varargin)
        status.Text='Station hold    /    1,500 m aft, 100 m below the tanker for 120 s.';
        try
            [m,p]=validate33(current());
        catch err
            runBtn.Enable='off';
            checkText.Text=err.message; checkText.FontColor=gold;
            rangeText.Text='Check the starting conditions';
            startText.Text=''; stationText.Text='';
            if ~isempty(ax) && isvalid(ax), cla(ax); end
            return
        end
        runBtn.Enable='on';
        rangeText.Text=sprintf('Horizontal  %.0f m     /     3D separation  %.0f m',p.horizontal_m,p.range_m);
        startText.Text=sprintf('Receiver start    N %+.0f m    E %+.0f m',p.startNE);
        stationText.Text=sprintf('Station altitude  %.0f m     /     Speed margin  %.2f m/s', ...
            p.target_m,156-m.tankerTAS_ms);
        if isempty(p.notes)
            checkText.FontColor=teal;
            checkText.Text='Both starting states and the station passed the trim check.';
        else
            checkText.FontColor=gold;
            checkText.Text=strjoin(p.notes,' ');
        end
        if ~isempty(ax) && isvalid(ax)
            try
                drawStart(ax,m,p,teal,gold,muted);
            catch err
                status.Text=['Map unavailable. ' err.message];
            end
        end
    end
    function newSeed(~,~)
        ed.seed.Value=mod(floor(posixtime(datetime('now'))*1000),2^32-1)+1;
        refresh();
        status.Text='New seed selected. Choose Receiver or Both aircraft to draw new starting conditions.';
    end
    function shuffle(both)
        try
            populate(random33(current(),both));
            status.Text=sprintf('Seed %.0f applied. Repeating the same seed reproduces these inputs.',ed.seed.Value);
        catch err
            uialert(fig,err.message,'Cannot randomize');
        end
    end
    function saveMission(~,~)
        try
            m=validate33(current());
            [name,path]=uiputfile('*.json','Save mission',fullfile(folder,'Mission.json'));
            if isequal(name,0), return; end
            [~,~,ext]=fileparts(name);
            if isempty(ext), name=[name '.json']; end
            scenario33(fullfile(path,name),m);
            folder=path;
            status.Text=['Saved ' name];
        catch err
            uialert(fig,err.message,'Save failed');
        end
    end
    function loadMission(~,~)
        try
            [name,path]=uigetfile('*.json','Open mission',fullfile(folder,'*.json'));
            if isequal(name,0), return; end
            populate(scenario33(fullfile(path,name)));
            folder=path;
            status.Text=['Loaded ' name];
        catch err
            uialert(fig,err.message,'Load failed');
        end
    end
    function keep=tick(elapsed,limit,alt)
        keep=isvalid(fig) && ~isempty(progress) && isvalid(progress);
        if ~keep, return; end
        progress.Value=elapsed/limit;
        progress.Message=sprintf('%.0f of %.0f s maximum    /    Receiver altitude %.0f m',elapsed,limit,alt);
        drawnow;
        keep=isvalid(fig) && isvalid(progress) && ~progress.CancelRequested;
    end
    function finish()
        if ~isempty(progress) && isvalid(progress), close(progress); end
        progress=[];
        if isvalid(fig)
            runBtn.Enable='on';
            if ~isempty(last), playBtn.Enable='on'; end
        end
    end
    function execute(~,~)
        cleanupRun=onCleanup(@finish);
        try
            m=validate33(current());
            runBtn.Enable='off'; playBtn.Enable='off';
            progress=uiprogressdlg(fig,'Title','Simulating flight','Message','Preparing aircraft', ...
                'Cancelable','on','CancelText','Stop');
            result=run_phase33(m,@tick);
            if ~isvalid(fig), return; end
            last=result;
            assignin('base','study33',result);
            disp(result.summary)
            s=result.summary;
            status.Text=sprintf('%s   /   %.1f s elapsed   /   %.1f s held   /   %.2f m final error. Saved as study33.', ...
                char(s.Result),result.receiver.t(end),s.LongestHold_s,s.FinalError_m);
        catch err
            if isvalid(fig)
                status.Text=err.message;
                if ~strcmp(err.identifier,'AAR:Cancelled33')
                    uialert(fig,err.message,'Flight stopped');
                end
            end
            return
        end
        clear cleanupRun
        if ~strcmp(m.viewer,'off'), playLast([],[]); end
    end
    function playLast(~,~)
        if isempty(last), return; end
        mode=viewer.Value;
        if strcmp(mode,'off'), mode='auto'; end
        try
            [player,diagnostics]=replay33(last,mode,rate.Value);
            assignin('base','figure33',player);
            assignin('base','diagnosis33',diagnostics);
            if ~isempty(diagnostics.browserFile)
                status.Text=['Replay saved to ' diagnostics.browserFile];
            end
        catch err
            uialert(fig,[err.message ' The completed flight is available as study33.'],'Replay failed');
        end
    end
end

function g=grid33(parent,row,col,heights,widths,bg,pad)
g=uigridlayout(parent,[numel(heights) numel(widths)],'RowHeight',heights, ...
    'ColumnWidth',widths,'BackgroundColor',bg,'Padding',[pad pad pad pad]);
place(g,row,col);
end

function obj=caption(parent,row,col,txt,sz,color,bold)
obj=uilabel(parent,'Text',txt,'FontSize',sz,'FontColor',color);
if bold, obj.FontWeight='bold'; end
place(obj,row,col);
end

function obj=button(parent,row,col,txt,fn,bg,fg,tag)
obj=uibutton(parent,'push','Text',txt,'ButtonPushedFcn',fn,'BackgroundColor',bg, ...
    'FontColor',fg,'FontWeight','bold','Tag',tag);
place(obj,row,col);
end

function place(obj,row,col)
obj.Layout.Row=row;
obj.Layout.Column=col;
end

function drawStart(ax,m,p,teal,gold,muted)
% East is screen x. All headings are clockwise from north.
cla(ax); hold(ax,'on');
xy=[zeros(2,1),p.startNE,p.stationNE]/1000;
xy=xy([2 1],:);
scale=max(max(xy,[],2)-min(xy,[],2));
mid=(max(xy,[],2)+min(xy,[],2))/2;
lim=.7*max(1,scale);
ax.XLim=mid(1)+[-lim lim]*1.4;
ax.YLim=mid(2)+[-lim lim];
ax.DataAspectRatio=[1 1 1];
ax.XColor=muted; ax.YColor=muted; ax.Color=[.97 .98 .99];
grid(ax,'on');
plot(ax,xy(1,[1 3]),xy(2,[1 3]),'--','Color',teal,'LineWidth',1.3);
plot(ax,xy(1,3),xy(2,3),'d','Color',muted,'MarkerSize',9,'LineWidth',1.5);
angles=[m.tankerHeading_deg m.receiverHeading_deg];
colors=[teal;gold];
for k=1:2
    d=angles(k);
    outline=[0 -.6 0 .6;1 -.65 -.38 -.65];
    plane=xy(:,k)+.102*lim*[cosd(d) sind(d);-sind(d) cosd(d)]*outline;
    patch(ax,plane(1,:),plane(2,:),colors(k,:),'EdgeColor',colors(k,:));
end
hold(ax,'off');
end
