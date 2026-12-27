function [fig,png] = plot_phase27(E)
% PLOT_PHASE27  Render existing Phase 27 data in a new, independent window.
%   [fig27,png27] = plot_phase27(env27);
% Accepts env27 from either the logged or steady-only run. No simulation.
% The old E.figure handle is deliberately ignored. No root settings changed.
if ~isstruct(E) || ~all(isfield(E,{'grid','bounds','limits','flight'}))
    error('Phase27:Input','Supply the saved output of phase27_envelope.');
end
G=E.grid; L=E.limits; B=E.bounds; F=E.flight;
[H,~,ih]=unique(G.Altitude_m);
[V,~,iv]=unique(G.TAS_ms);
[bank,~,ib]=unique(G.Bank_deg);
dims=[numel(H),numel(V),numel(bank)];
idx=sub2ind(dims,ih,iv,ib);
assert(numel(bank)==2 && bank(1)==0 && numel(unique(idx))==prod(dims) ...
    && numel(idx)==prod(dims),'Expected a complete two-bank Phase 27 grid.');
M=nan(dims); T=M; R=M; P=M;
M(idx)=G.Margin_N/1000; T(idx)=G.Available_N/1000;
R(idx)=G.Required_N/1000; P(idx)=G.SpecificExcessPower_ms;
[~,j]=min(abs(H-L.station_m)); [~,i]=min(abs(V-L.match_ms));
assert(abs(H(j)-L.station_m)<1e-5 && abs(V(i)-L.match_ms)<1e-5, ...
    'The station and reference speed are missing from the grid.');
png='';
fig=figure('Name','Phase 27 - Receiver performance','NumberTitle','off', ...
    'WindowStyle','normal','Visible','off','HandleVisibility','on', ...
    'Units','normalized','Position',[.04 .08 .92 .82], ...
    'Color','white','PaperPositionMode','auto','InvertHardcopy','off');
pos=[.072 .596 .375 .322; .56 .596 .407 .322; ...
     .072 .108 .375 .322; .56 .108 .407 .322];
ink=[.09 .16 .25]; blue=[.02 .32 .70]; orange=[.80 .27 .04]; green=[.01 .46 .36];
ax=gobjects(4,1);
for k=1:4
    ax(k)=axes('Parent',fig,'Units','normalized','Position',pos(k,:), ...
        'Color','white','XColor',ink,'YColor',ink,'FontSize',10, ...
        'Box','on','Visible','on','NextPlot','add','Layer','top');
    grid(ax(k),'on');
end

a=ax(1);
contourf(a,V,H/1000,M(:,:,1),24,'LineStyle','none');
colormap(a,parula(128));
cb=colorbar(a,'eastoutside'); cb.Color=ink;
cb.Label.String='Thrust margin (kN)'; cb.Label.Color=ink;
h1=plot(a,B.MinLevel_ms,B.Altitude_m/1000,'Color',ink,'LineWidth',2);
h2=plot(a,B.MinBank_ms,B.Altitude_m/1000,'--','Color',orange,'LineWidth',2);
hs=[h1 h2]; labels={'Level minimum',sprintf('%.0f deg minimum',bank(2))};
if ~isempty(F)
    plot(a,F.TAS_ms,F.Altitude_m/1000,'Color',ink,'LineWidth',3.5);
    hs(end+1)=plot(a,F.TAS_ms,F.Altitude_m/1000,'Color',[.85 .06 .33],'LineWidth',1.9);
    labels{end+1}='Flight';
end
xlim(a,[min(V)-5 max(V)+4]); ylim(a,[0 max(H)/1000+.2]);
decorate(a,'Steady flight envelope','True airspeed (m/s)','Altitude (km)',hs,labels,'southwest',ink);

a=ax(2);
h1=plot(a,V,T(j,:,1).','Color',green,'LineWidth',2);
h2=plot(a,V,R(j,:,1).','Color',blue,'LineWidth',2);
h3=plot(a,V,R(j,:,2).','--','Color',orange,'LineWidth',1.8);
decorate(a,sprintf('Thrust at %.0f m',H(j)),'True airspeed (m/s)','Thrust (kN)', ...
    [h1 h2 h3],{'Available','Required, level','Required, banked'},'west',ink);

a=ax(3);
excess=P(:,i,1); budget=L.powerFraction*max(0,excess);
h1=plot(a,H/1000,excess,'Color',blue,'LineWidth',2);
h2=plot(a,H/1000,budget,'Color',green,'LineWidth',2);
h3=plot(a,H/1000,min(L.climbCommand_ms,budget),'--','Color',orange,'LineWidth',2);
decorate(a,sprintf('Steady reference at %.2f m/s',V(i)),'Altitude (km)','Rate (m/s)', ...
    [h1 h2 h3],{'Specific excess power','Power allowance','Capped rate'},'northeast',ink);

a=ax(4);
if ~isempty(F)
    t=F.Time_s/60;
    h1=plot(a,t,F.PowerBound_ms,'Color',green,'LineWidth',2);
    h2=plot(a,t,F.Climb_ms,'Color',blue,'LineWidth',2.5);
    h3=plot(a,t,F.ClimbRequest_ms,'--','Color',orange,'LineWidth',1.5);
    decorate(a,'Flight and reconstructed climb command','Elapsed time (min)','Rate (m/s)', ...
        [h1 h2 h3],{'Power allowance','Actual climb','Requested climb'},'northeast',ink);
else
    h1=plot(a,H/1000,M(:,i,1),'Color',blue,'LineWidth',2);
    h2=plot(a,H/1000,M(:,i,2),'--','Color',orange,'LineWidth',1.8);
    decorate(a,'Margin at tanker cruise speed','Altitude (km)','Thrust margin (kN)', ...
        [h1 h2],{'Level','Banked'},'northeast',ink);
end
set(fig,'Visible','on'); figure(fig); drawnow;
if ~isgraphics(fig,'figure') || ~all(isgraphics(ax,'axes'))
    error('Phase27:Deleted','A figure or axis was deleted while rendering. Check figure callbacks.');
end
for k=1:4
    assert(isequal(ancestor(ax(k),'figure'),fig) && numel(findall(ax(k),'Type','line'))>=2, ...
        'Missing plot data in panel %d.',k);
end
fprintf('Phase 27: four populated axes. MATLAB %s on %s.\n',version,computer);
% Export by explicit figure handle. A disk error should not close the display.
try
    target=fullfile(pwd,'Phase27_Results.png');
    if isfile(target), target=[tempname(pwd) '.png']; end
    print(fig,target,'-dpng','-r180');
    info=imfinfo(target);
    png=target;
    fprintf('PNG (%d x %d): %s\n',info.Width,info.Height,png);
catch problem
    warning('Phase27:PNG','The figure was drawn but PNG export failed: %s',problem.message);
end
end

function decorate(a,heading,xname,yname,h,labels,loc,ink)
title(a,heading,'Color',ink,'FontWeight','bold');
xlabel(a,xname,'Color',ink); ylabel(a,yname,'Color',ink);
legend(a,h,labels,'Location',loc,'Color','white','TextColor',ink, ...
    'EdgeColor',[.80 .84 .88],'FontSize',9,'AutoUpdate','off');
end
