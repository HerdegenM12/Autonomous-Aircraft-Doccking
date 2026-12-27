function [fig,info] = replay26(study,mode)
% REPLAY26   Start the uploaded Phase 26 replay without recomputing the flight.
%   [figure26,diagnosis26] = replay26(study26)
%   replay26(study26,'browser')    % bypass all MATLAB graphics
%   replay26(study26,'matlab')     % run native viewer only
if nargin<2, mode='auto'; end
mode=validatestring(mode,{'auto','browser','matlab'});
root=fileparts(mfilename('fullpath'));
addpath(fullfile(root,'visualization'),fullfile(root,'utilities'),'-begin');
scene=study.scene;
titleText='Phase 26  /  Cooperative tracking';
variable='study26';
if isfield(study,'mission33')
    titleText='Phase 33  /  Mission replay';
    variable='study33';
elseif isfield(study,'comparison')
    titleText='Phase 28  /  Adaptive climb';
    variable='study28';
end
fig=[];
info=struct('browserFile','','renderer',[],'frameAdvanced',false, ...
    'meshCount',0,'axesVisible',false,'firstFrameInBounds',false,'message','');
assert(numel(scene.t)>1 && all(diff(scene.t)>0),'Invalid flight clock.');
% Inspect the same ENU vertices, face indices and limits used by the player.
initial=shared_replay_frame(scene,1,1,true);
for k=1:2
    if k==1, v=initial.va_m; f=initial.fa; else, v=initial.vb_m; f=initial.fb; end
    assert(all(isfinite(v(:))) && ~isempty(v) && ~isempty(f) && ...
        all(f(:)>=1 & f(:)<=size(v,1) & f(:)==floor(f(:))),'Invalid aircraft mesh.');
    info.vertices(k)=size(v,1);
    info.triangles(k)=size(f,1);
    info.inBox(k)=all(all(v>=initial.limits_m(1,:) & v<=initial.limits_m(2,:)));
end
info.firstFrameInBounds=all(info.inBox);
fprintf('First frame: %d / %d vertices, %d / %d triangles. Both inside axes: %d.\n', ...
    info.vertices(1),info.vertices(2),info.triangles(1),info.triangles(2),info.firstFrameInBounds);
if ~info.firstFrameInBounds
    warning('AAR:FrameBounds','One or more vertices extend beyond the initial axes.');
end
fallback=strcmp(mode,'browser');
if ~fallback
    fprintf('Viewer: %s\n',which('show_shared_replay'));
    try
        fig=show_shared_replay(scene,true,'on',1);
        set(fig,'Name',titleText);
        drawnow;
        ax=findall(fig,'Type','axes','Tag','SharedAxes');
        assert(isscalar(ax),'Missing or duplicate SharedAxes.');
        info.axesVisible=strcmp(ax.Visible,'on');
        for tag={'TankerMesh','ReceiverMesh'}
            obj=findall(ax,'Type','patch','Tag',tag{1});
            assert(isscalar(obj) && strcmp(obj.Visible,'on') && ~isempty(obj.Vertices), ...
                'Missing or invisible %s.',tag{1});
            info.meshCount=info.meshCount+1;
        end
        fprintf('Native axes visible: %d. Visible aircraft objects: %d.\n',info.axesVisible,info.meshCount);
        if ~info.axesVisible, error('AAR:HiddenAxes','The replay axes are hidden.'); end
        if exist('rendererinfo','file') || exist('rendererinfo','builtin')
            try
                info.renderer=rendererinfo(ax);
                disp(info.renderer);
                if isfield(info.renderer,'RendererDevice') && ...
                        (isempty(info.renderer.RendererDevice) || all(strlength(strtrim(string(info.renderer.RendererDevice)))==0))
                    info.message='Empty RendererDevice. Check browser graphics acceleration.';
                    fallback=true;
                end
            catch rendererError
                fprintf('Renderer query unavailable: %s\n',rendererError.message);
            end
        end
        started=tic;
        while isgraphics(fig,'figure') && toc(started)<2
            drawnow;
            if ~isgraphics(fig,'figure'), break; end
            if getappdata(fig,'FrameIndex')>1, info.frameAdvanced=true; break; end
            pause(0.05);
        end
        if ~isgraphics(fig,'figure'), return; end
        fprintf('Replay advanced beyond frame 1: %d.\n',info.frameAdvanced);
        if ~info.frameAdvanced
            info.message=[info.message ' Frame 1 did not advance within two seconds.'];
            fallback=true;
        end
    catch err
        info.message=getReport(err,'basic','hyperlinks','off');
        if strcmp(mode,'matlab'), rethrow(err); end
        fallback=true;
    end
    if ~isempty(info.message), fprintf('Replay diagnostic: %s\n',info.message); end
    if strcmp(mode,'matlab'), return; end
end
if fallback
    info.browserFile=phase26_browser(study);
    if ~isempty(fig) && isgraphics(fig,'figure')
        delete(fig); fig=[]; % the viewer DeleteFcn disposes its timer
    end
else
    fprintf('If the viewport is blank, run replay26(%s,''browser'') from this folder.\n',variable);
end
end
