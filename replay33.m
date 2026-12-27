function [fig,info]=replay33(study,viewer,speedup)
% Replay a completed run without repeating integration.
if nargin<2, viewer=study.mission33.viewer; end
if nargin<3, speedup=study.mission33.speedup; end
assert(isscalar(speedup) && ismember(speedup,[1 4 10 30 60 120]),'Unsupported replay speed.');
study.scene.speedup33=speedup;
if strcmpi(viewer,'off'), fig=[]; info=struct('browserFile',''); return; end
[fig,info]=replay26(study,viewer);
end
