function result=run_phase34(source,name)
% RUN_PHASE34 Offline validation of receiver navigation in Phase 33.
% Use an existing study33, a mission struct, a JSON path, or defaults.
root=fileparts(mfilename('fullpath'));
for part={'','simulation','utilities','navigation'}
    addpath(fullfile(root,part{1}),'-begin');
end
if nargin<1, source=defaults33(); name="Default"; end
if isstruct(source) && isfield(source,'receiver')
    study=source;
    if ~exist('name','var'), name="Saved"; end
else
    if ~exist('name','var')
        name="Custom";
        if ischar(source) || isstring(source)
            [~,leaf]=fileparts(source); name=string(leaf);
        end
    end
    study=run_phase33(source);
end
assert(isfield(study,'mission33'),'Provide a completed Phase 33 study or mission.');
result=validate_navigation34(study,string(name));
end
