%% Phase 34 | Validate navigation on an existing flight or the default mission.
% No change to the receiver, flight termination or Phase 33 success criteria.
root34=fileparts(mfilename('fullpath'));
addpath(fullfile(root34,'src'),'-begin');
aar_paths();
if exist('study33','var') && isstruct(study33) && isfield(study33,'mission33')
    fprintf('Scoring the existing study33 flight. No new integration.\n');
    nav34=run_phase34(study33,"Workspace");
else
    fprintf('No study33 flight found. Running the Phase 33 default once.\n');
    nav34=run_phase34();
end
disp(nav34.mission)
disp(nav34.summary)
disp(nav34.segments)
disp(nav34.checks)
fprintf('Flight result  %s    /    Navigation hold  %s\n',nav34.flightResult,nav34.holdStatus);
try
    report34=phase34_browser(nav34);
catch err34
    warning('AAR:Browser34','Report unavailable. Results remain in nav34. %s',err34.message);
end
