%% Phase 28 | Receiver climb comparison on the straight tanker track
% Edit the starting conditions here. Heading is clockwise from north.
altitude28_m = 100;
heading28_deg = 340;
seed28 = 14001;
includeFixed28 = true;   % false skips the constant 5 m/s comparison
viewer28 = 'auto';       % 'auto', 'browser', 'matlab' or 'off'
root28 = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root28,'src'),'-begin');
aar_paths();
fprintf('Computing matched flights before opening the adaptive replay.\n');
drawnow;
[study28,comparison28,baseline28,fixed28] = run_phase28( ...
    altitude28_m,heading28_deg,seed28,includeFixed28);
disp(comparison28)
if ~strcmpi(viewer28,'off')
    [figure28,diagnosis28] = replay26(study28,viewer28);
end
