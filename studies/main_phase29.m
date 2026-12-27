%% Phase 29 | Predict tanker position from timestamped reports
% Standalone forecast assessment. The receiver and its replay are unchanged.
route29 = 'straight';       % 'straight' or 'flight18'
duration29_s = 600;         % track length, in seconds
seed29 = 14001;            % noise seed, independent of tanker route
horizons29_s = [0 5 10 30 60];
showReport29 = true;
root29=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root29,'src'),'-begin');
aar_paths();
study29=run_phase29(route29,duration29_s,seed29,horizons29_s);
disp(study29.summary)
if showReport29
    report29=phase29_browser(study29);
end
