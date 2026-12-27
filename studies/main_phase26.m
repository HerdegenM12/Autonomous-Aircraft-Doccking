%% Phase 26 | Edit these values, then run this script.
% Heading in degrees clockwise from true north. Use 'random' to draw both.
start26 = 'custom';
altitude26_m = 1000;
heading26_deg = 90;
seed26 = 14001;
route26 = 'straight';  % 'straight' or 'flight18'
viewer26 = 'auto';     % 'auto', 'matlab', or 'browser'
showPlots26 = true;   % optional performance plots after replay starts
if strcmp(start26,'random')
    startStream26 = RandStream('mt19937ar','Seed',seed26);
    altitude26_m = 50 + 9050*rand(startStream26);
    heading26_deg = 360*rand(startStream26);
elseif ~strcmp(start26,'custom')
    error('AAR:StartMode','Choose custom or random.');
end
root26 = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root26,'src'),'-begin');
aar_paths();
fprintf('Phase 26 launcher: %s\n',root26);
fprintf('Computing flight first. The viewer opens after the summary.\n');
drawnow;
study26 = run_phase26(altitude26_m,heading26_deg,seed26,route26);
disp(study26.summary)
[figure26,diagnosis26] = replay26(study26,viewer26);
if showPlots26 && isempty(diagnosis26.browserFile)
    try
        plots26 = plot_tracking26(study26);
        drawnow;
    catch plotError26
        warning('AAR:Plot26','Optional tracking plots failed: %s',plotError26.message);
    end
    if isgraphics(figure26,'figure'), figure(figure26); end
end
