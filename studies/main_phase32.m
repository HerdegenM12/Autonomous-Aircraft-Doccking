%% Run the entire Phase 29-32 study once. No plots or file writes required.
root32=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root32,'src'),'-begin');
aar_paths();
fprintf('Computing the straight track, Flight 18, uncertainty and link tests.\n');
study32=run_phase32();
disp('Phase 29 | Straight baseline')
disp(study32.phase29.summary)
disp('Phase 30 | Matched forecasts on both routes')
disp(study32.phase30.summary(study32.phase30.summary.Group=="All",:))
disp('Phase 31 | Held-out coverage, nominal target 95 percent')
disp(study32.phase31.summary)
disp('Phase 31 | Independent calibration radii scored on the full MATLAB runs')
disp(study32.phase31.pooled)
disp('Phase 32 | Latency only, current position')
links32=study32.phase32.summary;
disp(links32(links32.Loss_s==0 & links32.Ahead_s==0,:))
disp('Phase 32 | Current position during outages')
disp(study32.phase32.outages)
