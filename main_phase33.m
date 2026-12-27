%% Mission setup. Leave earlier workspace variables and replays intact.
root33=fileparts(mfilename('fullpath'));
addpath(fullfile(root33,'src'),'-begin');
aar_paths();
app33=mission_setup33();
