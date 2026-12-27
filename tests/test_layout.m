function test_layout()
% A short path and data check, without flight integration or a viewer.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root,'src'),'-begin');
aar_paths();
assert(strcmpi(aar_root(),root),'The project path points to a different checkout.');
files=[dir(fullfile(root,'src','*.m'));dir(fullfile(root,'src','*','*.m')); ...
       dir(fullfile(root,'studies','*.m'))];
for k=1:numel(files)
    [~,name]=fileparts(files(k).name);
    actual=which(name);
    expected=fullfile(files(k).folder,files(k).name);
    assert(strcmpi(actual,expected),'Expected %s but MATLAB found %s.',expected,actual);
end
assert(isfile(fullfile(root,'src','reports','nav34_template.html')));
assert(isfile(fullfile(root,'src','reports','forecast29_template.html')));
assert(isfile(fullfile(root,'validation','reference','calibration.csv')));
assert(isfile(fullfile(root,'tests','independent_reference33.csv')));
m=scenario33(fullfile(root,'scenarios','QuickCheck.json'));
assert(m.limit_s==240 && m.receiverAltitude_m==7800);
disp('PASS | Source paths, study entry points, templates and QuickCheck mission.')
end
