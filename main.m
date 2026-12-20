%% Run the original flight 18 example once per workspace
root25 = fileparts(mfilename('fullpath'));
addpath(fullfile(root25,'visualization'),fullfile(root25,'utilities'));
if ~exist('study25','var') || ~isstruct(study25) || ~isfield(study25,'event')
    quick25 = true;
    run(fullfile(root25,'tests','test_phase25_trailing.m'));
end

%% Inspect first contact, then scrub back or select the pair camera
figure25 = show_shared_replay(study25.scene,false,'on',5);
set(figure25,'Name','Phase 25  /  Probe geometry  /  Flight 18');
set(findobj(figure25,'Tag','Rate'),'Value',1);
slider25 = findobj(figure25,'Tag','Timeline');
set(slider25,'Value',numel(study25.scene.t));
feval(get(slider25,'Callback'),slider25,[]);
disp(study25.event);
