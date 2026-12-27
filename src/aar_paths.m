function aar_paths()
% Enable only the project source and study launchers for this MATLAB session.
% The main scripts and tests add src before calling this helper.
root=aar_root();
modules={'analysis','control','dynamics','environment','mission','navigation', ...
    'refueling','reports','runners','simulation','utilities','vehicles','visualization'};
folders=cellfun(@(name) fullfile(root,'src',name),modules,'UniformOutput',false);
folders{end+1}=fullfile(root,'studies');
for i=1:numel(folders)
    if ~isfolder(folders{i})
        error('AAR:MissingFolder','Missing project folder %s. Extract the full package.',folders{i});
    end
end
addpath(folders{:},'-begin');
end
