function root=aar_root()
% Resolve the repository from this file, independent of the Current Folder.
root=fileparts(fileparts(mfilename('fullpath')));
end
