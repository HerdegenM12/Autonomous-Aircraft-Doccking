function m=scenario33(file,m)
% Read JSON with one argument. Validate and save with two arguments.
% A temporary file keeps an existing scenario intact during serialization.
if isstring(file) && isscalar(file), file=char(file); end
assert(ischar(file) && isrow(file),'Supply a JSON file path.');
[folder,~,ext]=fileparts(file);
assert(strcmpi(ext,'.json'),'Use a .json file.');
if nargin<2
    m=validate33(jsondecode(fileread(file)));
    return
end
m=validate33(m);
if isempty(folder), folder=pwd; end
scratch=[tempname(folder) '.json'];
cleaner=onCleanup(@()discard(scratch));
writeFile(scratch,jsonencode(m,'PrettyPrint',true));
check=validate33(jsondecode(fileread(scratch)));
names=fieldnames(m);
for k=1:numel(names)
    v=m.(names{k}); w=check.(names{k});
    assert(isequal(v,w) || (isnumeric(v) && abs(v-w)<=32*eps(max(1,abs(v)))), ...
        'Cannot round-trip scenario values through JSON.');
end
assert(~isfolder(file),'Choose a file, not a directory.');
[ok,msg]=movefile(scratch,file,'f');
if ~ok, error('AAR:File33','%s',msg); end
end

function writeFile(path,body)
[fid,msg]=fopen(path,'w','n','UTF-8');
if fid<0, error('AAR:File33','%s',msg); end
guard=onCleanup(@()fclose(fid));
fprintf(fid,'%s\n',body);
[msg,code]=ferror(fid);
if code~=0, error('AAR:File33','%s',msg); end
end

function discard(file)
if isfile(file), delete(file); end
end
