function file=aar_output(name)
% Route new reports to the ignored results directory and preserve older runs.
folder=fullfile(aar_root(),'results');
if ~isfolder(folder)
    [ok,msg]=mkdir(folder);
    if ~ok
        warning('AAR:OutputFolder','Using a temporary folder. %s',msg);
        folder=tempdir;
    end
end
[~,stem,ext]=fileparts(name);
file=fullfile(folder,[stem ext]);
i=1;
while isfile(file) || isfolder(file)
    file=fullfile(folder,sprintf('%s_%03d%s',stem,i,ext));
    i=i+1;
end
end
