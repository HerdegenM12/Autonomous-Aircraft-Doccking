function file=phase34_browser(q,openReport)
% Portable single-flight report. No plotting windows or network services.
if nargin<2, openReport=true; end
root=fileparts(mfilename('fullpath'));
h=q.history;
v.label=char(q.summary.Case);
v.info=table2struct(q.summary);
v.segs=table2struct(q.segments);
v.flight=char(q.flightResult);
v.rows=round([h.Time_s h.EstimatedPosError_m h.EstimatedVelError_ms ...
    h.TrueRelativeSpeed_ms h.EstimatedRelativeSpeed_ms h.TruthInside h.EstimateInside h.Fix],7);
data.source='MATLAB flight log'; data.runs={v};
payload=strrep(jsonencode(data),'<','\u003c');
html=strrep(fileread(fullfile(root,'visualization','nav34_template.html')),'__NAV_DATA__',payload);
file=fullfile(pwd,'Phase34_Results.html');
if isfile(file), file=[tempname(pwd) '.html']; end
[fid,msg]=fopen(file,'w','n','UTF-8');
if fid<0, error('AAR:Report34','%s',msg); end
guard=onCleanup(@()fclose(fid));
fprintf(fid,'%s',html);
[msg,code]=ferror(fid);
clear guard
if code~=0, error('AAR:Report34','%s',msg); end
fprintf('Saved navigation report   %s\n',file);
if openReport
    try
        web(file,'-browser');
    catch
        fprintf('Open the saved HTML file in a browser.\n');
    end
end
end
