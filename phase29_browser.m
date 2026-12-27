function file=phase29_browser(study,openReport)
% Export a portable local report. No graphics, external scripts or services.
if nargin<2, openReport=true; end
root=fileparts(mfilename('fullpath'));
D.route=study.route; D.seed=study.seed; D.source='MATLAB run';
m=numel(study.horizons_s);
D.series=table2struct(study.summary);
for k=1:height(study.summary)
    if k<=m, s=study.ideal; else, s=study.noisy; end
    j=mod(k-1,m)+1;
    ix=isfinite(s.rawError_m(:,j)) & isfinite(s.filteredError_m(:,j));
    D.series(k).rows=[study.t(ix),s.age_s(ix),s.actual(ix,:,j), ...
        s.raw(ix,:,j),s.filtered(ix,:,j),s.rawError_m(ix,j),s.filteredError_m(ix,j)];
end
html=fileread(fullfile(root,'visualization','forecast29_template.html'));
payload=strrep(jsonencode(D),'<','\u003c');
html=strrep(html,'__PHASE29_DATA__',payload);
file=fullfile(pwd,'Phase29_Results.html');
if isfile(file), file=[tempname(pwd) '.html']; end
[fid,reason]=fopen(file,'w','n','UTF-8');
if fid<0, error('AAR:Write29','Cannot write report to current folder. %s',reason); end
guard=onCleanup(@()fclose(fid));
fprintf(fid,'%s',html);
clear guard
fprintf('Forecast report saved to %s\n',file);
if openReport
    try
        web(file,'-browser');
    catch err
        warning('AAR:Report29','Open the saved HTML file in your browser. %s',err.message);
    end
end
end
