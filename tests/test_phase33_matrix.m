function results=test_phase33_matrix()
% Optional long regression with the supplied independent reference.
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root,'-begin');
R=readtable(fullfile(root,'tests','independent_reference33.csv'),'TextType','string');
rows=cell(height(R),1);
for j=1:height(R)
    name=R.Case(j);
    if name=="Timeout"
        m=defaults33(); m.limit_s=12;
    elseif startsWith(name,"Both") || startsWith(name,"Receiver")
        m=defaults33(); m.seed=R.seed(j); m=random33(m,startsWith(name,"Both"));
    else
        m=scenario33(fullfile(root,'scenarios',[char(name) '.json']));
    end
    fields=fieldnames(m);
    for k=1:numel(fields)
        key=fields{k};
        if strcmp(key,'viewer'), continue; end
        assert(abs(m.(key)-R.(key)(j))<1e-8,'Case inputs do not match the reference.');
    end
    a=run_phase33(m);
    rows{j}=a.summary;
    assert(a.summary.Pass==(R.Result(j)=="HOLD"));
    if a.summary.Pass
        assert(abs(a.summary.Completed_s-R.Completed_s(j))<1);
        assert(a.summary.LongestHold_s>=120-1e-8);
    else
        assert(a.summary.Result=="Timeout");
    end
    assert(abs(a.summary.PeakTAS_ms-R.PeakTAS_ms(j))<0.02);
end
results=[R(:,{'Case'}) vertcat(rows{:})];
disp(results)
end
