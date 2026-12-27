function [summary,segments]=phase34_matrix()
% Full regression. Use the archived Phase 33 inputs, including the timeout.
root=fileparts(mfilename('fullpath'));
addpath(root,'-begin');
cases=readtable(fullfile(root,'tests','independent_reference33.csv'),'TextType','string');
rows=cell(height(cases),1); blocks=rows;
for i=1:height(cases)
    m=defaults33();
    fields=fieldnames(m);
    for j=1:numel(fields)
        key=fields{j};
        m.(key)=cases.(key)(i);
    end
    fprintf('Case %d of %d    %s\n',i,height(cases),char(cases.Case(i)));
    q=run_phase34(m,cases.Case(i));
    rows{i}=q.summary;
    blocks{i}=q.segments;
    assert((q.flightResult=="Held")==(cases.Result(i)=="HOLD"),'Flight result changed.');
end
summary=vertcat(rows{:});
segments=vertcat(blocks{:});
disp(summary(:,{'Case','FixEstPos_m','FixEstVel_ms','TruthHold_s','EstHold_s','FalseOut','FalseIn'}))
end
