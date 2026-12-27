function results=test_phase34_matrix()
root=fileparts(fileparts(mfilename('fullpath')));
addpath(root,'-begin');
[results,segments]=phase34_matrix();
compare(results,'phase34.csv',root,{'Case'});
compare(segments,'phase34_segments.csv',root,{'Case','Segment'});
fprintf('Reference parity passed. Confirmed estimated holds: %d of %d truth holds.\n', ...
    nnz(results.EstHold_s>=120),nnz(results.TruthHold_s>=120));
end
function compare(actual,file,root,keys)
expected=readtable(fullfile(root,'validation','reference',file),'TextType','string');
assert(isequal(size(actual),size(expected)));
for k=keys
    assert(isequal(actual.(k{1}),expected.(k{1})));
end
for key=setdiff(expected.Properties.VariableNames,keys)
    col=key{1}; x=actual.(col); y=expected.(col);
    ok=isnan(x)&isnan(y) | abs(x-y)<1e-4;
    assert(all(ok),'Independent reference mismatch in %s at row %d.',col,find(~ok,1));
end
end
