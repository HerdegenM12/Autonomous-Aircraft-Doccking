%% Full 40-case grid, 120 simulations. No graphics. Run from project root.
matrixRoot28=fileparts(fileparts(mfilename('fullpath')));
addpath(matrixRoot28,'-begin');
refs28=readtable(fullfile(matrixRoot28,'tests','independent_reference28.csv'),'TextType','string');
grid28=refs28(refs28.Set=="grid",:);
cases28=grid28(grid28.Strategy=="adaptive",:);
assert(height(cases28)==40);
rows28=cell(height(cases28),1);
for k28=1:height(cases28)
    case28=cases28(k28,:);
    [s28,r28]=run_phase28(case28.Start_m,case28.Heading_deg,case28.Seed);
    expected28=grid28(grid28.Seed==case28.Seed,:);
    assert(isequal(expected28.Strategy,["baseline";"fixed5";"adaptive"]));
    r28.DeltaFromReference_s=r28.Completed_s-expected28.Completed_s;
    rows28{k28}=[repmat(case28(:,{'Start_m','Heading_deg','Seed'}),3,1) r28];
    assert(all(isfinite(s28.receiver.X),'all'));
    assert(all(s28.receiver.history.SpeedRef_ms<=156));
    fprintf('Finished case %d / %d\n',k28,height(cases28));
end
matrix28=vertcat(rows28{:});
adaptiveRows28=matrix28(matrix28.Strategy=="Adaptive",:);
disp(adaptiveRows28);
assert(all(matrix28.Pass) && all(matrix28.LongestHold_s>=120-1e-8));
fprintf('Adaptive faster / tied / slower (0.1 s tolerance) = %d / %d / %d\n', ...
    nnz(adaptiveRows28.Saved_s>0.1),nnz(abs(adaptiveRows28.Saved_s)<=0.1), ...
    nnz(adaptiveRows28.Saved_s< -0.1));
if any(abs(matrix28.DeltaFromReference_s)>1)
    warning('AAR:Timing28','Some completion times differ from the independent model by over 1 s. Inspect matrix28.');
end
assert(all(adaptiveRows28.Saved_s>=-0.1),'Adaptive climb regressed on the grid.');
