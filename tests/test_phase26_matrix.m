%% Long, headless MATLAB regression. Retain each result in the workspace.
root26=fileparts(fileparts(mfilename('fullpath')));
addpath(root26);
reference26=readtable(fullfile(root26,'tests','independent_reference26.csv'));
rows26=cell(height(reference26),1);
for k26=1:height(reference26)
    case26=reference26(k26,:);
    result26=run_phase26(case26.Start_m,case26.Heading_deg,case26.Seed,'straight');
    rows26{k26}=result26.summary;
    rows26{k26}.Stop_s=result26.receiver.t(end);
    rows26{k26}.StopDelta_s=rows26{k26}.Stop_s-case26.Stop_s;
    assert(all(isfinite(result26.receiver.X),'all'));
    assert(nnz(~result26.receiver.history.Fix)==10);
    assert(all(result26.receiver.history.SpeedRef_ms<=156));
    assert(abs(result26.receiver.history.Altitude_m(1)-case26.Start_m)<1e-8);
    assert(abs(rad2deg(result26.receiver.X(1,9))-case26.Heading_deg)<1e-8);
    fprintf('Completed %d / %d\n',k26,height(reference26));
end
matrix26=vertcat(rows26{:});
disp(matrix26)
assert(all(matrix26.Pass),'One or more cases failed the hold or separation check.');
assert(all(matrix26.LongestHold_s>=120-1e-8));
disp('PASS: all 40 MATLAB cases held for 120 s without separation alerts.');
