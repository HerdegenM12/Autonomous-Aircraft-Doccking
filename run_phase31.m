function b=run_phase31(s)
% Score nominal 3-D prediction regions and a split-sample empirical radius.
if nargin<1, s=run_phase30(); end
% Frozen radii from the independent 19-trial calibration. The reference
% CSV also records coverage on 10 disjoint trials, including Flight 18.
root=fileparts(mfilename('fullpath'));
calFile=fullfile(root,'validation','reference','calibration.csv');
b.calibration=readtable(calFile,'TextType','string');
classes=["Straight","Maneuver"];
pool=cell(2,numel(s.horizons_s));
runs={s.straight,s.turn}; rows=cell(2,numel(s.horizons_s));
for k=1:2
    a=runs{k};
    r=forecast_radius31(a.noisy,s.horizons_s,a.q);
    b.radius95_m{k}=r;
    for j=1:numel(s.horizons_s)
        h=s.horizons_s(j); e=a.noisy.filteredError_m(:,j);
        valid=isfinite(e) & isfinite(r(:,j));
        % No calibration target may reach the 300 s evaluation boundary.
        cal=valid & a.t+h<300;
        test=valid & a.t>=300;
        pick=b.calibration.TrackClass==classes(k) & b.calibration.Ahead_s==h;
        assert(nnz(pick)==1,'Missing or duplicate calibration row.');
        frozen=b.calibration.Radius_m(pick);
        pool{k,j}=table(s.names(k),h,frozen,100*mean(e(valid)<=frozen), ...
            'VariableNames',{'Route','Ahead_s','PooledRadius_m','ObservedCoverage_pct'});
        ec=sort(e(cal));
        emp=ec(ceil(.95*numel(ec)));
        rows{k,j}=table(s.names(k),h,nnz(cal),nnz(test),median(r(test,j)), ...
            100*mean(e(test)<=r(test,j)),emp,100*mean(e(test)<=emp), ...
            'VariableNames',{'Route','Ahead_s','CalibrationN','TestN','MedianModelRadius_m', ...
            'ModelCoverage_pct','EmpiricalRadius_m','EmpiricalCoverage_pct'});
    end
end
b.pooled=sortrows(vertcat(pool{:}),{'Route','Ahead_s'});
b.summary=sortrows(vertcat(rows{:}),{'Route','Ahead_s'});
end
