function out=run_phase32()
% Run the complete forecast assessment with fixed testing conditions.
% No receiver commands are generated. Preserve the Phase 28 controller.
a=run_phase30();
out.phase29=a.straight;
out.phase30=a;
out.phase31=run_phase31(a);
out.phase32=link_study32(a);
end

function s=link_study32(a)
% Delays on a 5 Hz grid. Outages start at source time 300 s.
s.cases=[0 0;.4 0;1 0;2 0;5 0;.4 2;.4 10;.4 30;.4 60];
runs={a.straight,a.turn};
rows={}; gaps={};
for k=1:2
    b=runs{k}; t=b.t; n=numel(t);
    stream=RandStream('mt19937ar','Seed',b.seed);
    u=rand(stream,6,n).';
    z=b.truth+sqrt(2)*erfinv(2*min(1-eps,max(eps,u))-1).*b.sigma.';
    for c=1:size(s.cases,1)
        delay=s.cases(c,1); loss=s.cases(c,2);
        reports=z;
        reports(t>=300 & t<300+loss,:)=NaN;
        f=forecast_track29(reports,delay,a.horizons_s,b.sigma,b.q);
        r=forecast_radius31(f,a.horizons_s,b.q);
        if delay==0.4 && loss==2
            assert(isequaln(f.filtered,b.noisy.filtered),'Phase 29 baseline mismatch.');
        end
        for j=1:numel(a.horizons_s)
            h=a.horizons_s(j);
            e=vecnorm(f.filtered(:,:,j)-b.noisy.actual(:,:,j),2,2);
            % Score each delay on the same clock, starting at 5 s.
            valid=isfinite(e) & t>=5;
            rows{end+1,1}=table(a.names(k),delay,loss,h,nnz(valid),sqrt(mean(e(valid).^2)), ...
                max(e(valid)),100*mean(e(valid)<=r(valid,j)), ...
                'VariableNames',{'Route','Delay_s','Loss_s','Ahead_s','Samples', ...
                'RMSE_m','MaxError_m','ModelCoverage_pct'}); %#ok<AGROW>
            if loss>0 && h==0
                missed=t>=300+delay & t<300+delay+loss;
                assert(nnz(missed)==5*loss && ~any(f.received(missed)));
                first=find(t>=300+delay+loss,1);
                assert(f.received(first));
                good=e(first:end)<=5;
                start=find(conv(double(good),ones(11,1),'valid')==11,1);
                recovery=NaN;
                if ~isempty(start), recovery=(start-1)/5; end
                gaps{end+1,1}=table(a.names(k),delay,loss,max(f.age_s(missed)), ...
                    max(e(missed)),max(r(missed,j)),100*mean(e(missed)<=r(missed,j)), ...
                    e(first),recovery,'VariableNames',{'Route','Delay_s','Loss_s', ...
                    'OldestReport_s','PeakDuringLoss_m','PeakRadius_m','CoverageDuringLoss_pct', ...
                    'AtReacquisition_m','Recovery_s'}); %#ok<AGROW>
            end
        end
    end
end
s.summary=vertcat(rows{:});
s.outages=vertcat(gaps{:});
end
