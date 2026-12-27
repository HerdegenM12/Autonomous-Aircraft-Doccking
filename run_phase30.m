function s=run_phase30()
% Straight and maneuvering track comparison using identical report noise.
root=fileparts(mfilename('fullpath'));
addpath(root,'-begin');
s.names=["Straight","Flight18"];
s.horizons_s=[0 5 10 30 60];
s.seed=14001;
s.straight=run_phase29('straight',600,s.seed,s.horizons_s);
s.turn=run_phase29('flight18',600,s.seed,s.horizons_s);
runs={s.straight,s.turn};
rows={};
for k=1:2
    a=runs{k};
    % Course rate labels group errors after prediction. They never enter
    % the estimator. No future data are needed to classify time of issue.
    course=unwrap(atan2(a.truth(:,5),a.truth(:,4)));
    turning=abs([0;diff(course)]*5*180/pi)>=0.05;
    masks={true(size(turning)),turning,~turning};
    labels=["All","Turning","LowRate"];
    for g=1:3
        for j=1:numel(s.horizons_s)
            valid=masks{g} & isfinite(a.noisy.filteredError_m(:,j));
            if ~any(valid), continue; end
            raw=a.noisy.rawError_m(valid,j);
            filtered=sort(a.noisy.filteredError_m(valid,j));
            rows{end+1,1}=table(s.names(k),labels(g),s.horizons_s(j),numel(raw), ...
                sqrt(mean(raw.^2)),sqrt(mean(filtered.^2)),filtered(ceil(.95*numel(raw))), ...
                'VariableNames',{'Route','Group','Ahead_s','Samples','RawRMSE_m', ...
                'FilteredRMSE_m','FilteredP95_m'}); %#ok<AGROW>
        end
    end
end
s.summary=vertcat(rows{:});
end
