function r=forecast_radius31(s,horizons,q)
% Model-based 95 percent 3-D radius. Covariance is already propagated
% through missed packets, so only add the transport delay and forecast lead.
P=s.packetCov;
r=nan(size(P,1),numel(horizons));
for j=1:numel(horizons)
    u=s.delay_s+horizons(j);
    v=P(:,1:3)+2*u*P(:,4:6)+u^2*P(:,7:9)+q*u^3/3;
    % sqrt(chi2inv(0.95,3)); exact for isotropic Gaussian position error.
    % Use the largest axis variance if component variances differ.
    r(:,j)=2.7954834829151074*sqrt(max(v,[],2));
end
end
