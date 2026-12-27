function [inside,err,rel,rangeErr]=tracking_gate26(B,A,slot)
% Same thresholds as assess_separation_hold, with a rotating offset.
delta=slot-B(:,1:3);
err=vecnorm(delta,2,2);
rel=vecnorm(A(:,4:6)-B(:,4:6),2,2);
rangeErr=abs(vecnorm(A(:,1:3)-B(:,1:3),2,2)-vecnorm(A(:,1:3)-slot,2,2));
inside=err<=15 & abs(delta(:,3))<=2 & rel<=0.2 & rangeErr<=5;
end
