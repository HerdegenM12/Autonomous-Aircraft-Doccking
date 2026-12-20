function nav = receiver_navigation_step(previous,z,dt,sigma,q)
% RECEIVER_NAVIGATION_STEP Estimate own NED position [m] and velocity [m/s].
% A complete NaN fix indicates a missed measurement. q is in m^2/s^3.

%% Initialize once from the first complete fix
validateattributes(dt,{'double'},{'real','finite','positive','scalar'});
validateattributes(sigma,{'double'},{'real','finite','positive','size',[6,1]});
validateattributes(q,{'double'},{'real','finite','nonnegative','scalar'});
if ~isequal(size(z),[6,1]) || ~isreal(z) || ...
        (~all(isfinite(z)) && ~(all(isnan(z)) && ~isempty(previous)))
    error('AAR:ReceiverFix','Expected a complete NED fix or a declared outage after initialization.');
end
R = diag(sigma.^2);
nav.updated = all(isfinite(z));
if isempty(previous)
    nav.x = z;
    nav.P = R;
    return;
end

%% Predict using continuous white acceleration over one sample
F = [eye(3),dt*eye(3);zeros(3),eye(3)];
Q = q*kron([dt^3/3,dt^2/2;dt^2/2,dt],eye(3));
nav.x = F*previous.x;
nav.P = F*previous.P*F.'+Q;

%% Fuse a direct position and velocity fix using the Joseph covariance update
if nav.updated
    K = nav.P/(nav.P+R);
    nav.x = nav.x+K*(z-nav.x);
    J = eye(6)-K;
    nav.P = J*nav.P*J.'+K*R*K.';
end
nav.P = (nav.P+nav.P.')/2;
end
