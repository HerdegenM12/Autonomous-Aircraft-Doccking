function [bias_hat,bias_history,P_history] = ...
    estimate_sensor_bias(residuals,sigma)
% Kalman estimation of constant sensor bias.
% residuals: Calibration residuals [m]
% sigma: Measurement noise standard deviation [m]

%% Validate inputs
if isempty(residuals) || size(residuals,2) ~= 3
    error('Residuals must be an Nx3 matrix.');
end

if any(~isfinite(residuals(:)))
    error('Residuals must be finite.');
end

if ~isscalar(sigma) || ~isfinite(sigma) || sigma <= 0
    error('Noise standard deviation must be positive.');
end

%% Initialize filter
n = size(residuals,1);
bias_hat = zeros(1,3);
P = 100; % Initial uncertainty variance [m^2]
R = sigma^2; % Measurement noise variance [m^2]

bias_history = zeros(n,3);
P_history = zeros(n,1);

%% Estimate constant sensor bias
for i = 1:n
    K = P/(P+R);
    innovation = residuals(i,:) - bias_hat;
    bias_hat = bias_hat + K*innovation;
    P = (1-K)*P;

    bias_history(i,:) = bias_hat;
    P_history(i) = P;
end
end
