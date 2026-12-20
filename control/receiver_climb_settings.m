function cfg = receiver_climb_settings(retained,target_m)
% RECEIVER_CLIMB_SETTINGS Common Phase 4 gains, limits and simulation clock.

%% Preserve original defaults for both longitudinal experiments
cfg.target_m = target_m;
cfg.speed_ms = 60;
cfg.rate_limit_ms = 3;
cfg.accel_limit = 0.55;
cfg.power_fraction = 0.80;
cfg.speed_gain = 0.20;
cfg.altitude_gain = 0.07;
cfg.path_gain = 0.25;
cfg.duration_s = 1200;
cfg.sample_s = 0.2;
cfg.retained = retained;
end
