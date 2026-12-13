function display_aircraft_parameters(params)
% DISPLAY_AIRCRAFT_PARAMETERS
% Prints aircraft physical properties.

fprintf('       AIRCRAFT PARAMETERS\n');

fprintf('Name: %s\n', params.name);

fprintf('\nMass Properties\n');
fprintf('Mass:          %.2f kg\n', params.mass);
fprintf('Weight:        %.2f N\n', params.weight);
fprintf('Gravity:       %.2f m/s^2\n', params.gravity);
fprintf('\nAircraft Geometry\n');
fprintf('Wing area:     %.2f m^2\n', params.S);
fprintf('Wingspan:      %.2f m\n', params.b);
fprintf('Chord:         %.2f m\n', params.c);
fprintf('Aspect ratio:  %.2f\n', params.AR);
fprintf('Wing loading:  %.3f N/m^2\n', ...
    params.wing_loading);
fprintf('\nInertia Tensor [kg*m^2]\n');
disp(params.inertia);
fprintf('Center of Gravity [m]\n');
disp(params.cg);

end
