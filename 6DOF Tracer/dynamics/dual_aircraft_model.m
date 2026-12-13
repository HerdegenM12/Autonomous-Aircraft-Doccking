function dX = dual_aircraft_model(t,X,configA,configB)
% Independent nonlinear aircraft dynamics.

%% Extract individual state vectors
xA = X(1:12);
xB = X(13:24);

%% Aircraft A dynamics
dxA = controlled_aircraft_model(t,xA, ...
    configA.throttle,configA.reference,configA.params);

%% Aircraft B dynamics
dxB = controlled_aircraft_model(t,xB, ...
    configB.throttle,configB.reference,configB.params);

%% Assemble combined state derivatives
dX = [dxA;dxB];
end
