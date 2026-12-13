function [F, aero] = aerodynamics(V_body, rho, params)
% AERODYNAMICS Calculates simplified lift and drag.
% V_body: Air-relative body velocity [m/s]
% rho: Air density [kg/m^3]
% params: Aircraft parameter structure
% F: Aerodynamic body forces [N]
% aero: Aerodynamic flight data

%% Extract velocity components
u = V_body(1);
v = V_body(2);
w = V_body(3);

%% Calculate airspeed
V = norm(V_body);

%% Calculate aerodynamic angles
if V < 1e-6
    alpha = 0;
    beta = 0;
else
    alpha = atan2(w,u);
    beta = atan2(v,hypot(u,w));
end

%% Dynamic pressure
qbar = 0.5*rho*V^2;

%% Aerodynamic coefficients
CL = params.CL0 + params.CLalpha*alpha;
CD = params.CD0 + params.k*CL^2;

%% Calculate lift and drag
L = qbar*params.S*CL;
D = qbar*params.S*CD;

%% Body-frame aerodynamic forces
if V < 1e-6
    F = zeros(3,1);
else
    F_drag = -D*V_body/V;
    F_lift = L*[sin(alpha); 0; -cos(alpha)];
    F = F_drag + F_lift;
end

%% Store aerodynamic data
aero.V = V;
aero.alpha = alpha;
aero.beta = beta;
aero.rho = rho;
aero.qbar = qbar;
aero.CL = CL;
aero.CD = CD;
aero.L = L;
aero.D = D;

end
