function p = research_jet_parameters()
% RESEARCH_JET_PARAMETERS Generic unarmed trainer-scale research jet.
% Fixed loading and provisional polar. Sources and caveats are in PHASE17.md.

%% Use the existing gravity, basic polar and dry turbojet lapse model
[~,base] = aircraft_screening_parameters();
p.name = 'Aircraft B - generic unarmed jet research aircraft';
p.gravity = base.gravity;
p.rho0 = base.rho0;
p.engine = base.engine;
p.reference_only = false;
p.rating_N = 2*1025*0.45359237*9.80665;
p.rating_basis = 'Two 1025 lbf static reference ratings';

%% Use the midpoint of the published empty and loaded values
p.mass = (1967+3048)/2;
p.cg = zeros(3,1);
p.Ixx = (4081+11301)/2;
p.Iyy = (5216+5377)/2;
p.Izz = (8666+16026)/2;
p.Ixy = 0;
p.Ixz = 0;
p.Iyz = 0;
p.inertia = diag([p.Ixx,p.Iyy,p.Izz]);
p.weight = p.mass*p.gravity;

%% Convert the source area from square feet for aspect ratio consistency
p.S = 183.9*0.3048^2;
p.b = 10.31;
p.c = 1.70;
p.length = 8.92;
p.AR = p.b^2/p.S;
p.wing_loading = p.weight/p.S;
p.e = base.e;
p.CLalpha = 2*pi/(1+2/(p.e*p.AR));
p.k = 1/(pi*p.e*p.AR);

%% Study assumptions for symmetric high lift
p.flaps.clean_CL0 = base.CL0;
p.flaps.clean_CD0 = base.CD0;
p.flaps.delta_CL0 = 0.40;
p.flaps.delta_CD0 = 0.035;
p.flaps.rate_per_s = 0.05;
p.flaps.retract_ms = [50,65];
p = research_jet_flaps(p,0);
end
