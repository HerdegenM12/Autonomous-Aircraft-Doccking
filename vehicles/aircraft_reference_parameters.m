function [pA,pB] = aircraft_reference_parameters()
% AIRCRAFT_REFERENCE_PARAMETERS Provisional airframes for force assessment.
% Reference ratings are metadata. No installed thrust at altitude is assumed.
% See PHASE2.md for sources, conversions and modeling assumptions.

%% Shared units and body axes
base = aircraft_parameters();
ft = 0.3048;
lb = 0.45359237;
lbf = lb*9.80665;
common.gravity = base.gravity;
common.rho0 = base.rho0;
common.cg = zeros(3,1);
common.reference_only = true;

%% A: civil transport, clean condition at Mach 0.5
pA = common;
pA.name = 'A - 747-class transport reference';
pA.mass = 636636*lb;
pA.S = 511;
pA.b = 59.64;
pA.c = 8.33;
pA.length = 70.51;
pA.rating_N = 4*43500*lbf;
pA.rating_basis = 'Four JT9D-3A dry ideal sea-level static ratings';
pA.CLalpha = 4.67;
pA.CL0 = 0.680 - pA.CLalpha*deg2rad(6.8);
pA.k = 0.366/(2*0.680*pA.CLalpha);
pA.CD0 = 0.0393 - pA.k*0.680^2;

%% A: condition 7 has the same weight and zero stability-axis rotation
slug_ft2 = lbf*ft;
pA.Ixx = 18.2e6*slug_ft2;
pA.Iyy = 33.1e6*slug_ft2;
pA.Izz = 49.7e6*slug_ft2;
pA.Ixz = 0.97e6*slug_ft2;
pA = complete_airframe(pA);

%% B: small jet at the published utility gross mass
pB = common;
pB.name = 'B - JSX-2-size small jet reference';
pB.mass = 1000*lb;
pB.S = 60*ft^2;
pB.b = 18*ft;
pB.c = pB.S/pB.b;
pB.length = 16.5*ft;
pB.rating_N = 247*lbf;
pB.rating_basis = 'One TJ100 takeoff rating';
pB.reference_mach = 0.386; % Published comparison at 10000 ft only
pB.CL0 = base.CL0;
pB.CD0 = base.CD0;
pB.e = 0.80; % Assumed span efficiency
aspect = pB.b^2/pB.S;
pB.CLalpha = 2*pi/(1 + 2/(pB.e*aspect));
pB.k = 1/(pi*pB.e*aspect);

%% B: centered uniform cylinder and thin rectangular wing approximation
pB.wing_mass_fraction = 0.25;
pB.body_radius = 0.08*pB.length;
mw = pB.mass*pB.wing_mass_fraction;
mf = pB.mass - mw;
Itransverse = mf*(3*pB.body_radius^2 + pB.length^2)/12;
pB.Ixx = mf*pB.body_radius^2/2 + mw*pB.b^2/12;
pB.Iyy = Itransverse + mw*pB.c^2/12;
pB.Izz = Itransverse + mw*(pB.b^2 + pB.c^2)/12;
pB.Ixz = 0;
pB = complete_airframe(pB);
end

function p = complete_airframe(p)
%% Compute dependent fields once from the selected loading
p.Ixy = 0;
p.Iyz = 0;
p.inertia = [p.Ixx,-p.Ixy,-p.Ixz; -p.Ixy,p.Iyy,-p.Iyz; -p.Ixz,-p.Iyz,p.Izz];
p.weight = p.mass*p.gravity;
p.AR = p.b^2/p.S;
p.wing_loading = p.weight/p.S;
end
