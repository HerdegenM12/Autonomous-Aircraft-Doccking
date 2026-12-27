function p = tanker_loading(mass_kg,retained)
% TANKER_LOADING Independent fixed-load study. Original defaults stay intact.
% The reference CG and normalized mass distribution are held constant.

%% Select the initial loading and thrust retention
[base,~] = aircraft_screening_parameters();
if nargin < 1
    mass_kg = base.mass;
end
if nargin < 2
    retained = 1;
end
validateattributes(mass_kg,{'numeric'},{'scalar','real','finite','>=',217000,'<=',base.mass});
validateattributes(retained,{'numeric'},{'scalar','real','finite','>',0,'<=',1});
p = base;
p.reference_mass_kg = base.mass;
p.engine.retained = retained;

%% Scale mass-dependent fields consistently with fixed radii of gyration
ratio = mass_kg/base.mass;
p.mass = mass_kg;
p.weight = mass_kg*p.gravity;
p.wing_loading = p.weight/p.S;
p.inertia = ratio*base.inertia;
p.Ixx = p.inertia(1,1);
p.Iyy = p.inertia(2,2);
p.Izz = p.inertia(3,3);
p.Ixy = -p.inertia(1,2);
p.Ixz = -p.inertia(1,3);
p.Iyz = -p.inertia(2,3);
end
